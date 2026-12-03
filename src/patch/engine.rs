//! Patch engine: runs the module graph one frame at a time.
//!
//! ## Scheduling
//! The graph is split into strongly connected components (Tarjan). An
//! acyclic component (one module) runs once per frame on whole-frame
//! buffers. A component with a feedback loop runs in steps of B samples:
//! B = 1 when every module in it can work on any block length (the loop
//! closes with one sample of delay — the minimum in a sampled system), or
//! B = one frame when a frame-based module (device model, source, TV,
//! physical cable…) is in the loop. Cables that close a loop ("back
//! edges") read their source delayed by B.
//!
//! Components run as a dependency graph: each starts as soon as the ones it
//! reads from have finished, so independent branches run in parallel (each
//! module's own work is parallel too).
//!
//! ## Standards (domains)
//! Every module runs in a standard (NTSC-M, PAL-B/G…): its raster, sample
//! rate and frame clock. A standards converter (`Desc::native_in`) puts its
//! output in the standard it is set to; every other module takes the
//! standard of its main (or first) signal input, and modules without signal
//! inputs take the standard of what they feed when it all agrees (else the
//! patch's starting standard). Each standard runs its own frame clock
//! against stream time: per engine step the TV's standard runs one frame
//! and the others as many frames (0, 1, 2…) as their clocks need, producers
//! first and 0.05 s ahead per standard change on the way to the TV (so a
//! reader always finds its input made). A cable between standards carries
//! the voltage in time: it is resampled (cubic) at the consumer's sample
//! times from the producer's recent frames (`hist`); a converter's input
//! instead gets those frames in their own standard (`Io::native`).
//! Programme audio crossing standards goes through per-producer FIFOs.
//! A standard added to a running patch starts its clock at the current
//! stream time; one that fell far behind jumps.
//!
//! ## Band cables
//! A Band port (`PortKind::Band`) carries a whole frame of a radio band
//! (`band::BandFrame`) instead of a voltage stream. Its frames are owned by
//! the instance (`Inst::bands`, reused, never pooled) and read in place by
//! the modules patched to it (`Io::band_in`); a back edge reads the
//! previous frame's (`bands_prev`). Band modules are frame-only, so loops
//! through them run in frame steps. A band cable between standards carries
//! nothing (its rate belongs to its standard); physical cables, sync
//! protection, the TVs and the cross-standard history ignore band ports.
//! Patches without band cables take none of these paths.
//!
//! ## Sync protection
//! A node's sync mode keeps its main input's sync pulses (detected on the
//! signal: below −0.1 V) and optionally the blanking intervals (house
//! raster) untouched, so modules can process the picture without breaking
//! the timing — or, with "Affect everything", break it on purpose.

use super::band::BandFrame;
use super::{modules, Cable, Io, Jack, Module, Node, PMod, Patch, PortKind, Raster};
use crate::stage::Block;
use crate::standard::{Standard, System};

use std::collections::HashMap;
use std::time::Instant;

/// Sync-tip threshold for "keep sync pulses" (V).
const SYNC_THR: f32 = -0.1;

/// Shortest run below `SYNC_THR` taken as a sync pulse: 1/64 of a line
/// (≈ 1 µs). A sync separator tells sync from picture by pulse width, not
/// level alone: saturated blue / red chroma (and the burst) dips below
/// blanking for half a subcarrier cycle (≈ 0.14 µs NTSC) at a time, while
/// the narrowest sync is the 2.3 µs equalising pulse. Level alone kept
/// those chroma troughs from the input — strongly coloured bars stayed in
/// a "Keep sync" module's output.
fn sync_min_run(raster: &Raster) -> usize {
    (raster.spl / 64).max(4)
}
/// Most inputs a module can have (the 3D shape has the most: 21, six faces ×
/// RGB + background RGB).
const MAX_IN: usize = 32;

struct Inst {
    id: u32,
    kind: String,
    m: Option<Box<dyn Module>>,
    outs: Vec<Vec<f32>>,
    /// The previous frame's outputs (back edges read it).
    prev: Vec<Vec<f32>>,
    /// Programme audio carried with this module's outputs.
    audio: (Vec<f32>, Vec<f32>),
    data: String,
    frame_only: bool,
    /// Reads its modulation per sample (`Desc::modulatable`); otherwise the
    /// engine sets the modulated knobs once per call (frame) itself.
    modulatable: bool,
    /// (not `modulatable`) this frame's knob values after modulation, when
    /// any knob is modulated (a TV's screen decodes with them)
    mod_params: Option<crate::stage::ParamSet>,
    main_in: Option<usize>,
    /// Input whose programme audio rides along (Desc::audio_in or main_in).
    audio_in: Option<usize>,
    /// Desc::audio_in2.
    audio_in2: Option<usize>,
    n_in: usize,
    /// Scratch for back-edge inputs.
    tmp: Vec<Vec<f32>>,
    /// (v0.8.157) Sync protection's per-sample mask (`protect`), kept from call to call.
    mask: Vec<u8>,
    /// Time spent this frame (ms).
    ms: f32,
    /// The standard the module was last reset for.
    sys: System,
    native_in: bool,
    /// Noise salt given to the module (`Module::set_salt`).
    salt: u64,
    /// Per input / output: a Band port.
    in_band: Vec<bool>,
    out_band: Vec<bool>,
    /// Per output: the band frame of a Band output (empty for the others),
    /// and the previous frame's (back edges).
    bands: Vec<BandFrame>,
    bands_prev: Vec<BandFrame>,
    /// (v0.8.123) The first node of a 1-sample loop: its parallel runs.
    spec: SpecState,
}

/// One standard's frame clock and raster.
struct Domain {
    std: Standard,
    raster: Raster,
    frame: u64,
    abs: u64,
    zero: Vec<f32>,
    audio_frac: f64,
}

impl Domain {
    /// A standard's clock, starting with the first frame at or after
    /// stream time `t` (a standard added to a running patch joins in step).
    fn new(sys: System, t: f64) -> Self {
        let std = Standard::new(sys);
        let raster = Raster::new(&std);
        let mut d = Domain { zero: vec![0.0; raster.frame_len], std, raster, frame: 0, abs: 0, audio_frac: 0.0 };
        d.jump((t * d.std.frame_rate - 1e-6).ceil().max(0.0) as u64);
        d
    }
    fn jump(&mut self, frame: u64) {
        self.frame = frame;
        self.abs = frame * self.raster.frame_len as u64;
    }
    /// Stream time of the start of frame f (s).
    fn t_of(&self, f: u64) -> f64 {
        f as f64 / self.std.frame_rate
    }
    /// Programme-audio samples in the next frame (48 kHz).
    fn audio_len(&mut self) -> usize {
        self.audio_frac += crate::stage::AUDIO_RATE / self.std.frame_rate;
        let n = self.audio_frac.floor();
        self.audio_frac -= n;
        n as usize
    }
}

/// Where one input comes from.
#[derive(Clone, Copy)]
struct Src {
    /// Source instance index.
    si: usize,
    port: usize,
    /// Closes a loop: read delayed by the group's block.
    back: bool,
    /// Cable index (physical cables: processed buffer).
    cable: usize,
    /// 0 = same standard, 1 = other standard (resampled in time),
    /// 2 = a converter's native input.
    cross: u8,
}

/// What a TV after the first receives in one frame.
pub enum TvIn {
    /// Its own signal.
    Own(Block),
    /// The main TV's (wired alike).
    Main,
    /// That of the TV with this node id (wired alike; its frame at the same
    /// place counted from the end of its list, which is `Own`).
    Same(u32),
    /// Already decoded by the TV's own receiver (its Composite out is
    /// patched): its screen shows these pictures, no second decode.
    Decoded(Box<modules::io::TvPre>),
}

/// Cables into one node for this frame.
struct Wiring {
    ins: Vec<Option<Src>>,
    pms: Vec<Option<Src>>,
    /// Per output: patched anywhere.
    used: Vec<bool>,
    /// Instance feeding the audio input (`Inst::audio_in`), whose programme
    /// audio rides along.
    audio_from: Option<usize>,
    /// ... and it runs in another standard (audio through a FIFO).
    audio_cross: bool,
    /// Instance whose audio is read as `Io::audio2` (same standard only).
    audio2_from: Option<usize>,
}

struct Group {
    /// Instance indices in evaluation order.
    nodes: Vec<usize>,
    /// 1 = sample by sample (tight loops), 0 = one frame of the group's
    /// standard (acyclic groups, loops with frame-only modules / cables).
    block: usize,
    looped: bool,
    /// The standard its modules run in.
    dom: System,
}

/// A physical patch cable: the coax model (its travel time in it, v0.8.135).
struct CableRt {
    /// Standard it runs in.
    sys: System,
    key: (u8, u32),
    coax: crate::stages::cable::Coax,
    /// (v0.8.135) The physical cables on its source's output (a T-piece: each gets the source
    /// in parallel with the others' 75 Ω).
    split: usize,
    /// wall time of the last frame (ms)
    ms: f32,
    out: Vec<f32>,
}

/// Info about a Source node for the UI (transport, status).
#[derive(Clone, Debug)]
pub struct SourceInfo {
    pub node: u32,
    pub name: String,
    pub pos: Option<(f64, Option<f64>)>,
    pub error: Option<String>,
    pub late: u64,
    /// Performance log: how it plays, feeder totals, rasterising ms.
    pub mode: String,
    pub feed: crate::feeder::FeedStats,
    pub raster_ms: f64,
    /// Loading into RAM: (fraction done, seconds left).
    pub loading: Option<(f32, Option<f64>)>,
    /// A still image (held; no position to show or seek).
    pub still: bool,
    /// A folder's list: (1-based position, count, the file's name).
    pub playlist: Option<(usize, usize, String)>,
    /// Auto-crop's state (None: off).
    pub autocrop: Option<String>,
}

pub struct Engine {
    pub std: Standard,
    pub raster: Raster,
    insts: Vec<Inst>,
    groups: Vec<Group>,
    /// Cable index → is a back edge.
    back: Vec<bool>,
    sched_key: u64,
    cables: Vec<Cable>,
    phys: HashMap<usize, CableRt>,
    pub frame: u64,
    pub abs: u64,
    /// Per node (title, ms) of the last frame.
    pub times: Vec<(String, f32)>,
    /// Per node (id, ms, in a feedback loop). Loop members share the loop's
    /// time evenly (they run interleaved and cannot be timed apart).
    pub node_ms: Vec<(u32, f32, bool)>,
    /// Per physical cable (cable index in the patch, ms).
    pub cable_ms: Vec<(usize, f32)>,
    /// Scratch buffers for unpatched outputs while a module runs.
    sinks: std::sync::Mutex<Vec<Vec<f32>>>,
    /// Modulation rate of the patch (`Patch::mod_rate`).
    mod_rate: u8,
    /// Free frame buffers for module outputs (reused level by level).
    pool: Vec<Vec<f32>>,
    /// Programme audio of the last frame (for speakers / recorder).
    pub audio: (Vec<f32>, Vec<f32>),
    /// The TV node's input signals of the last frame.
    pub tv: Block,
    /// The main TV's screen pictures as its own receiver decoded them this
    /// frame (its Composite out patched), or None: decode `tv`.
    pub tv_pre: Option<modules::io::TvPre>,
    /// Slow motion (simulation speed < 1, set by the caller): the main TV's
    /// screen pictures are one per set field (see `Tv::slow`).
    pub slow: bool,
    /// CRTX: the main TV drives the simulated tube (its own receiver, when
    /// its Composite out is patched, makes the drive too: `TvPre::drive`).
    pub crtx: bool,
    /// (v0.8.115) The speakers and the recorder take the TV's sound as received (the app's
    /// Audio / record choice): every device's sound may reach them.
    pub tv_sound: bool,
    /// Every TV node, oldest first (as `Patch::tv_ids`; the first is the main
    /// screen).
    pub tv_ids: Vec<u32>,
    /// The other TVs' input signals: per TV (node id, its standard), the
    /// frames made since the pipeline last took them (at most 4 kept).
    pub tv_extra: Vec<(u32, System, Vec<TvIn>)>,
    /// The TV's Audio L / R inputs (any signal: sound from an Audio source,
    /// or composite to listen to) brought down to 48 kHz for the speakers /
    /// recorder; None when both are unpatched.
    pub tv_audio_in: Option<(Vec<f32>, Vec<f32>)>,
    /// Their DC-blocking high-pass states (input, output), L and R.
    tv_audio_hp: [(f32, f32); 2],
    pub sources: Vec<SourceInfo>,
    /// Pending seeks (node, seconds).
    pub seeks: Vec<(u32, f64)>,
    /// Pending folder-list steps (node, ±files).
    pub steps: Vec<(u32, i64)>,
    /// Frame clocks per standard in use.
    domains: HashMap<System, Domain>,
    /// Per instance: its standard.
    dom_of: Vec<System>,
    /// Standard of the TV node (what the receiver decodes).
    pub tv_system: System,
    /// Recent frames of outputs read across standards, by (node id, port).
    hist: HashMap<(u32, usize), Vec<crate::patch::NativeFrame>>,
    /// Programme audio crossing standards, per (source id, reader id):
    /// every reader has its own FIFO (the speakers are reader `u32::MAX`), so
    /// two readers of one source each get all of its audio.
    audio_fifo: HashMap<(u32, u32), (std::collections::VecDeque<f32>, std::collections::VecDeque<f32>)>,
    /// Audio samples of the TV standard's last frame.
    last_tv_na: usize,
    /// Stream time reached (end of the TV standard's last frame, s).
    t_now: f64,
    /// Visualiser output since it was last taken (per node id; waterfall
    /// rows accumulate, scopes keep the latest).
    pub viz: HashMap<u32, super::Viz>,
    /// Per node id: its standard (for the UI).
    pub node_sys: Vec<(u32, System)>,
    /// Per cable: 0 same standard, 1 resampled across standards, 2 native.
    cross: Vec<u8>,
    /// Per cable: from a Band output (into a Band input).
    band_cable: Vec<bool>,
    /// `take_prefeeds`: the histories taken out (output, the reader that has it).
    pre_keys: Vec<((u32, usize), usize)>,
    /// Resampled cross-standard signals for the domain frame being run.
    xbuf: HashMap<usize, Vec<f32>>,
    /// (v0.8.123) 1-sample loops of stateless modules run in pieces on every
    /// core (`run_loop_1`); on by default (off: in sequence, for checking
    /// that both give the same samples).
    pub speculate: bool,
    /// (v0.8.123) Pieces of such runs so far: (caught up, tried).
    pub spec_pieces: (u64, u64),
}

/// What a running module task may touch, as raw tables: each task owns the
/// instances of its group (exclusive) and only reads outputs of groups that
/// have finished (the scheduler's dependency counts guarantee it), or its
/// own group's (run sequentially inside the task).
struct Cx<'a> {
    insts: *mut Inst,
    /// Per instance: base of its output / previous-frame slot arrays
    /// (these arrays are not resized while the frame runs).
    outs: Vec<*mut Vec<f32>>,
    prevs: Vec<*const Vec<f32>>,
    /// Physical cable state per cable index (null = ideal wire).
    phys: Vec<*mut CableRt>,
    /// Per instance: base of its band frames / previous band frames.
    bands: Vec<*const BandFrame>,
    bprevs: Vec<*const BandFrame>,
    /// Per cable from another standard: the signal resampled into this one.
    cross: Vec<*const Vec<f32>>,
    /// Per converter input cable: the source's recent native frames.
    native: Vec<*const Vec<crate::patch::NativeFrame>>,
    /// Per instance with programme audio from another standard.
    xaudio: &'a HashMap<usize, (Vec<f32>, Vec<f32>)>,
    /// Stream time of this frame's first sample (s).
    t0: f64,
    std: &'a Standard,
    raster: &'a Raster,
    frame: u64,
    abs: u64,
    flen: usize,
    na: usize,
    zero: &'a [f32],
    /// Scratch output buffers for unpatched outputs (pool, reused).
    sinks: &'a std::sync::Mutex<Vec<Vec<f32>>>,
    /// Samples per modulation update (`patch::mod_hold`).
    hold: usize,
    /// (v0.8.123) `Engine::speculate`.
    spec: bool,
}

// SAFETY: see the type's comment — access is partitioned by the scheduler.
unsafe impl Sync for Cx<'_> {}
unsafe impl Send for Cx<'_> {}

impl Cx<'_> {
    /// Output `port` of instance `si` (finished, or in the caller's group).
    #[inline]
    unsafe fn out(&self, si: usize, port: usize) -> &[f32] {
        unsafe { (*self.outs[si].add(port)).as_slice() }
    }
    #[inline]
    unsafe fn prev(&self, si: usize, port: usize) -> &[f32] {
        unsafe { (*self.prevs[si].add(port)).as_slice() }
    }
    #[inline]
    unsafe fn audio(&self, si: usize) -> &(Vec<f32>, Vec<f32>) {
        unsafe { &*std::ptr::addr_of!((*self.insts.add(si)).audio) }
    }
    /// The processed signal of a physical cable (written by the consumer's
    /// own task before the consumer runs).
    #[inline]
    unsafe fn phys_out(&self, cable: usize) -> Option<&[f32]> {
        let p = *self.phys.get(cable)?;
        if p.is_null() {
            return None;
        }
        let o = unsafe { &*std::ptr::addr_of!((*p).out) };
        (o.len() == self.flen).then_some(o.as_slice())
    }
    /// A cable from another standard, resampled into this one.
    #[inline]
    unsafe fn cross_out(&self, cable: usize) -> Option<&[f32]> {
        let p = *self.cross.get(cable)?;
        if p.is_null() {
            return None;
        }
        Some(unsafe { (*p).as_slice() })
    }
    #[inline]
    unsafe fn native_in(&self, cable: usize) -> Option<&[crate::patch::NativeFrame]> {
        let p = *self.native.get(cable)?;
        if p.is_null() {
            return None;
        }
        Some(unsafe { (*p).as_slice() })
    }
    /// Band output `port` of instance `si` (finished, or earlier in the
    /// caller's group), or its previous frame.
    #[inline]
    unsafe fn band(&self, si: usize, port: usize, prev: bool) -> &BandFrame {
        unsafe { &*if prev { self.bprevs[si] } else { self.bands[si] }.add(port) }
    }
    #[inline]
    #[allow(clippy::mut_from_ref)]
    unsafe fn inst(&self, v: usize) -> &mut Inst {
        unsafe { &mut *self.insts.add(v) }
    }
}

impl Engine {
    pub fn new(std: &Standard) -> Self {
        Engine {
            std: std.clone(),
            raster: Raster::new(std),
            insts: Vec::new(),
            groups: Vec::new(),
            back: Vec::new(),
            sched_key: 0,
            cables: Vec::new(),
            phys: HashMap::new(),
            frame: 0,
            abs: 0,
            times: Vec::new(),
            node_ms: Vec::new(),
            cable_ms: Vec::new(),
            sinks: std::sync::Mutex::new(Vec::new()),
            mod_rate: 0,
            pool: Vec::new(),
            audio: (Vec::new(), Vec::new()),
            tv: Block::new(),
            tv_pre: None,
            slow: false,
            crtx: false,
            tv_sound: false,
            tv_ids: Vec::new(),
            tv_extra: Vec::new(),
            tv_audio_in: None,
            tv_audio_hp: [(0.0, 0.0); 2],
            sources: Vec::new(),
            seeks: Vec::new(),
            steps: Vec::new(),
            domains: HashMap::new(),
            dom_of: Vec::new(),
            tv_system: std.system,
            hist: HashMap::new(),
            audio_fifo: HashMap::new(),
            node_sys: Vec::new(),
            viz: HashMap::new(),
            last_tv_na: 0,
            t_now: 0.0,
            cross: Vec::new(),
            band_cable: Vec::new(),
            pre_keys: Vec::new(),
            xbuf: HashMap::new(),
            speculate: true,
            spec_pieces: (0, 0),
        }
    }

    /// Bring the instances in line with the patch (create / drop / data).
    fn sync_nodes(&mut self, patch: &Patch) {
        let std = &self.std;
        // id -> position in the patch (no linear searches: big patches)
        let pos: HashMap<u32, usize> = patch.nodes.iter().enumerate().map(|(k, n)| (n.id, k)).collect();
        self.insts.retain(|i| pos.get(&i.id).is_some_and(|&k| patch.nodes[k].kind == i.kind));
        let have: std::collections::HashSet<u32> = self.insts.iter().map(|i| i.id).collect();
        for n in &patch.nodes {
            if have.contains(&n.id) {
                continue;
            }
            let Some(m) = modules::make(&n.kind, std) else { continue };
            let d = m.desc();
            let (frame_only, modulatable, main_in, n_in, n_out) = (d.frame_only, d.modulatable, d.main_in, d.ins.len(), d.outs.len());
            let in_band: Vec<bool> = d.ins.iter().map(|p| p.kind == PortKind::Band).collect();
            let out_band: Vec<bool> = d.outs.iter().map(|p| p.kind == PortKind::Band).collect();
            // (band frames are whole frames: only frame-only modules have them)
            debug_assert!(frame_only || !in_band.iter().chain(&out_band).any(|&b| b), "{}: band ports need a frame-only module", d.id);
            let audio_in = d.audio_in.or(d.main_in);
            let audio_in2 = d.audio_in2;
            let native_in = d.native_in;
            self.insts.push(Inst {
                id: n.id,
                kind: n.kind.clone(),
                m: Some(m),
                outs: vec![Vec::new(); n_out],
                prev: vec![Vec::new(); n_out],
                audio: (Vec::new(), Vec::new()),
                data: String::from("\u{0}"),
                frame_only,
                modulatable,
                mod_params: None,
                main_in,
                audio_in,
                audio_in2,
                n_in,
                tmp: Vec::new(),
                mask: Vec::new(),
                ms: 0.0,
                sys: std.system,
                native_in,
                salt: 0,
                in_band,
                out_band,
                bands: vec![BandFrame::default(); n_out],
                bands_prev: vec![BandFrame::default(); n_out],
                spec: SpecState::default(),
            });
        }
        // instance order = patch order (stable, deterministic)
        self.insts.sort_by_key(|i| pos.get(&i.id).copied().unwrap_or(usize::MAX));
        // noise salts: the lowest id of each kind keeps the reference noise
        // (0), every other instance of that kind gets its own
        let mut first: HashMap<&str, u32> = HashMap::new();
        for i in &self.insts {
            let e = first.entry(i.kind.as_str()).or_insert(i.id);
            *e = (*e).min(i.id);
        }
        let salts: Vec<u64> = self.insts.iter().map(|i| crate::dsp::instance_salt(i.id, first[i.kind.as_str()])).collect();
        for (inst, s) in self.insts.iter_mut().zip(salts) {
            if inst.salt != s {
                inst.salt = s;
                if let Some(m) = inst.m.as_mut() {
                    m.set_salt(s);
                }
            }
        }
        // (every TV, the main one too, has its own receiver settings: its
        // node's params)
        let main_tv = self.insts.iter().filter(|i| i.kind == "tv").map(|i| i.id).min();
        for inst in &mut self.insts {
            let Some(n) = pos.get(&inst.id).map(|&k| &patch.nodes[k]) else { continue };
            let m = inst.m.as_mut().unwrap();
            m.params_mut().copy_values(&n.params);
            if inst.kind == "tv" {
                if let Some(t) = m.as_any().downcast_mut::<modules::io::Tv>() {
                    t.main = Some(inst.id) == main_tv;
                    t.slow = self.slow;
                    t.crtx = self.crtx;
                }
            }
            if inst.data != n.data {
                inst.data.clone_from(&n.data);
                m.set_data(&n.data);
            }
        }
    }

    /// A whole-frame module's knob values after this frame's modulation
    /// (None: no knob modulated — its node's values).
    pub fn mod_params(&self, id: u32) -> Option<&crate::stage::ParamSet> {
        self.insts.iter().find(|i| i.id == id).and_then(|i| i.mod_params.as_ref())
    }

    /// Recompute the schedule when the graph structure changed.
    fn schedule(&mut self, patch: &Patch) {
        use std::hash::{Hash, Hasher};
        let mut h = std::collections::hash_map::DefaultHasher::new();
        for i in &self.insts {
            i.id.hash(&mut h);
            i.kind.hash(&mut h);
        }
        for c in &patch.cables {
            c.from.hash(&mut h);
            c.to.hash(&mut h);
            c.phys.is_some().hash(&mut h);
        }
        // converters' target standards decide the domains
        for i in &self.insts {
            if i.native_in {
                if let Some(m) = &i.m {
                    m.params().0.first().map(|p| p.value.to_bits()).hash(&mut h);
                }
            }
        }
        let key = h.finish();
        self.cables.clone_from(&patch.cables);
        if key == self.sched_key && !self.groups.is_empty() {
            return;
        }
        self.sched_key = key;
        let n = self.insts.len();
        let idx: HashMap<u32, usize> = self.insts.iter().enumerate().map(|(i, x)| (x.id, i)).collect();
        let all_edges: Vec<Option<(usize, usize)>> = self
            .cables
            .iter()
            .map(|c| match (idx.get(&c.from.0), idx.get(&c.to.0)) {
                // a modulation cable into a module that ignores its jacks is no
                // edge, nor is a cable to / from a jack the module doesn't have
                // (as `wiring` ignores them: they must not order the modules
                // or set standards)
                (Some(&a), Some(&b)) if self.jack_ok(c, a, b) => Some((a, b)),
                _ => None,
            })
            .collect();
        // ---- standards: converters fix theirs (output side); the rest
        // follow their main / first input forwards, or what they feed
        let base = self.std.system;
        let native_v: Vec<bool> = self.insts.iter().map(|i| i.native_in).collect();
        let to_main: Vec<bool> = self.cables.iter().map(|c| matches!(c.to.1, Jack::In(0))).collect();
        let native_edge = |ci: usize, b: usize| native_v[b] && to_main[ci];
        let mut dom: Vec<Option<System>> = vec![None; n];
        for (v, inst) in self.insts.iter().enumerate() {
            if inst.native_in {
                let t = inst.m.as_ref().and_then(|m| m.params().0.first()).map(|p| p.value.round().max(0.0) as usize).unwrap_or(0);
                dom[v] = Some(System::ALL[t.min(System::ALL.len() - 1)]);
            }
        }
        // signal inputs only: a modulation source (LFO…) doesn't set a module's
        // standard, it follows the module it modulates
        let mut ins_of: Vec<Vec<(usize, usize, bool)>> = vec![Vec::new(); n]; // (src, cable, is main input)
        let mut outs_of: Vec<Vec<(usize, usize)>> = vec![Vec::new(); n]; // (dst, cable)
        for (ci, e) in all_edges.iter().enumerate() {
            if let Some((a, b)) = *e {
                let main = self.insts[b].main_in.is_some_and(|mi| self.cables[ci].to.1 == Jack::In(mi as u16));
                if matches!(self.cables[ci].to.1, Jack::In(_)) {
                    ins_of[b].push((a, ci, main));
                }
                outs_of[a].push((b, ci));
            }
        }
        // A module with signal inputs takes the standard of its main (or
        // first) input. A module without (generators, sources, LFOs) takes
        // the standard of the modules it feeds when they all agree; when
        // they disagree, or feed only converters, the starting standard.
        // Undecided modules wait for their neighbours; what stays undecided
        // (closed loops of undecided modules) gets the starting standard.
        let primary: Vec<Option<usize>> = (0..n).map(|v| ins_of[v].iter().find(|x| x.2).or(ins_of[v].first()).map(|x| x.0)).collect();
        let consumers: Vec<Vec<usize>> = (0..n).map(|v| outs_of[v].iter().filter(|&&(b, ci)| !native_edge(ci, b)).map(|&(b, _)| b).collect()).collect();
        let agree = |cs: &[usize], dom: &[Option<System>], lenient: bool| -> Option<System> {
            if cs.is_empty() {
                return Some(base);
            }
            let mut d: Option<System> = None;
            for &b in cs {
                let x = match dom[b] {
                    Some(x) => x,
                    None if lenient => base,
                    None => return None,
                };
                if d.is_some_and(|d| d != x) {
                    return Some(base);
                }
                d = Some(x);
            }
            d
        };
        for _ in 0..(4 * n + 4) {
            let mut changed = false;
            for v in 0..n {
                if self.insts[v].native_in {
                    continue;
                }
                let d = match primary[v] {
                    Some(a) => dom[a],
                    None => agree(&consumers[v], &dom, false),
                };
                if d.is_some() && d != dom[v] {
                    dom[v] = d;
                    changed = true;
                }
            }
            if !changed {
                // nothing moved: undecided consumers count as the starting standard
                for v in 0..n {
                    if !self.insts[v].native_in && primary[v].is_none() && dom[v].is_none() {
                        dom[v] = agree(&consumers[v], &dom, true);
                        changed = true;
                    }
                }
                if !changed {
                    break;
                }
            }
        }
        let dom: Vec<System> = dom.into_iter().map(|d| d.unwrap_or(base)).collect();
        // modules whose standard changed start over in the new one
        for (v, inst) in self.insts.iter_mut().enumerate() {
            if inst.sys != dom[v] {
                inst.sys = dom[v];
                if let Some(m) = inst.m.as_mut() {
                    m.reset(&Standard::new(dom[v]));
                }
                inst.outs.iter_mut().for_each(|o| *o = Vec::new());
                inst.prev.iter_mut().for_each(|o| *o = Vec::new());
            }
        }
        // same-standard cables are graph edges; the others are read from
        // history (resampled or native) and don't order the modules
        let edges: Vec<Option<(usize, usize)>> = all_edges
            .iter()
            .enumerate()
            .map(|(ci, e)| e.filter(|&(a, b)| dom[a] == dom[b] && !native_edge(ci, b)))
            .collect();
        self.cross = all_edges
            .iter()
            .enumerate()
            .map(|(ci, e)| match *e {
                Some((_, b)) if native_edge(ci, b) => 2,
                Some((a, b)) if dom[a] != dom[b] => 1,
                _ => 0,
            })
            .collect();
        self.band_cable = self.cables.iter().zip(&all_edges).map(|(c, e)| e.is_some_and(|(a, _)| self.insts[a].out_band.get(c.from.1 as usize).copied().unwrap_or(false))).collect();
        self.dom_of = dom.clone();
        let mut adj: Vec<Vec<usize>> = vec![Vec::new(); n];
        for &(a, b) in edges.iter().flatten() {
            adj[a].push(b);
        }
        let comps = tarjan(n, &adj); // reverse topological order
        let mut comp_of = vec![0usize; n];
        for (ci, c) in comps.iter().enumerate() {
            for &v in c {
                comp_of[v] = ci;
            }
        }
        self.groups.clear();
        let mut pos_in_order = vec![0usize; n];
        let mut counter = 0usize;
        // (v0.8.131) a loop's modules in an order that leaves its reference cables (a TBC's
        // Ref, a VCR's Ext sync: timing references, which a frame of lag does not change) as the
        // cables that close it, whatever order the modules were made in; else by index
        let is_ref = |ci: usize| -> bool {
            let c = &self.cables[ci];
            let Some((_, b)) = edges[ci] else { return false };
            match c.to.1 {
                Jack::In(i) => self.insts[b].m.as_ref().and_then(|m| m.desc().ins.get(i as usize).map(|p| p.key == "ref" || p.key == "ext_sync")).unwrap_or(false),
                Jack::Param(_) => false,
            }
        };
        for (ci, c) in comps.iter().enumerate().rev() {
            let self_loop = c.len() == 1 && adj[c[0]].contains(&c[0]);
            let looped = c.len() > 1 || self_loop;
            let mut nodes = c.clone();
            nodes.sort_unstable();
            if nodes.len() > 1 {
                // Kahn's order of the loop without its reference cables (lowest index first)
                let inn: Vec<bool> = (0..n).map(|v| comp_of[v] == ci).collect();
                let mut indeg = vec![0usize; n];
                let mut out_e: Vec<Vec<usize>> = vec![Vec::new(); n];
                for (k, e) in edges.iter().enumerate() {
                    if let Some((a, b)) = *e {
                        if inn[a] && inn[b] && a != b && !is_ref(k) {
                            indeg[b] += 1;
                            out_e[a].push(b);
                        }
                    }
                }
                let mut ready: std::collections::BTreeSet<usize> = nodes.iter().copied().filter(|&v| indeg[v] == 0).collect();
                let mut order = Vec::with_capacity(nodes.len());
                while let Some(&v) = ready.iter().next() {
                    ready.remove(&v);
                    order.push(v);
                    for &b in &out_e[v] {
                        indeg[b] -= 1;
                        if indeg[b] == 0 {
                            ready.insert(b);
                        }
                    }
                }
                if order.len() == nodes.len() {
                    nodes = order;
                }
            }
            for &v in &nodes {
                pos_in_order[v] = counter;
                counter += 1;
            }
            // block 0 = one frame of the group's standard ((v0.8.135) a physical cable inside
            // the loop no longer makes it frame steps: the coax runs sample by sample there)
            let block = if !looped || nodes.iter().any(|&v| self.insts[v].frame_only) { 0 } else { 1 };
            let gd = dom[nodes[0]];
            self.groups.push(Group { nodes, block, looped, dom: gd });
        }
        self.back = edges
            .iter()
            .map(|e| match e {
                Some((a, b)) => comp_of[*a] == comp_of[*b] && pos_in_order[*a] >= pos_in_order[*b],
                None => false,
            })
            .collect();
    }

    /// Whether a cable joins jacks its modules have (as `wiring` reads
    /// them), of the same kind (a band only into a band input, never into a
    /// modulation jack).
    fn jack_ok(&self, c: &super::Cable, a: usize, b: usize) -> bool {
        let np = self.insts[b].m.as_ref().map(|m| m.params().0.len()).unwrap_or(0);
        let Some(&ob) = self.insts[a].out_band.get(c.from.1 as usize) else { return false };
        match c.to.1 {
            Jack::In(i) => self.insts[b].in_band.get(i as usize).is_some_and(|&ib| ib == ob),
            Jack::Param(i) => (i as usize) < np && !ob,
        }
    }

    /// Cables into node v (`into` = indices of the cables ending at v,
    /// `used` = which of v's outputs are patched).
    fn wiring(&self, v: usize, idx: &HashMap<u32, usize>, into: &[usize], used: Vec<bool>) -> Wiring {
        let n_in = self.insts[v].n_in;
        let np = self.insts[v].m.as_ref().map(|m| m.params().0.len()).unwrap_or(0);
        let mut w = Wiring { ins: vec![None; n_in], pms: vec![None; np], used, audio_from: None, audio_cross: false, audio2_from: None };
        for &ci in into {
            let c = &self.cables[ci];
            let Some(&si) = idx.get(&c.from.0) else { continue };
            if c.from.1 as usize >= self.insts[si].outs.len() {
                continue;
            }
            if !self.jack_ok(c, si, v) {
                continue;
            }
            let s = Src { si, port: c.from.1 as usize, back: self.back[ci], cable: ci, cross: self.cross.get(ci).copied().unwrap_or(0) };
            match c.to.1 {
                Jack::In(i) if (i as usize) < n_in => w.ins[i as usize] = Some(s),
                Jack::Param(i) if (i as usize) < np => w.pms[i as usize] = Some(s),
                _ => {}
            }
        }
        w.audio_from = self.insts[v].audio_in.and_then(|mi| w.ins.get(mi).copied().flatten()).filter(|s| s.si != v).map(|s| s.si);
        w.audio_cross = self.insts[v].audio_in.and_then(|mi| w.ins.get(mi).copied().flatten()).is_some_and(|s| s.si != v && s.cross != 0);
        w.audio2_from = self.insts[v].audio_in2.and_then(|mi| w.ins.get(mi).copied().flatten()).filter(|s| s.si != v && s.cross == 0).map(|s| s.si);
        w
    }

    /// Run one engine step: one frame of the TV's standard, and as many
    /// frames of the other standards in the patch as their clocks need.
    /// (`_na` is ignored: each standard counts its own programme audio.)
    pub fn run(&mut self, patch: &Patch, _na: usize) {
        let mut pm = crate::prof::start();
        self.mod_rate = patch.mod_rate;
        // (set again when the main TV's standard runs a frame)
        self.tv_pre = None;
        crate::media::RAM_LOAD.store(patch.ram_load, std::sync::atomic::Ordering::Relaxed);
        self.sync_nodes(patch);
        pm.lap(20, "eng sync_nodes");
        self.schedule(patch);
        pm.lap(21, "eng schedule");
        for (node, t) in std::mem::take(&mut self.seeks) {
            if let Some(i) = self.insts.iter_mut().find(|i| i.id == node) {
                if let Some(s) = i.m.as_mut().unwrap().as_any().downcast_mut::<modules::io::Source>() {
                    s.seek(t);
                }
            }
        }
        for (node, d) in std::mem::take(&mut self.steps) {
            if let Some(i) = self.insts.iter_mut().find(|i| i.id == node) {
                if let Some(s) = i.m.as_mut().unwrap().as_any().downcast_mut::<modules::io::Source>() {
                    s.step(d);
                }
            }
        }
        self.prepare_phys();
        let idx: HashMap<u32, usize> = self.insts.iter().enumerate().map(|(i, x)| (x.id, i)).collect();
        let mut into: Vec<Vec<usize>> = vec![Vec::new(); self.insts.len()];
        let mut used: Vec<Vec<bool>> = self.insts.iter().map(|i| vec![false; i.outs.len()]).collect();
        for (ci, c) in self.cables.iter().enumerate() {
            if let Some(u) = idx.get(&c.from.0).and_then(|&a| used[a].get_mut(c.from.1 as usize)) {
                *u = true;
            }
            if let Some(&b) = idx.get(&c.to.0) {
                into[b].push(ci);
            }
        }
        let wirings: Vec<Wiring> = (0..self.insts.len()).map(|v| self.wiring(v, &idx, &into[v], std::mem::take(&mut used[v]))).collect();
        // (v0.8.115) the cable plant, (v0.8.119) the VCR, (v0.8.128) the LaserDisc make their
        // sound only when something takes it: the TV's sound as received, or any module
        // downstream but a TV or a visualiser (a device that carries it on, a listener; its own
        // audio jacks it checks itself). ((v0.8.128) The list is the wrapper's: v0.8.127 put the
        // LaserDisc there and not here — its sound was made always.)
        for k in 0..self.insts.len() {
            let kind = self.insts[k].kind.as_str();
            if !crate::patch::wrap::SOUND_ON_DEMAND.contains(&kind) && !crate::patch::wrap::SOUND_HINT.contains(&kind) {
                continue;
            }
            let mut wanted = self.tv_sound;
            let mut seen = vec![false; self.insts.len()];
            let mut todo = vec![k];
            seen[k] = true;
            while let Some(v) = todo.pop() {
                if wanted {
                    break;
                }
                let from = self.insts[v].id;
                for c in self.cables.iter().filter(|c| c.from.0 == from) {
                    let Some(&w) = idx.get(&c.to.0) else { continue };
                    if seen[w] {
                        continue;
                    }
                    seen[w] = true;
                    let viz = self.insts[w].m.as_ref().is_some_and(|m| m.desc().viz);
                    if self.insts[w].kind != "tv" && !viz {
                        wanted = true;
                    }
                    todo.push(w);
                }
            }
            if let Some(m) = self.insts[k].m.as_mut() {
                m.set_sound_wanted(wanted);
            }
        }
        let pos: HashMap<u32, usize> = patch.nodes.iter().enumerate().map(|(k, n)| (n.id, k)).collect();
        let node_of = |id: u32| pos.get(&id).map(|&k| &patch.nodes[k]);
        let title = |id: u32| node_title(node_of(id));
        let nodes: Vec<Option<&Node>> = self.insts.iter().map(|i| node_of(i.id)).collect();
        for inst in self.insts.iter_mut() {
            inst.ms = 0.0;
        }
        // ---- the standards in use, producers first
        let base = self.std.system;
        // every TV; the first is the main screen (and sets the standard the
        // frame clock follows)
        // (oldest first, as `Patch::tv_ids`)
        let mut tvs: Vec<usize> = self.insts.iter().enumerate().filter(|(_, i)| i.kind == "tv").map(|(k, _)| k).collect();
        tvs.sort_by_key(|&k| self.insts[k].id);
        let tv_i = tvs.first().copied();
        self.tv_ids = tvs.iter().map(|&k| self.insts[k].id).collect();
        {
            let ids = &self.tv_ids;
            self.tv_extra.retain(|e| ids.iter().skip(1).any(|&i| i == e.0));
        }
        let tv_sys = tv_i.map(|t| self.dom_of[t]).unwrap_or(base);
        self.tv_system = tv_sys;
        let mut doms: Vec<System> = self.dom_of.clone();
        doms.push(tv_sys);
        doms.sort_by_key(|d| System::ALL.iter().position(|x| x == d));
        doms.dedup();
        let t_now = self.t_now;
        for d in &doms {
            self.domains.entry(*d).or_insert_with(|| Domain::new(*d, t_now));
        }
        self.domains.retain(|k, _| doms.contains(k));
        // depth = longest chain of standard changes down to the TV's
        let mut dedges: Vec<(System, System)> = Vec::new();
        for (ci, c) in self.cables.iter().enumerate() {
            if self.cross.get(ci).copied().unwrap_or(0) != 0 {
                if let (Some(&a), Some(&b)) = (idx.get(&c.from.0), idx.get(&c.to.0)) {
                    dedges.push((self.dom_of[a], self.dom_of[b]));
                }
            }
        }
        // Lead (`depth`): how many standard changes a standard is upstream of
        // the TV's. The TV's standard has none and runs exactly one frame per
        // step; standards that don't lead to the TV (a converter whose output
        // goes nowhere, side branches) have none either. Each change towards
        // the TV adds 0.05 s, so a reader always finds its input made.
        let mut depth: HashMap<System, usize> = doms.iter().map(|&d| (d, 0)).collect();
        let mut feeds_tv: std::collections::HashSet<System> = [tv_sys].into_iter().collect();
        for _ in 0..doms.len() {
            for &(a, b) in &dedges {
                if a != b && a != tv_sys && feeds_tv.contains(&b) {
                    feeds_tv.insert(a);
                    let db = depth[&b];
                    let da = depth.get_mut(&a).unwrap();
                    *da = (*da).max(db + 1).min(doms.len());
                }
            }
        }
        // run order: most lead first; equal lead: producers before consumers
        let mut rank: HashMap<System, usize> = doms.iter().map(|&d| (d, 0)).collect();
        for _ in 0..doms.len() {
            for &(a, b) in &dedges {
                if a != b {
                    let ra = rank[&a];
                    let rb = rank.get_mut(&b).unwrap();
                    *rb = (*rb).max(ra + 1).min(doms.len());
                }
            }
        }
        let mut order = doms.clone();
        order.sort_by_key(|d| (std::cmp::Reverse(depth[d]), rank[d]));
        let t_end = {
            let tvd = &self.domains[&tv_sys];
            tvd.t_of(tvd.frame + 1)
        };
        pm.lap(22, "eng prep+wiring");
        let mut loop_ms_all: Vec<(usize, f32)> = Vec::new();
        for d in order {
            // the TV's standard runs one frame; producers run ahead a little
            // (0.05 s per standard change) so every reader finds its input
            let target = t_end + depth[&d] as f64 * 0.05;
            {
                // far behind (stalled): jump instead of catching up
                let dm = self.domains.get_mut(&d).unwrap();
                if dm.t_of(dm.frame) < target - 0.5 {
                    let f = ((target - 0.1) * dm.std.frame_rate).floor().max(0.0) as u64;
                    dm.jump(f);
                }
            }
            // (never more than one frame of the TV's standard per step — its
            // frames are what the screen shows — and a few of any other)
            let cap = if d == tv_sys { 1 } else { 8 };
            for it in 0..cap {
                let dm = &self.domains[&d];
                if dm.t_of(dm.frame) >= target - 1e-9 {
                    break;
                }
                // converters in another standard reading this one: their
                // decoding runs alongside this standard's first frame here
                // (it only reads frames made before)
                let pre = if it == 0 { self.take_prefeeds(d, &idx) } else { Vec::new() };
                let lm = if pre.is_empty() {
                    self.run_domain_frame(d, &wirings, &nodes, &idx, &tvs)
                } else {
                    let mut pre = pre;
                    let (lm, _) = rayon::join(
                        || self.run_domain_frame(d, &wirings, &nodes, &idx, &tvs),
                        || {
                            use rayon::prelude::*;
                            pre.par_iter_mut().for_each(|(_, m, h, ms)| {
                                let t = std::time::Instant::now();
                                m.prefeed(h);
                                // (its time counts as the converter's)
                                *ms = t.elapsed().as_secs_f32() * 1e3;
                            });
                        },
                    );
                    self.put_prefeeds(pre);
                    lm
                };
                loop_ms_all.extend(lm);
            }
        }
        self.t_now = t_end;
        pm.lap(23, "eng levels (modules)");
        let mut loop_times: Vec<(String, f32)> = Vec::new();
        let mut loop_node_ms: Vec<(u32, f32, bool)> = Vec::new();
        for (g, lms) in loop_ms_all {
            let gr = &self.groups[g];
            let names: Vec<String> = gr.nodes.iter().map(|&v| title(self.insts[v].id)).collect();
            let sp = self.insts[gr.nodes[0]].spec;
            if gr.block == 1 && sp.used {
                self.spec_pieces.0 += sp.caught as u64;
                self.spec_pieces.1 += sp.pieces as u64;
            }
            let kind = match gr.block {
                1 if sp.used => "1-sample, in parallel",
                1 => "1-sample",
                _ => "1-frame",
            };
            loop_times.push((format!("loop [{}] ({kind})", names.join(", ")), lms));
            for &v in &gr.nodes {
                loop_node_ms.push((self.insts[v].id, lms / gr.nodes.len() as f32, true));
            }
        }
        self.times = self.insts.iter().filter(|i| i.ms > 0.0).map(|i| (title(i.id), i.ms)).collect();
        self.times.extend(loop_times);
        self.node_ms = self.insts.iter().filter(|i| i.ms > 0.0).map(|i| (i.id, i.ms, false)).collect();
        self.node_ms.extend(loop_node_ms);
        self.cable_ms = self.phys.iter().map(|(ci, p)| (*ci, p.ms)).collect();
        for (ci, p) in &self.phys {
            if let Some(c) = self.cables.get(*ci) {
                let name = format!("cable {} -> {} (coax {:.0} m)", title(c.from.0), title(c.to.0), c.phys.map(|p| p.length).unwrap_or(0.0));
                self.times.push((name, p.ms));
            }
        }
        self.node_sys = self.insts.iter().zip(&self.dom_of).map(|(i, d)| (i.id, *d)).collect();
        // forget history of outputs no longer read across standards
        let live: std::collections::HashSet<(u32, usize)> = self
            .cables
            .iter()
            .enumerate()
            .filter(|(ci, _)| self.cross.get(*ci).copied().unwrap_or(0) != 0)
            .map(|(_, c)| (c.from.0, c.from.1 as usize))
            .collect();
        self.hist.retain(|k, _| live.contains(k));
        pm.lap(24, "eng times");
        // programme audio (speakers / recorder): the first source with audio
        // on, in the TV's standard (or through its FIFO from another one)
        self.sources.clear();
        let tv_na = self.last_tv_na;
        self.audio = (vec![0.0; tv_na], vec![0.0; tv_na]);
        let mut got = false;
        for (v, inst) in self.insts.iter_mut().enumerate() {
            if let Some(s) = inst.m.as_mut().unwrap().as_any().downcast_mut::<modules::io::Source>() {
                let (mode, feed, raster_ms) = s.perf();
                self.sources.push(SourceInfo { node: inst.id, name: s.name(), pos: s.position(), error: s.error(), late: s.late(), mode, feed, raster_ms, loading: s.loading(), still: s.still(), playlist: s.playlist(), autocrop: s.autocrop_text() });
                if !got && s.programme_audio() {
                    if self.dom_of[v] == tv_sys {
                        if inst.audio.0.len() == tv_na && inst.audio.0.iter().any(|v| *v != 0.0) {
                            self.audio = inst.audio.clone();
                            got = true;
                        }
                    } else if let Some(f) = self.audio_fifo.get_mut(&(inst.id, u32::MAX)) {
                        let take = |q: &mut std::collections::VecDeque<f32>| (0..tv_na).map(|_| q.pop_front().unwrap_or(0.0)).collect::<Vec<f32>>();
                        self.audio = (take(&mut f.0), take(&mut f.1));
                        got = true;
                    }
                }
            }
        }
        pm.lap(26, "eng audio+tv");
    }

    /// The converters reading standard `d` from another one (native input
    /// from a module of `d`): each taken out with its source's history
    /// (taken out too: the run of `d` appends this frame to a fresh one,
    /// merged back by `put_prefeeds`). Several readers of one output share
    /// it (the first gets it, the others a copy).
    #[allow(clippy::type_complexity)]
    fn take_prefeeds(&mut self, d: System, idx: &HashMap<u32, usize>) -> Vec<(usize, Box<dyn Module>, Vec<crate::patch::NativeFrame>, f32)> {
        let mut out: Vec<(usize, Box<dyn Module>, Vec<crate::patch::NativeFrame>, f32)> = Vec::new();
        let mut keys: Vec<(usize, (u32, usize))> = Vec::new();
        for (ci, c) in self.cables.iter().enumerate() {
            if self.cross.get(ci).copied().unwrap_or(0) != 2 {
                continue;
            }
            let (Some(&a), Some(&b)) = (idx.get(&c.from.0), idx.get(&c.to.0)) else { continue };
            if self.dom_of[a] != d || self.dom_of[b] == d || self.insts[b].m.is_none() || keys.iter().any(|k| k.0 == b) {
                continue;
            }
            keys.push((b, (c.from.0, c.from.1 as usize)));
        }
        let mut taken: HashMap<(u32, usize), Vec<crate::patch::NativeFrame>> = HashMap::new();
        for (b, key) in keys {
            let h = match taken.get(&key) {
                Some(h) => h.iter().map(|f| crate::patch::NativeFrame { frame: f.frame, t0: f.t0, system: f.system, data: f.data.clone() }).collect(),
                None => {
                    let h = self.hist.remove(&key).unwrap_or_default();
                    taken.insert(key, Vec::new());
                    self.pre_keys.push((key, b));
                    h
                }
            };
            let m = self.insts[b].m.take().unwrap();
            out.push((b, m, h, 0.0));
        }
        out
    }

    /// After `take_prefeeds`: the modules back, the histories merged with
    /// what the run appended (a run of consecutive frames, ~0.3 s).
    #[allow(clippy::type_complexity)]
    fn put_prefeeds(&mut self, pre: Vec<(usize, Box<dyn Module>, Vec<crate::patch::NativeFrame>, f32)>) {
        let keys = std::mem::take(&mut self.pre_keys);
        let mut hs: HashMap<usize, Vec<crate::patch::NativeFrame>> = HashMap::new();
        for (b, m, h, ms) in pre {
            self.insts[b].m = Some(m);
            self.insts[b].ms += ms;
            hs.insert(b, h);
        }
        for (key, b) in keys {
            let mut h = hs.remove(&b).unwrap_or_default();
            let new = self.hist.remove(&key).unwrap_or_default();
            for f in new {
                if h.last().is_some_and(|l| l.system != f.system || l.frame + 1 != f.frame) {
                    h.clear();
                }
                let t0 = f.t0;
                h.push(f);
                while h.len() > 2 && h[0].t0 < t0 - 0.3 {
                    h.remove(0);
                }
            }
            self.hist.insert(key, h);
        }
    }

    /// One frame of standard `d`: the modules running in it, in dependency
    /// order. Returns the loop groups' times.
    fn run_domain_frame(&mut self, d: System, wirings: &[Wiring], nodes: &[Option<&Node>], idx: &HashMap<u32, usize>, tvs: &[usize]) -> Vec<(usize, f32)> {
        let tv_i = tvs.first().copied();
        let (flen, na, t0, fs) = {
            let dm = self.domains.get_mut(&d).unwrap();
            let na = dm.audio_len();
            (dm.raster.frame_len, na, dm.t_of(dm.frame), dm.std.fs)
        };
        let n_inst = self.insts.len();
        let in_dom: Vec<bool> = self.dom_of.iter().map(|&x| x == d).collect();
        // ---- signals from other standards, resampled at this frame's sample
        // times; programme audio from them through FIFOs
        self.xbuf.clear();
        for (ci, c) in self.cables.iter().enumerate() {
            if self.cross.get(ci).copied().unwrap_or(0) != 1 || self.band_cable.get(ci).copied().unwrap_or(false) {
                continue;
            }
            let Some(&b) = idx.get(&c.to.0) else { continue };
            if !in_dom[b] {
                continue;
            }
            let mut buf = vec![0.0f32; flen];
            if let Some(h) = self.hist.get(&(c.from.0, c.from.1 as usize)) {
                resample(h, t0, fs, &mut buf);
            }
            self.xbuf.insert(ci, buf);
        }
        let mut xaudio: HashMap<usize, (Vec<f32>, Vec<f32>)> = HashMap::new();
        for (v, w) in wirings.iter().enumerate() {
            if in_dom[v] && w.audio_cross {
                if let Some(a) = w.audio_from {
                    let f = self.audio_fifo.entry((self.insts[a].id, self.insts[v].id)).or_default();
                    let take = |q: &mut std::collections::VecDeque<f32>| (0..na).map(|_| q.pop_front().unwrap_or(0.0)).collect::<Vec<f32>>();
                    xaudio.insert(v, (take(&mut f.0), take(&mut f.1)));
                }
            }
        }
        // ---- Output buffers live only while needed: a patched output gets a
        // frame buffer from the pool when its module runs and gives it back
        // once every module reading it has run (outputs read through back
        // edges, by the TV, across standards or by a physical cable inside
        // their own loop stay to the end of the frame). Unpatched outputs get
        // scratch buffers (`sinks`) while the module runs. Memory follows the
        // patch's width, not its size, and freed (cache-warm) buffers are
        // reused.
        let mut pool = std::mem::take(&mut self.pool);
        for (v, inst) in self.insts.iter_mut().enumerate() {
            if !in_dom[v] {
                continue;
            }
            for buf in inst.outs.iter_mut() {
                if buf.capacity() > 0 {
                    pool.push(std::mem::take(buf));
                }
            }
        }
        let ng = self.groups.len();
        let mut group_of = vec![usize::MAX; n_inst];
        for (g, gr) in self.groups.iter().enumerate() {
            for &v in &gr.nodes {
                group_of[v] = g;
            }
        }
        let mut keep_alive: Vec<Vec<bool>> = self.insts.iter().map(|i| vec![false; i.outs.len()]).collect();
        let mut keep_prev = keep_alive.clone();
        // outputs read from other standards (or by converters): kept for history
        let mut to_hist: Vec<(usize, usize)> = Vec::new();
        // (source, reader) pairs of programme audio read in another standard
        let mut audio_out: Vec<(usize, u32)> = Vec::new();
        let mut readers: Vec<Vec<Vec<usize>>> = self.insts.iter().map(|i| vec![Vec::new(); i.outs.len()]).collect();
        let mut preds: Vec<Vec<usize>> = vec![Vec::new(); ng];
        for (u, w) in wirings.iter().enumerate() {
            for src in w.ins.iter().chain(w.pms.iter()).flatten() {
                let (si, port) = (src.si, src.port);
                if port >= keep_alive[si].len() {
                    continue;
                }
                // a band output: its frame is the instance's own (never
                // pooled or freed), not read across standards
                let band = self.insts[si].out_band[port];
                if band {
                    keep_alive[si][port] = true;
                }
                if src.cross != 0 {
                    if in_dom[si] && !band {
                        keep_alive[si][port] = true;
                        if !to_hist.contains(&(si, port)) {
                            to_hist.push((si, port));
                        }
                    }
                    continue;
                }
                if !in_dom[u] {
                    continue;
                }
                let gu = group_of[u];
                let gs = group_of[si];
                let phys_in_group = self.phys.contains_key(&src.cable) && gs == gu;
                if src.back || phys_in_group {
                    keep_alive[si][port] = true;
                    keep_prev[si][port] = true;
                } else if tvs.contains(&u) {
                    // (every TV reads its inputs after the frame has run)
                    keep_alive[si][port] = true;
                }
                if !readers[si][port].contains(&gu) {
                    readers[si][port].push(gu);
                }
                if gs != gu && !src.back && gu != usize::MAX && gs != usize::MAX && !preds[gu].contains(&gs) {
                    preds[gu].push(gs);
                }
            }
            if w.audio_cross {
                if let Some(a) = w.audio_from {
                    let key = (a, self.insts[u].id);
                    if in_dom[a] && !audio_out.contains(&key) {
                        audio_out.push(key);
                    }
                }
            }
        }
        let mut succ: Vec<Vec<usize>> = vec![Vec::new(); ng];
        for (g, ps) in preds.iter().enumerate() {
            for &q in ps {
                succ[q].push(g);
            }
        }
        // per group: the outputs it is a reader of (freed by the last reader)
        let mut frees: Vec<Vec<(usize, usize)>> = vec![Vec::new(); ng];
        let mut readers_left: Vec<Vec<std::sync::atomic::AtomicUsize>> = Vec::with_capacity(n_inst);
        for (si, per) in readers.iter().enumerate() {
            let mut row = Vec::with_capacity(per.len());
            for (port, rs) in per.iter().enumerate() {
                row.push(std::sync::atomic::AtomicUsize::new(rs.len()));
                // ((v0.8.159) in the goldens every output stays to the end of the frame:
                // `keep_outputs`)
                if !keep_alive[si][port] && !keep_outputs() {
                    for &g in rs {
                        if g != usize::MAX {
                            frees[g].push((si, port));
                        }
                    }
                }
            }
            readers_left.push(row);
        }
        // ---- run this standard's groups as a dependency graph: a group
        // starts as soon as the groups it reads from have finished (no level
        // barriers), so a slow loop or serial module never holds up
        // unrelated branches.
        let mut phys_tab: Vec<*mut CableRt> = vec![std::ptr::null_mut(); self.cables.len()];
        for (ci, rt) in self.phys.iter_mut() {
            if let Some(slot) = phys_tab.get_mut(*ci) {
                *slot = rt as *mut CableRt;
            }
        }
        let mut cross_tab: Vec<*const Vec<f32>> = vec![std::ptr::null(); self.cables.len()];
        for (ci, b) in &self.xbuf {
            cross_tab[*ci] = b as *const Vec<f32>;
        }
        let mut native_tab: Vec<*const Vec<crate::patch::NativeFrame>> = vec![std::ptr::null(); self.cables.len()];
        for (ci, c) in self.cables.iter().enumerate() {
            if self.cross.get(ci).copied().unwrap_or(0) == 2 {
                if let Some(h) = self.hist.get(&(c.from.0, c.from.1 as usize)) {
                    native_tab[ci] = h as *const Vec<crate::patch::NativeFrame>;
                }
            }
        }
        let used: Vec<Vec<bool>> = wirings.iter().map(|w| w.used.clone()).collect();
        let dm = &self.domains[&d];
        let fr = FrameRun {
            cx: Cx {
                outs: self.insts.iter_mut().map(|i| i.outs.as_mut_ptr()).collect(),
                prevs: self.insts.iter().map(|i| i.prev.as_ptr()).collect(),
                bands: self.insts.iter().map(|i| i.bands.as_ptr()).collect(),
                bprevs: self.insts.iter().map(|i| i.bands_prev.as_ptr()).collect(),
                insts: self.insts.as_mut_ptr(),
                phys: phys_tab,
                cross: cross_tab,
                native: native_tab,
                xaudio: &xaudio,
                t0,
                std: &dm.std,
                raster: &dm.raster,
                frame: dm.frame,
                abs: dm.abs,
                flen,
                na,
                zero: &dm.zero,
                sinks: &self.sinks,
                hold: crate::patch::mod_hold(self.mod_rate, dm.raster.spl),
                spec: self.speculate,
            },
            groups: &self.groups,
            wirings,
            nodes,
            used: &used,
            group_of: &group_of,
            pool: std::sync::Mutex::new(pool),
            pending: preds.iter().map(|p| std::sync::atomic::AtomicUsize::new(p.len())).collect(),
            succ,
            readers_left,
            frees,
            loop_ms: std::sync::Mutex::new(Vec::new()),
            started: (0..ng).map(|_| std::sync::atomic::AtomicBool::new(false)).collect(),
        };
        // (v0.8.124) The groups with nothing to wait for, taken before any starts: a group
        // started here can finish and start its successors while this loop still runs, and a
        // successor later in the list then read 0 pending here too and ran a second time, at
        // the same time — its module taken twice, its outputs given buffers and freed twice
        // (other groups then read freed, empty buffers: the crash of v0.8.123 with many
        // modules, "range end index … out of range for slice of length 0")
        let ready: Vec<usize> = (0..ng).filter(|&g| fr.groups[g].dom == d && preds[g].is_empty()).collect();
        rayon::scope(|sc| {
            for g in ready {
                let f = &fr;
                sc.spawn(move |sc| run_group(sc, f, g));
                // (tests: the spawning thread held up between starts, as a busy machine's
                // scheduler does: the groups started first finish meanwhile)
                #[cfg(test)]
                {
                    let us = tests::SPAWN_PAUSE_US.load(std::sync::atomic::Ordering::Relaxed);
                    if us > 0 {
                        std::thread::sleep(std::time::Duration::from_micros(us));
                    }
                }
            }
        });
        let FrameRun { pool, loop_ms, .. } = fr;
        self.pool = pool.into_inner().unwrap();
        // ---- the TVs' screen pictures already decoded by their own
        // receivers (Composite out patched): no second decode
        let mut pres: std::collections::HashMap<usize, modules::io::TvPre> = std::collections::HashMap::new();
        for &ti in tvs.iter().filter(|&&t| in_dom[t]) {
            if let Some(p) = self.insts[ti].m.as_mut().and_then(|m| m.as_any().downcast_mut::<modules::io::Tv>()).and_then(|t| t.pre.take()) {
                pres.insert(ti, p);
            }
        }
        // ---- the TV node's inputs -> receiver block
        if tv_i.is_some_and(|t| in_dom[t]) {
            let ti = tv_i.unwrap();
            self.tv_pre = pres.remove(&ti);
            self.last_tv_na = na;
            self.tv = Block::new();
            let w = &wirings[ti];
            // ((v0.8.157) the frame of zeros cloned only when the video input is unpatched:
            // a patched one replaces it just below — it was cloned (1.9 MB) and dropped)
            let video_in = !modules::io::TV_PORTS.is_empty() && w.ins.first().copied().flatten().is_some();
            self.tv.video = if video_in { Vec::new() } else { self.domains[&d].zero.clone() };
            self.tv.video_open = true;
            for (k, name) in modules::io::TV_PORTS.iter().enumerate() {
                if let Some(s) = w.ins.get(k).copied().flatten() {
                    let data = self.src_data(&s, 0, flen).to_vec();
                    if k == 0 {
                        self.tv.video = data;
                        self.tv.video_open = false;
                    } else {
                        self.tv.set_wire(name, data);
                    }
                }
            }
            // the Audio L / R inputs at 48 kHz (`signal_to_audio`); one side
            // alone plays on both
            let mut side = |port: usize, k: usize| -> Option<Vec<f32>> {
                let s = w.ins.get(port).copied().flatten()?;
                if na == 0 {
                    return None;
                }
                // (v0.8.157) the signal read in place (it was copied out, a frame, only to
                // be borrowed alongside the filter state): the state copied out and back
                let mut hp = self.tv_audio_hp[k];
                let a = super::signal_to_audio(self.src_data(&s, 0, flen), na, &mut hp);
                self.tv_audio_hp[k] = hp;
                Some(a)
            };
            let l = side(modules::io::TV_AUDIO_L, 0);
            let r = side(modules::io::TV_AUDIO_R, 1);
            self.tv_audio_in = match (l, r) {
                (Some(l), Some(r)) => Some((l, r)),
                (Some(l), None) => Some((l.clone(), l)),
                (None, Some(r)) => Some((r.clone(), r)),
                (None, None) => None,
            };
            if let Some(a) = w.audio_from {
                if w.audio_cross {
                    if let Some(x) = xaudio.get(&ti) {
                        self.tv.audio = x.0.clone();
                        self.tv.audio_r = x.1.clone();
                    }
                } else {
                    self.tv.audio = self.insts[a].audio.0.clone();
                    self.tv.audio_r = self.insts[a].audio.1.clone();
                }
            }
        } else if tv_i.is_none() && d == self.tv_system {
            self.tv_audio_in = None;
            self.last_tv_na = na;
            self.tv = Block::new();
            self.tv.video = self.domains[&d].zero.clone();
            self.tv.video_open = true;
        }
        // ---- the other TVs' inputs (video wires only: the speakers play
        // the main TV's sound). A TV wired exactly as the main TV, or as an
        // earlier one this frame (same outputs into the same inputs, no
        // physical cable or standard change of its own between), gets the
        // same signal: it is marked so instead of copied.
        let key_of = |s: &Src| if self.phys.contains_key(&s.cable) || s.cross != 0 { (usize::MAX, s.cable, s.cross) } else { (s.si, s.port, 0) };
        let sig_of = |ti: usize| -> Vec<Option<(usize, usize, u8)>> {
            (0..modules::io::TV_PORTS.len()).map(|k| wirings[ti].ins.get(k).copied().flatten().map(|s| key_of(&s))).collect()
        };
        let main_sig = tv_i.filter(|&t| in_dom[t]).map(sig_of);
        let mut own: Vec<(Vec<Option<(usize, usize, u8)>>, u32)> = Vec::new();
        let mut ins: Vec<(u32, TvIn)> = Vec::new();
        for &ti in tvs.iter().skip(1).filter(|&&t| in_dom[t]) {
            let id = self.insts[ti].id;
            if let Some(p) = pres.remove(&ti) {
                ins.push((id, TvIn::Decoded(Box::new(p))));
                continue;
            }
            let sg = sig_of(ti);
            if main_sig.as_ref() == Some(&sg) {
                ins.push((id, TvIn::Main));
                continue;
            }
            if let Some((_, o)) = own.iter().find(|(s, _)| *s == sg) {
                ins.push((id, TvIn::Same(*o)));
                continue;
            }
            let mut b = Block::new();
            b.video_open = true;
            let w = &wirings[ti];
            for (k, name) in modules::io::TV_PORTS.iter().enumerate() {
                if let Some(s) = w.ins.get(k).copied().flatten() {
                    let data = self.src_data(&s, 0, flen).to_vec();
                    if k == 0 {
                        b.video = data;
                        b.video_open = false;
                    } else {
                        b.set_wire(name, data);
                    }
                }
            }
            if b.video.is_empty() {
                b.video = self.domains[&d].zero.clone();
            }
            own.push((sg, id));
            ins.push((id, TvIn::Own(b)));
        }
        for (id, x) in ins {
            match self.tv_extra.iter_mut().find(|e| e.0 == id) {
                Some(e) => {
                    if e.1 != d {
                        e.2.clear();
                    }
                    e.1 = d;
                    e.2.push(x);
                    if e.2.len() > 4 {
                        e.2.remove(0);
                    }
                }
                None => self.tv_extra.push((id, d, vec![x])),
            }
        }
        // ---- history for readers in other standards / converters
        let frame_no = self.domains[&d].frame;
        for &(si, port) in &to_hist {
            let data = self.insts[si].outs[port].clone();
            let h = self.hist.entry((self.insts[si].id, port)).or_default();
            // history is a run of consecutive frames of one standard
            if h.last().is_some_and(|l| l.system != d || l.frame + 1 != frame_no) {
                h.clear();
            }
            h.push(crate::patch::NativeFrame { frame: frame_no, t0, system: d, data });
            // keep ~0.3 s
            while h.len() > 2 && h[0].t0 < t0 - 0.3 {
                h.remove(0);
            }
        }
        for &(a, r) in &audio_out {
            let f = self.audio_fifo.entry((self.insts[a].id, r)).or_default();
            f.0.extend(self.insts[a].audio.0.iter());
            f.1.extend(self.insts[a].audio.1.iter());
            // never more than 0.5 s behind
            while f.0.len() > 24000 {
                f.0.pop_front();
                f.1.pop_front();
            }
        }
        // sources in this standard feeding speakers from another one
        if d != self.tv_system {
            for inst in self.insts.iter_mut().filter(|i| i.sys == d) {
                if let Some(s) = inst.m.as_mut().and_then(|m| m.as_any().downcast_mut::<modules::io::Source>()) {
                    if s.programme_audio() {
                        let f = self.audio_fifo.entry((inst.id, u32::MAX)).or_default();
                        f.0.extend(inst.audio.0.iter());
                        f.1.extend(inst.audio.1.iter());
                        while f.0.len() > 24000 {
                            f.0.pop_front();
                            f.1.pop_front();
                        }
                    }
                }
            }
        }
        // visualisers
        for (v, inst) in self.insts.iter_mut().enumerate() {
            if !in_dom[v] {
                continue;
            }
            if let Some(z) = inst.m.as_mut().and_then(|m| m.take_viz()) {
                super::merge_viz(&mut self.viz, inst.id, z);
            }
        }
        // keep this frame's outputs for the back edges of the next one
        // (a swap, not a copy: every module rewrites all the outputs anyone
        // reads on the next frame, so the old buffer is free to reuse).
        // Only outputs read through a back edge need it; the others drop
        // their old copy.
        let keep = keep_prev;
        for (v, inst) in self.insts.iter_mut().enumerate() {
            if !in_dom[v] {
                continue;
            }
            for (o, (out, p)) in inst.outs.iter_mut().zip(inst.prev.iter_mut()).enumerate() {
                if keep[v][o] {
                    std::mem::swap(out, p);
                } else if p.capacity() > 0 {
                    *p = Vec::new();
                }
            }
            // (band frames likewise; an output nobody reads any more lets
            // its frame go)
            for (o, (b, p)) in inst.bands.iter_mut().zip(inst.bands_prev.iter_mut()).enumerate() {
                if keep[v][o] && inst.out_band[o] {
                    std::mem::swap(b, p);
                } else if p.data.capacity() > 0 {
                    *p = BandFrame::default();
                }
                if inst.out_band[o] && !wirings[v].used.get(o).copied().unwrap_or(false) && b.data.capacity() > 0 {
                    *b = BandFrame::default();
                }
            }
        }
        let dm = self.domains.get_mut(&d).unwrap();
        dm.frame += 1;
        dm.abs += flen as u64;
        if d == self.std.system {
            self.frame = dm.frame;
            self.abs = dm.abs;
        }
        loop_ms.into_inner().unwrap()
    }

    fn src_data(&self, s: &Src, off: usize, n: usize) -> &[f32] {
        if let Some(p) = self.phys.get(&s.cable).filter(|p| s.cross != 2 && p.out.len() >= off + n) {
            return &p.out[off..off + n];
        }
        if s.cross != 0 {
            return match self.xbuf.get(&s.cable) {
                Some(x) if x.len() >= off + n => &x[off..off + n],
                _ => &self.domains[&self.tv_system].zero[..n],
            };
        }
        &self.insts[s.si].outs[s.port][off..off + n]
    }

    /// Physical cables: coax model state per cable (rebuilt on change).
    fn prepare_phys(&mut self) {
        use crate::stage::Stage;
        // (a band cable has no coax model: `Patch::sanitize` clears it)
        let used: Vec<usize> = self.cables.iter().enumerate().filter(|(i, c)| c.phys.is_some() && !self.band_cable.get(*i).copied().unwrap_or(false)).map(|(i, _)| i).collect();
        self.phys.retain(|k, _| used.contains(k));
        let idx: HashMap<u32, usize> = self.insts.iter().enumerate().map(|(i, x)| (x.id, i)).collect();
        for &ci in &used {
            let ph = self.cables[ci].phys.unwrap();
            // the cable runs in its consumer's standard
            let sys = idx.get(&self.cables[ci].to.0).and_then(|&b| self.dom_of.get(b)).copied().unwrap_or(self.std.system);
            let key = (ph.kind, ph.length.to_bits());
            let std_own;
            let std = if sys == self.std.system {
                &self.std
            } else {
                std_own = Standard::new(sys);
                &std_own
            };
            if self.phys.get(&ci).is_some_and(|e| e.sys != sys) {
                self.phys.remove(&ci);
            }
            let e = self.phys.entry(ci).or_insert_with(|| CableRt {
                sys,
                key: (255, 0),
                coax: crate::stages::cable::Coax::new(std),
                split: 1,
                ms: 0.0,
                out: Vec::new(),
            });
            if e.key != key {
                e.key = key;
                // (the travel time is the coax model's own, its type's velocity: before
                // v0.8.135 the engine delayed by a table of its own)
                e.coax.params_mut().set("type", ph.kind as f32);
                e.coax.params_mut().set("length", ph.length);
            }
            // (v0.8.135) a T-piece: the physical cables on the same output
            let from = self.cables[ci].from;
            e.split = used.iter().filter(|&&cj| self.cables[cj].from == from).count().max(1);
        }
    }
}

/// One frame's parallel run: the shared tables plus the scheduler state.
struct FrameRun<'a> {
    cx: Cx<'a>,
    groups: &'a [Group],
    wirings: &'a [Wiring],
    nodes: &'a [Option<&'a Node>],
    used: &'a [Vec<bool>],
    group_of: &'a [usize],
    pool: std::sync::Mutex<Vec<Vec<f32>>>,
    /// Unfinished predecessor groups per group.
    pending: Vec<std::sync::atomic::AtomicUsize>,
    succ: Vec<Vec<usize>>,
    /// Groups still to read each output (instance, port).
    readers_left: Vec<Vec<std::sync::atomic::AtomicUsize>>,
    /// Per group: outputs it reads that may be freed after it.
    frees: Vec<Vec<(usize, usize)>>,
    /// (loop group, ms)
    loop_ms: std::sync::Mutex<Vec<(usize, f32)>>,
    /// (v0.8.124) Groups started this frame: a group started twice would run its modules
    /// twice at once and free its outputs twice (undefined behaviour), so a second start is
    /// a panic with the group's name instead (see `run_domain_frame`'s ready list).
    started: Vec<std::sync::atomic::AtomicBool>,
}

/// Run group g, then release what it read and start the groups it unblocks.
fn run_group<'s>(sc: &rayon::Scope<'s>, f: &'s FrameRun<'s>, g: usize) {
    use std::sync::atomic::Ordering::AcqRel;
    let cx = &f.cx;
    let flen = cx.flen;
    let gr = &f.groups[g];
    assert!(!f.started[g].swap(true, AcqRel), "patch group {g} (instances {:?}) started twice in one frame", gr.nodes);
    // SAFETY (whole function): this task owns group g's instances; the
    // outputs it reads belong to finished groups (or to g itself).
    // 1. buffers for the group's patched outputs
    {
        let mut pool = f.pool.lock().unwrap();
        for &v in &gr.nodes {
            let inst = unsafe { cx.inst(v) };
            for (o, buf) in inst.outs.iter_mut().enumerate() {
                if f.used[v].get(o).copied().unwrap_or(false) && !inst.out_band[o] {
                    let mut b = pool.pop().unwrap_or_default();
                    b.resize(flen, 0.0);
                    *buf = b;
                }
            }
        }
    }
    // 2. physical cables into the group's modules ((v0.8.135) those inside a loop in 1-sample
    // steps run sample by sample in it)
    let ticked = gr.looped && gr.block == 1;
    for &v in &gr.nodes {
        run_phys(cx, &f.wirings[v], |si| f.group_of[si] == g, ticked);
    }
    // 3. the modules
    if gr.looped {
        let t0 = Instant::now();
        if gr.block == 1 {
            run_loop_1(cx, &gr.nodes, f.nodes, f.wirings);
        } else {
            for &v in &gr.nodes {
                if let Some(node) = f.nodes[v] {
                    exec(cx, v, unsafe { cx.inst(v) }, node, &f.wirings[v], 0, flen, flen);
                }
            }
        }
        f.loop_ms.lock().unwrap().push((g, t0.elapsed().as_secs_f32() * 1e3));
    } else {
        let v = gr.nodes[0];
        if let Some(node) = f.nodes[v] {
            exec(cx, v, unsafe { cx.inst(v) }, node, &f.wirings[v], 0, flen, flen);
        }
    }
    // 4. outputs this group was the last reader of go back to the pool
    for &(si, port) in &f.frees[g] {
        if f.readers_left[si][port].fetch_sub(1, AcqRel) == 1 {
            let b = unsafe { std::ptr::replace(cx.outs[si].add(port), Vec::new()) };
            f.pool.lock().unwrap().push(b);
        }
    }
    // 5. successors whose inputs are now all ready
    for &h in &f.succ[g] {
        if f.pending[h].fetch_sub(1, AcqRel) == 1 {
            sc.spawn(move |sc| run_group(sc, f, h));
        }
    }
}

/// Run the physical cables feeding a node over the whole frame. A cable
/// inside its own loop (`same_group`) carries the source's previous frame —
/// unless the loop runs in 1-sample steps (`ticked`): those run sample by sample
/// in it (`run_loop_1`).
fn run_phys(cx: &Cx, w: &Wiring, same_group: impl Fn(usize) -> bool, ticked: bool) {
    use crate::stage::Stage;
    let flen = cx.flen;
    for s in w.ins.iter().chain(w.pms.iter()).flatten() {
        let Some(&pp) = cx.phys.get(s.cable) else { continue };
        // (a converter's native input reads the source standard directly,
        // not this cable: nothing to run)
        if pp.is_null() || s.cross == 2 {
            continue;
        }
        let inside = s.cross == 0 && (s.back || same_group(s.si));
        if inside && ticked {
            continue;
        }
        let t0 = Instant::now();
        // SAFETY: the cable belongs to this consumer's task; its source has
        // finished (or is in this group: then its previous frame is read)
        let data = unsafe {
            match s.cross {
                0 if inside => cx.prev(s.si, s.port),
                0 => cx.out(s.si, s.port),
                _ => cx.cross_out(s.cable).unwrap_or(cx.zero),
            }
        };
        let p = unsafe { &mut *pp };
        // ((v0.8.135) its buffer reused, not a new frame's each frame)
        let mut blk = Block::new();
        blk.video = std::mem::take(&mut p.out);
        blk.video.clear();
        blk.video.extend_from_slice(&data[..data.len().min(flen)]);
        blk.video.resize(flen, 0.0);
        let ctx = crate::stage::Ctx { std: cx.std, frame: cx.frame, abs_start: cx.abs };
        p.coax.set_link(p.split, 0);
        p.coax.process(&ctx, &mut blk);
        p.out = blk.video;
        p.ms = t0.elapsed().as_secs_f32() * 1e3;
    }
}

/// (v0.8.135) A physical cable inside a 1-sample loop: its coax (in the consumer's task) and
/// the signal it carries (the source's output; a feedback path's the sample before).
struct CabTick {
    rt: *mut CableRt,
    src: S,
}

/// (v0.8.135) Sample t of the loop's cables into a node (`g` as in `S::rd`).
#[inline(always)]
fn tick_cables(cs: &[CabTick], t: usize, g: usize) {
    for c in cs {
        let x = c.src.rd(t, g);
        // SAFETY: the loop's task's cable; t < its buffer's length (the frame's)
        unsafe {
            let rt = &mut *c.rt;
            let y = crate::stage::Stage::tick(&mut rt.coax, t, x);
            *rt.out.as_mut_ptr().add(t) = y;
        }
    }
}

/// Per node of a 1-sample loop: its knob ranges and what replaces its tick.
struct Tn {
    v: usize,
    pbase: Vec<f32>,
    pk: Vec<f32>,
    pmin: Vec<f32>,
    pmax: Vec<f32>,
    plog: Vec<bool>,
    sync: u8,
    bypass: bool,
    /// (bypass: per output, the input with the same port key)
    bys: Vec<Option<usize>>,
    main_in: Option<usize>,
    nout: usize,
}

/// A signal read by a 1-sample loop: a raw pointer into an output buffer
/// (not resized during the loop; every node writes only its own buffers,
/// at sample t, after reading its inputs). A feedback path (`back`) reads
/// the sample before: at the frame's first sample the previous frame's last
/// (`last`); at a speculative piece's first sample the previous frame's
/// sample there (`pp`, `plen` long).
#[derive(Clone, Copy)]
struct S {
    p: *const f32,
    last: f32,
    back: bool,
    pp: *const f32,
    plen: usize,
}

impl S {
    /// Sample t (a feedback path: the one before). `g`: the first sample of
    /// a speculative piece (its feedback reads the guess), 0 in exact runs.
    #[inline(always)]
    fn rd(&self, t: usize, g: usize) -> f32 {
        // SAFETY: t < frame length = buffer length; a feedback path reads
        // t - 1 inside the run (t > g), or `last`, or the previous frame's
        // buffer within its length
        unsafe {
            if !self.back {
                *self.p.add(t)
            } else {
                let v = if t > g {
                    *self.p.add(t - 1)
                } else if t == 0 {
                    self.last
                } else if t - 1 < self.plen {
                    *self.pp.add(t - 1)
                } else {
                    0.0
                };
                // a non-finite sample (an unstable loop) would circulate for
                // ever, so it re-enters as 0
                if v.is_finite() {
                    v
                } else {
                    0.0
                }
            }
        }
    }
}

/// What a 1-sample loop carries from one sample to the next besides its
/// output buffers: per node its tick (knob values held between modulation
/// updates, outputs) and its sync protection (samples left of the 2-sample
/// widening after a pulse, run below the threshold so far).
#[derive(Clone)]
struct St {
    ticks: Vec<super::Tick>,
    mh: Vec<(u8, usize)>,
}

/// A 1-sample loop's tables for one frame.
struct Lp<'a> {
    cx: &'a Cx<'a>,
    ws: &'a [Wiring],
    tns: Vec<Tn>,
    in_src: Vec<Vec<(usize, S)>>,
    pm_src: Vec<Vec<(usize, S)>>,
    /// Per node and output: its buffer (null: unpatched, not stored).
    out_p: Vec<Vec<*mut f32>>,
    /// Per node: its main input's source when that is outside the loop
    /// (readable ahead, for the sync protection).
    main_ahead: Vec<Option<S>>,
    min_run: usize,
    /// (v0.8.135) Per node: the physical cables inside the loop into it.
    cab: Vec<Vec<CabTick>>,
}

// SAFETY: the pieces of a speculative run (`run_spec`) write disjoint
// sample ranges of the loop's own buffers and read only their own range,
// finished buffers outside the loop and the previous frame's buffers.
unsafe impl Sync for Lp<'_> {}

impl Lp<'_> {
    /// Every node of the loop at sample t (`g` as in `S::rd`); `tick(k, …)`
    /// runs node k's module.
    #[inline(always)]
    fn step(&self, st: &mut St, t: usize, g: usize, line: usize, x: usize, tick: &mut impl FnMut(usize, &mut super::Tick)) {
        let cx = self.cx;
        let flen = cx.flen;
        let St { ticks, mh } = st;
        for (k, tn) in self.tns.iter().enumerate() {
            let tk = &mut ticks[k];
            tick_cables(&self.cab[k], t, g);
            for (i, s) in &self.in_src[k] {
                tk.ins[*i] = s.rd(t, g);
            }
            // modulation read at the patch's rate (held in between)
            if cx.hold <= 1 || x % cx.hold == 0 || t == 0 {
                for (i, s) in &self.pm_src[k] {
                    let i = *i;
                    let m = s.rd(t, g);
                    let v = if tn.plog[i] {
                        (tn.pbase[i] * (tn.pk[i] * m).exp()).clamp(tn.pmin[i], tn.pmax[i])
                    } else {
                        (tn.pbase[i] + tn.pk[i] * m).clamp(tn.pmin[i], tn.pmax[i])
                    };
                    // (v0.8.123) a NaN modulator leaves the knob's value, as
                    // `PV::at` in the block path
                    tk.p[i] = if v.is_nan() { tn.pbase[i] } else { v };
                }
            }
            tk.abs = cx.abs + t as u64;
            tk.line = line;
            tk.x = x;
            let w = &self.ws[tn.v];
            if tn.bypass {
                // (the same-key input when patched, else the main input)
                let patched = |i: usize| i < w.ins.len().min(super::TICK_IN) && w.ins[i].is_some();
                for o in 0..tn.nout {
                    let src = tn.bys[o].filter(|&i| patched(i)).or(tn.main_in.filter(|&i| patched(i)));
                    tk.outs[o] = src.map_or(0.0, |i| tk.ins[i]);
                }
            } else {
                tick(k, tk);
                if tn.sync > 0 {
                    // as `protect` in the block path: only with the main input
                    // patched; its sync pulses widened by 2 samples each side
                    // (ahead only when the main source is outside the loop,
                    // i.e. already computed for the whole frame)
                    if let Some(mi) = tn.main_in.filter(|&mi| mi < super::TICK_IN && tk.has_in[mi]) {
                        let main = tk.ins[mi];
                        let mh = &mut mh[k];
                        // a sync pulse by width (see `sync_min_run`): the run
                        // below the threshold so far, plus what lies ahead
                        // when the source is readable ahead; inside the loop
                        // (nothing ahead) a run's first samples count when
                        // they lie in the raster's blanking — no picture
                        // chroma there
                        let min_run = self.min_run;
                        let below = main < SYNC_THR;
                        let run = if below { mh.1 + 1 } else { 0 };
                        let pulse = below
                            && (run >= min_run
                                || match &self.main_ahead[k] {
                                    Some(s) => (1..min_run).take_while(|&d| t + d < flen && s.rd(t + d, g) < SYNC_THR).count() + run >= min_run,
                                    None => cx.raster.blank[t] != 0,
                                });
                        // widened by 2 samples each side, as in the block path
                        let ahead = self.main_ahead[k].is_some_and(|s| t + 2 < flen && (t + 2..(t + 2 + min_run).min(flen)).all(|u| s.rd(u, g) < SYNC_THR));
                        let keep = pulse || mh.0 > 0 || ahead || (tn.sync >= 2 && cx.raster.blank[t] != 0);
                        mh.0 = if pulse { 2 } else { mh.0.saturating_sub(1) };
                        mh.1 = run;
                        if keep {
                            for o in 0..tn.nout {
                                // (v0.8.139) the input with the output's key, else the main input
                                tk.outs[o] = match tn.bys.get(o).copied().flatten() {
                                    Some(i) if i < w.ins.len() && tk.has_in[i] => tk.ins[i],
                                    _ => main,
                                };
                            }
                        }
                    }
                }
            }
            for (o, p) in self.out_p[k].iter().enumerate() {
                if !p.is_null() {
                    // SAFETY: own output buffer (length = frame), t < frame length
                    unsafe { *p.add(t) = tk.outs[o] };
                }
            }
        }
    }

    /// Samples [from, to) (`g` as in `S::rd`). After every `ck` samples
    /// from `from`, and after the last, `at(t, state)` says whether to stop
    /// there. Returns where it stopped (exclusive).
    fn run(&self, st: &mut St, from: usize, to: usize, g: usize, ck: usize, tick: &mut impl FnMut(usize, &mut super::Tick), at: &mut impl FnMut(usize, &St) -> bool) -> usize {
        let spl = self.cx.raster.spl;
        let (mut line, mut x) = (from / spl, from % spl);
        let mut next = from.saturating_add(ck);
        for t in from..to {
            self.step(st, t, g, line, x, tick);
            x += 1;
            if x == spl {
                x = 0;
                line += 1;
            }
            if t + 1 == next || t + 1 == to {
                if at(t, st) {
                    return t + 1;
                }
                next = next.saturating_add(ck);
            }
        }
        to
    }

    /// The loop state that carries from sample t to the next, as bits,
    /// appended to `out`: per node its patched outputs (read back at t + 1),
    /// its modulated knob values (held between updates) and its sync
    /// protection. (Its other tick values are rewritten at every sample or
    /// never change.)
    fn key(&self, st: &St, out: &mut Vec<u32>) {
        for (k, tn) in self.tns.iter().enumerate() {
            let tk = &st.ticks[k];
            for (o, p) in self.out_p[k].iter().enumerate() {
                if !p.is_null() {
                    out.push(tk.outs[o].to_bits());
                }
            }
            for (i, _) in &self.pm_src[k] {
                out.push(tk.p[*i].to_bits());
            }
            if tn.sync > 0 {
                out.push(st.mh[k].0 as u32);
                out.push(st.mh[k].1 as u32);
            }
        }
    }
}

/// Speculative pieces record the loop state every `SPEC_CK` samples (the
/// catch-up compares there).
const SPEC_CK: usize = 64;
/// Longest wait (frames) before a loop whose pieces mostly did not catch up
/// is tried in pieces again (the wait doubles from 1 after each such frame).
const SPEC_BACKOFF: u32 = 32;

/// One speculative piece: samples [t0, t1), its state (at the start: the
/// guess; after the run: its end), its modules' copies, and the loop state
/// it recorded (`Lp::key`, `keys` / `at` long each) after samples `at`.
struct Piece {
    t0: usize,
    t1: usize,
    st: St,
    forks: Vec<Option<Box<dyn super::TickFork>>>,
    at: Vec<usize>,
    keys: Vec<u32>,
}

/// The loop's frame in pieces on every core (see `run_loop_1`). False
/// (nothing done) when it does not apply: not every module is stateless,
/// one core, a short frame, turned off (`Engine::speculate`), or waiting
/// after a frame whose pieces mostly did not catch up.
fn run_spec(lp: &Lp, mods: &mut [Box<dyn Module>], init: &St, sp: &mut SpecState) -> bool {
    let cx = lp.cx;
    sp.used = false;
    if !cx.spec {
        return false;
    }
    if sp.skip > 0 {
        sp.skip -= 1;
        return false;
    }
    let (flen, spl) = (cx.flen, cx.raster.spl);
    let lines = flen / spl.max(1);
    let threads = rayon::current_num_threads();
    // pieces of at least 4 lines, a few per core (they take unequal time)
    let n = (4 * threads).min(lines / 4);
    if threads < 2 || n < 2 {
        return false;
    }
    let fork_all = || -> Option<Vec<Option<Box<dyn super::TickFork>>>> {
        mods.iter().zip(&lp.tns).map(|(m, tn)| if tn.bypass { Some(None) } else { m.tick_fork().map(Some) }).collect()
    };
    let bound = |c: usize| if c == n { flen } else { lines * c / n * spl };
    let mut pieces: Vec<Piece> = Vec::with_capacity(n);
    for c in 0..n {
        let Some(forks) = fork_all() else { return false };
        pieces.push(Piece { t0: bound(c), t1: bound(c + 1), st: init.clone(), forks, at: Vec::new(), keys: Vec::new() });
    }
    let r = cx.raster;
    {
        use rayon::prelude::*;
        pieces.par_iter_mut().for_each(|pc| {
            let Piece { t0, t1, st, forks, at, keys } = pc;
            let (t0, t1) = (*t0, *t1);
            // (the first piece starts from the true state: g = t0 = 0)
            lp.run(
                st,
                t0,
                t1,
                t0,
                SPEC_CK,
                &mut |k, tk| {
                    if let Some(f) = forks[k].as_mut() {
                        f.tick(tk, r);
                    }
                },
                &mut |t, s| {
                    if t0 > 0 && t + 1 < t1 {
                        at.push(t);
                        lp.key(s, keys);
                    }
                    false
                },
            );
        });
    }
    // catch up piece after piece from the true state at the previous one's
    // end (a piece not caught up is run through in sequence: the next one
    // is then tried from its true start)
    let mut it = pieces.into_iter();
    let Some(first) = it.next() else { return false };
    let mut cur = first.st;
    let mut key = Vec::new();
    let mut caught_n = 0;
    for pc in it {
        let stride = if pc.at.is_empty() { 0 } else { pc.keys.len() / pc.at.len() };
        let mut si = 0;
        let mut caught = false;
        lp.run(&mut cur, pc.t0, pc.t1, 0, SPEC_CK, &mut |k, tk| mods[k].tick(tk, r), &mut |t, s| {
            while si < pc.at.len() && pc.at[si] < t {
                si += 1;
            }
            if si < pc.at.len() && pc.at[si] == t {
                key.clear();
                lp.key(s, &mut key);
                caught = key[..] == pc.keys[si * stride..(si + 1) * stride];
            }
            caught
        });
        if caught {
            // from here on the piece's samples are the sequential run's
            cur = pc.st;
            caught_n += 1;
        }
    }
    sp.used = true;
    sp.caught = caught_n;
    sp.pieces = n as u32 - 1;
    // mostly not caught up (a loop that does not settle): wait before the
    // next try, longer each time
    if 2 * caught_n < n as u32 - 1 {
        sp.wait = (sp.wait * 2).clamp(1, SPEC_BACKOFF);
        sp.skip = sp.wait;
    } else {
        sp.wait = 0;
    }
    true
}

/// (v0.8.123) A 1-sample loop's parallel runs: whether this frame ran in
/// pieces and how many of them (after the first) caught up; frames left
/// before the next try, and the current wait.
#[derive(Clone, Copy, Default)]
struct SpecState {
    used: bool,
    caught: u32,
    pieces: u32,
    skip: u32,
    wait: u32,
}

/// A loop group in 1-sample steps. Modules that support `tick` run
/// through it (no per-sample block setup); others get 1-sample blocks.
///
/// (v0.8.123) A loop made only of modules whose `tick` keeps nothing from
/// one sample to the next (`Module::tick_fork`: colour, mixing, keying,
/// shaping, maths…) runs in pieces on every core, and exactly: each piece
/// (whole lines) starts from a guess of what the loop carries into it (the
/// previous frame's samples there) and records the loop's state every
/// `SPEC_CK` samples; then, piece after piece, the true run goes on from
/// the end of the previous piece until its state equals the piece's at one
/// of those points, bit for bit — from there on the piece's samples are
/// the sequential run's (the same arithmetic from the same state). A damped
/// loop (most: the feedback settles) catches up within a few dozen samples;
/// one that does not (a chaotic loop) runs in sequence from there, and for
/// the next `SPEC_BACKOFF` frames.
fn run_loop_1(cx: &Cx, gnodes: &[usize], nodes: &[Option<&Node>], ws: &[Wiring]) {
    let flen = cx.flen;
    // SAFETY (whole function): the group's instances belong to this task;
    // sources outside it have finished.
    let all_tick = gnodes.iter().all(|&v| unsafe { cx.inst(v) }.m.as_ref().is_some_and(|m| m.can_tick()));
    // (v0.8.135) the physical cables inside the loop, per node: sample by sample, each before
    // the node it feeds (a feedback path's carries the sample before: its travel takes that
    // sample off, the loop's delay then the longer of the two)
    let raw = |s: &Src| -> S {
        let (o, p) = unsafe { (cx.out(s.si, s.port), cx.prev(s.si, s.port)) };
        S { p: o.as_ptr(), last: p.last().copied().unwrap_or(0.0), back: s.back, pp: p.as_ptr(), plen: p.len() }
    };
    let ctx = crate::stage::Ctx { std: cx.std, frame: cx.frame, abs_start: cx.abs };
    let mut cab_t = Vec::new();
    let cab: Vec<Vec<CabTick>> = gnodes
        .iter()
        .map(|&v| {
            ws[v]
                .ins
                .iter()
                .chain(ws[v].pms.iter())
                .flatten()
                .filter(|s| s.cross == 0 && (s.back || gnodes.contains(&s.si)))
                .filter_map(|s| {
                    let pp = *cx.phys.get(s.cable)?;
                    if pp.is_null() {
                        return None;
                    }
                    // SAFETY: the cable belongs to this consumer's task
                    let rt = unsafe { &mut *pp };
                    rt.out.resize(flen, 0.0);
                    rt.coax.set_link(rt.split, s.back as usize);
                    crate::stage::Stage::tick_begin(&mut rt.coax, &ctx, flen);
                    cab_t.push(pp);
                    Some(CabTick { rt: pp, src: raw(s) })
                })
                .collect()
        })
        .collect();
    let t_cab = Instant::now();
    let end_cables = |cab_t: &[*mut CableRt]| {
        let ms = t_cab.elapsed().as_secs_f32() * 1e3 / cab_t.len().max(1) as f32;
        for &pp in cab_t {
            // SAFETY: this task's cable
            let rt = unsafe { &mut *pp };
            crate::stage::Stage::tick_end(&mut rt.coax);
            rt.ms = ms;
        }
    };
    if !all_tick {
        for t in 0..flen {
            for (k, &v) in gnodes.iter().enumerate() {
                tick_cables(&cab[k], t, 0);
                if let Some(node) = nodes[v] {
                    exec(cx, v, unsafe { cx.inst(v) }, node, &ws[v], t, 1, 1);
                }
            }
        }
        end_cables(&cab_t);
        return;
    }
    let mut tns: Vec<Tn> = Vec::new();
    for &v in gnodes {
        let Some(node) = nodes[v] else { continue };
        let inst = unsafe { cx.inst(v) };
        let m = inst.m.as_ref().unwrap();
        let mut tn = Tn {
            v,
            pbase: vec![],
            pk: vec![],
            pmin: vec![],
            pmax: vec![],
            plog: vec![],
            // (not for converters, as in `exec`: their input's sync is
            // another standard's)
            sync: if inst.native_in { 0 } else { node.sync },
            bypass: node.bypass,
            bys: (0..inst.outs.len().min(super::TICK_OUT)).map(|o| super::bypass_in(m.desc(), o)).collect(),
            main_in: inst.main_in,
            nout: inst.outs.len().min(super::TICK_OUT),
        };
        for (i, p) in m.params().0.iter().enumerate() {
            let (min, max, log) = super::param_range(p);
            let depth = if ws[v].pms.get(i).copied().flatten().is_some() { node.depth.get(i).copied().unwrap_or(0.0) } else { 0.0 };
            tn.pbase.push(p.value);
            tn.pk.push(if log { depth * (max / min.max(1e-30)).ln() } else { depth * (max - min) });
            tn.pmin.push(min);
            tn.pmax.push(max);
            tn.plog.push(log);
        }
        tns.push(tn);
    }
    let mut mods: Vec<Box<dyn Module>> = tns.iter().map(|tn| unsafe { cx.inst(tn.v) }.m.take().unwrap()).collect();
    for m in mods.iter_mut() {
        m.tick_begin(cx.std, cx.raster, cx.abs, cx.frame);
    }
    let src = |s: &Src| -> S {
        let none = S { p: std::ptr::null(), last: 0.0, back: false, pp: std::ptr::null(), plen: 0 };
        // a physical cable: its coax output (already a whole frame; inside
        // the loop it carries the source's previous frame, as in the block path)
        if s.cross != 2 {
            if let Some(o) = unsafe { cx.phys_out(s.cable) } {
                return S { p: o.as_ptr(), ..none };
            }
        }
        if s.cross != 0 {
            let o = unsafe { cx.cross_out(s.cable) }.filter(|_| s.cross == 1).unwrap_or(cx.zero);
            return S { p: o.as_ptr(), ..none };
        }
        let (o, p) = unsafe { (cx.out(s.si, s.port), cx.prev(s.si, s.port)) };
        S { p: o.as_ptr(), last: p.last().copied().unwrap_or(0.0), back: s.back, pp: p.as_ptr(), plen: p.len() }
    };
    let mut ticks: Vec<super::Tick> = Vec::new();
    let mut in_src: Vec<Vec<(usize, S)>> = Vec::new();
    let mut pm_src: Vec<Vec<(usize, S)>> = Vec::new();
    let mut out_p: Vec<Vec<*mut f32>> = Vec::new();
    for tn in &tns {
        let w = &ws[tn.v];
        let mut tk = super::Tick::default();
        for (i, c) in w.ins.iter().enumerate().take(super::TICK_IN) {
            tk.has_in[i] = c.is_some();
        }
        for i in 0..tn.pbase.len().min(super::TICK_P) {
            tk.p[i] = tn.pbase[i];
        }
        in_src.push(w.ins.iter().enumerate().take(super::TICK_IN).filter_map(|(i, c)| c.as_ref().map(|s| (i, src(s)))).collect());
        let pm: Vec<(usize, S)> =
            w.pms.iter().enumerate().take(super::TICK_P).filter(|(i, c)| c.is_some() && tn.pk[*i] != 0.0).map(|(i, c)| (i, src(c.as_ref().unwrap()))).collect();
        tk.modded = pm.iter().fold(0, |b, (i, _)| b | 1 << i);
        pm_src.push(pm);
        ticks.push(tk);
    }
    // (v0.8.139) each module learns which knobs are modulated before `run_spec` asks it for a
    // stateless copy (a knob modulated up from 0 can give it a state: Math's hysteresis)
    for (m, tk) in mods.iter_mut().zip(&ticks) {
        m.tick_modded(tk.modded);
    }
    for tn in &tns {
        // unpatched outputs (empty buffers) are not stored
        out_p.push(unsafe { cx.inst(tn.v) }.outs.iter_mut().take(tn.nout).map(|o| if o.len() >= flen { o.as_mut_ptr() } else { std::ptr::null_mut() }).collect());
    }
    // sync protection: the main input's source when that is outside the
    // loop (readable ahead)
    let main_ahead: Vec<Option<S>> = tns
        .iter()
        .map(|tn| {
            let s = tn.main_in.and_then(|mi| ws[tn.v].ins.get(mi).copied().flatten())?;
            let ext = !s.back && s.cross != 2 && (s.cross == 1 || !gnodes.contains(&s.si));
            let ph = s.cross != 2 && unsafe { cx.phys_out(s.cable) }.is_some();
            (ext || ph).then(|| src(&s))
        })
        .collect();
    let mh = vec![(0, 0); tns.len()];
    let mut cab = cab;
    let cab: Vec<Vec<CabTick>> = tns.iter().map(|tn| gnodes.iter().position(|&v| v == tn.v).map_or_else(Vec::new, |i| std::mem::take(&mut cab[i]))).collect();
    let has_cab = cab.iter().any(|c| !c.is_empty());
    let lp = Lp { cx, ws, tns, in_src, pm_src, out_p, main_ahead, min_run: sync_min_run(cx.raster), cab };
    let init = St { ticks, mh };
    let mut sp = unsafe { cx.inst(gnodes[0]) }.spec;
    // (a loop with a cable in it runs in sequence: the cable keeps its state)
    if has_cab || !run_spec(&lp, &mut mods, &init, &mut sp) {
        let mut st = init;
        lp.run(&mut st, 0, flen, 0, usize::MAX, &mut |k, tk| mods[k].tick(tk, cx.raster), &mut |_, _| false);
    }
    unsafe { cx.inst(gnodes[0]) }.spec = sp;
    for m in mods.iter_mut() {
        m.tick_end();
    }
    end_cables(&cab_t);
    for (k, m) in mods.into_iter().enumerate() {
        let v = lp.tns[k].v;
        let audio = match ws[v].audio_from {
            Some(_) if ws[v].audio_cross => cx.xaudio.get(&v).cloned().unwrap_or_default(),
            Some(a) => unsafe { cx.audio(a) }.clone(),
            None => (Vec::new(), Vec::new()),
        };
        let inst = unsafe { cx.inst(v) };
        inst.m = Some(m);
        inst.audio = audio;
    }
}


/// Run one module on samples [off, off + n) of the frame.
#[allow(clippy::too_many_arguments)]
fn exec(cx: &Cx, v: usize, inst: &mut Inst, node: &Node, w: &Wiring, off: usize, n: usize, block: usize) {
    let t0 = Instant::now();
    let flen = cx.flen;
    let mut m = inst.m.take().unwrap();
    // back edges (and self-loops) into scratch buffers: delayed by the block
    let nb = w.ins.len() + w.pms.len();
    if inst.tmp.len() < nb {
        inst.tmp.resize(nb, Vec::new());
    }
    // 1-sample steps (a loop of modules without `tick`) with the modulation
    // held (patch modulation rate): the modulation jacks read the sample at
    // the start of the hold group (already computed), as the tick path and
    // `Simple::process` hold it
    let hoff = if block == 1 && n == 1 && cx.hold > 1 { (off % cx.raster.spl) % cx.hold } else { 0 };
    let n_ins = w.ins.len();
    let off_k = |k: usize| if k >= n_ins { off - hoff } else { off };
    for (k, s) in w.ins.iter().chain(w.pms.iter()).enumerate() {
        let Some(s) = s else { continue };
        // (a band input is read in place below, not as samples)
        if !s.back || s.cross != 0 || (k < n_ins && inst.in_band[k]) {
            continue;
        }
        let off = off_k(k);
        let t = &mut inst.tmp[k];
        t.clear();
        if let Some(p) = unsafe { cx.phys_out(s.cable) } {
            t.extend_from_slice(&p[off..off + n]);
            continue;
        }
        let (cur, prev): (&[f32], &[f32]) = if s.si == v {
            (&inst.outs[s.port], &inst.prev[s.port])
        } else {
            // SAFETY: a back-edge source is in this task's own group
            unsafe { (cx.out(s.si, s.port), cx.prev(s.si, s.port)) }
        };
        // (non-finite feedback re-enters as 0, as in the tick path)
        // (v0.8.157) as two runs instead of a test per sample: sample tt = off + j is the
        // previous frame's flen + tt − block while tt < block (0 past its end: a previous
        // frame not made yet), then this frame's tt − block — the same samples, the same
        // mapping, in order
        let fin = |x: &f32| if x.is_finite() { *x } else { 0.0 };
        let np = block.saturating_sub(off).min(n);
        if np > 0 {
            // (block ≤ flen: exec runs frames or 1-sample steps)
            let p = prev.get(flen + off - block..).unwrap_or(&[]);
            t.extend(p[..p.len().min(np)].iter().map(fin));
            t.resize(np, 0.0);
        }
        if np < n {
            t.extend(cur[off + np - block..off + n - block].iter().map(fin));
        }
    }
    let tmp = std::mem::take(&mut inst.tmp);
    let get = |k: usize, s: &Src| -> &[f32] {
        if s.back {
            return &tmp[k][..n];
        }
        let off = off_k(k);
        // a physical cable carries its coax output (also from another
        // standard: the coax runs on the resampled signal)
        if s.cross != 2 {
            if let Some(p) = unsafe { cx.phys_out(s.cable) } {
                return &p[off..off + n];
            }
        }
        if s.cross != 0 {
            // another standard: resampled into this one (a converter's
            // native input reads `Io::native` instead)
            return match unsafe { cx.cross_out(s.cable) } {
                Some(x) if s.cross == 1 => &x[off..off + n],
                _ => &cx.zero[..n],
            };
        }
        if s.si == v {
            return &cx.zero[..n]; // (cannot happen: self edges are back edges)
        }
        // SAFETY: a finished source (or one earlier in this task's group)
        unsafe { &cx.out(s.si, s.port)[off..off + n] }
    };
    let mut ins_a: [Option<&[f32]>; MAX_IN] = [None; MAX_IN];
    for (k, c) in w.ins.iter().enumerate().take(MAX_IN) {
        if !inst.in_band[k] {
            ins_a[k] = c.as_ref().map(|s| get(k, s));
        }
    }
    // band inputs: the source's frame in place (its previous frame through
    // a back edge); nothing from another standard
    let mut band_a: [Option<&BandFrame>; MAX_IN] = [None; MAX_IN];
    let has_band = inst.in_band.iter().any(|&b| b) || inst.out_band.iter().any(|&b| b);
    if has_band {
        for (k, c) in w.ins.iter().enumerate().take(MAX_IN) {
            let Some(s) = c.filter(|s| inst.in_band[k] && s.cross == 0) else { continue };
            // SAFETY: a finished source, one earlier in this task's group, or
            // (back edge) its previous frame, which nobody writes now
            band_a[k] = Some(if s.si == v { &inst.bands_prev[s.port] } else { unsafe { cx.band(s.si, s.port, s.back) } });
        }
    }
    let n_in = inst.n_in.min(MAX_IN);
    let ins = &ins_a[..n_in];
    let pms: Vec<PMod> = w
        .pms
        .iter()
        .enumerate()
        .map(|(i, c)| PMod { sig: c.as_ref().map(|s| get(w.ins.len() + i, s)), depth: node.depth.get(i).copied().unwrap_or(0.0) })
        .collect();
    let na = cx.na;
    let mut audio = if off == 0 {
        match w.audio_from {
            Some(_) if w.audio_cross => cx.xaudio.get(&v).cloned().unwrap_or_default(),
            Some(a) if a != v => unsafe { cx.audio(a) }.clone(),
            _ => (Vec::new(), Vec::new()),
        }
    } else {
        std::mem::take(&mut inst.audio)
    };
    if off == 0 && audio.0.is_empty() {
        audio = (vec![0.0; na], vec![0.0; na]);
    }
    let abs = cx.abs + off as u64;
    let main_in = inst.main_in;
    // Whole-frame modules (not `modulatable`) take their modulation once per
    // call (a frame): each modulated knob set from the modulator's mean over
    // it, as the per-sample modules' formula (linear: + depth × range × m;
    // logarithmic: × (max / min)^(depth × m)), clamped to its range. The
    // knobs are the node's again next frame (sync_nodes).
    inst.mod_params = None;
    if !inst.modulatable && pms.iter().any(|p| p.sig.is_some() && p.depth != 0.0) {
        let ps = m.params_mut();
        for (i, pm) in pms.iter().enumerate() {
            let (Some(sig), Some(p)) = (pm.sig.filter(|_| pm.depth != 0.0), ps.0.get_mut(i)) else { continue };
            let (mut sum, mut k) = (0.0f64, 0usize);
            for &x in sig.iter().filter(|x| x.is_finite()) {
                sum += x as f64;
                k += 1;
            }
            if k == 0 {
                continue;
            }
            let mean = (sum / k as f64) as f32;
            let (min, max, log) = super::param_range(p);
            // (from the node's value: a module run in several blocks of a
            // frame does not add it up)
            let base = node.params.0.iter().find(|q| q.key == p.key).map_or(p.value, |q| q.value);
            let v = if log { base * (pm.depth * (max / min.max(1e-30)).ln() * mean).exp() } else { base + pm.depth * (max - min) * mean };
            if v.is_finite() {
                p.value = v.clamp(min, max);
            }
        }
        inst.mod_params = Some(m.params().clone());
    }
    let outs = &mut inst.outs;
    let band_in = &band_a[..n_in];
    if node.bypass {
        let d = m.desc();
        // a band output carries the band input with the same key, else silence
        for (o, b) in inst.bands.iter_mut().enumerate() {
            if inst.out_band[o] && w.used.get(o).copied().unwrap_or(false) {
                match super::bypass_in(d, o).and_then(|i| band_in.get(i).copied().flatten()) {
                    Some(src) => {
                        b.centre_hz = src.centre_hz;
                        b.fs = src.fs;
                        b.r = src.r;
                        b.data.clone_from(&src.data);
                    }
                    None => b.data.clear(),
                }
            }
        }
        for (o, out) in outs.iter_mut().enumerate() {
            if out.len() < off + n || inst.out_band[o] {
                continue; // unpatched output (or a band output)
            }
            // the input with the same port key when patched, else the main input
            let src = super::bypass_in(d, o).and_then(|i| ins.get(i).copied().flatten()).or(main_in.and_then(|mi| ins.get(mi).copied().flatten()));
            match src {
                Some(s) => out[off..off + n].copy_from_slice(s),
                None => out[off..off + n].fill(0.0),
            }
        }
    } else {
        {
            // unpatched outputs write into pooled scratch buffers (band
            // outputs get an empty slice: their frame is `band_out`)
            let ob = &inst.out_band;
            let need = outs.iter().enumerate().filter(|(o, b)| b.len() < off + n && !ob[*o]).count();
            let mut sinks: Vec<Vec<f32>> = if need > 0 {
                let mut pool = cx.sinks.lock().unwrap();
                (0..need).map(|_| pool.pop().unwrap_or_default()).collect()
            } else {
                Vec::new()
            };
            for b in sinks.iter_mut() {
                if b.len() < n {
                    b.resize(n, 0.0);
                }
            }
            {
                let mut sk = sinks.iter_mut();
                let out_slices: Vec<&mut [f32]> = outs
                    .iter_mut()
                    .enumerate()
                    .map(|(k, o)| if ob[k] { &mut [][..] } else if o.len() >= off + n { &mut o[off..off + n] } else { &mut sk.next().unwrap()[..n] })
                    .collect();
                let band_out: Vec<Option<&mut BandFrame>> = if has_band {
                    inst.bands.iter_mut().enumerate().map(|(k, b)| (ob[k] && w.used.get(k).copied().unwrap_or(false)).then_some(b)).collect()
                } else {
                    Vec::new()
                };
                let native = w.ins.first().copied().flatten().filter(|s| s.cross == 2).and_then(|s| unsafe { cx.native_in(s.cable) });
                let t0 = cx.t0 + off as f64 / cx.std.fs;
                let audio2 = w.audio2_from.filter(|&a| a != v).map(|a| unsafe { cx.audio(a) });
                let mut io = Io { std: cx.std, r: cx.raster, abs, frame: cx.frame, n, ins, outs: out_slices, band_in, band_out, pm: &pms, audio: &mut audio, audio2, used: &w.used, native, t0, hold: cx.hold };
                m.process(&mut io);
            }
            if !sinks.is_empty() {
                cx.sinks.lock().unwrap().extend(sinks);
            }
        }
        // (not for converters: their input's sync is another standard's)
        if node.sync > 0 && !inst.native_in {
            if let Some(mi) = main_in {
                // (v0.8.139) each output keeps the sync of the input with its own key, else the
                // main input's (as bypass: not the input that happens to share its index)
                let same: Vec<Option<usize>> = (0..outs.len()).map(|o| super::bypass_in(m.desc(), o)).collect();
                protect(outs, &mut inst.mask, ins, &same, mi, node.sync, cx.raster, abs, off, n);
            }
        }
    }
    drop(pms);
    inst.tmp = tmp;
    inst.m = Some(m);
    inst.audio = audio;
    inst.ms += t0.elapsed().as_secs_f32() * 1e3;
}

/// Read a signal from another standard at this frame's sample times: the
/// source's recent frames (`h`, consecutive, each starting at its stream
/// time `t0`) are interpolated (Catmull-Rom cubic) at `t0 + i / fs` for
/// every output sample. Video crossing standards this way is not
/// converted — its lines and fields land wherever the clocks put them (as
/// when a set is fed a signal of the wrong standard); control signals
/// (LFOs, envelopes) come across intact.
fn resample(h: &[crate::patch::NativeFrame], t0: f64, fs: f64, out: &mut [f32]) {
    use rayon::prelude::*;
    if h.is_empty() {
        out.fill(0.0);
        return;
    }
    let fs_src = Standard::new(h[0].system).fs;
    // sample k of the concatenated history, with edges held
    let total: usize = h.iter().map(|f| f.data.len()).sum();
    let starts: Vec<usize> = h
        .iter()
        .scan(0usize, |a, f| {
            let s = *a;
            *a += f.data.len();
            Some(s)
        })
        .collect();
    // history samples a..b (clamped to the history: edges held) into `dst`
    let first = h[0].data.first().copied().unwrap_or(0.0);
    let lastv = h.last().and_then(|f| f.data.last()).copied().unwrap_or(0.0);
    let gather = |a: i64, dst: &mut Vec<f32>, len: usize| {
        dst.clear();
        dst.reserve(len);
        let e = a + len as i64;
        // before the history: its first sample
        let lead = (0i64.min(e) - a).max(0) as usize;
        dst.resize(lead, first);
        // the frames' runs
        let (mut k, end) = (a.max(0) as usize, e.clamp(0, total as i64) as usize);
        while k < end {
            let fi = starts.partition_point(|&s| s <= k) - 1;
            let f = &h[fi].data;
            let o = k - starts[fi];
            let n = (f.len() - o).min(end - k);
            dst.extend_from_slice(&f[o..o + n]);
            k += n;
        }
        // after it: its last sample
        dst.resize(len, lastv);
    };
    // history time origin: the first frame's start
    let base = h[0].t0;
    // in parallel chunks, each with its stretch of the history copied out
    // first (no frame lookup per tap; a cubic per sample, the same
    // arithmetic as one long loop)
    const CH: usize = 8192;
    // source position of output sample i: u0 + i·step
    let (u0, step) = ((t0 - base) * fs_src, fs_src / fs);
    let last = (total - 1) as f64;
    out.par_chunks_mut(CH).enumerate().for_each_init(Vec::new, |loc, (ci, o)| {
        let i0 = ci * CH;
        let u_of = |i: usize| u0 + i as f64 * step;
        let (ua, ub) = (u_of(i0), u_of(i0 + o.len() - 1));
        let ka = ua.min(ub).floor() as i64 - 1;
        let kb = ua.max(ub).floor() as i64 + 3;
        gather(ka, loc, (kb - ka + 1).max(1) as usize);
        let nl = loc.len();
        for (j, v) in o.iter_mut().enumerate() {
            let u = u_of(i0 + j);
            let k = u.floor();
            // index of sample k − 1 in `loc` (k − 1 − ka ≥ 0, k + 2 − ka < nl)
            let b = (k as i64 - 1 - ka) as usize;
            if u < 0.0 || u > last || b + 3 >= nl {
                *v = loc[((k as i64) - ka).clamp(0, nl as i64 - 1) as usize];
                continue;
            }
            let x = (u - k) as f32;
            let (p0, p1, p2, p3) = (loc[b], loc[b + 1], loc[b + 2], loc[b + 3]);
            *v = p1 + 0.5 * x * (p2 - p0 + x * (2.0 * p0 - 5.0 * p1 + 4.0 * p2 - p3 + x * (3.0 * (p1 - p2) + p3 - p0)));
        }
    });
}

/// Keep the main input's sync pulses (signal-detected) and, for mode 2,
/// the house-raster blanking, on every output of a block.
/// (v0.8.157) `keep`: the caller's mask buffer (the instance's, reused: two new 477 KB
/// buffers a call before), 1 = the sample is the input's.
#[allow(clippy::too_many_arguments)]
fn protect(outs: &mut [Vec<f32>], keep: &mut Vec<u8>, ins: &[Option<&[f32]>], same: &[Option<usize>], mi: usize, mode: u8, raster: &Raster, abs: u64, off: usize, n: usize) {
    use rayon::prelude::*;
    let Some(main) = ins.get(mi).copied().flatten() else { return };
    let flen = raster.frame_len;
    let pos0 = (abs % flen as u64) as usize;
    // (v0.8.157) the mask starts as mode 2's blanking (the raster's `blank` from pos0 on,
    // wrapping at the frame's end — the `(pos0 + j) % flen` of before, as two slices: a block
    // is at most a frame), else 0; the sync runs are then set in it (an OR, as the
    // `sync || blank` of before)
    keep.clear();
    if mode >= 2 && n <= flen {
        keep.extend(raster.blank[pos0..].iter().chain(&raster.blank[..pos0]).take(n).map(|&b| (b != 0) as u8));
    } else if mode >= 2 {
        keep.extend((0..n).map(|j| (raster.blank[(pos0 + j) % flen] != 0) as u8));
    } else {
        keep.resize(n, 0);
    }
    // sync = runs below the threshold at least `sync_min_run` long (a run
    // cut by the block's edge counts when it lies in the raster's blanking:
    // the rest of the pulse is in the next / previous block), widened by 2
    // samples each side
    let min_run = sync_min_run(raster);
    let mut j = 0;
    while j < n {
        if main[j] >= SYNC_THR {
            j += 1;
            continue;
        }
        let s0 = j;
        while j < n && main[j] < SYNC_THR {
            j += 1;
        }
        let edge = (s0 == 0 || j == n) && raster.blank[(pos0 + s0) % flen] != 0;
        if j - s0 >= min_run || edge {
            keep[s0.saturating_sub(2)..(j + 2).min(n)].fill(1);
        }
    }
    let keep = &keep[..n];
    for (o, out) in outs.iter_mut().enumerate() {
        if out.len() < off + n {
            continue; // unpatched output
        }
        let src = same.get(o).copied().flatten().and_then(|i| ins.get(i).copied().flatten()).unwrap_or(main);
        let dst = &mut out[off..off + n];
        // (v0.8.157) a select per sample (the input's sample where kept, else the module's:
        // the same values as the conditional store), in parallel chunks
        const CH: usize = 1 << 15;
        dst.par_chunks_mut(CH).zip(src[..n].par_chunks(CH)).zip(keep.par_chunks(CH)).for_each(|((d, s), k)| {
            for ((d, &s), &k) in d.iter_mut().zip(s).zip(k) {
                *d = if k != 0 { s } else { *d };
            }
        });
    }
}

fn node_title(n: Option<&Node>) -> String {
    match n {
        Some(n) if !n.title.is_empty() => n.title.clone(),
        Some(n) => modules::name_of(&n.kind).to_string(),
        None => "?".into(),
    }
}

/// Tarjan's strongly connected components (iterative). Components are
/// returned in reverse topological order.
fn tarjan(n: usize, adj: &[Vec<usize>]) -> Vec<Vec<usize>> {
    let mut index = vec![usize::MAX; n];
    let mut low = vec![0usize; n];
    let mut on = vec![false; n];
    let mut stack: Vec<usize> = Vec::new();
    let mut out = Vec::new();
    let mut next = 0usize;
    for s in 0..n {
        if index[s] != usize::MAX {
            continue;
        }
        let mut call: Vec<(usize, usize)> = vec![(s, 0)];
        index[s] = next;
        low[s] = next;
        next += 1;
        stack.push(s);
        on[s] = true;
        while let Some(&mut (v, ref mut ei)) = call.last_mut() {
            if *ei < adj[v].len() {
                let w = adj[v][*ei];
                *ei += 1;
                if index[w] == usize::MAX {
                    index[w] = next;
                    low[w] = next;
                    next += 1;
                    stack.push(w);
                    on[w] = true;
                    call.push((w, 0));
                } else if on[w] {
                    low[v] = low[v].min(index[w]);
                }
            } else {
                call.pop();
                if let Some(&(u, _)) = call.last() {
                    low[u] = low[u].min(low[v]);
                }
                if low[v] == index[v] {
                    let mut comp = Vec::new();
                    loop {
                        let w = stack.pop().unwrap();
                        on[w] = false;
                        comp.push(w);
                        if w == v {
                            break;
                        }
                    }
                    out.push(comp);
                }
            }
        }
    }
    out
}

/// (v0.8.159) Tests only: every output kept to the end of the frame instead of going back to the
/// pool after its last reader, so `golden_dump` / `golden_params` can read the modules' outputs
/// after `run` (DECISIONS 431: until v0.8.158 they found them all handed back, empty). A global
/// flag, not a thread's: a converter's frame runs on a rayon thread (`rayon::join`).
#[cfg(test)]
pub(crate) static KEEP_OUTPUTS: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);

#[cfg(test)]
fn keep_outputs() -> bool {
    KEEP_OUTPUTS.load(std::sync::atomic::Ordering::Relaxed)
}

/// (v0.8.159) Outside the tests outputs always go back to the pool after their last reader.
#[cfg(not(test))]
#[inline(always)]
fn keep_outputs() -> bool {
    false
}

#[cfg(test)]
mod tests {
    use super::*;

    /// (v0.8.157) The golden check for optimisations ("making sure the software isn't affected"):
    /// every module of the menu (but the ones on the GPU or the desktop's sound) under NTSC-M and
    /// PAL-B/G, added to the default patch with each signal input fed by the Source's or the
    /// Encoder's output of the same key (else the Encoder's composite) and each signal output
    /// taken by a mixer, `GOLDEN_FRAMES` frames
    /// (4); per instance output and programme audio: its length, an FNV-1a hash of its bits,
    /// sum, sum of squares and 16 block means; per module its time per frame after the first.
    /// Written to `GOLDEN_OUT` (/tmp/golden.tsv); `GOLDEN_ONLY` (comma-separated ids) runs just
    /// those. Two runs compared with `tools/golden_cmp.py`. Ignored (minutes): run with
    /// `cargo test --profile fastdev --lib golden_dump -- --ignored`.
    #[test]
    #[ignore]
    fn golden_dump() {
        crate::rf::worker::set_synchronous(true);
        // ((v0.8.159) the outputs kept to be read: `KEEP_OUTPUTS`)
        KEEP_OUTPUTS.store(true, std::sync::atomic::Ordering::Relaxed);
        let out = std::env::var("GOLDEN_OUT").unwrap_or_else(|_| "/tmp/golden.tsv".into());
        let only: Option<Vec<String>> = std::env::var("GOLDEN_ONLY").ok().map(|s| s.split(',').map(str::to_string).collect());
        let frames: usize = std::env::var("GOLDEN_FRAMES").ok().and_then(|s| s.parse().ok()).unwrap_or(4).max(2);
        // (the GPU, the desktop's sound: not here)
        const SKIP: [&str; 2] = ["crtx_cam", "audio_src"];
        let stats = |v: &[f32]| -> String {
            let mut h: u64 = 0xcbf2_9ce4_8422_2325;
            let (mut s, mut q) = (0f64, 0f64);
            for &x in v {
                h = (h ^ x.to_bits() as u64).wrapping_mul(0x0100_0000_01b3);
                s += x as f64;
                q += x as f64 * x as f64;
            }
            let blocks: Vec<String> = (0..16)
                .map(|b| {
                    let (a, e) = (b * v.len() / 16, (b + 1) * v.len() / 16);
                    let m = if e > a { v[a..e].iter().map(|&x| x as f64).sum::<f64>() / (e - a) as f64 } else { 0.0 };
                    format!("{m:.6e}")
                })
                .collect();
            format!("{}\t{h:016x}\t{s:.9e}\t{q:.9e}\t{}", v.len(), blocks.join(","))
        };
        let mut lines = Vec::new();
        for sys in [System::NtscM, System::PalBG] {
            let std = Standard::new(sys);
            let sd = modules::make("source", &std).unwrap().desc().clone();
            let ed = modules::make("encoder", &std).unwrap().desc().clone();
            for (id, _, _) in modules::menu_list() {
                if SKIP.contains(&id) || only.as_ref().is_some_and(|o| !o.iter().any(|x| x == id)) {
                    continue;
                }
                let mut p = crate::patch::default_patch(&std);
                let src = p.nodes.iter().find(|n| n.kind == "source").unwrap().id;
                let enc = p.nodes.iter().find(|n| n.kind == "encoder").unwrap().id;
                let n = p.add(id, [0.0, 0.0], &std).unwrap();
                let d = modules::make(id, &std).unwrap().desc().clone();
                for (i, port) in d.ins.iter().enumerate() {
                    if port.kind != PortKind::Signal {
                        continue;
                    }
                    let from = match (sd.outs.iter().position(|o| o.key == port.key), ed.outs.iter().position(|o| o.key == port.key)) {
                        (Some(k), _) => (src, k as u16),
                        (None, Some(k)) => (enc, k as u16),
                        (None, None) => (enc, 0),
                    };
                    p.connect(from, (n, Jack::In(i as u16)));
                }
                // every signal output taken by a mixer (4 to a mixer): an output nobody takes
                // may be left unwritten (`Io::used`), and a device makes its sound only when
                // something after it takes it — all of it is made and compared
                let mut sink = None;
                for (k, port) in d.outs.iter().enumerate().filter(|(_, o)| o.kind == PortKind::Signal) {
                    if k % 4 == 0 || sink.is_none() {
                        sink = p.add("mixer", [0.0, 0.0], &std);
                    }
                    p.connect((n, k as u16), (sink.unwrap(), Jack::In((k % 4) as u16)));
                }
                let mut e = Engine::new(&std);
                let mut ms = 0.0;
                for f in 0..frames {
                    e.run(&p, 1601);
                    if f > 0 {
                        ms += e.insts.iter().find(|i| i.id == n).map_or(0.0, |i| i.ms);
                    }
                }
                for inst in &e.insts {
                    for (o, v) in inst.outs.iter().enumerate() {
                        lines.push(format!("{}\t{id}\t{}#{}\to{o}\t{}", std.name, inst.kind, inst.id, stats(v)));
                    }
                    lines.push(format!("{}\t{id}\t{}#{}\taudioL\t{}", std.name, inst.kind, inst.id, stats(&inst.audio.0)));
                    lines.push(format!("{}\t{id}\t{}#{}\taudioR\t{}", std.name, inst.kind, inst.id, stats(&inst.audio.1)));
                }
                lines.push(format!("{}\t{id}\tTIME\t-\t{:.3}", std.name, ms / (frames - 1) as f32));
            }
        }
        std::fs::write(&out, lines.join("\n") + "\n").unwrap();
    }

    /// (v0.8.158) `golden_dump` for settings the defaults don't reach:
    /// `GOLDEN_PARAMS="module:key=v,key=v;module:key=v;…"` (`src.key` sets the Source) — each entry
    /// the module added as in `golden_dump` with those settings; per entry its outputs' FNV-1a hash
    /// of the bits per frame and its time. Compare two runs' `GOLDEN_OUT` line by line.
    #[test]
    #[ignore]
    fn golden_params() {
        crate::rf::worker::set_synchronous(true);
        // ((v0.8.159) the outputs kept to be read: `KEEP_OUTPUTS`)
        KEEP_OUTPUTS.store(true, std::sync::atomic::Ordering::Relaxed);
        let out = std::env::var("GOLDEN_OUT").unwrap_or_else(|_| "/tmp/golden_params.tsv".into());
        let spec = std::env::var("GOLDEN_PARAMS").unwrap_or_default();
        let frames: usize = std::env::var("GOLDEN_FRAMES").ok().and_then(|s| s.parse().ok()).unwrap_or(3).max(2);
        let hash = |v: &[f32]| v.iter().fold(0xcbf2_9ce4_8422_2325u64, |h, &x| (h ^ x.to_bits() as u64).wrapping_mul(0x0100_0000_01b3));
        let mut lines = Vec::new();
        for sys in [System::NtscM, System::PalBG] {
            let std = Standard::new(sys);
            let sd = modules::make("source", &std).unwrap().desc().clone();
            let ed = modules::make("encoder", &std).unwrap().desc().clone();
            for entry in spec.split(';').map(str::trim).filter(|s| !s.is_empty()) {
                let (id, kv) = entry.split_once(':').unwrap_or((entry, ""));
                let mut p = crate::patch::default_patch(&std);
                let src = p.nodes.iter().find(|n| n.kind == "source").unwrap().id;
                let enc = p.nodes.iter().find(|n| n.kind == "encoder").unwrap().id;
                let n = p.add(id, [0.0, 0.0], &std).unwrap();
                for (k, v) in kv.split(',').filter_map(|s| s.split_once('=')) {
                    let (k, v) = (k.trim(), v.trim().parse::<f32>().unwrap());
                    if let Some(sk) = k.strip_prefix("src.") {
                        p.node_mut(src).unwrap().params.set(sk, v);
                    } else {
                        p.node_mut(n).unwrap().params.set(k, v);
                    }
                }
                let d = modules::make(id, &std).unwrap().desc().clone();
                for (i, port) in d.ins.iter().enumerate() {
                    if port.kind != PortKind::Signal {
                        continue;
                    }
                    let from = match (sd.outs.iter().position(|o| o.key == port.key), ed.outs.iter().position(|o| o.key == port.key)) {
                        (Some(k), _) => (src, k as u16),
                        (None, Some(k)) => (enc, k as u16),
                        (None, None) => (enc, 0),
                    };
                    p.connect(from, (n, Jack::In(i as u16)));
                }
                let mut sink = None;
                for (k, _) in d.outs.iter().enumerate().filter(|(_, o)| o.kind == PortKind::Signal) {
                    if k % 4 == 0 || sink.is_none() {
                        sink = p.add("mixer", [0.0, 0.0], &std);
                    }
                    p.connect((n, k as u16), (sink.unwrap(), Jack::In((k % 4) as u16)));
                }
                let mut e = Engine::new(&std);
                let mut ms = 0.0;
                let mut hs = Vec::new();
                for f in 0..frames {
                    e.run(&p, 1601);
                    let inst = e.insts.iter().find(|i| i.id == n).unwrap();
                    if f > 0 {
                        ms += inst.ms;
                    }
                    hs.extend(inst.outs.iter().map(|v| format!("{:016x}", hash(v))));
                }
                lines.push(format!("{}\t{entry}\t{}\t{:.3}", std.name, hs.join(","), ms / (frames - 1) as f32));
            }
        }
        std::fs::write(&out, lines.join("\n") + "\n").unwrap();
    }

    /// (v0.8.132) A new proc amp shows all its settings on its face; another device its first
    /// four.
    #[test]
    fn proc_amp_pins_every_setting() {
        let std = Standard::new(crate::standard::System::NtscM);
        let mut p = crate::patch::Patch::default();
        let pa = p.add("procamp", [0.0, 0.0], &std).unwrap();
        let n = p.node(pa).unwrap();
        assert!(n.pinned.len() == n.params.0.len() && n.pinned.iter().all(|&x| x), "{:?}", n.pinned);
        let rf = p.add("rf", [0.0, 0.0], &std).unwrap();
        let pins = &p.node(rf).unwrap().pinned;
        assert!(pins.len() > 4 && pins.iter().filter(|&&x| x).count() == 4, "{pins:?}");
    }

    /// A TV's Composite out: its picture re-encoded (sync on every line,
    /// the test pattern's bars come back); the main TV decodes with its own
    /// settings (saturation 0 → the re-encoded picture has no colour);
    /// unpatched it does nothing.
    #[test]
    fn tv_composite_out_reencodes_its_picture() {
        let std = Standard::new(crate::standard::System::NtscM);
        let mut p = crate::patch::default_patch(&std);
        let tv1 = p.tv_ids()[0];
        let src = p.nodes.iter().find(|n| n.kind == "source").unwrap().id;
        p.node_mut(src).unwrap().params.set("pattern", 1.0);
        let tv2 = p.add("tv", [0.0, 0.0], &std).unwrap();
        p.connect((tv1, 0), (tv2, Jack::In(0)));
        let enc = p.nodes.iter().find(|n| n.kind == "encoder").unwrap().id;
        let run = |sat: f32| {
            let mut e = Engine::new(&std);
            let mut p = p.clone();
            p.node_mut(tv1).unwrap().params.set("saturation", sat);
            for _ in 0..4 {
                e.run(&p, 1601);
            }
            let get = |id: u32| e.insts.iter().find(|i| i.id == id).unwrap().outs[0].clone();
            (get(enc), get(tv1))
        };
        let (inp, out) = run(1.0);
        assert_eq!(out.len(), inp.len());
        // sync tips on the picture lines, like the input
        let line = 100 * std.spl;
        let tip = |v: &[f32]| v[line..line + std.spl].iter().cloned().fold(f32::MAX, f32::min);
        assert!((tip(&out) - tip(&inp)).abs() < 0.05, "sync {} vs {}", tip(&out), tip(&inp));
        // the picture: the active line's ups and downs follow the input's
        let act = |v: &[f32]| -> Vec<f32> {
            let a = line + (std.active_start * std.fs) as usize + 40;
            let e = line + (std.active_end * std.fs) as usize - 40;
            v[a..e].chunks(16).map(|c| c.iter().sum::<f32>() / c.len() as f32).collect()
        };
        let (ai, ao) = (act(&inp), act(&out));
        let corr = {
            let (mi, mo) = (ai.iter().sum::<f32>() / ai.len() as f32, ao.iter().sum::<f32>() / ao.len() as f32);
            let (mut sxy, mut sxx, mut syy) = (0.0, 0.0, 0.0);
            for (x, y) in ai.iter().zip(&ao) {
                sxy += (x - mi) * (y - mo);
                sxx += (x - mi) * (x - mi);
                syy += (y - mo) * (y - mo);
            }
            sxy / (sxx * syy).sqrt().max(1e-12)
        };
        assert!(corr > 0.9, "picture correlation {corr}");
        // the main TV's own settings: no colour → the
        // re-encoded line carries (almost) no subcarrier
        let (_, grey) = run(0.0);
        let hf = |v: &[f32]| -> f32 {
            let a = line + (std.active_start * std.fs) as usize + 40;
            v[a..a + 400].windows(3).map(|w| (w[0] - 2.0 * w[1] + w[2]).abs()).sum::<f32>()
        };
        assert!(hf(&grey) < 0.3 * hf(&out), "colour {} vs {}", hf(&grey), hf(&out));
    }

    /// "Keep sync pulses" / "Keep sync + blanking" tell sync from picture by
    /// pulse width: a mixer at level 0 after the encoder passes the sync
    /// tips but none of the saturated bars' chroma troughs (blue / red dip
    /// below −0.1 V for half a subcarrier cycle; level alone kept them).
    #[test]
    fn keep_sync_ignores_chroma_troughs() {
        let std = Standard::new(crate::standard::System::NtscM);
        let mut p = crate::patch::default_patch(&std);
        let tv = p.tv_ids()[0];
        let src = p.nodes.iter().find(|n| n.kind == "source").unwrap().id;
        p.node_mut(src).unwrap().params.set("pattern", 1.0);
        let enc = p.nodes.iter().find(|n| n.kind == "encoder").unwrap().id;
        let mix = p.add("mixer", [0.0, 0.0], &std).unwrap();
        p.connect((enc, 0), (mix, Jack::In(0)));
        p.connect((mix, 0), (tv, Jack::In(0)));
        // (the mixer's own output at level 1, sync untouched, is its input)
        let run = |mode: u8, l1: f32| {
            let mut p = p.clone();
            p.node_mut(mix).unwrap().sync = mode;
            p.node_mut(mix).unwrap().params.set("l1", l1);
            let mut e = Engine::new(&std);
            for _ in 0..4 {
                e.run(&p, 1601);
            }
            e.insts.iter().find(|i| i.id == mix).unwrap().outs[0].clone()
        };
        let inp = run(0, 1.0);
        for mode in [1u8, 2] {
            let out = run(mode, 0.0);
            assert!(inp.len() == out.len() && !inp.is_empty(), "lengths {} {}", inp.len(), out.len());
            let line = 100 * std.spl;
            // the bars' chroma does dip below the threshold
            let (a, b) = (line + (std.active_start * std.fs) as usize + 20, line + (std.active_end * std.fs) as usize - 20);
            assert!(inp[a..b].iter().any(|&v| v < SYNC_THR), "no chroma trough to test");
            let worst = out[a..b].iter().fold(0f32, |m, v| m.max(v.abs()));
            assert!(worst < 0.01, "mode {mode}: picture kept from the input ({worst} V)");
            // the sync tip is kept
            let tip = |v: &[f32]| v[line..line + std.spl].iter().cloned().fold(f32::MAX, f32::min);
            assert!((tip(&out) - tip(&inp)).abs() < 0.01, "mode {mode}: sync {} vs {}", tip(&out), tip(&inp));
        }
    }

    /// (v0.8.131) A VCR played into the TBC: the TBC's advanced sync on the deck's Ext sync (a
    /// back edge: the frame before, the same timing) locks the deck's drum so its pictures come
    /// the advance ahead of the TBC's output, and the store's delay falls from about a frame to
    /// those 32 lines; the deck's RF dropout pulse reaches the TBC's dropout input.
    #[test]
    fn tbc_advanced_sync_locks_a_vcr() {
        // (either module made first: the loop is closed by the sync cable, `is_ref`)
        for tbc_first in [false, true] {
            tbc_vcr_loop(tbc_first);
        }
    }

    fn tbc_vcr_loop(tbc_first: bool) {
        let std = Standard::new(crate::standard::System::NtscM);
        let mut p = crate::patch::default_patch(&std);
        let tv = p.tv_ids()[0];
        let enc = p.nodes.iter().find(|n| n.kind == "encoder").unwrap().id;
        let (vcr, tbc) = if tbc_first {
            let t = p.add("tbc", [0.0, 0.0], &std).unwrap();
            (p.add("vcr", [0.0, 0.0], &std).unwrap(), t)
        } else {
            let v = p.add("vcr", [0.0, 0.0], &std).unwrap();
            (v, p.add("tbc", [0.0, 0.0], &std).unwrap())
        };
        for (k, v) in [("lockup", 0.0f32), ("dropouts", 30.0)] {
            p.node_mut(vcr).unwrap().params.set(k, v);
        }
        p.connect((enc, 0), (vcr, Jack::In(0)));
        p.connect((vcr, 0), (tbc, Jack::In(0)));
        p.connect((tbc, 0), (tv, Jack::In(0)));
        let port = |kind: &str, out: bool, key: &str| {
            let m = crate::patch::modules::make(kind, &std).unwrap();
            let d = m.desc();
            (if out { &d.outs } else { &d.ins }).iter().position(|q| q.key == key).unwrap() as u16
        };
        let delay = |p: &Patch| {
            let mut e = Engine::new(&std);
            for _ in 0..100 {
                e.run(p, 1601);
            }
            match e.viz.get(&tbc) {
                Some(crate::patch::Viz::Values(v)) => (v[crate::stages::tbc::live::DELAY], v[crate::stages::tbc::live::DOC_LINES]),
                _ => panic!("no live values"),
            }
        };
        let (d0, _) = delay(&p);
        assert!(d0 > 100.0, "TBC first {tbc_first}: delay without the advanced sync: {d0} lines");
        p.connect((tbc, port("tbc", true, "adv_sync")), (vcr, Jack::In(port("vcr", false, "ext_sync"))));
        p.connect((vcr, port("vcr", true, "dropout")), (tbc, Jack::In(port("tbc", false, "dropout"))));
        let (d1, doc) = delay(&p);
        assert!((d1 - 32.0).abs() < 1.5, "TBC first {tbc_first}: delay with it: {d1} lines");
        assert!(doc > 0.0, "TBC first {tbc_first}: no line compensated from the pulse");
    }

    /// Two identical noisy devices on one signal make different noise (each
    /// instance its own salt); the first keeps the reference noise of a
    /// patch with only it.
    #[test]
    fn identical_devices_make_their_own_noise() {
        let std = Standard::new(crate::standard::System::NtscM);
        let run = |two: bool| {
            let mut p = Patch { next_id: 1, ..Default::default() };
            let c = p.add("const", [0.0, 0.0], &std).unwrap();
            let mut ids = Vec::new();
            for _ in 0..if two { 2 } else { 1 } {
                let b = p.add("basic", [0.0, 0.0], &std).unwrap();
                p.node_mut(b).unwrap().params.set("noise", 0.1);
                p.connect((c, 0), (b, Jack::In(0)));
                let tv = p.add("tv", [0.0, 0.0], &std).unwrap();
                p.connect((b, 0), (tv, Jack::In(0)));
                ids.push(b);
            }
            let mut e = Engine::new(&std);
            e.run(&p, 1601);
            ids.iter().map(|&b| e.insts.iter().find(|i| i.id == b).unwrap().outs[0][1000..1100].to_vec()).collect::<Vec<_>>()
        };
        let one = run(false);
        let two = run(true);
        assert_eq!(one[0], two[0], "the first device's noise changed");
        assert_ne!(two[0], two[1], "two devices made the same noise");
        let d: f32 = two[0].iter().zip(&two[1]).map(|(a, b)| (a - b).abs()).sum();
        assert!(d > 1.0, "{d}");
    }

    /// (v0.8.128) The LaserDisc makes its sound only when something takes it: its picture into a
    /// TV alone, its stage gets no audio (its face: "nothing takes it"); its Audio L out into the
    /// TV's Audio L, it does. (v0.8.127 listed it with the devices that skip their sound, but
    /// the engine told only the cable plant and the VCR: its sound was made always.)
    #[test]
    fn laserdisc_sound_only_when_taken() {
        let std = Standard::new(crate::standard::System::NtscM);
        let heard = |audio: bool| {
            let mut p = Patch { next_id: 1, ..Default::default() };
            let c = p.add("const", [0.0, 0.0], &std).unwrap();
            let ld = p.add("laserdisc", [0.0, 0.0], &std).unwrap();
            let tv = p.add("tv", [0.0, 0.0], &std).unwrap();
            p.connect((c, 0), (ld, Jack::In(0)));
            p.connect((ld, 0), (tv, Jack::In(0)));
            let mut e = Engine::new(&std);
            e.run(&p, 1601);
            let k = e.insts.iter().position(|i| i.id == ld).unwrap();
            let al = e.insts[k].m.as_ref().unwrap().desc().outs.iter().position(|o| o.key == "audio_l").unwrap();
            if audio {
                p.connect((ld, al as u16), (tv, Jack::In(crate::patch::modules::io::TV_AUDIO_L as u16)));
            }
            let mut e = Engine::new(&std);
            for _ in 0..2 {
                e.run(&p, 1601);
            }
            // (the engine takes the faces' live values after each run)
            match e.viz.get(&ld) {
                Some(crate::patch::Viz::Values(v)) => v[crate::stages::laserdisc::live::HEARD],
                _ => panic!("no live values"),
            }
        };
        assert_eq!(heard(false), 3.0, "the sound made with nothing taking it");
        assert_ne!(heard(true), 3.0, "the sound not made with the TV's Audio L taking it");
    }

    /// Bypass: each output carries the input with its port key (an
    /// Encoder's R / B outs its R / B ins); one with no such input and no
    /// main input (its Composite) is silent.
    #[test]
    fn bypass_pairs_ports_by_key() {
        let std = Standard::new(crate::standard::System::NtscM);
        let mut p = Patch { next_id: 1, ..Default::default() };
        let r = p.add("const", [0.0, 0.0], &std).unwrap();
        let b = p.add("const", [0.0, 0.0], &std).unwrap();
        p.node_mut(r).unwrap().params.set("value", 0.3);
        p.node_mut(b).unwrap().params.set("value", 0.7);
        let enc = p.add("encoder", [0.0, 0.0], &std).unwrap();
        p.connect((r, 0), (enc, Jack::In(0)));
        p.connect((b, 0), (enc, Jack::In(2)));
        p.node_mut(enc).unwrap().bypass = true;
        let tv = p.add("tv", [0.0, 0.0], &std).unwrap();
        for (o, i) in [(0u16, 0u16), (6, 6), (8, 8)] {
            p.connect((enc, o), (tv, Jack::In(i)));
        }
        let mut e = Engine::new(&std);
        e.run(&p, 1601);
        let outs = &e.insts.iter().find(|i| i.id == enc).unwrap().outs;
        assert!(outs[0].iter().all(|&v| v == 0.0), "Composite carried an input");
        assert!(outs[6].iter().all(|&v| (v - 0.3).abs() < 1e-6), "R");
        assert!(outs[8].iter().all(|&v| (v - 0.7).abs() < 1e-6), "B");
    }

    /// A whole-frame module (the TV) takes a cable into a knob once per
    /// frame: the modulator's mean × depth × the knob's range, added to the
    /// node's value (not added up frame after frame).
    #[test]
    fn frame_modules_take_modulation_per_frame() {
        let std = Standard::new(crate::standard::System::NtscM);
        let mut p = crate::patch::default_patch(&std);
        let tv = p.tv_ids()[0];
        let c = p.add("const", [0.0, 0.0], &std).unwrap();
        p.node_mut(c).unwrap().params.set("value", 0.5);
        let n = p.node(tv).unwrap();
        let i = n.params.0.iter().position(|q| q.key == "saturation").unwrap();
        let (min, max, log) = crate::patch::param_range(&n.params.0[i]);
        assert!(!log);
        let base = n.params.0[i].value;
        p.connect((c, 0), (tv, Jack::Param(i as u16)));
        p.node_mut(tv).unwrap().depth[i] = 0.2;
        let mut e = Engine::new(&std);
        for _ in 0..3 {
            e.run(&p, 1601);
            let v = e.mod_params(tv).expect("no modulated knobs").get("saturation");
            let want = (base + 0.2 * 0.5 * (max - min)).clamp(min, max);
            assert!((v - want).abs() < 1e-4, "{v} vs {want}");
        }
    }

    /// A shown TV with its Composite out patched decodes once: its own
    /// receiver's screen pictures go to the screen (the main TV's as
    /// `tv_pre`, another's as `TvIn::Decoded`); a TV without its output
    /// patched gets its signal to decode.
    #[test]
    fn tv_with_composite_out_decodes_once() {
        let std = Standard::new(crate::standard::System::NtscM);
        let mut p = crate::patch::default_patch(&std);
        let tv1 = p.tv_ids()[0];
        let tv2 = p.add("tv", [0.0, 0.0], &std).unwrap();
        let tv3 = p.add("tv", [0.0, 0.0], &std).unwrap();
        p.connect((tv1, 0), (tv2, Jack::In(0)));
        p.connect((tv2, 0), (tv3, Jack::In(0)));
        let mut e = Engine::new(&std);
        let mut fields = 0;
        for _ in 0..6 {
            e.run(&p, 1601);
            let pre = e.tv_pre.take().expect("main TV not pre-decoded");
            assert_eq!(pre.raws.len(), pre.fields.len(), "the main TV's fields carry their composite");
            fields += pre.fields.len();
        }
        assert!(fields >= 8, "{fields} fields in 6 frames");
        let kinds = |id: u32| e.tv_extra.iter().find(|x| x.0 == id).map(|x| x.2.iter().map(|f| matches!(f, TvIn::Decoded(_))).collect::<Vec<_>>()).unwrap();
        assert!(kinds(tv2).iter().all(|&d| d), "TV 2 (output patched) decodes again");
        assert!(kinds(tv3).iter().all(|&d| !d), "TV 3 (output unpatched) got no signal");
        // Show picture off: nothing for the screen
        p.node_mut(tv1).unwrap().params.set("show", 0.0);
        e.run(&p, 1601);
        assert!(e.tv_pre.is_none());
    }

    #[test]
    fn tarjan_finds_loops() {
        // 0 → 1 → 2 → 1, 2 → 3
        let adj = vec![vec![1], vec![2], vec![1, 3], vec![]];
        let c = tarjan(4, &adj);
        assert_eq!(c.len(), 3);
        assert!(c.iter().any(|c| c.len() == 2));
        assert_eq!(c[0], vec![3]);
        assert_eq!(c[2], vec![0]);
    }

    /// (v0.8.123) A 1-sample loop of stateless modules runs in pieces on
    /// every core and gives the sequential run's samples, bit for bit, frame
    /// after frame: a damped loop (its pieces catch up), a chaotic one (they
    /// do not: it runs in sequence and waits), and one with its own output
    /// in a knob, sync protection and a bypassed module inside the loop.
    /// (v0.8.139) Math with hysteresis in a 1-sample loop (its output into its own B): with the
    /// knob at 0 and nothing modulating it the loop runs in pieces; with the knob at 0 but an LFO
    /// modulating it the Math keeps a state, says so (`tick_modded`), and the loop runs in
    /// sequence — both give the sequential run's values, bit for bit.
    #[test]
    fn math_hysteresis_loop_matches_the_sequential_run() {
        let std = Standard::new(crate::standard::System::NtscM);
        let pool = rayon::ThreadPoolBuilder::new().num_threads(4).build().unwrap();
        for case in 0..2 {
            let mut p = crate::patch::default_patch(&std);
            let src = p.nodes.iter().find(|n| n.kind == "source").unwrap().id;
            let m = p.add("math", [0.0, 0.0], &std).unwrap();
            {
                let n = p.node_mut(m).unwrap();
                n.params.set("op", 10.0);
                n.params.set("gb", 0.4);
            }
            p.connect((src, 3), (m, Jack::In(0)));
            p.connect((m, 0), (m, Jack::In(1)));
            if case == 1 {
                let l = p.add("lfo", [0.0, 0.0], &std).unwrap();
                p.connect((l, 0), (m, Jack::Param(6)));
                p.node_mut(m).unwrap().depth[6] = 0.3;
            }
            let run = |spec: bool| {
                let mut e = Engine::new(&std);
                e.speculate = spec;
                let mut outs = Vec::new();
                for _ in 0..4 {
                    e.run(&p, 1601);
                    let i = e.insts.iter().find(|i| i.id == m).unwrap();
                    outs.push(i.prev.iter().flatten().map(|v| v.to_bits()).collect::<Vec<u32>>());
                }
                (outs, e.spec_pieces)
            };
            let (par, pieces) = pool.install(|| run(true));
            let (seq, _) = pool.install(|| run(false));
            for (f, (a, b)) in par.iter().zip(&seq).enumerate() {
                assert!(a == b, "case {case} frame {f}: the parallel run differs");
            }
            if case == 0 {
                assert!(pieces.0 > 0, "a pure loop runs in pieces: {pieces:?}");
            } else {
                assert_eq!(pieces.0, 0, "a modulated hysteresis keeps the loop in sequence: {pieces:?}");
            }
        }
    }

    #[test]
    fn parallel_one_sample_loops_match_the_sequential_run() {
        let std = Standard::new(crate::standard::System::NtscM);
        let pool = rayon::ThreadPoolBuilder::new().num_threads(4).build().unwrap();
        for case in 0..3 {
            let mut p = crate::patch::default_patch(&std);
            let src = p.nodes.iter().find(|n| n.kind == "source").unwrap().id;
            let enc = p.nodes.iter().find(|n| n.kind == "encoder").unwrap().id;
            p.cables.retain(|c| c.to.0 != enc || matches!(c.to.1, Jack::In(i) if i > 2));
            let c = p.add("cospal", [0.0, 0.0], &std).unwrap();
            {
                let n = p.node_mut(c).unwrap();
                n.params.set("grad", 1.0);
                if case == 1 {
                    // steep: chaotic
                    for (k, v) in [("cr", 4.0), ("cg", 3.7), ("cb", 3.3), ("br", 1.5), ("bg", 1.5), ("bb", 1.5)] {
                        n.params.set(k, v);
                    }
                }
            }
            for i in 0..3u16 {
                p.connect((c, i), (enc, Jack::In(i)));
            }
            if case == 2 {
                // R from the picture through a bypassed mixer, sync kept,
                // R out into its own phase knob
                let m = p.add("mixer", [0.0, 0.0], &std).unwrap();
                p.node_mut(m).unwrap().bypass = true;
                p.connect((src, 0), (m, Jack::In(0)));
                p.connect((c, 0), (m, Jack::In(1)));
                p.connect((m, 0), (c, Jack::In(0)));
                for i in 1..3u16 {
                    p.connect((c, i), (c, Jack::In(i)));
                }
                let n = p.node_mut(c).unwrap();
                let pi = n.params.0.iter().position(|q| q.key == "phase").unwrap();
                n.sync = 1;
                n.depth[pi] = 0.5;
                p.connect((c, 0), (c, Jack::Param(pi as u16)));
            } else {
                for i in 0..3u16 {
                    p.connect((c, i), (c, Jack::In(i)));
                }
            }
            let run = |spec: bool| {
                let mut e = Engine::new(&std);
                e.speculate = spec;
                let mut outs = Vec::new();
                for _ in 0..6 {
                    e.run(&p, 1601);
                    let i = e.insts.iter().find(|i| i.id == c).unwrap();
                    outs.push(i.prev.iter().flatten().map(|v| v.to_bits()).collect::<Vec<u32>>());
                }
                (outs, e.spec_pieces)
            };
            let (par, pieces) = pool.install(|| run(true));
            let (seq, none) = pool.install(|| run(false));
            assert_eq!(none, (0, 0));
            for (f, (a, b)) in par.iter().zip(&seq).enumerate() {
                assert!(a == b, "case {case} frame {f}: the parallel run differs");
            }
            match case {
                1 => assert!(pieces.0 * 4 < pieces.1, "chaotic: {pieces:?} caught up"),
                _ => assert!(pieces.1 > 0 && pieces.0 * 10 >= pieces.1 * 9, "case {case}: {pieces:?} caught up"),
            }
        }
    }

    /// A 1-sample feedback loop behaves like the recursion it describes:
    /// mixer(in1 = 1, in2 = own output delayed 1 sample, level 0.5) →
    /// y[n] = 1 + 0.5 y[n-1] → 2.
    #[test]
    fn one_sample_loop_converges() {
        let std = Standard::new(crate::standard::System::NtscM);
        let mut p = Patch { next_id: 1, ..Default::default() };
        let c = p.add("const", [0.0, 0.0], &std).unwrap();
        p.node_mut(c).unwrap().params.set("value", 1.0);
        let m = p.add("mixer", [0.0, 0.0], &std).unwrap();
        {
            let n = p.node_mut(m).unwrap();
            n.params.set("l1", 1.0);
            n.params.set("l2", 0.5);
        }
        p.connect((c, 0), (m, Jack::In(0)));
        p.connect((m, 0), (m, Jack::In(1)));
        let mut e = Engine::new(&std);
        e.run(&p, 1601);
        let mi = e.insts.iter().position(|i| i.id == m).unwrap();
        // (an output read through a back edge is kept as `prev` after the frame)
        let o = &e.insts[mi].prev[0];
        assert!((o[0] - 1.0).abs() < 1e-6, "{}", o[0]);
        assert!((o[1] - 1.5).abs() < 1e-6, "{}", o[1]);
        assert!((o[100] - 2.0).abs() < 1e-5, "{}", o[100]);
    }

    /// (v0.8.135) A 1-sample loop through a coax — a physical cable on its feedback path, or
    /// the module in it — still runs sample by sample: it settles within its first frame at
    /// the cable's level (before v0.8.135 a physical cable made the loop frame steps: its
    /// feedback came a frame late).
    #[test]
    fn a_cable_in_a_loop_keeps_it_sample_by_sample() {
        use crate::stage::Stage;
        let std = Standard::new(crate::standard::System::NtscM);
        let g_dc = {
            let mut c = crate::stages::cable::Coax::new(&std);
            c.params_mut().set("length", 30.0);
            let mut b = Block { video: vec![1.0; std.samples_per_frame()], ..Block::new() };
            c.process(&crate::stage::Ctx { std: &std, frame: 0, abs_start: 0 }, &mut b);
            b.video[5000] as f64
        };
        for module in [false, true] {
            let mut p = Patch { next_id: 1, ..Default::default() };
            let c = p.add("const", [0.0, 0.0], &std).unwrap();
            p.node_mut(c).unwrap().params.set("value", 1.0);
            let m = p.add("mixer", [0.0, 0.0], &std).unwrap();
            {
                let n = p.node_mut(m).unwrap();
                n.params.set("l1", 1.0);
                n.params.set("l2", 0.5);
            }
            p.connect((c, 0), (m, Jack::In(0)));
            if module {
                let x = p.add("coax", [0.0, 0.0], &std).unwrap();
                p.node_mut(x).unwrap().params.set("length", 30.0);
                p.connect((m, 0), (x, Jack::In(0)));
                p.connect((x, 0), (m, Jack::In(1)));
            } else {
                p.connect((m, 0), (m, Jack::In(1)));
                let ci = p.cables.iter().position(|k| k.from.0 == m && k.to.0 == m).unwrap();
                p.cables[ci].phys = Some(crate::patch::CablePhys { kind: 0, length: 30.0 });
            }
            let mut e = Engine::new(&std);
            e.run(&p, 1601);
            let mi = e.insts.iter().position(|i| i.id == m).unwrap();
            assert!(e.groups.iter().any(|g| g.looped && g.block == 1 && g.nodes.contains(&mi)), "module {module}: the loop in 1-sample steps");
            // (the output read through the feedback path is kept as `prev`: the mixer's, or the
            // coax module's — the cable's level times the mixer's)
            let fb = e.insts.iter().position(|i| i.prev.first().is_some_and(|v| !v.is_empty())).unwrap();
            let o = &e.insts[fb].prev[0];
            let want = if fb == mi { 1.0 } else { g_dc } / (1.0 - 0.5 * g_dc);
            assert!((o[2000] as f64 - want).abs() < 1e-3, "module {module}: {} vs {want}", o[2000]);
        }
    }

    /// Every TV after the first gets its own frames: the same signal as the
    /// main TV when patched alike, in its own standard behind a converter
    /// (one frame of it per frame time), and nothing more once removed.
    #[test]
    fn other_tvs_get_their_own_frames() {
        let std = Standard::new(crate::standard::System::NtscM);
        let mut p = Patch { next_id: 1, ..Default::default() };
        let o = p.add("osc", [0.0, 0.0], &std).unwrap();
        let tv1 = p.add("tv", [0.0, 0.0], &std).unwrap();
        let tv2 = p.add("tv", [0.0, 0.0], &std).unwrap();
        let cv = p.add("convert", [0.0, 0.0], &std).unwrap();
        p.node_mut(cv).unwrap().params.set("target", 3.0); // PAL-B/G
        let tv3 = p.add("tv", [0.0, 0.0], &std).unwrap();
        let tv4 = p.add("tv", [0.0, 0.0], &std).unwrap();
        p.connect((cv, 0), (tv4, Jack::In(0)));
        p.connect((o, 0), (tv1, Jack::In(0)));
        p.connect((o, 0), (tv2, Jack::In(0)));
        p.connect((o, 0), (cv, Jack::In(0)));
        p.connect((cv, 0), (tv3, Jack::In(0)));
        let mut e = Engine::new(&std);
        let mut n3 = 0;
        for _ in 0..30 {
            e.run(&p, 1601);
            assert_eq!(e.tv_ids, vec![tv1, tv2, tv3, tv4]);
            let x = std::mem::take(&mut e.tv_extra);
            let t2 = x.iter().find(|t| t.0 == tv2).expect("TV 2 frame");
            assert_eq!(t2.1, crate::standard::System::NtscM);
            assert_eq!(t2.2.len(), 1);
            // (wired as the main TV: marked, not copied)
            assert!(matches!(t2.2[0], TvIn::Main));
            if let Some(t3) = x.iter().find(|t| t.0 == tv3) {
                assert_eq!(t3.1, crate::standard::System::PalBG);
                let TvIn::Own(b) = &t3.2[0] else { panic!("TV 3: own signal") };
                assert_eq!(b.video.len(), e.domains[&crate::standard::System::PalBG].raster.frame_len);
                n3 += t3.2.len();
                // TV 4, on the same converter output: TV 3's signal
                let t4 = x.iter().find(|t| t.0 == tv4).expect("TV 4 frame");
                assert!(t4.2.iter().all(|f| matches!(f, TvIn::Same(i) if *i == tv3)));
            }
        }
        // 30 NTSC frames ≈ 1.0 s ≈ 25 PAL frames
        assert!((24..=26).contains(&n3), "PAL TV frames {n3}");
        p.remove(tv2);
        e.run(&p, 1601);
        assert!(e.tv_extra.iter().all(|t| t.0 != tv2));
    }

    /// (v0.8.137) A generated picture made lockable with the Sync / ramp generator (owner: "if I
    /// combine their H and V sync in a blender and then blend that with a circle from the shapes
    /// module it's never well V or H synced at all"). Its Comp. sync blended 50 / 50 with a circle,
    /// or its H and V sync set to sync pulses blended 50 / 50 and that 50 / 50 with the circle: a
    /// receiver locks (H and V) and shows the circle in the middle of the picture. Left as gates
    /// (0 → +1 V) they go up toward white — a receiver finds no sync below black, as a real set
    /// would not.
    #[test]
    fn syncgen_sync_makes_a_generated_picture_lockable() {
        for sys in [System::NtscM, System::PalBG] {
            let std = Standard::new(sys);
            let run = |how: u8| -> (crate::decoder::DecoderStatus, f64) {
                let mut p = Patch { next_id: 1, ..Default::default() };
                let sg = p.add("syncgen", [0.0, 0.0], &std).unwrap();
                let sh = p.add("shape", [0.0, 0.0], &std).unwrap();
                let b2 = p.add("blend", [0.0, 0.0], &std).unwrap();
                let tv = p.add("tv", [0.0, 0.0], &std).unwrap();
                if how == 0 {
                    p.connect((sg, 9), (b2, Jack::In(0)));
                } else {
                    let b1 = p.add("blend", [0.0, 0.0], &std).unwrap();
                    p.node_mut(sg).unwrap().params.set("pulses", if how == 1 { 1.0 } else { 0.0 });
                    p.connect((sg, 6), (b1, Jack::In(0)));
                    p.connect((sg, 7), (b1, Jack::In(1)));
                    p.connect((b1, 0), (b2, Jack::In(0)));
                }
                p.connect((sh, 0), (b2, Jack::In(1)));
                p.connect((b2, 0), (tv, Jack::In(0)));
                let mut e = Engine::new(&std);
                let mut rx = crate::decoder::Decoder::new(std.clone());
                let mut b = Block::new();
                for _ in 0..6 {
                    e.run(&p, 1601);
                    b.video = e.insts.iter().find(|i| i.id == b2).unwrap().outs[0].clone();
                    rx.feed_block(&b);
                }
                // the circle across the middle row: centre of the samples above half its level
                let (w, h) = (std.width, std.height);
                let row: Vec<f64> = (0..w).map(|x| rx.frame[((h / 2) * w + x) * 4 + 1] as f64).collect();
                let top = row.iter().cloned().fold(0.0, f64::max);
                let lit: Vec<usize> = (0..w).filter(|&x| row[x] > 0.5 * top).collect();
                let centre = if lit.is_empty() { -1.0 } else { (lit[0] + lit[lit.len() - 1]) as f64 * 0.5 };
                (rx.status, centre)
            };
            for how in [0u8, 1] {
                let (st, c) = run(how);
                assert!(st.h_lock_ratio > 0.95 && st.v_locked, "{sys:?} {}: {st:?}", ["Comp. sync", "H / V sync pulses"][how as usize]);
                assert!((c - std.width as f64 * 0.5).abs() < 3.0, "{sys:?} {}: circle centre {c}", ["Comp. sync", "H / V sync pulses"][how as usize]);
            }
            let (st, _) = run(2);
            assert!(st.h_lock_ratio < 0.5, "{sys:?} gates locked a receiver: {st:?}");
        }
    }

    /// (v0.8.137) The Sync splitter after a 50 / 50 blend (the composite halved: sync tips at
    /// −143 mV) still separates — its clamp slices 70 mV above the tips: its H / V sync set to sync
    /// pulses, blended and mixed with a circle, lock a receiver. With "Slicing: Fixed level" (the
    /// only slicing before; −0.15 V) it finds no sync in the halved signal and the receiver has
    /// nothing to lock to (`syncsep::tip_clamp_slices_any_size_and_level` counts the pulses).
    #[test]
    fn sync_splitter_works_after_a_blend() {
        for (sys, slicing) in [(System::NtscM, 0.0), (System::PalBG, 0.0), (System::NtscM, 1.0)] {
            let std = Standard::new(sys);
            let mut p = crate::patch::default_patch(&std);
            let tv = p.tv_ids()[0];
            let enc = p.nodes.iter().find(|n| n.kind == "encoder").unwrap().id;
            let k = p.add("const", [0.0, 0.0], &std).unwrap();
            let half = p.add("blend", [0.0, 0.0], &std).unwrap();
            let ss = p.add("sync_split", [0.0, 0.0], &std).unwrap();
            p.node_mut(ss).unwrap().params.set("pulses", 1.0);
            p.node_mut(ss).unwrap().params.set("slicing", slicing);
            let b1 = p.add("blend", [0.0, 0.0], &std).unwrap();
            let sh = p.add("shape", [0.0, 0.0], &std).unwrap();
            let b2 = p.add("blend", [0.0, 0.0], &std).unwrap();
            p.cables.retain(|c| c.to.0 != tv);
            // the composite crossfaded with 0 V: halved
            p.node_mut(k).unwrap().params.set("value", 0.0);
            for (a, b) in [((enc, 0), (half, 0)), ((k, 0), (half, 1)), ((half, 0), (ss, 0)), ((ss, 3), (b1, 0)), ((ss, 4), (b1, 1)), ((b1, 0), (b2, 0)), ((sh, 0), (b2, 1)), ((b2, 0), (tv, 0))] {
                assert!(p.connect(a, (b.0, Jack::In(b.1))), "{sys:?}: cable {a:?} → {b:?}");
            }
            let mut e = Engine::new(&std);
            let mut rx = crate::decoder::Decoder::new(std.clone());
            let mut b = Block::new();
            for _ in 0..6 {
                e.run(&p, 1601);
                b.video = e.insts.iter().find(|i| i.id == b2).unwrap().outs[0].clone();
                rx.feed_block(&b);
            }
            if slicing == 0.0 {
                assert!(rx.status.h_lock_ratio > 0.95 && rx.status.v_locked, "{sys:?}: {:?}", rx.status);
            } else {
                // the fixed −0.15 V level: no H / V sync from the halved signal, nothing to lock to
                assert!(rx.status.h_lock_ratio < 0.5, "{sys:?} fixed level: {:?}", rx.status);
            }
        }
    }

    /// (v0.8.138) The Colour generator's field of colour — its Chroma, Burst and Luma with the
    /// Sync / ramp generator's Comp. sync, mixed — decodes to the colour picked (within 0.03 in R,
    /// G, B) in NTSC, PAL and SECAM. Its Phase (60°): NTSC's hue turns by it (the decoded U / V
    /// angle +60° ± 4°); PAL's delay line keeps the hue (± 3°) and loses saturation to cos 60°
    /// (0.5 ± 0.06 of the chroma); SECAM's FM takes no notice of a steady phase.
    #[test]
    fn colour_generator_decodes_to_its_colour() {
        let (x, y) = (0.6f32, 0.6f32);
        let (pr, pg, pb) = crate::patch::modules::colorgen::field_rgb(x, y);
        let uv = |c: [f64; 3]| {
            let yy = 0.299 * c[0] + 0.587 * c[1] + 0.114 * c[2];
            (0.492 * (c[2] - yy), 0.877 * (c[0] - yy))
        };
        for sys in [System::NtscM, System::PalBG, System::SecamL] {
            let std = Standard::new(sys);
            let run = |deg: f32| -> [f64; 3] {
                let mut p = Patch { next_id: 1, ..Default::default() };
                let sg = p.add("syncgen", [0.0, 0.0], &std).unwrap();
                let cg = p.add("colorgen", [0.0, 0.0], &std).unwrap();
                let mx = p.add("mixer", [0.0, 0.0], &std).unwrap();
                let tv = p.add("tv", [0.0, 0.0], &std).unwrap();
                for (k, v) in [("x", x), ("y", y), ("phase", deg)] {
                    p.node_mut(cg).unwrap().params.set(k, v);
                }
                for k in ["l1", "l2", "l3", "l4", "master"] {
                    p.node_mut(mx).unwrap().params.set(k, 1.0);
                }
                for (a, b) in [((cg, 0), 0), ((cg, 1), 1), ((cg, 2), 2), ((sg, 9), 3)] {
                    assert!(p.connect(a, (mx, Jack::In(b))));
                }
                assert!(p.connect((mx, 0), (tv, Jack::In(0))));
                let mut e = Engine::new(&std);
                let mut rx = crate::decoder::Decoder::new(std.clone());
                let mut b = Block::new();
                for _ in 0..8 {
                    e.run(&p, 1601);
                    b.video = e.insts.iter().find(|i| i.id == mx).unwrap().outs[0].clone();
                    rx.feed_block(&b);
                }
                assert!(rx.status.h_lock_ratio > 0.95 && rx.status.v_locked && rx.status.color_on, "{sys:?}: {:?}", rx.status);
                // the middle of the picture
                let (w, h) = (std.width, std.height);
                let mut acc = [0.0f64; 3];
                let mut cnt = 0.0;
                for r in h * 2 / 5..h * 3 / 5 {
                    for c in w * 2 / 5..w * 3 / 5 {
                        for (k, a) in acc.iter_mut().enumerate() {
                            *a += rx.frame[(r * w + c) * 4 + k] as f64 / 255.0;
                        }
                        cnt += 1.0;
                    }
                }
                acc.map(|a| a / cnt)
            };
            let c0 = run(0.0);
            for (k, want) in [pr, pg, pb].into_iter().enumerate() {
                assert!((c0[k] - want as f64).abs() < 0.03, "{sys:?}: decoded {c0:?}, picked ({pr}, {pg}, {pb})");
            }
            let c1 = run(60.0);
            let ((u0, v0), (u1, v1)) = (uv(c0), uv(c1));
            let turn = (v1.atan2(u1) - v0.atan2(u0)).to_degrees();
            let turn = (turn + 540.0) % 360.0 - 180.0;
            let gain = (u1.hypot(v1)) / (u0.hypot(v0));
            match sys {
                System::NtscM => assert!((turn - 60.0).abs() < 4.0, "NTSC: the hue turned {turn}°"),
                System::PalBG => assert!(turn.abs() < 3.0 && (gain - 0.5).abs() < 0.06, "PAL: hue {turn}°, saturation ×{gain}"),
                _ => assert!(turn.abs() < 1.0 && (gain - 1.0).abs() < 0.02, "SECAM: hue {turn}°, saturation ×{gain}"),
            }
        }
    }

    /// SDR positive-modulation TV receiver, black-level AGC: the porch gate
    /// is keyed by the line timing (a flywheel on the sync tips), so a clean
    /// flat field has no row streaks and light noise does not move the black
    /// level (before v0.8.98 the gate was placed from each line's lowest
    /// box, anywhere along the flat tip: NTSC row SD 1.7 codes with no noise;
    /// −55 dBFS: +6.6 codes).
    #[test]
    fn sdr_black_level_agc_is_keyed_by_the_line_timing() {
        let std = Standard::new(crate::standard::System::NtscM);
        let run = |noise: f32| {
            let mut p = crate::patch::default_patch(&std);
            let tv = p.tv_ids()[0];
            let src = p.nodes.iter().find(|n| n.kind == "source").unwrap().id;
            p.node_mut(src).unwrap().params.set("pattern", 21.0);
            let enc = p.nodes.iter().find(|n| n.kind == "encoder").unwrap().id;
            let sdr = p.add("sdr", [0.0, 0.0], &std).unwrap();
            for (k, v) in [("v1_f", 10.0), ("v1_mod", 1.0), ("v1_db", -20.0), ("rx1_f", 10.0), ("rx1_mode", 1.0), ("noise", noise)] {
                p.node_mut(sdr).unwrap().params.set(k, v);
            }
            p.cables.retain(|c| c.to.0 != tv);
            p.connect((enc, 0), (sdr, Jack::In(0)));
            p.connect((sdr, 0), (tv, Jack::In(0)));
            let mut e = Engine::new(&std);
            let mut rx = crate::decoder::Decoder::new(std.clone());
            let mut b = crate::stage::Block::new();
            for _ in 0..8 {
                e.run(&p, 1601);
                b.video = e.insts.iter().find(|i| i.id == sdr).unwrap().outs[0].clone();
                rx.feed_block(&b);
            }
            // row means of the picture's middle
            let (w, h) = (std.width, std.height);
            let rows: Vec<f64> = (20..h - 20).map(|r| (60..w - 60).map(|x| rx.frame[(r * w + x) * 4 + 1] as f64).sum::<f64>() / (w - 120) as f64).collect();
            let m = rows.iter().sum::<f64>() / rows.len() as f64;
            let sd = (rows.iter().map(|v| (v - m) * (v - m)).sum::<f64>() / rows.len() as f64).sqrt();
            (m, sd)
        };
        let (m0, sd0) = run(-100.0);
        let (m1, sd1) = run(-55.0);
        assert!(sd0 < 0.5, "clean: row SD {sd0:.2}");
        assert!(sd1 < 1.0, "−55 dBFS: row SD {sd1:.2}");
        assert!((m1 - m0).abs() < 1.5, "black level moved with the noise: {m0:.1} → {m1:.1}");
    }

    /// A standards converter inserts no VBI data of its own: from an NTSC
    /// source with captions into PAL, a receiver of its output finds no
    /// teletext, no WSS-carrying test lines and no captions (before v0.8.98
    /// its encoder's generators ran: teletext 100 % from nothing).
    #[test]
    fn converter_inserts_no_vbi_data() {
        let std = Standard::new(crate::standard::System::NtscM);
        let mut p = crate::patch::default_patch(&std);
        let tv = p.tv_ids()[0];
        let enc = p.nodes.iter().find(|n| n.kind == "encoder").unwrap().id;
        let cv = p.add("convert", [0.0, 0.0], &std).unwrap();
        p.node_mut(cv).unwrap().params.set("target", 3.0); // PAL-B/G
        p.cables.retain(|c| c.to.0 != tv);
        p.connect((enc, 0), (cv, Jack::In(0)));
        p.connect((cv, 0), (tv, Jack::In(0)));
        let mut e = Engine::new(&std);
        let pal = Standard::new(crate::standard::System::PalBG);
        let mut rx = crate::decoder::Decoder::new(pal.clone());
        let mut b = crate::stage::Block::new();
        let mut last = None;
        for _ in 0..40 {
            e.run(&p, 1601);
            // (each new PAL frame once: the PAL side steps at 25 Hz)
            let f = e.domains.get(&crate::standard::System::PalBG).map(|d| d.frame);
            if f.is_some() && f != last {
                last = f;
                b.video = e.insts.iter().find(|i| i.id == cv).unwrap().outs[0].clone();
                rx.feed_block(&b);
            }
        }
        assert!(rx.status.v_locked, "{:?}", rx.status);
        assert_eq!(rx.status.vbi.ttx, None, "{:?}", rx.status.vbi);
        assert_eq!(rx.status.vbi.vitc_ok, None);
        assert_eq!(rx.cc_text(), "");
        // NTSC → NTSC: blanked by default; "VBI data passed" passes the
        // received captions (same lines and colour system)
        for pass in [false, true] {
            let mut p = p.clone();
            p.node_mut(cv).unwrap().params.set("target", 0.0); // NTSC-M
            p.node_mut(cv).unwrap().params.set("vbi", if pass { 1.0 } else { 0.0 });
            let mut e = Engine::new(&std);
            let mut rx = crate::decoder::Decoder::new(std.clone());
            for _ in 0..90 {
                e.run(&p, 1601);
                b.video = e.insts.iter().find(|i| i.id == cv).unwrap().outs[0].clone();
                rx.feed_block(&b);
            }
            assert_eq!(rx.cc_text().contains("NTSC SYNTH"), pass, "pass {pass}: {:?}", rx.cc_text());
        }
    }

    /// A converter whose output goes nowhere (its standard does not lead to
    /// the TV) must not make the TV's standard run ahead: one TV frame per
    /// step, and the side standard keeps pace with it.
    #[test]
    fn dead_end_converter_keeps_one_frame_per_step() {
        let std = Standard::new(crate::standard::System::NtscM);
        let mut p = Patch { next_id: 1, ..Default::default() };
        let o = p.add("osc", [0.0, 0.0], &std).unwrap();
        let tv = p.add("tv", [0.0, 0.0], &std).unwrap();
        let cv = p.add("convert", [0.0, 0.0], &std).unwrap();
        p.node_mut(cv).unwrap().params.set("target", 3.0); // PAL-B/G
        p.connect((o, 0), (tv, Jack::In(0)));
        p.connect((o, 0), (cv, Jack::In(0)));
        let mut e = Engine::new(&std);
        for _ in 0..6 {
            e.run(&p, 1601);
        }
        let ntsc = &e.domains[&crate::standard::System::NtscM];
        let pal = &e.domains[&crate::standard::System::PalBG];
        assert_eq!(ntsc.frame, 6);
        let t_ntsc = ntsc.t_of(ntsc.frame);
        assert!((pal.t_of(pal.frame) - t_ntsc).abs() <= 1.0 / 25.0 + 1e-9, "PAL at {} vs NTSC {}", pal.t_of(pal.frame), t_ntsc);
    }

    /// The band of SDR node `id` after the last frame.
    fn sdr_band(e: &mut Engine, id: u32) -> Vec<rustfft::num_complex::Complex32> {
        let i = e.insts.iter_mut().find(|i| i.id == id).unwrap();
        i.m.as_mut().unwrap().as_any().downcast_mut::<modules::sdr::Sdr>().unwrap().band_samples().to_vec()
    }

    /// Level (dBFS) of a carrier at baseband `f` (Hz) of a band at `fs`.
    fn carrier_db(b: &[rustfft::num_complex::Complex32], fs: f64, f: f64) -> f64 {
        let (mut re, mut im) = (0.0f64, 0.0f64);
        for (i, v) in b.iter().enumerate() {
            let w = -2.0 * std::f64::consts::PI * (f * i as f64 / fs).rem_euclid(1.0);
            re += v.re as f64 * w.cos() - v.im as f64 * w.sin();
            im += v.re as f64 * w.sin() + v.im as f64 * w.cos();
        }
        let k = b.len() as f64;
        20.0 * ((re / k).hypot(im / k)).log10()
    }

    /// Band cables through the engine: SDR 1's Band out into SDR 2's Band
    /// in carries SDR 1's transmitter (A1, silent WFM: a carrier, −30 dBFS →
    /// −40 dBm → −30 dBFS); a bypassed SDR passes its Band in on to Band out
    /// (SDR 2 bypassed: SDR 3 hears SDR 1); a band can only go into a band
    /// input (not a signal input, not a modulation jack; signal outputs not
    /// into Band in); a saved mismatched cable is dropped and a band cable
    /// loses a coax model; a loop through band cables runs in frame steps.
    #[test]
    fn rf_band_cables_through_the_engine() {
        let _cap = crate::rf::test_cap::Cap::new("rf_band_cables_through_the_engine", 120.0);
        use modules::sdr::{BAND_IN, BAND_OUT, NV};
        let std = Standard::new(crate::standard::System::NtscM);
        let mut p = Patch { next_id: 1, ..Default::default() };
        let k = p.add("const", [0.0, 0.0], &std).unwrap();
        let s1 = p.add("sdr", [0.0, 0.0], &std).unwrap();
        let s2 = p.add("sdr", [0.0, 0.0], &std).unwrap();
        let s3 = p.add("sdr", [0.0, 0.0], &std).unwrap();
        // (0 V: the WFM transmitter sends its bare carrier)
        p.node_mut(k).unwrap().params.set("value", 0.0);
        for s in [s1, s2, s3] {
            p.node_mut(s).unwrap().params.set("noise", -140.0);
        }
        assert!(p.connect((k, 0), (s1, Jack::In(NV as u16))));
        assert!(p.connect((s1, BAND_OUT as u16), (s2, Jack::In(BAND_IN as u16))));
        assert!(p.connect((s2, BAND_OUT as u16), (s3, Jack::In(BAND_IN as u16))));
        // kinds must match
        assert!(!p.connect((s1, BAND_OUT as u16), (s3, Jack::In(0))));
        assert!(!p.connect((s1, 0), (s3, Jack::In(BAND_IN as u16))));
        assert!(!p.connect((s1, BAND_OUT as u16), (s3, Jack::Param(0))));
        assert!(p.connect((s1, 0), (s3, Jack::Param(0))));
        p.cables.retain(|c| c.to != (s3, Jack::Param(0)));
        let mut bad = p.clone();
        bad.cables.push(crate::patch::Cable { from: (s1, BAND_OUT as u16), to: (s3, Jack::In(1)), phys: None });
        bad.cables.iter_mut().for_each(|c| c.phys = Some(crate::patch::CablePhys { kind: 0, length: 5.0 }));
        bad.sanitize(&std);
        assert_eq!(bad.cables.len(), p.cables.len());
        assert!(bad.cables.iter().all(|c| (c.from.1 as usize == BAND_OUT) == c.phys.is_none()));
        let fs = std.fs * 3.0;
        let fa = 18.3e6 - 0.5 * fs;
        let run = |p: &Patch| {
            let mut e = Engine::new(&std);
            for _ in 0..3 {
                e.run(p, 1601);
            }
            [carrier_db(&sdr_band(&mut e, s2), fs, fa), carrier_db(&sdr_band(&mut e, s3), fs, fa)]
        };
        // SDR 2 receives SDR 1; SDR 3 hears only SDR 2's own (silent) transmitters
        let [l2, l3] = run(&p);
        assert!((l2 + 30.0).abs() < 0.05, "SDR 2: {l2} dBFS");
        assert!(l3 < -120.0, "SDR 3: {l3} dBFS");
        // SDR 2 bypassed: its Band out is its Band in
        let mut pb = p.clone();
        pb.node_mut(s2).unwrap().bypass = true;
        let [_, l3] = run(&pb);
        assert!((l3 + 30.0).abs() < 0.05, "through the bypass: {l3} dBFS");
        // a loop: SDR 3's Video out back into SDR 1 (frame steps, no panic)
        let mut pl = p.clone();
        assert!(pl.connect((s3, 0), (s1, Jack::In(0))));
        let [l2, _] = run(&pl);
        assert!((l2 + 30.0).abs() < 0.05, "in a loop: {l2} dBFS");
    }

    /// The RF module's probe into an SDR's Band in at every band width (×2 / ×3 / ×4, NTSC and
    /// PAL; the SDR at the same width — the cable's band taken as it is — and at another — the
    /// band resampled): a silent WFM carrier on Audio 1 (isotropic TX of 0 dBm, isotropic probe
    /// 100 m away, the default 100 m calibration) reads 0 dBm − 3D free-space loss at its
    /// frequency, i.e. that + 10 dB in dBFS (antenna full scale −10 dBm), ±0.1 dB.
    #[test]
    fn rf_probe_into_sdr_at_every_band_width() {
        let _cap = crate::rf::test_cap::Cap::new("rf_probe_into_sdr_at_every_band_width", 120.0);
        use modules::sdr::BAND_IN;
        crate::rf::worker::set_synchronous(true);
        for sys in [crate::standard::System::NtscM, crate::standard::System::PalBG] {
            let std = Standard::new(sys);
            for ri in 0..3usize {
                for si in [ri, (ri + 1) % 3] {
                    let mut p = Patch { next_id: 1, ..Default::default() };
                    let k = p.add("const", [0.0, 0.0], &std).unwrap();
                    let rf = p.add("rf_field", [0.0, 0.0], &std).unwrap();
                    let s = p.add("sdr", [0.0, 0.0], &std).unwrap();
                    p.node_mut(k).unwrap().params.set("value", 0.0);
                    {
                        let n = p.node_mut(rf).unwrap();
                        n.params.set("rate", ri as f32);
                        n.params.set("env_noise", 0.0);
                        let mut sc = crate::rf::scene_json::SceneJ::default();
                        sc.ants = vec![
                            crate::rf::scene_json::AntJ { id: 1, role: "tx".into(), kind: "isotropic".into(), pos: [0.0, 0.0], feed: "a1".into(), dbm: 0.0, ..Default::default() },
                            crate::rf::scene_json::AntJ { id: 2, role: "rx".into(), kind: "isotropic".into(), pos: [100.0, 0.0], out: 1, ..Default::default() },
                        ];
                        n.data = crate::rf::scene_json::Data { v: 1, scene: sc, ..Default::default() }.to_json();
                    }
                    {
                        let n = p.node_mut(s).unwrap();
                        n.params.set("noise", -140.0);
                        n.params.set("adc_bits", 16.0);
                        n.params.set("rate", si as f32);
                    }
                    assert!(p.connect((k, 0), (rf, Jack::In(4))));
                    assert!(p.connect((rf, 0), (s, Jack::In(BAND_IN as u16))));
                    let mut e = Engine::new(&std);
                    for _ in 0..3 {
                        e.run(&p, 1601);
                    }
                    let fs_rf = std.fs * [2.0, 3.0, 4.0][ri];
                    let fs = std.fs * [2.0, 3.0, 4.0][si];
                    // A1 at 18.3 MHz into the RF band (clamped into it, as the SDR places it)
                    let f_rf = 54e6 + (18.3e6f64).min(fs_rf);
                    let c_sdr = 54e6 + fs / 2.0;
                    let lam = 299_792_458.0 / f_rf;
                    let want = 0.0 - 20.0 * (4.0 * std::f64::consts::PI * 100.0 / lam).log10() + 10.0;
                    let got = carrier_db(&sdr_band(&mut e, s), fs, f_rf - c_sdr);
                    eprintln!("{} RF ×{} → SDR ×{}: {got:.3} dBFS (want {want:.3})", std.name, ri + 2, si + 2);
                    assert!((got - want).abs() < 0.1, "{} ×{} → ×{}: {got} vs {want}", std.name, ri + 2, si + 2);
                }
            }
        }
    }

    /// (v0.8.136, owner: "BAND IN doesn't seem to work unless I boost it 50DB") An SDR's Band out
    /// through the RF field into another SDR: SDR 1's silent WFM transmitter on Audio 1 at 0 dBFS
    /// (−10 dBm out of its Band out) into Band in 1, a TX on that feed (isotropic, Amplifier 0 dB)
    /// and a probe 100 m away into SDR 2's Band in: the probe gives −10 dBm less the 3D
    /// free-space loss at the carrier (±0.05 dB), SDR 2 reads that + 10 dB (its antenna's −10 dBm
    /// full scale), ±0.1 dB; the RF field's face reads the cable at −10 dBm (`vals::BAND_DBM`,
    /// the band's mean power: a bare carrier). (At SDR 1's default −30 dBFS the carrier reaches
    /// SDR 2 at −80 dBFS: 3 steps of its 16-bit ADC, which read it 0.4 dB low.)
    #[test]
    fn rf_field_band_feed_from_an_sdr() {
        let _cap = crate::rf::test_cap::Cap::new("rf_field_band_feed_from_an_sdr", 120.0);
        use modules::sdr::{BAND_IN, BAND_OUT, NV};
        crate::rf::worker::set_synchronous(true);
        let std = Standard::new(crate::standard::System::NtscM);
        let mut p = Patch { next_id: 1, ..Default::default() };
        let k = p.add("const", [0.0, 0.0], &std).unwrap();
        let s1 = p.add("sdr", [0.0, 0.0], &std).unwrap();
        let rf = p.add("rf_field", [0.0, 0.0], &std).unwrap();
        let s2 = p.add("sdr", [0.0, 0.0], &std).unwrap();
        p.node_mut(k).unwrap().params.set("value", 0.0);
        for s in [s1, s2] {
            let n = p.node_mut(s).unwrap();
            n.params.set("noise", -140.0);
            n.params.set("adc_bits", 16.0);
        }
        p.node_mut(s1).unwrap().params.set("a1_db", 0.0);
        {
            let n = p.node_mut(rf).unwrap();
            n.params.set("env_noise", 0.0);
            let mut sc = crate::rf::scene_json::SceneJ::default();
            sc.ants = vec![
                crate::rf::scene_json::AntJ { id: 1, role: "tx".into(), kind: "isotropic".into(), pos: [0.0, 0.0], feed: "b1".into(), ..Default::default() },
                crate::rf::scene_json::AntJ { id: 2, role: "rx".into(), kind: "isotropic".into(), pos: [100.0, 0.0], out: 1, ..Default::default() },
            ];
            n.data = crate::rf::scene_json::Data { v: 1, scene: sc, ..Default::default() }.to_json();
        }
        assert!(p.connect((k, 0), (s1, Jack::In(NV as u16))));
        assert!(p.connect((s1, BAND_OUT as u16), (rf, Jack::In(8))));
        assert!(p.connect((rf, 0), (s2, Jack::In(BAND_IN as u16))));
        let mut e = Engine::new(&std);
        let (mut cable, mut probe) = (-999.0, -999.0);
        for _ in 0..4 {
            e.run(&p, 1601);
            if let Some(crate::patch::Viz::Rf { vals, .. }) = e.viz.get(&rf) {
                cable = vals[crate::rf::module::vals::BAND_DBM];
                probe = vals[crate::rf::module::vals::OUT_DBM];
            }
        }
        let fs = std.fs * 3.0;
        let f_rf = 54e6 + 18.3e6;
        let lam = 299_792_458.0 / f_rf;
        let at_probe = -10.0 - 20.0 * (4.0 * std::f64::consts::PI * 100.0 / lam).log10();
        let want = at_probe + 10.0;
        let got = carrier_db(&sdr_band(&mut e, s2), fs, f_rf - (54e6 + fs / 2.0));
        eprintln!("SDR → RF field (band feed, 0 dB) → SDR: {got:.3} dBFS (want {want:.3}); the cable read {cable:.2} dBm, the probe {probe:.2} dBm");
        assert!((got - want).abs() < 0.1, "{got} vs {want}");
        assert!((cable + 10.0).abs() < 0.05, "cable {cable}");
        assert!((probe as f64 - at_probe).abs() < 0.05, "probe {probe} vs {at_probe}");
    }

    /// A band cable between standards carries nothing (silence, no
    /// panic): SDR 1 runs in PAL (its Video 1 from a converter), SDR 2 in
    /// NTSC.
    #[test]
    fn rf_band_cable_between_standards_is_silent() {
        let _cap = crate::rf::test_cap::Cap::new("rf_band_cable_between_standards_is_silent", 120.0);
        use modules::sdr::{BAND_IN, BAND_OUT, NV};
        let std = Standard::new(crate::standard::System::NtscM);
        let mut p = Patch { next_id: 1, ..Default::default() };
        let k = p.add("const", [0.0, 0.0], &std).unwrap();
        let cv = p.add("convert", [0.0, 0.0], &std).unwrap();
        let s1 = p.add("sdr", [0.0, 0.0], &std).unwrap();
        let k2 = p.add("const", [0.0, 0.0], &std).unwrap();
        let s2 = p.add("sdr", [0.0, 0.0], &std).unwrap();
        p.node_mut(cv).unwrap().params.set("target", 3.0);
        for s in [s1, s2] {
            p.node_mut(s).unwrap().params.set("noise", -140.0);
        }
        p.connect((k, 0), (cv, Jack::In(0)));
        p.connect((cv, 0), (s1, Jack::In(0)));
        p.connect((k, 0), (s1, Jack::In(NV as u16)));
        p.connect((k2, 0), (s2, Jack::In(0)));
        assert!(p.connect((s1, BAND_OUT as u16), (s2, Jack::In(BAND_IN as u16))));
        let mut e = Engine::new(&std);
        for _ in 0..3 {
            e.run(&p, 1601);
        }
        let sys = |id: u32| e.node_sys.iter().find(|x| x.0 == id).unwrap().1;
        assert_ne!(sys(s1), sys(s2));
        let fs = std.fs * 3.0;
        let l = carrier_db(&sdr_band(&mut e, s2), fs, 18.3e6 - 0.5 * fs);
        assert!(l < -120.0, "across standards: {l} dBFS");
    }

    /// `run_domain_frame`'s pause between starting the ready groups (µs; tests).
    pub static SPAWN_PAUSE_US: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);

    /// (v0.8.124) Many small groups that depend on each other, on many threads: a group is
    /// started once a frame (before, the first loop started every group it read 0 pending
    /// for — including successors already started by a predecessor that had finished: run
    /// twice at once, their outputs freed twice; the crash with many modules). The frame's
    /// guard (`FrameRun::started`) panics on a second start. Run on 16 threads, the starts
    /// held up (`SPAWN_PAUSE_US`).
    #[test]
    fn dependent_groups_start_once() {
        let std = Standard::new(crate::standard::System::NtscM);
        let mut p = crate::patch::default_patch(&std);
        let enc = p.nodes.iter().find(|n| n.kind == "encoder").unwrap().id;
        // chains of cosine palettes: a → b → c, the last into the encoder's inputs in turn,
        // and the stacking order shuffled (instances in an order unlike the chains')
        let mut ids = Vec::new();
        for _ in 0..12 {
            ids.push(p.add("cospal", [0.0, 0.0], &std).unwrap());
        }
        for c in ids.chunks(3) {
            p.connect((c[0], 0), (c[1], Jack::In(0)));
            p.connect((c[1], 1), (c[2], Jack::In(1)));
            p.connect((c[0], 2), (c[2], Jack::Param(1)));
        }
        for (k, c) in ids.chunks(3).enumerate() {
            p.connect((c[2], 0), (enc, Jack::In(k as u16 % 3)));
        }
        p.nodes.reverse();
        let pool = rayon::ThreadPoolBuilder::new().num_threads(16).build().unwrap();
        let mut e = Engine::new(&std);
        // (the starts held up by 20 ms each: every group started first has finished by the
        // time the next starts — the old loop then started its successors a second time)
        SPAWN_PAUSE_US.store(20_000, std::sync::atomic::Ordering::Relaxed);
        let r = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            pool.install(|| {
                for _ in 0..3 {
                    e.run(&p, 1601);
                }
            })
        }));
        SPAWN_PAUSE_US.store(0, std::sync::atomic::Ordering::Relaxed);
        assert!(r.is_ok(), "a group was started twice");
    }

    /// (v0.8.124) Edits while the patch runs, as a user clicking around a
    /// patch of many cosine palettes: random cables (signal and modulation,
    /// loops of every length), modules added, duplicated, removed, raised
    /// (a click: the canvas's stacking order is the instances' order),
    /// bypassed, their sync protection, parameters and the modulation rate,
    /// converters into other standards; a frame after each edit. No panic.
    /// `FUZZ_EDITS` sets the edits (default 60), `FUZZ_SEED` the seed; with
    /// `RAYON_NUM_THREADS=16` it found the double start (seed 101, edit 12).
    #[test]
    fn edits_while_running_never_panic() {
        let env = |k: &str, d: u64| std::env::var(k).ok().and_then(|v| v.parse().ok()).unwrap_or(d);
        let (edits, mut rng) = (env("FUZZ_EDITS", 60), env("FUZZ_SEED", 0x9e37_79b9_7f4a_7c15) | 1);
        let mut rnd = move |n: usize| -> usize {
            rng ^= rng << 13;
            rng ^= rng >> 7;
            rng ^= rng << 17;
            (rng % n.max(1) as u64) as usize
        };
        let std = Standard::new(crate::standard::System::NtscM);
        let mut p = crate::patch::default_patch(&std);
        for _ in 0..6 {
            p.add("cospal", [0.0, 0.0], &std);
        }
        let kinds = ["cospal", "cospal", "cospal", "cospal", "lfo", "osc", "hsv2rgb", "rgb2hsv", "mixer", "blend", "rgb_levels", "delay", "blur", "tv", "eq", "keyer_rgb"];
        let mut e = Engine::new(&std);
        let mut log: Vec<String> = Vec::new();
        let shape = |kind: &str, std: &Standard| {
            let m = super::modules::make(kind, std).unwrap();
            (m.desc().ins.len(), m.desc().outs.len(), m.params().0.len())
        };
        for it in 0..edits {
            let ids: Vec<u32> = p.nodes.iter().map(|n| n.id).collect();
            let pick = |r: usize| ids.get(r).copied();
            let op = rnd(14);
            let mut what = format!("{it}: op {op}");
            match op {
                0..=3 => {
                    let (Some(a), Some(b)) = (pick(rnd(ids.len())), pick(rnd(ids.len()))) else { continue };
                    let (ka, kb) = (p.node(a).unwrap().kind.clone(), p.node(b).unwrap().kind.clone());
                    let ((_, no, _), (ni, _, np)) = (shape(&ka, &std), shape(&kb, &std));
                    if no == 0 {
                        continue;
                    }
                    let from = (a, rnd(no) as u16);
                    let to = if op == 3 && np > 0 {
                        let k = rnd(np);
                        p.node_mut(b).unwrap().depth[k] = rnd(200) as f32 / 100.0 - 1.0;
                        Jack::Param(k as u16)
                    } else if ni > 0 {
                        Jack::In(rnd(ni) as u16)
                    } else {
                        continue;
                    };
                    let ok = p.connect(from, (b, to));
                    what += &format!(" connect {ka}#{a}:{} -> {kb}#{b}:{to:?} ({ok})", from.1);
                }
                4 | 5 => {
                    if p.cables.is_empty() {
                        continue;
                    }
                    let c = p.cables.remove(rnd(p.cables.len()));
                    what += &format!(" disconnect {:?} -> {:?}", c.from, c.to);
                }
                6 => {
                    let k = kinds[rnd(kinds.len())];
                    let id = p.add(k, [0.0, 0.0], &std);
                    what += &format!(" add {k} {id:?}");
                }
                7 => {
                    let Some(a) = pick(rnd(ids.len())) else { continue };
                    let id = p.duplicate(a);
                    what += &format!(" duplicate {a} -> {id:?}");
                }
                8 => {
                    let Some(a) = pick(rnd(ids.len())) else { continue };
                    p.remove(a);
                    what += &format!(" remove {a}");
                }
                9 | 10 => {
                    // (a click raises the module: last in the stacking order)
                    if p.nodes.is_empty() {
                        continue;
                    }
                    let n = p.nodes.remove(rnd(p.nodes.len()));
                    what += &format!(" raise {}", n.id);
                    p.nodes.push(n);
                }
                11 => {
                    let Some(a) = pick(rnd(ids.len())) else { continue };
                    let n = p.node_mut(a).unwrap();
                    match rnd(3) {
                        0 => n.bypass = !n.bypass,
                        1 => n.sync = rnd(crate::patch::SYNC_MODES.len()) as u8,
                        _ => p.mod_rate = rnd(crate::patch::MOD_RATES.len()) as u8,
                    }
                    what += &format!(" toggles on {a}");
                }
                12 => {
                    let Some(a) = pick(rnd(ids.len())) else { continue };
                    let n = p.node_mut(a).unwrap();
                    if n.params.0.is_empty() {
                        continue;
                    }
                    let k = rnd(n.params.0.len());
                    let (lo, hi, _) = crate::patch::param_range(&n.params.0[k]);
                    let v = lo + (hi - lo) * rnd(1001) as f32 / 1000.0;
                    let key = n.params.0[k].key;
                    n.params.set(key, v);
                    what += &format!(" param {a}.{key} = {v}");
                }
                _ => {
                    // (a converter into another standard: the modules after it run in it)
                    let id = p.add("convert", [0.0, 0.0], &std);
                    if let Some(n) = id.and_then(|id| p.node_mut(id)) {
                        let k = rnd(crate::standard::System::ALL.len());
                        let key = n.params.0[0].key;
                        n.params.set(key, k as f32);
                    }
                    what += &format!(" add convert {id:?}");
                }
            }
            log.push(what);
            let r = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| e.run(&p, 1601)));
            if r.is_err() {
                let tail = log.iter().rev().take(25).rev().cloned().collect::<Vec<_>>().join("\n");
                panic!("the engine panicked after edit {it}; the last edits:\n{tail}");
            }
        }
    }
}
