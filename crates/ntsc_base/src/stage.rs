//! Stage framework (signal-chain modules and picture-domain modules).
//!
//! ## Two kinds of module
//! * [`Stage`] — works on **signals**: sampled voltages at `std.fs` (cables,
//!   VCR, RF link, TBC, switcher, ...). This is also where the future analog
//!   circuit simulator plugs in (a netlist solved per sample is just a Stage).
//! * [`ImageStage`] — works on **pictures** before they are encoded (camera
//!   tube, telecine). One call per *field* image.
//!
//! ## Signals = named wires
//! A [`Block`] carries one frame of time for every wire in use:
//! * `video` — the main wire, normally composite video (V into 75 Ω).
//! * `wires` — extra named wires, e.g. `"y"`/`"c"` (S-Video),
//!   `"y_comp"`/`"pb"`/`"pr"` (component), `"r"`/`"g"`/`"b"` (RGB),
//!   `"b_video"` (second source for switchers/keyers). See [`wire`].
//! * `audio` / `audio_r` — programme audio, left/right (mono: both equal),
//!   at [`AUDIO_RATE`], same time span.
//!
//! Every stage declares its input **ports** by wire name
//! ([`Stage::inputs`]). In the patch (`patch/wrap.rs`) each declared input
//! becomes a jack whose cable fills the wire of that name; only `video`
//! comes out (the module's one Video out). Keep stages free of assumptions
//! about what is before/after them; talk only through ports.
//!
//! ## Signal contract
//! * Frame aligned: `video[l*spl + k]` is line `l+1`, sample `k`, 0H of every
//!   line at `k = std.lead`. Stages may delay/warp time (receivers resync
//!   from the waveform) but must keep block lengths unchanged and keep their
//!   own history across blocks (signals are continuous streams).
//! * Parameters are plain f32 values described by [`Param`], so the UI,
//!   presets and modulation drive any module generically.

use crate::standard::Standard;

pub const AUDIO_RATE: f64 = 48_000.0;

/// Well-known wire names (port names). Free-form names are allowed too.
pub mod wire {
    pub const VIDEO: &str = "video";
    pub const Y: &str = "y";
    pub const C: &str = "c";
    pub const Y_COMP: &str = "y_comp";
    pub const PB: &str = "pb";
    pub const PR: &str = "pr";
    pub const R: &str = "r";
    pub const G: &str = "g";
    pub const B: &str = "b";
    /// Second programme source (composite) for switchers / keyers.
    pub const B_VIDEO: &str = "b_video";
    /// The programme already on the tape a VCR records over (incomplete
    /// erase).
    pub const OLD_VIDEO: &str = "old_video";
    pub const AUDIO: &str = "audio";
    /// (v0.8.131) A reference video (black burst, or any video with sync) a device locks its
    /// output timing to (the TBC's genlock input).
    pub const REF: &str = "ref";
    /// (v0.8.131) A VCR's external sync input: its playback servo locks to it (the TBC's
    /// advanced sync).
    pub const EXT_SYNC: &str = "ext_sync";
    /// (v0.8.131) The TBC's advanced sync output: black burst some lines ahead of its own
    /// output, for the VCR feeding it.
    pub const ADV_SYNC: &str = "adv_sync";
    /// (v0.8.131) A VCR's RF dropout pulse (1 V while its RF envelope is lost, aligned with
    /// its video output), taken by the TBC's dropout compensator.
    pub const DROPOUT: &str = "dropout";
    /// Interface wires that only exist on S-Video / component / RGB links.
    pub const INTERFACE: [&str; 8] = [Y, C, Y_COMP, PB, PR, R, G, B];
}

pub struct Block {
    /// Main wire (composite video).
    pub video: Vec<f32>,
    /// Extra named wires, same length as `video`.
    pub wires: Vec<(&'static str, Vec<f32>)>,
    /// Programme audio, left (or mono).
    pub audio: Vec<f32>,
    /// Programme audio, right (equal to `audio` for mono sources).
    pub audio_r: Vec<f32>,
    /// A second programme's audio (L, R) where a stage takes one (the VCR's
    /// old recording); None otherwise.
    pub audio2: Option<(Vec<f32>, Vec<f32>)>,
    /// At a receiver: no cable on the composite jack (`video` is then 0 V,
    /// only there to give the block its length).
    pub video_open: bool,
}

impl Block {
    pub fn new() -> Self {
        Block { video: Vec::new(), wires: Vec::new(), audio: Vec::new(), audio_r: Vec::new(), audio2: None, video_open: false }
    }
    pub fn wire(&self, name: &str) -> Option<&[f32]> {
        if name == wire::VIDEO {
            return Some(&self.video);
        }
        self.wires.iter().find(|w| w.0 == name).map(|w| w.1.as_slice())
    }
    /// Create or replace a wire.
    pub fn set_wire(&mut self, name: &'static str, data: Vec<f32>) {
        match self.wires.iter_mut().find(|w| w.0 == name) {
            Some(w) => w.1 = data,
            None => self.wires.push((name, data)),
        }
    }
    /// Drop S-Video / component / RGB wires (after a composite-only device).
    pub fn drop_interface_wires(&mut self) {
        self.wires.retain(|w| !wire::INTERFACE.contains(&w.0));
    }
}

impl Default for Block {
    fn default() -> Self {
        Self::new()
    }
}

pub struct Ctx<'a> {
    pub std: &'a Standard,
    /// Frame counter since the stream started.
    pub frame: u64,
    /// Absolute sample index of `video[0]`.
    pub abs_start: u64,
}

/// One picture field before encoding: gamma-encoded R'G'B' in 0..1
/// (interleaved, `w*h*3`), full frame raster (the encoder takes the rows of
/// the field it is encoding from this image).
pub struct FieldImage {
    pub w: usize,
    pub h: usize,
    pub rgb: Vec<f32>,
    /// Where the source picture (e.g. the film frame) lies in the raster:
    /// [x0, y0, x1, y1) in pixels. Outside it are letterbox / pillarbox bars
    /// added by the transfer (framing), which film-domain effects must not
    /// touch. Whole raster when the picture fills it.
    pub pic: [usize; 4],
}

impl Clone for FieldImage {
    fn clone(&self) -> Self {
        FieldImage { w: self.w, h: self.h, rgb: self.rgb.clone(), pic: self.pic }
    }
    /// Into the existing buffer (no new allocation when it is big enough).
    fn clone_from(&mut self, o: &Self) {
        self.w = o.w;
        self.h = o.h;
        self.pic = o.pic;
        self.rgb.clone_from(&o.rgb);
    }
}

impl FieldImage {
    pub fn from_rgb8(w: usize, h: usize, rgb: &[u8]) -> Self {
        FieldImage { w, h, rgb: rgb.iter().map(|&v| v as f32 * (1.0 / 255.0)).collect(), pic: [0, 0, w, h] }
    }

    /// Black image (picture area = whole raster).
    pub fn black(w: usize, h: usize) -> Self {
        FieldImage { w, h, rgb: vec![0.0; w * h * 3], pic: [0, 0, w, h] }
    }
}

pub struct ImageCtx<'a> {
    pub std: &'a Standard,
    /// Field counter since the stream started (two per frame).
    pub field: u64,
    /// Which field of the frame this is (0 = first in time, 1 = second).
    pub parity: usize,
    /// True when this field shows a new moment of the source (false when the
    /// source repeats, e.g. frame mode 2nd field or 3:2 pulldown repeats).
    pub new_picture: bool,
}

/// Picture-domain module (camera, telecine...). Called once per field.
pub trait ImageStage: Send {
    fn params(&self) -> &ParamSet;
    fn params_mut(&mut self) -> &mut ParamSet;
    fn reset(&mut self, std: &Standard);
    fn process(&mut self, ctx: &ImageCtx, img: &mut FieldImage);
    /// Noise salt of this instance (see `Stage::set_salt`).
    fn set_salt(&mut self, _salt: u64) {}
}

#[derive(Clone, Debug, PartialEq)]
pub enum ParamKind {
    Float { min: f32, max: f32, log: bool, unit: &'static str },
    Int { min: i32, max: i32 },
    Bool,
    Choice(&'static [&'static str]),
}

#[derive(Clone, Debug)]
pub struct Param {
    pub key: &'static str,
    pub label: &'static str,
    pub group: &'static str,
    pub kind: ParamKind,
    pub value: f32,
    pub default: f32,
}

impl Param {
    pub fn float(key: &'static str, label: &'static str, min: f32, max: f32, default: f32, unit: &'static str) -> Self {
        Param { key, label, group: "", kind: ParamKind::Float { min, max, log: false, unit }, value: default, default }
    }
    pub fn log(key: &'static str, label: &'static str, min: f32, max: f32, default: f32, unit: &'static str) -> Self {
        Param { key, label, group: "", kind: ParamKind::Float { min, max, log: true, unit }, value: default, default }
    }
    pub fn int(key: &'static str, label: &'static str, min: i32, max: i32, default: i32) -> Self {
        Param { key, label, group: "", kind: ParamKind::Int { min, max }, value: default as f32, default: default as f32 }
    }
    pub fn toggle(key: &'static str, label: &'static str, default: bool) -> Self {
        let v = if default { 1.0 } else { 0.0 };
        Param { key, label, group: "", kind: ParamKind::Bool, value: v, default: v }
    }
    pub fn choice(key: &'static str, label: &'static str, options: &'static [&'static str], default: usize) -> Self {
        Param { key, label, group: "", kind: ParamKind::Choice(options), value: default as f32, default: default as f32 }
    }
    /// Builder: put the parameter in a UI sub-group.
    pub fn in_group(mut self, g: &'static str) -> Self {
        self.group = g;
        self
    }
    /// `v` limited to the parameter's range (its slider's travel; whole
    /// numbers for counts, toggles and choices); a non-finite value keeps
    /// the present one. Every value from outside — presets, `--set`,
    /// modulation — goes through this: a module only ever sees values its
    /// UI could set (before v0.8.98 a preset's `peak_freq` 0 crashed the
    /// receiver; contrast −5, killer_delay 1e9, yc 99… ran).
    pub fn clamp_value(&self, v: f32) -> f32 {
        if !v.is_finite() {
            return self.value;
        }
        match self.kind {
            ParamKind::Float { min, max, .. } => v.clamp(min.min(max), max.max(min)),
            ParamKind::Int { min, max } => v.round().clamp(min as f32, max as f32),
            ParamKind::Bool => if v >= 0.5 { 1.0 } else { 0.0 },
            ParamKind::Choice(o) => v.round().clamp(0.0, o.len().saturating_sub(1) as f32),
        }
    }
}

/// Ordered parameter list with lookup by key.
#[derive(Clone, Debug, Default)]
pub struct ParamSet(pub Vec<Param>);

impl ParamSet {
    pub fn new(v: Vec<Param>) -> Self {
        ParamSet(v)
    }
    #[inline]
    pub fn get(&self, key: &str) -> f32 {
        self.0.iter().find(|p| p.key == key).map(|p| p.value).unwrap_or_else(|| panic!("unknown param {key}"))
    }
    #[inline]
    pub fn on(&self, key: &str) -> bool {
        self.get(key) >= 0.5
    }
    #[inline]
    pub fn idx(&self, key: &str) -> usize {
        self.get(key).round().max(0.0) as usize
    }
    pub fn set(&mut self, key: &str, v: f32) {
        if let Some(p) = self.0.iter_mut().find(|p| p.key == key) {
            p.value = p.clamp_value(v);
        }
    }
    /// Copy values for matching keys from another set (limited to this
    /// set's ranges).
    pub fn copy_values(&mut self, other: &ParamSet) {
        for (i, p) in self.0.iter_mut().enumerate() {
            // (v0.8.157) the same index first (two sets of one module list their parameters
            // in the same order: no search, called for every node every frame), else the
            // search by key as before. The same parameter either way: a set's keys are
            // unique (`get` / `set` find by key too).
            let o = match other.0.get(i) {
                Some(o) if o.key == p.key => Some(o),
                _ => other.0.iter().find(|o| o.key == p.key),
            };
            if let Some(o) = o {
                p.value = p.clamp_value(o.value);
            }
        }
    }
    pub fn reset(&mut self) {
        for p in &mut self.0 {
            p.value = p.default;
        }
    }
}

pub trait Stage: Send {
    /// Input ports (wire names). Default: the main video wire.
    fn inputs(&self) -> &'static [&'static str] {
        &[wire::VIDEO]
    }
    fn params(&self) -> &ParamSet;
    fn params_mut(&mut self) -> &mut ParamSet;
    /// Called when the standard changes (or on reset). Clear history, rebuild filters.
    fn reset(&mut self, std: &Standard);
    fn process(&mut self, ctx: &Ctx, block: &mut Block);
    /// Constant processing delay of the stage's outputs, in samples (filter
    /// group delays, fixed look-ahead latencies, ...). The patch's device
    /// module pads the output up to a whole number of lines, so H sync stays
    /// at `std.lead` in the line grid and downstream modules (keyed AGC,
    /// clamps, gates, TBC, genlock) see a correctly timed signal. A stage
    /// that already pads itself to whole lines returns 0 (or a multiple of
    /// `spl`). **Line alignment contract:** output H sync at `lead` + k·spl.
    fn latency(&self) -> usize {
        0
    }
    /// Noise salt of this instance (0 = the first device of its kind in a
    /// patch: the reference noise). Another value re-seeds every random
    /// source of the device, so two identical devices do not make the same
    /// noise (it would add up coherently when mixed). See `dsp::salted`.
    fn set_salt(&mut self, _salt: u64) {}
    /// (v0.8.120) Live values for the module's face (the patch editor's `Viz::Values`), taken
    /// after each block; None: nothing new. Their layout is the stage's own.
    fn readout(&mut self) -> Option<Vec<f32>> {
        None
    }
    /// (v0.8.121) Output wires (the main video first): a stage with S-Video / component / RGB
    /// outputs lists them (`wire::INTERFACE` names) and leaves them in the block.
    fn outputs(&self) -> &'static [&'static str] {
        &[wire::VIDEO]
    }
    /// (v0.8.121) Which of `outputs` something takes (set before each block): a stage can skip
    /// the work for the others.
    fn set_outputs_used(&mut self, _used: &[bool]) {}
    /// (v0.8.136) Whether anything takes the stage's sound this block (its audio jacks, the TV
    /// sound downstream): a stage whose receiver's sound costs real time can skip it (the RF
    /// link: its transmitter still modulates the programme's sound, which the picture shows).
    fn set_sound_wanted(&mut self, _wanted: bool) {}
    /// (v0.8.135) Per-sample processing, for a feedback loop that runs in 1-sample steps (the
    /// coax cable: a physical patch cable, or the module, inside the loop): `tick_begin` before
    /// a frame of `len` samples (false: the stage has none, it runs on whole frames only),
    /// `tick(t, x)` for t = 0, 1, … in order, `tick_end` after the last. The same arithmetic
    /// as `process`, bit for bit.
    fn tick_begin(&mut self, _ctx: &Ctx, _len: usize) -> bool {
        false
    }
    fn tick(&mut self, _t: usize, x: f32) -> f32 {
        x
    }
    fn tick_end(&mut self) {}
}
