//! Patch bay: free routing between modules.
//!
//! ## Everything is a signal
//! A patch cable carries exactly one thing: a stream of voltage samples at
//! the standard's sample rate (`std.fs`: 910 samples per line in 525, 1136
//! in 625, ≈4×fsc), locked to the TV raster
//! (sample `i` of a frame block is line `i / spl`, position `i % spl`; 0H at
//! `std.lead`). Composite video, Y, C, R, G, B, an oscillator, an LFO, a
//! ramp — all the same type, all patchable anywhere, like an analog modular
//! (LZX style) — no data types, no conversions.
//!
//! Level conventions (only conventions, nothing enforces them):
//! * synth signals: 0 V = black / minimum, 1 V = white / full scale
//!   (bipolar modulators −1…+1);
//! * composite / interface wires: real volts into 75 Ω (blanking 0 V,
//!   white ≈ 0.7 V, sync −0.3 V), as made by the Encoder module and the
//!   analog device modules.
//!
//! ## Modules
//! A module ([`Module`]) has signal inputs, signal outputs and parameters.
//! **Every parameter also has a modulation jack**: a cable patched into it
//! moves the parameter around its knob position, scaled by the jack's depth
//! (attenuverter, −1…+1 of the parameter's full range per volt; exponential
//! for logarithmic parameters, e.g. frequency = exponential FM).
//!
//! ## Timing
//! The engine processes one frame per call. Feedback loops (a cable from a
//! module's output back to an earlier input) are allowed: a loop of
//! zero-latency synth modules is evaluated sample by sample with the
//! smallest delay a sampled system can have, one sample (≈70 ns in 525,
//! ≈56 ns in 625); a loop
//! through a frame-based device (VCR, RF link, Source, TV…) closes after one
//! frame. Use the Delay module for longer, deliberate delays.

pub mod band;
pub mod engine;
pub mod modules;
pub mod raster;
pub mod wrap;

use crate::stage::{ParamKind, ParamSet};
use crate::standard::Standard;
pub use raster::Raster;

/// Module families (browser menus, title colours).
#[derive(Clone, Copy, PartialEq, Eq, Debug, Hash)]
pub enum Category {
    /// Sources, encoder, decoder, TV output, sync tools.
    Io,
    /// Oscillators, ramps, noise, shapes, constants.
    Generator,
    /// Colour: colorizer, HSV, RGB levels.
    Color,
    /// Mixers, blend, VCA, keyers.
    Mix,
    /// Per-sample processors: shaper, filter, sample & hold, delay.
    Process,
    /// Frame-store processors: transform, mirror, scroll, displace.
    Spatial,
    /// Across frames: delay, stop motion, motion blur.
    Time,
    /// Digital picture effects: blur, mosaic, JPEG, datamosh.
    Digital,
    /// Text and ASCII art.
    Text,
    /// Physically modelled analog devices (the signal-chain modules).
    Device,
    /// Picture devices (camera tube, telecine) working on R, G, B.
    Picture,
    /// Visualisers: oscilloscope, waterfall (show the signal on the face).
    Visual,
    /// Analog motion graphics: scan-processor (Rutt/Etra, Scanimate)
    /// effects, phosphor afterglow, luma processors, video feedback,
    /// pattern wipes, oscilloscope / pattern generators.
    Motion,
    /// (v0.8.139) New modules the owner has not placed yet (owner: "put all
    /// these modules under a section called "New, unclassified" and I will
    /// then decide which ones we keep later").
    New,
}

impl Category {
    pub const ALL: [Category; 14] = [
        Category::Io,
        Category::Generator,
        Category::Color,
        Category::Mix,
        Category::Process,
        Category::Spatial,
        Category::Time,
        Category::Digital,
        Category::Text,
        Category::Picture,
        Category::Device,
        Category::Visual,
        Category::Motion,
        Category::New,
    ];
    pub fn label(self) -> &'static str {
        match self {
            Category::Io => "I/O",
            Category::Generator => "Generators",
            Category::Color => "Colour",
            Category::Mix => "Mixers",
            Category::Process => "Processors",
            Category::Spatial => "Spatial",
            Category::Time => "Time",
            Category::Digital => "Digital FX",
            Category::Text => "Text",
            Category::Device => "Analog devices",
            Category::Picture => "Picture devices",
            Category::Visual => "Visualisers",
            Category::Motion => "Analog motion graphics",
            Category::New => "New, unclassified",
        }
    }
    /// Title bar colour (r, g, b).
    pub fn color(self) -> [u8; 3] {
        match self {
            Category::Io => [40, 110, 200],
            Category::Generator => [70, 170, 160],
            Category::Color => [190, 120, 50],
            Category::Mix => [120, 90, 190],
            Category::Process => [80, 150, 80],
            Category::Spatial => [180, 70, 120],
            Category::Time => [60, 140, 90],
            Category::Digital => [200, 80, 200],
            Category::Text => [210, 180, 60],
            Category::Device => [150, 110, 60],
            Category::Picture => [140, 140, 60],
            Category::Visual => [40, 150, 170],
            Category::Motion => [230, 110, 70],
            Category::New => [150, 150, 150],
        }
    }
}

/// What a port carries.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum PortKind {
    /// A real voltage stream at the standard's sample rate (every cable
    /// before v0.9: video, sound, control).
    Signal,
    /// A radio band: complex baseband at R × the standard's rate with its
    /// centre frequency (`band::BandFrame`, absolute power: |x|² in mW).
    /// Only joins Band ports; never a modulation source.
    Band,
}

/// A signal port.
#[derive(Clone, Copy, Debug)]
pub struct Port {
    pub key: &'static str,
    pub label: &'static str,
    pub kind: PortKind,
}

/// Bypass: the input an output passes through — the input with the same
/// port key (an Encoder's R / G / B outs carry its R / G / B ins), else
/// none (the engine then uses the main input, or silence).
pub fn bypass_in(d: &Desc, o: usize) -> Option<usize> {
    let key = d.outs.get(o)?.key;
    d.ins.iter().position(|p| p.key == key)
}

pub const fn port(key: &'static str, label: &'static str) -> Port {
    Port { key, label, kind: PortKind::Signal }
}

/// A radio-band port (`PortKind::Band`).
pub const fn band_port(key: &'static str, label: &'static str) -> Port {
    Port { key, label, kind: PortKind::Band }
}

/// Whether a cable from output `from` of a module of kind `a` may end at
/// `to` of a module of kind `b`: band outputs only into band inputs,
/// signal outputs into signal inputs and modulation jacks. Unknown kinds or
/// ports: true (the other checks drop them).
pub fn kinds_match(a: &str, from: u16, b: &str, to: Jack) -> bool {
    let (Some(pa), Some(pb)) = (modules::port_kinds(a), modules::port_kinds(b)) else { return true };
    let Some(&ko) = pa.1.get(from as usize) else { return true };
    match to {
        Jack::In(i) => pb.0.get(i as usize).is_none_or(|&ki| ki == ko),
        Jack::Param(_) => ko == PortKind::Signal,
    }
}

/// Static description of a module type.
#[derive(Clone, Debug)]
pub struct Desc {
    pub id: &'static str,
    pub name: &'static str,
    pub cat: Category,
    pub help: &'static str,
    pub ins: Vec<Port>,
    pub outs: Vec<Port>,
    /// The input that carries "the" signal being processed: with the node's
    /// sync protection on, the output is this input wherever it is
    /// protected (sync pulses / blanking).
    pub main_in: Option<usize>,
    /// The module only works on whole frames (loops through it close after
    /// one frame).
    pub frame_only: bool,
    /// The module reads its parameter modulation jacks per sample (`Io::pv`
    /// / `Tick::p`). False for whole-frame modules that take their knobs
    /// once per frame (Source, Encoder, Decoder, TV, analog and picture
    /// devices): their knobs have jacks too, and the engine sets each
    /// modulated knob once per frame from the modulator's mean over it.
    pub modulatable: bool,
    /// Input 0 takes the source signal in its own standard (a standards
    /// converter): the engine hands the module the source's recent frames
    /// (`Io::native`) instead of resampling the signal into this module's
    /// standard.
    pub native_in: bool,
    /// The input whose programme audio rides along with this module's
    /// outputs (None = `main_in`). The Encoder has no main input (it makes
    /// the composite) but carries the sound of its R input's source, so the
    /// programme reaches an RF transmitter / VCR after it.
    pub audio_in: Option<usize>,
    /// A second input whose programme audio the module reads as well
    /// (`Io::audio2`; same standard only): the VCR's old recording.
    pub audio_in2: Option<usize>,
    /// A visualiser: the patch bay draws its picture (`Module::take_viz`)
    /// on the module face.
    pub viz: bool,
}

/// Add visualiser output for node `id` to `map`: waterfall rows
/// accumulate (at most 4096 kept), the rest replaces.
pub fn merge_viz(map: &mut std::collections::HashMap<u32, Viz>, id: u32, z: Viz) {
    if let (Some(Viz::Waterfall { rows, .. }), Viz::Waterfall { rows: new, rate, f_lo, f_hi, db, grad, dir }) = (map.get_mut(&id), &z) {
        let mut all = std::mem::take(rows);
        all.extend(new.iter().cloned());
        if all.len() > 4096 {
            let k = all.len() - 4096;
            all.drain(..k);
        }
        map.insert(id, Viz::Waterfall { rows: all, rate: *rate, f_lo: *f_lo, f_hi: *f_hi, db: *db, grad: *grad, dir: *dir });
        return;
    }
    if let (Some(Viz::Sdr { rows, covs, .. }), Viz::Sdr { rows: new, rate, span_mhz, start_mhz, db, grad, spec, rx_db, rx_st, covs: new_c, spec_cov }) = (map.get_mut(&id), &z) {
        let mut all = std::mem::take(rows);
        let mut allc = std::mem::take(covs);
        // (rows and their coverages stay paired)
        allc.resize(all.len(), [0.0, 1.0]);
        all.extend(new.iter().cloned());
        allc.extend(new_c.iter().copied());
        allc.resize(all.len(), [0.0, 1.0]);
        if all.len() > 256 {
            let k = all.len() - 256;
            all.drain(..k);
            allc.drain(..k);
        }
        map.insert(id, Viz::Sdr { rows: all, covs: allc, rate: *rate, span_mhz: *span_mhz, start_mhz: *start_mhz, db: *db, grad: *grad, spec: spec.clone(), spec_cov: *spec_cov, rx_db: *rx_db, rx_st: *rx_st });
        return;
    }
    // the RF field: a newer frame without a heatmap (P6: or overlays) keeps the one not yet shown
    if let (Some(Viz::Rf { map: m0, ov: o0, .. }), Viz::Rf { vals, map: m1, ov: o1 }) = (map.get(&id), &z) {
        let m = m1.clone().or_else(|| m0.clone());
        let o = o1.clone().or_else(|| o0.clone());
        map.insert(id, Viz::Rf { vals: vals.clone(), map: m, ov: o });
        return;
    }
    map.insert(id, z);
}

/// What a visualiser module shows (sent from the engine to the patch bay).
#[derive(Clone, Debug)]
pub enum Viz {
    /// Oscilloscope: raster lines from `first` (1-based, of `total`), `spl`
    /// samples each, drawn between `lo` and `hi` volts; `composite` = the
    /// graticule in IRE (`s525`) / mV (625) like the receiver's scope.
    Scope { data: Vec<f32>, spl: usize, first: usize, total: usize, lo: f32, hi: f32, s525: bool, composite: bool },
    /// Waterfall: new spectrum rows (levels 0…255, low → high frequency),
    /// produced at `rate` rows per second of signal; `f_lo`/`f_hi` (MHz)
    /// and the dB range label the axes; `grad` / `dir` the look.
    Waterfall { rows: Vec<Vec<u8>>, rate: f32, f_lo: f32, f_hi: f32, db: [f32; 2], grad: u8, dir: u8 },
    /// SDR: new waterfall rows (levels 0…255 across the band, low →
    /// high), produced at `rate` rows per second; the band is `span_mhz`
    /// wide from `start_mhz`; `spec` = the newest row (spectrum line);
    /// `rx_db` = the receivers' channel power (dBFS).
    /// `rx_st`: bit k = receiver k+1 decodes stereo (WFM pilot found).
    /// `covs`: the part of the band (fractions 0…1) each row covers (the
    /// whole band, or the visible span of a zoomed FFT); `spec_cov` the
    /// spectrum line's.
    Sdr { rows: Vec<Vec<u8>>, covs: Vec<[f32; 2]>, rate: f32, span_mhz: f32, start_mhz: f32, db: [f32; 2], grad: u8, spec: Vec<u8>, spec_cov: [f32; 2], rx_db: [f32; 3], rx_st: u8 },
    /// Graphical EQ analyzer: spectra (dB re a 1 V sine) at log-spaced
    /// frequencies from `f_lo` to `f_hi` (Hz); empty = not shown.
    Eq { inp: Vec<f32>, out: Vec<f32>, f_lo: f32, f_hi: f32 },
    /// Live values for a module face (what each value means is the
    /// module's: the envelope follower's meters / BPM, the corner pin's
    /// corners, the quad fader's position… — with modulation applied).
    Values(Vec<f32>),
    /// The RF field's face: its live values (as `Values`) and, when a new one is ready, the
    /// field heatmap (`rf::heatmap::RfImage`, shared; None = the face keeps the one it has).
    /// (P6) `ov`: the overlays of a new channel set (paths, |H(f)|, power-delay profile).
    Rf { vals: Vec<f32>, map: Option<std::sync::Arc<crate::rf::heatmap::RfImage>>, ov: Option<std::sync::Arc<crate::rf::worker::Overlay>> },
}

/// One frame of a signal in its own standard (for `Desc::native_in`).
#[derive(Clone)]
pub struct NativeFrame {
    /// Frame number in that standard's clock.
    pub frame: u64,
    /// Stream time of its first sample (s).
    pub t0: f64,
    pub system: crate::standard::System,
    pub data: Vec<f32>,
}

/// How a module's output treats the sync and blanking of its main input.
pub const SYNC_MODES: [&str; 3] = ["Affect everything", "Keep sync pulses", "Keep sync + blanking"];

/// One parameter's modulation for this call.
#[derive(Clone, Copy)]
pub struct PMod<'a> {
    pub sig: Option<&'a [f32]>,
    pub depth: f32,
}

/// A parameter value for this block, possibly modulated per sample.
#[derive(Clone, Copy)]
pub struct PV<'a> {
    pub base: f32,
    k: f32,
    sig: Option<&'a [f32]>,
    min: f32,
    max: f32,
    log: bool,
    /// Modulation rate (`Patch::mod_rate`): the modulating signal is read
    /// every `hold` samples of a line (1 = every sample; ≥ spl = once per
    /// line), and held in between. `ph` = position in its line of index 0.
    hold: u32,
    ph: u32,
    spl: u32,
}

/// Modulation rates (`Patch::mod_rate`): labels, and samples per update
/// (0 = once per line).
pub const MOD_RATES: [(&str, usize); 5] =
    [("Every sample (exact)", 1), ("Every 4 samples", 4), ("Every 16 samples", 16), ("Every 64 samples", 64), ("Once per line", 0)];

/// Samples per modulation update for a rate index and line length.
pub fn mod_hold(rate: u8, spl: usize) -> usize {
    match MOD_RATES.get(rate as usize).map_or(1, |r| r.1) {
        0 => spl,
        n => n.min(spl).max(1),
    }
}

/// (v0.8.157) `n` zeros, read-only, for an unpatched input: a slice of one shared frame of
/// zeros (the longest frame of all the standards, made once) instead of a new zeroed buffer
/// (1.9 MB) every frame (`Simple`'s block path, the picture devices). The same values as the
/// buffer it replaces (0.0); a longer request (none in the engine: a module runs at most a
/// frame) gets its own.
pub fn zeros(n: usize) -> std::borrow::Cow<'static, [f32]> {
    static Z: std::sync::OnceLock<Vec<f32>> = std::sync::OnceLock::new();
    let z = Z.get_or_init(|| vec![0.0; crate::standard::System::ALL.iter().map(|&s| Standard::new(s).samples_per_frame()).max().unwrap_or(0)]);
    match z.get(..n) {
        Some(s) => std::borrow::Cow::Borrowed(s),
        None => std::borrow::Cow::Owned(vec![0.0; n]),
    }
}

impl<'a> PV<'a> {
    pub fn constant(v: f32) -> Self {
        PV { base: v, k: 0.0, sig: None, min: f32::MIN, max: f32::MAX, log: false, hold: 1, ph: 0, spl: 1 }
    }
    /// Index of the sample whose modulation sample i uses: i itself, or the
    /// start of its hold group (groups start at the line start and every
    /// `hold` samples after; a group begun before this block uses index 0).
    #[inline(always)]
    pub fn held(&self, i: usize) -> usize {
        if self.hold <= 1 {
            i
        } else {
            let x = (self.ph as usize + i) % self.spl as usize;
            i.saturating_sub(x % self.hold as usize)
        }
    }
    /// True when the value is the same for every sample.
    #[inline]
    pub fn is_const(&self) -> bool {
        self.sig.is_none()
    }
    /// Value at sample i of the block.
    #[inline(always)]
    pub fn at(&self, i: usize) -> f32 {
        match self.sig {
            None => self.base,
            Some(s) => self.of(s[self.held(i)]),
        }
    }
    /// (v0.8.158) The modulated value for modulator value `m` (`at`'s formula).
    #[inline(always)]
    fn of(&self, m: f32) -> f32 {
        let v = if self.log { (self.base * (self.k * m).exp()).clamp(self.min, self.max) } else { (self.base + self.k * m).clamp(self.min, self.max) };
        // a NaN modulator (clamp passes NaN) leaves the knob's value
        if v.is_nan() { self.base } else { v }
    }
    /// (v0.8.158) A memo for `at_memo`: a modulator value's bits and the value they give (made
    /// for 0.0).
    #[inline]
    pub fn memo(&self) -> (u32, f32) {
        (0f32.to_bits(), self.of(0.0))
    }
    /// (v0.8.158) `at`, remembering the last modulator value and its result in `memo`: a
    /// logarithmic knob's `exp` is made again only when the modulator's bits change (a gate,
    /// a sample & hold, steps, logic hold a value for long stretches). The value depends on
    /// the modulator's bits alone (the rest of the formula is fixed for the block), so the
    /// remembered one is what `at` gives. A linear knob's formula is cheaper than the test: as
    /// `at`.
    #[inline(always)]
    pub fn at_memo(&self, i: usize, memo: &mut (u32, f32)) -> f32 {
        match self.sig {
            Some(s) if self.log => {
                let m = s[self.held(i)];
                if m.to_bits() != memo.0 {
                    *memo = (m.to_bits(), self.of(m));
                }
                memo.1
            }
            _ => self.at(i),
        }
    }
    /// The same value source restricted to samples [j0, j1) of the block
    /// (sample j0 becomes index 0).
    #[inline]
    pub fn sub(&self, j0: usize, j1: usize) -> PV<'a> {
        let ph = if self.spl > 0 { ((self.ph as usize + j0) % self.spl as usize) as u32 } else { 0 };
        PV { sig: self.sig.map(|s| &s[j0..j1]), ph, ..*self }
    }
    /// Integer / choice value at sample i (rounded).
    #[inline(always)]
    pub fn idx(&self, i: usize) -> usize {
        self.at(i).round().max(0.0) as usize
    }
    /// Boolean value at sample i.
    #[inline(always)]
    pub fn on(&self, i: usize) -> bool {
        self.at(i) >= 0.5
    }
}

/// Everything a module sees for one call.
pub struct Io<'a> {
    pub std: &'a Standard,
    pub r: &'a Raster,
    /// Absolute sample index of sample 0 of this call (house raster: the
    /// position in the frame is `abs % frame_len`).
    pub abs: u64,
    /// Frame counter.
    pub frame: u64,
    pub n: usize,
    pub ins: &'a [Option<&'a [f32]>],
    pub outs: Vec<&'a mut [f32]>,
    /// Per input (indexed like `ins`): the band at a Band input (None:
    /// unpatched, a signal port, or a band from another standard). Its
    /// `data` may be empty (silence).
    pub band_in: &'a [Option<&'a band::BandFrame>],
    /// Per output (indexed like `outs`): a patched Band output's frame to
    /// fill (whole frame: `n` · r samples, with its centre / rate); None for
    /// signal ports and unpatched band outputs.
    pub band_out: Vec<Option<&'a mut band::BandFrame>>,
    /// Per parameter (same order as the module's ParamSet).
    pub pm: &'a [PMod<'a>],
    /// Programme audio that rides with the main input (frame-only modules;
    /// modules that modulate it, e.g. an RF modulator or a VCR, may alter
    /// it, and their outputs then carry the altered audio).
    pub audio: &'a mut (Vec<f32>, Vec<f32>),
    /// The programme audio of input `Desc::audio_in2` (None: no such input,
    /// unpatched, or from another standard).
    pub audio2: Option<&'a (Vec<f32>, Vec<f32>)>,
    /// Per output: is a cable connected (modules may skip unused outputs).
    pub used: &'a [bool],
    /// `Desc::native_in` modules: recent frames of the signal at input 0, in
    /// its own standard (oldest first).
    pub native: Option<&'a [NativeFrame]>,
    /// Stream time of sample 0 of this call (s).
    pub t0: f64,
    /// Samples per modulation update (`mod_hold`; 1 = every sample).
    pub hold: usize,
}

impl<'a> Io<'a> {
    /// Parameter `i` of `ps` for this block (with its modulation).
    #[inline]
    pub fn pv(&self, ps: &ParamSet, i: usize) -> PV<'a> {
        let p = &ps.0[i];
        let m = self.pm.get(i).copied().unwrap_or(PMod { sig: None, depth: 0.0 });
        let (min, max, log) = param_range(p);
        let sig = if m.depth != 0.0 { m.sig } else { None };
        let k = if log { m.depth * (max / min.max(1e-30)).ln() } else { m.depth * (max - min) };
        let spl = self.r.spl;
        let hold = self.hold.clamp(1, spl);
        PV { base: p.value, k, sig, min, max, log, hold: hold as u32, ph: (self.pos0() % spl) as u32, spl: spl as u32 }
    }
    /// Input i, or None when unpatched.
    #[inline]
    pub fn input(&self, i: usize) -> Option<&'a [f32]> {
        self.ins.get(i).copied().flatten()
    }
    /// Band input i (None: unpatched or from another standard).
    #[inline]
    pub fn band(&self, i: usize) -> Option<&'a band::BandFrame> {
        self.band_in.get(i).copied().flatten()
    }
    /// Position in the frame (sample index 0..frame_len) of sample 0.
    #[inline]
    pub fn pos0(&self) -> usize {
        (self.abs % self.r.frame_len as u64) as usize
    }
}

/// A patch-bay module.
pub trait Module: Send {
    fn desc(&self) -> &Desc;
    fn params(&self) -> &ParamSet;
    fn params_mut(&mut self) -> &mut ParamSet;
    /// Standard changed / module created: clear state.
    fn reset(&mut self, std: &Standard);
    fn process(&mut self, io: &mut Io);
    /// `Desc::native_in` modules in another standard than their source: the
    /// engine hands them the source's recent frames while the source's
    /// standard runs (in parallel with it), so the heavy part of reading
    /// them (a converter's decoding) is not in series with it.
    fn prefeed(&mut self, _native: &[NativeFrame]) {}
    /// Non-signal node setting (e.g. a Source module's file path).
    fn set_data(&mut self, _data: &str) {}
    /// Engine services (sources, TV output) — see `engine`.
    fn as_any(&mut self) -> &mut dyn std::any::Any;
    /// Supports per-sample evaluation (`tick`), used for 1-sample feedback
    /// loops (much cheaper than 1-sample blocks).
    fn can_tick(&self) -> bool {
        false
    }
    /// Noise salt of this instance (0 = the first module of its kind in
    /// the patch; see `Stage::set_salt`). Modules with random sources
    /// re-seed them.
    fn set_salt(&mut self, _salt: u64) {}
    /// (v0.8.115) Is the sound this module carries on taken by anything (the TV's sound as
    /// received, its audio outputs, a device or listener downstream)? Set by the engine each
    /// frame for the modules that skip costly sound work otherwise (the cable plant).
    fn set_sound_wanted(&mut self, _w: bool) {}
    /// Visualisers: what to show (taken after each frame).
    fn take_viz(&mut self) -> Option<Viz> {
        None
    }
    /// Before a run of ticks (one frame).
    fn tick_begin(&mut self, _std: &Standard, _r: &Raster, _abs: u64, _frame: u64) {}
    /// One sample: read `t.ins` / `t.p`, write `t.outs`.
    fn tick(&mut self, _t: &mut Tick, _r: &Raster) {}
    /// (v0.8.135) After a run of ticks (the frame's last).
    fn tick_end(&mut self) {}
    /// (v0.8.123) For a module whose `tick` keeps nothing from one sample to
    /// the next (its outputs follow from the inputs, knobs and position
    /// alone; per-frame values set by `tick_begin` may be read): a copy that
    /// ticks as it does, taken after `tick_begin`. A 1-sample feedback loop
    /// made only of such modules runs in pieces on every core (see
    /// `engine::run_loop_1`). None for every other module.
    fn tick_fork(&self) -> Option<Box<dyn TickFork>> {
        None
    }
    /// (v0.8.139) Before a 1-sample loop's run (after `tick_begin`, before `tick_fork`): which
    /// knobs are modulated (bit i: parameter i). A knob that gives the module a state when it
    /// leaves 0 (Math's hysteresis) makes it stateful for the frame even at 0 on the face.
    fn tick_modded(&mut self, _modded: u64) {}
}

/// (v0.8.123) A copy of a module's stateless `tick` (see `Module::tick_fork`).
pub trait TickFork: Send {
    fn tick(&mut self, t: &mut Tick, r: &Raster);
}

pub const TICK_IN: usize = 16;
/// (v0.8.123) 48 (was 32): the graphic EQ (42 knobs) ticks too.
pub const TICK_P: usize = 48;
pub const TICK_OUT: usize = 16;

/// One sample for `Module::tick`.
#[derive(Clone, Copy)]
pub struct Tick {
    pub ins: [f32; TICK_IN],
    pub has_in: [bool; TICK_IN],
    /// Current parameter values (modulation applied).
    pub p: [f32; TICK_P],
    pub outs: [f32; TICK_OUT],
    pub abs: u64,
    /// Frame line (0-based) and sample in line.
    pub line: usize,
    pub x: usize,
    /// (v0.8.123) Bit i: parameter i is modulated (a cable in its jack and
    /// a depth): a module that works differently then (the EQ's modulated
    /// bands) can tell, as `PV::is_const` tells its block path.
    pub modded: u64,
}

impl Default for Tick {
    fn default() -> Self {
        Tick { ins: [0.0; TICK_IN], has_in: [false; TICK_IN], p: [0.0; TICK_P], outs: [0.0; TICK_OUT], abs: 0, line: 0, x: 0, modded: 0 }
    }
}

/// (min, max, logarithmic) of a parameter (modulation range).
pub fn param_range(p: &crate::stage::Param) -> (f32, f32, bool) {
    match &p.kind {
        ParamKind::Float { min, max, log, .. } => (*min, *max, *log),
        ParamKind::Int { min, max } => (*min as f32, *max as f32, false),
        ParamKind::Bool => (0.0, 1.0, false),
        ParamKind::Choice(o) => (0.0, (o.len().max(1) - 1) as f32, false),
    }
}

// ---------------------------------------------------------------------------
// Patch description (what the UI edits, what presets store)
// ---------------------------------------------------------------------------

/// Where a cable ends.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Hash)]
pub enum Jack {
    /// Signal input port.
    In(u16),
    /// Modulation jack of parameter i.
    Param(u16),
}

/// Optional physical model of a patch cable (off = ideal wire).
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct CablePhys {
    /// Coax type index (see `stages::cable` types).
    pub kind: u8,
    /// Length (m).
    pub length: f32,
}

#[derive(Clone, PartialEq, Debug)]
pub struct Cable {
    pub from: (u32, u16),
    pub to: (u32, Jack),
    pub phys: Option<CablePhys>,
}

#[derive(Clone, Debug)]
pub struct Node {
    pub id: u32,
    /// Module type id.
    pub kind: String,
    pub params: ParamSet,
    /// Canvas position (patch units).
    pub pos: [f32; 2],
    /// Modulation depth per parameter (−1…+1).
    pub depth: Vec<f32>,
    /// Parameters shown on the module face (the rest are in the inspector).
    pub pinned: Vec<bool>,
    /// Sync protection (index into `SYNC_MODES`).
    pub sync: u8,
    /// Bypass: each output carries the input with the same port key when
    /// that is patched, else the main input, else silence.
    pub bypass: bool,
    /// Non-signal data (file path for sources).
    pub data: String,
    /// User title (empty = module name).
    pub title: String,
}

#[derive(Clone, Debug, Default)]
pub struct Patch {
    pub nodes: Vec<Node>,
    pub cables: Vec<Cable>,
    pub next_id: u32,
    /// Modulation rate (index into `MOD_RATES`; 0 = every sample).
    pub mod_rate: u8,
    /// Video files of Sources loaded into RAM (`media::RAM_LOAD`); off by
    /// default: streamed from ffmpeg.
    pub ram_load: bool,
}

impl Patch {
    pub fn node(&self, id: u32) -> Option<&Node> {
        self.nodes.iter().find(|n| n.id == id)
    }
    pub fn node_mut(&mut self, id: u32) -> Option<&mut Node> {
        self.nodes.iter_mut().find(|n| n.id == id)
    }
    /// Every TV node, oldest first (node ids only grow): the first is the
    /// main screen, the others have their own windows. (Not the node list's
    /// order: that is the canvas's stacking order, changed by a click.)
    pub fn tv_ids(&self) -> Vec<u32> {
        let mut v: Vec<u32> = self.nodes.iter().filter(|n| n.kind == "tv").map(|n| n.id).collect();
        v.sort_unstable();
        v
    }

    /// Add a module of type `kind` at `pos`; returns its id.
    pub fn add(&mut self, kind: &str, pos: [f32; 2], std: &Standard) -> Option<u32> {
        let m = modules::make(kind, std)?;
        let id = self.next_id.max(1);
        self.next_id = id + 1;
        let ps = m.params().clone();
        let n = ps.0.len();
        let pinned = default_pins(m.desc(), &ps);
        self.nodes.push(Node {
            id,
            kind: kind.to_string(),
            params: ps,
            pos,
            depth: vec![0.0; n],
            pinned,
            sync: 0,
            bypass: false,
            data: String::new(),
            title: String::new(),
        });
        Some(id)
    }
    /// Remove a node and its cables.
    pub fn remove(&mut self, id: u32) {
        self.nodes.retain(|n| n.id != id);
        self.cables.retain(|c| c.from.0 != id && c.to.0 != id);
    }
    /// Connect (an input / modulation jack takes one cable: a new cable
    /// replaces the old one). Returns false for invalid ends (and for a
    /// band output into a signal jack or the reverse: `kinds_match`).
    pub fn connect(&mut self, from: (u32, u16), to: (u32, Jack)) -> bool {
        let (Some(a), Some(b)) = (self.node(from.0), self.node(to.0)) else { return false };
        if !kinds_match(&a.kind, from.1, &b.kind, to.1) {
            return false;
        }
        self.cables.retain(|c| c.to != to);
        self.cables.push(Cable { from, to, phys: None });
        true
    }
    /// Duplicate a node (same parameters, no cables), offset on the canvas.
    pub fn duplicate(&mut self, id: u32) -> Option<u32> {
        let mut n = self.node(id)?.clone();
        let nid = self.next_id.max(1);
        self.next_id = nid + 1;
        n.id = nid;
        n.pos = [n.pos[0] + 30.0, n.pos[1] + 30.0];
        self.nodes.push(n);
        Some(nid)
    }
    /// Make the node list consistent with the module types (parameter
    /// lists changed between versions, unknown modules dropped).
    pub fn sanitize(&mut self, std: &Standard) {
        let mut keep = Vec::new();
        for mut n in std::mem::take(&mut self.nodes) {
            let Some(m) = modules::make(&n.kind, std) else { continue };
            let mut ps = m.params().clone();
            ps.copy_values(&n.params);
            let len = ps.0.len();
            if n.params.0.len() != len || n.params.0.iter().zip(&ps.0).any(|(a, b)| a.key != b.key) {
                // re-map depth / pins by key
                let old = std::mem::replace(&mut n.params, ps.clone());
                let mut depth = vec![0.0; len];
                let mut pins = default_pins(m.desc(), &ps);
                for (i, p) in ps.0.iter().enumerate() {
                    if let Some(j) = old.0.iter().position(|o| o.key == p.key) {
                        depth[i] = n.depth.get(j).copied().unwrap_or(0.0);
                        pins[i] = n.pinned.get(j).copied().unwrap_or(pins[i]);
                    }
                }
                n.depth = depth;
                n.pinned = pins;
            }
            n.params = ps;
            // ((v0.8.143) a stepped knob saved between steps — the codec's bitrate before its
            // knob stopped at its bitrates — put on the step the coder took anyway)
            modules::snap_params(&n.kind, &mut n.params);
            n.depth.resize(len, 0.0);
            n.pinned.resize(len, false);
            self.next_id = self.next_id.max(n.id + 1);
            keep.push(n);
        }
        self.nodes = keep;
        let nodes = &self.nodes;
        self.cables.retain(|c| {
            let (Some(a), Some(b)) = (nodes.iter().find(|n| n.id == c.from.0), nodes.iter().find(|n| n.id == c.to.0)) else {
                return false;
            };
            let (Some(ma), Some(mb)) = (modules::make(&a.kind, std), modules::make(&b.kind, std)) else { return false };
            let Some(ko) = ma.desc().outs.get(c.from.1 as usize).map(|p| p.kind) else { return false };
            // (a band output only into a band input: no other cable can be
            // one, nor can a band be a modulation source)
            match c.to.1 {
                Jack::In(i) => mb.desc().ins.get(i as usize).is_some_and(|p| p.kind == ko),
                Jack::Param(i) => (i as usize) < b.params.0.len() && ko == PortKind::Signal,
            }
        });
        // a band cable has no coax model (it is not a voltage on a wire)
        for c in &mut self.cables {
            if c.phys.is_some() && self.nodes.iter().find(|n| n.id == c.from.0).is_some_and(|n| modules::port_kinds(&n.kind).is_some_and(|k| k.1.get(c.from.1 as usize) == Some(&PortKind::Band))) {
                c.phys = None;
            }
        }
    }
}

/// The SDR's settings always shown on its face (whatever a saved patch
/// pinned): band, display, the receivers' pairing, the stereo options;
/// (v0.8.136, owner: "add knobs there and in the space to the right of the existing 3 knobs
/// ... only knobs related to the signal field degradation ... all the knobs under the "Band"
/// section") the sixteen Band settings, after the first three knobs. The face's knobs follow
/// this order (`SDR_BAND_KEYS` from the fourth).
pub const SDR_FACE_KEYS: &[&str] = &[
    "start",
    "rx_pair_off",
    "rx3_pair_off",
    "noise",
    "imp_rate",
    "imp_db",
    "spurs",
    "spur_db",
    "dc_db",
    "iq_db",
    "mp_us",
    "mp_db",
    "mp_dop",
    "mp_flut",
    "mp_flut_hz",
    "fade",
    "fade_hz",
    "rf_gain",
    "adc_bits",
    "rate",
    "size",
    "fft",
    "rx_pair",
    "rx3_pair",
    "aout",
    "st_l",
    "st_r",
];
/// (v0.8.136) The SDR's Band settings (the degradation of the band it receives), on its face.
pub const SDR_BAND_KEYS: &[&str] = &[
    "noise",
    "imp_rate",
    "imp_db",
    "spurs",
    "spur_db",
    "dc_db",
    "iq_db",
    "mp_us",
    "mp_db",
    "mp_dop",
    "mp_flut",
    "mp_flut_hz",
    "fade",
    "fade_hz",
    "rf_gain",
    "adc_bits",
];

/// Parameters shown on the module face by default: all of a synth module's
/// (they are designed small); the first few for big device models.
pub fn default_pins(d: &Desc, ps: &ParamSet) -> Vec<bool> {
    // modules whose face shows their coefficients pin only the rest
    let face_keys: &[&str] = match d.id {
        "conv3" => &["width"],
        "cospal" => &["grad", "phase"],
        // the SDR: its everyday settings (always on its face)
        "sdr" => SDR_FACE_KEYS,
        // the RF field: its band and environment beside the map
        "rf_field" => &["start", "rate", "size", "env_noise", "hm", "hm_q"],
        // faces with their own controls: the everyday settings beside them
        "envf" => &["gain", "attack", "release", "thresh", "band", "tempo"],
        "cornerpin" => &["opacity", "soft", "mapping", "direction"],
        "quadfade" => &["x", "y", "glide", "speed", "law", "motion"],
        "shape3d" => &["rx", "ry", "rz", "size", "pos_x", "pos_y", "pos_z", "spin_y", "shape"],
        _ => &[],
    };
    // a TV's face stays bare (its receiver settings are in its window)
    if !face_keys.is_empty() || d.id == "tv" {
        return ps.0.iter().map(|p| face_keys.contains(&p.key)).collect();
    }
    // big modules show their first settings; the rest are in the inspector — (v0.8.132) but
    // the proc amp shows all of its nine (owner: "make sure all parameters of it are pinned by
    // default to the ui"): two rows of knobs and its regeneration line
    let n = match d.cat {
        _ if d.id == "procamp" => usize::MAX,
        Category::Device | Category::Picture | Category::Io => 4,
        Category::Text => 8,
        Category::Visual => 3,
        Category::Motion => 6,
        // the EQ's face is its curve: only where it acts is pinned
        _ if d.id == "eq" => 4,
        _ => usize::MAX,
    };
    ps.0.iter().enumerate().map(|(i, _)| i < n).collect()
}

/// The patch a new session opens with: Source -> Encoder -> TV (the classic
/// generator -> receiver path), plus room for modules in between.
pub fn default_patch(std: &Standard) -> Patch {
    let mut p = Patch { next_id: 1, ..Default::default() };
    let src = p.add("source", [40.0, 60.0], std).unwrap();
    let enc = p.add("encoder", [380.0, 60.0], std).unwrap();
    let tv = p.add("tv", [720.0, 60.0], std).unwrap();
    for i in 0..3 {
        p.connect((src, i), (enc, Jack::In(i)));
    }
    p.connect((enc, 0), (tv, Jack::In(0)));
    p
}

/// A linear patch like the old fixed chain: Source -> picture devices ->
/// Encoder -> devices -> TV. Returns the patch and the ids of
/// (source, pictures…, encoder, devices…, tv).
pub fn linear(std: &Standard, pictures: &[&str], devices: &[&str]) -> (Patch, Vec<Option<u32>>) {
    // `ids` has one entry per module asked for, in order (source,
    // pictures…, encoder, devices…, tv): None for an unknown kind, so the
    // entries after it still line up with their modules
    let mut p = Patch { next_id: 1, ..Default::default() };
    let mut ids = Vec::new();
    let mut x = 40.0;
    let mut add = |p: &mut Patch, k: &str, ids: &mut Vec<Option<u32>>| {
        let id = p.add(k, [x, 60.0], std);
        x += 330.0;
        ids.push(id);
        id
    };
    let mut prev = add(&mut p, "source", &mut ids).unwrap();
    for k in pictures {
        if let Some(id) = add(&mut p, k, &mut ids) {
            for i in 0..3 {
                p.connect((prev, i), (id, Jack::In(i)));
            }
            prev = id;
        }
    }
    let enc = add(&mut p, "encoder", &mut ids).unwrap();
    for i in 0..3 {
        p.connect((prev, i), (enc, Jack::In(i)));
    }
    let mut prev = enc;
    for k in devices {
        if let Some(id) = add(&mut p, k, &mut ids) {
            p.connect((prev, 0), (id, Jack::In(0)));
            prev = id;
        }
    }
    let tv = add(&mut p, "tv", &mut ids).unwrap();
    p.connect((prev, 0), (tv, Jack::In(0)));
    (p, ids)
}

/// A signal at the video sample rate as 48 kHz audio (`na` samples): each
/// audio sample is the mean of the video samples it spans (a box low-pass
/// against aliasing), then a ~10 Hz high-pass (`hp` = its state: input,
/// output) so a video signal's levels give no DC thump; clamped to ±1.
/// (Audio jacks of the TV and the audio-carrying devices.)
pub fn signal_to_audio(x: &[f32], na: usize, hp: &mut (f32, f32)) -> Vec<f32> {
    if na == 0 || x.is_empty() {
        return vec![0.0; na];
    }
    let step = x.len() as f64 / na as f64;
    let a = (-2.0 * std::f32::consts::PI * 10.0 / crate::stage::AUDIO_RATE as f32).exp();
    // segment means (in parallel; each summed in order)
    use rayon::prelude::*;
    let means: Vec<f32> = (0..na)
        .into_par_iter()
        .with_min_len(256)
        .map(|i| {
            let j0 = ((i as f64 * step) as usize).min(x.len() - 1);
            let j1 = (((i + 1) as f64 * step) as usize).clamp(j0 + 1, x.len());
            let seg = &x[j0..j1];
            seg.iter().map(|v| if v.is_finite() { *v as f64 } else { 0.0 }).sum::<f64>() as f32 / seg.len() as f32
        })
        .collect();
    let (mut xp, mut yp) = *hp;
    let out = means
        .into_iter()
        .map(|m| {
            let y = a * (yp + m - xp);
            xp = m;
            yp = y;
            y.clamp(-1.0, 1.0)
        })
        .collect();
    *hp = (xp, yp);
    out
}

/// `out[j] = map(x0 + (x1 − x0)·f)` for the audio position u = j·k of
/// every output sample (i = ⌊u⌋, f = u − i, x0 = a[i − 1] or `prev` for
/// i = 0, x1 = a[min(i, na − 1)]): runs of samples between two audio
/// samples share x0 / x1 (a branch-free inner loop), tasks of 16k samples
/// in parallel. Bit-identical to the per-sample formula.
pub fn lerp_audio(a: &[f32], prev: f32, out: &mut [f32], map: impl Fn(f32) -> f32 + Sync) {
    use rayon::prelude::*;
    let (na, n) = (a.len(), out.len());
    let k = na as f64 / n as f64;
    const T: usize = 16384;
    out.par_chunks_mut(T).enumerate().for_each(|(c, o)| {
        let j0 = c * T;
        let mut j = j0;
        let end = j0 + o.len();
        while j < end {
            let i = (j as f64 * k) as usize;
            // last sample of this run: (j · k) still floors to i
            let mut e = (((i + 1) as f64 / k).ceil() as usize).clamp(j + 1, end);
            while e > j + 1 && ((e - 1) as f64 * k) as usize > i {
                e -= 1;
            }
            while e < end && (e as f64 * k) as usize == i {
                e += 1;
            }
            let x0 = if i == 0 { prev } else { a[(i - 1).min(na - 1)] };
            let x1 = a[i.min(na - 1)];
            let d = x1 - x0;
            for (jj, v) in (j..e).zip(o[j - j0..e - j0].iter_mut()) {
                let u = jj as f64 * k;
                let f = (u - i as f64) as f32;
                *v = map(x0 + d * f);
            }
            j = e;
        }
    });
}

/// 48 kHz audio as a signal at the video sample rate (`out.len()` samples):
/// linear interpolation, running on from the previous frame's last sample
/// (`prev`, updated).
pub fn audio_to_signal(a: &[f32], prev: &mut f32, out: &mut [f32]) {
    let (na, n) = (a.len(), out.len());
    if na == 0 || n == 0 {
        out.fill(*prev);
        return;
    }
    lerp_audio(a, *prev, out, |v| v);
    *prev = a[na - 1];
}
