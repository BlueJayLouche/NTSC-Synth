//! The physically modelled devices of the signal chain (VCR, RF link,
//! cables, TBC…) and the picture devices (camera tube, telecine) as patch
//! modules.
//!
//! * Device modules run their `Stage` on whole frames of their input
//!   signal, including the line alignment (their latency is padded to whole lines, so H sync stays on
//!   the line grid). The programme audio riding with the main input is
//!   handed to them (an RF modulator transmits it, a VCR records it…).
//! * Picture devices take R, G, B sample planes, turn them into the two
//!   field images their models work on, and back.

use super::modules::desc;
use super::{port, Category, Desc, Io, Module, Port, Raster};
use crate::stage::{Block, Ctx, FieldImage, ImageCtx, ImageStage, ParamSet, Stage};
use crate::standard::{Scan, Standard};

/// Device modules (stage id, display name).
pub const DEVICES: &[(&str, &str)] = &[
    ("vcr", "VCR (record -> tape -> playback)"),
    ("laserdisc", "LaserDisc"),
    ("rf", "RF link (TX -> channel -> tuner)"),
    ("catv", "Cable TV plant (CATV)"),
    ("satellite", "Satellite FM link"),
    ("tbc", "Time-base corrector"),
    ("procamp", "Proc amp"),
    ("switcher", "Vision mixer / keyer"),
    ("basic", "Line: gain / noise / ghost"),
    ("coax", "Coax cable"),
    ("ac_coupling", "AC coupling / tilt"),
    ("hum", "Mains hum / ground loop"),
    ("group_delay", "Group delay"),
    ("nonlinear", "Amplifier nonlinearity"),
];

/// Picture devices (image stage id, display name).
pub const PICTURES: &[(&str, &str)] = &[("telecine", "Film telecine / film stock"), ("camera", "Camera (tube / CCD)")];

pub fn device_list() -> Vec<(&'static str, &'static str)> {
    DEVICES.to_vec()
}
pub fn picture_list() -> Vec<(&'static str, &'static str)> {
    PICTURES.to_vec()
}

pub fn make(kind: &str, std: &Standard) -> Option<Box<dyn Module>> {
    if let Some(&(id, _)) = DEVICES.iter().find(|d| d.0 == kind) {
        let s = crate::stages::make(id, std)?;
        return Some(Box::new(DeviceM::new(id, s)));
    }
    if let Some(&(kind, _)) = PICTURES.iter().find(|d| d.0 == kind) {
        let s: Box<dyn ImageStage> = match kind {
            "camera" => Box::new(crate::image_stages::camera::CameraTube::new(std)),
            "telecine" => Box::new(crate::image_stages::telecine::Telecine::new(std)),
            _ => return None,
        };
        return Some(Box::new(PictureM::new(kind, s)));
    }
    None
}

// ((v0.8.122) "Video (composite)": real decks label it VIDEO, the other modules Composite)
const VIDEO_IN: [Port; 3] = [port("video", "Video (composite) in"), port("b_video", "B video in"), port("old_video", "Old recording in")];
/// (v0.8.121) A device's S-Video / component / RGB jacks (the VCR's), in and out, by wire.
const IF_IN: [Port; 8] = [
    port("y", "S-Video Y in"),
    port("c", "S-Video C in"),
    port("y_comp", "Component Y in"),
    port("pb", "Pb in"),
    port("pr", "Pr in"),
    port("r", "R in"),
    port("g", "G (sync) in"),
    port("b", "B in"),
];
const IF_OUT: [Port; 8] = [
    port("y", "S-Video Y out"),
    port("c", "S-Video C out"),
    port("y_comp", "Component Y out"),
    port("pb", "Pb out"),
    port("pr", "Pr out"),
    port("r", "R out"),
    port("g", "G (sync) out"),
    port("b", "B out"),
];
fn if_port(set: &[Port; 8], w: &str) -> Option<Port> {
    crate::stage::wire::INTERFACE.iter().position(|x| *x == w).map(|i| set[i])
}
/// (v0.8.131) The TBC's genlock reference and RF dropout pulse inputs, the VCR's external sync.
fn sync_in_port(w: &str) -> Option<Port> {
    use crate::stage::wire;
    match w {
        wire::REF => Some(port("ref", "Ref (genlock) in")),
        wire::EXT_SYNC => Some(port("ext_sync", "Ext sync in")),
        wire::DROPOUT => Some(port("dropout", "RF dropout in")),
        _ => None,
    }
}
/// (v0.8.131) The TBC's advanced sync output, the VCR's RF dropout pulse.
fn sync_out_port(w: &str) -> Option<Port> {
    use crate::stage::wire;
    match w {
        wire::ADV_SYNC => Some(port("adv_sync", "Advanced sync out")),
        wire::DROPOUT => Some(port("dropout", "RF dropout out")),
        _ => None,
    }
}
const VIDEO_OUT: [Port; 1] = [port("video", "Video (composite) out")];
const AUDIO_IN: [Port; 3] = [port("audio_l", "Audio L in"), port("audio_r", "Audio R in"), port("audio_m", "Audio mono in")];
const AUDIO_OUT: [Port; 3] = [port("audio_l", "Audio L out"), port("audio_r", "Audio R out"), port("audio_m", "Audio mono out")];

/// Devices whose sound goes through a simulated channel shared with the
/// picture (interference, not only noise): RF link (intercarrier buzz from
/// the picture, multipath, adjacent channels), satellite FM link (sound
/// subcarriers in the video's FM baseband, threshold clicks), LaserDisc
/// (FM sound carriers read from the same optical track, dropouts). They get
/// Audio L / R jacks: in (replacing the programme audio riding with the
/// video, when patched) and out (the sound after the device). The cable
/// plant (v0.8.115: its aural carrier, BTSC or mono, through the plant). The VCR (v0.8.119:
/// the sound it records — Line in L / R / mono — and plays back: Hi-Fi stereo or the mono
/// linear track).
const AUDIO_JACKS: &[&str] = &["rf", "satellite", "laserdisc", "catv", "vcr"];
/// (v0.8.115) Of those, the ones with a Mono jack each way as well: in, the
/// sound for the sides the L / R jacks leave unpatched; out, (L + R) / 2.
const MONO_JACKS: &[&str] = &["catv", "vcr"];
/// (v0.8.119) Devices whose sound costs real time (the cable plant's aural carrier, the VCR's
/// Hi-Fi FM channel; (v0.8.127) the LaserDisc's FM sound receiver, ~15 % of its stage): made
/// only when something downstream takes it; otherwise the stage gets no audio and the
/// programme audio passes.
pub(crate) const SOUND_ON_DEMAND: &[&str] = &["catv", "vcr", "laserdisc"];
/// (v0.8.136, critic) Devices told whether anything takes their sound, which keep the programme's
/// sound all the same (the RF link's transmitter puts it on the air, and the picture shows it):
/// they skip only their receiver's sound.
pub(crate) const SOUND_HINT: &[&str] = &["rf"];

pub struct DeviceM {
    d: Desc,
    s: Box<dyn Stage>,
    /// Wire names of the inputs (Block wires).
    in_wires: Vec<&'static str>,
    /// (v0.8.121) The stage's outputs besides video (`Stage::outputs`): (v0.8.122) right after
    /// the video out, before the audio jacks (the inputs' order: video, interfaces, audio).
    out_wires: Vec<&'static str>,
    pad_hist: Vec<f32>,
    /// Audio jacks (see `AUDIO_JACKS`, `MONO_JACKS`: 2 or 3 each way): their
    /// inputs' DC-block states and the outputs' last samples (L, R, mono).
    audio_jacks: usize,
    a_hp: [(f32, f32); 3],
    a_prev: [f32; 3],
    /// (v0.8.115) The engine's word: is this device's sound taken downstream? (see
    /// `Module::set_sound_wanted`; true until told)
    snd_wanted: bool,
    /// (v0.8.135) A device that runs sample by sample in a 1-sample feedback loop (the coax
    /// cable, `Stage::tick_begin`): the frame it ticks in (its standard, start, number), whether
    /// its stage has begun it, the next sample of a run of 1-sample blocks.
    tickable: bool,
    tick_std: Option<Standard>,
    tick_at: (u64, u64),
    tick_on: bool,
    tick_pos: usize,
    /// (v0.8.157) The block's wire buffers of the frame before, refilled with the next frame's
    /// inputs (`fin_into`) instead of new ones every frame.
    bufs: Vec<Vec<f32>>,
}

impl DeviceM {
    fn new(kind: &'static str, s: Box<dyn Stage>) -> Self {
        let in_wires: Vec<&'static str> = s.inputs().iter().copied().filter(|w| *w != crate::stage::wire::AUDIO).collect();
        let ins: Vec<Port> = in_wires
            .iter()
            .map(|w| match *w {
                // ((v0.8.136) the RF link's: the co-channel station's own programme)
                "b_video" if kind == "rf" => port("b_video", "Other station in"),
                "b_video" => VIDEO_IN[1],
                "old_video" => VIDEO_IN[2],
                w => if_port(&IF_IN, w).or_else(|| sync_in_port(w)).unwrap_or(VIDEO_IN[0]),
            })
            .collect();
        let audio_jacks = if MONO_JACKS.contains(&kind) {
            3
        } else if AUDIO_JACKS.contains(&kind) {
            2
        } else {
            0
        };
        let mut ins = ins;
        let mut outs = VIDEO_OUT.to_vec();
        ins.extend_from_slice(&AUDIO_IN[..audio_jacks]);
        // (v0.8.121) the stage's interface outputs, (v0.8.122) before the audio as on the input
        // side (cables find ports by key: saved patches keep their cables)
        // ((v0.8.131) and the sync / dropout pulse outputs)
        let out_wires: Vec<&'static str> = s.outputs().iter().copied().skip(1).filter(|w| if_port(&IF_OUT, w).or_else(|| sync_out_port(w)).is_some()).collect();
        outs.extend(out_wires.iter().filter_map(|w| if_port(&IF_OUT, w).or_else(|| sync_out_port(w))));
        outs.extend_from_slice(&AUDIO_OUT[..audio_jacks]);
        // (v0.8.135) the coax runs sample by sample in a feedback loop (a cable in a tight loop
        // adds its travel and loss, not a frame)
        let tickable = kind == "coax";
        let help = if tickable { "Physically modelled analog device (works on whole frames; in a feedback loop sample by sample)." } else { "Physically modelled analog device (works on whole frames)." };
        let mut d = desc(kind, Category::Device, help, &ins, &outs, Some(0));
        d.frame_only = !tickable;
        d.modulatable = false;
        // the old recording's programme audio (VCR: recorded over)
        d.audio_in2 = in_wires.iter().position(|w| *w == crate::stage::wire::OLD_VIDEO);
        DeviceM { d, s, in_wires, out_wires, pad_hist: Vec::new(), audio_jacks, a_hp: [(0.0, 0.0); 3], a_prev: [0.0; 3], snd_wanted: true, tickable, tick_std: None, tick_at: (0, 0), tick_on: false, tick_pos: 0, bufs: Vec::new() }
    }
}

impl Module for DeviceM {
    fn desc(&self) -> &Desc {
        &self.d
    }
    fn params(&self) -> &ParamSet {
        self.s.params()
    }
    fn params_mut(&mut self) -> &mut ParamSet {
        self.s.params_mut()
    }
    fn reset(&mut self, std: &Standard) {
        self.s.reset(std);
        self.pad_hist.clear();
    }
    fn set_salt(&mut self, salt: u64) {
        self.s.set_salt(salt);
    }
    fn set_sound_wanted(&mut self, w: bool) {
        self.snd_wanted = w;
    }
    fn take_viz(&mut self) -> Option<super::Viz> {
        // (v0.8.120) the stage's live values for its face (the VCR's status strip)
        self.s.readout().map(super::Viz::Values)
    }
    fn can_tick(&self) -> bool {
        self.tickable
    }
    fn tick_begin(&mut self, std: &Standard, _r: &Raster, abs: u64, frame: u64) {
        self.tick_std = Some(std.clone());
        self.tick_at = (abs, frame);
        self.tick_on = false;
    }
    fn tick(&mut self, t: &mut super::Tick, r: &Raster) {
        let pos = t.line * r.spl + t.x;
        if !self.tick_on {
            // (the frame's first sample: its knobs as modulated there — a device takes its
            // modulation once a frame)
            let Some(std) = self.tick_std.take() else { return };
            let np = self.s.params().0.len().min(super::TICK_P);
            for i in (0..np).filter(|&i| t.modded >> i & 1 == 1) {
                let key = self.s.params().0[i].key;
                self.s.params_mut().set(key, t.p[i]);
            }
            let ctx = Ctx { std: &std, frame: self.tick_at.1, abs_start: self.tick_at.0 };
            self.tick_on = self.s.tick_begin(&ctx, std.samples_per_frame());
            self.tick_std = Some(std);
        }
        let x = if t.has_in[0] && t.ins[0].is_finite() { t.ins[0] } else { 0.0 };
        t.outs[0] = self.s.tick(pos, x);
    }
    fn tick_end(&mut self) {
        if std::mem::take(&mut self.tick_on) {
            self.s.tick_end();
        }
    }
    fn process(&mut self, io: &mut Io) {
        let n = io.n;
        // (v0.8.135) a run of 1-sample blocks (a feedback loop with modules that do not tick):
        // sample by sample, as `tick`
        let flen = io.std.samples_per_frame();
        if self.tickable && n < flen {
            if self.tick_pos == 0 {
                let ctx = Ctx { std: io.std, frame: io.frame, abs_start: io.abs };
                self.s.tick_begin(&ctx, flen);
            }
            for i in 0..n {
                let x = io.input(0).and_then(|s| s.get(i).copied()).filter(|v| v.is_finite()).unwrap_or(0.0);
                let y = self.s.tick(self.tick_pos + i, x);
                if let Some(o) = io.outs.get_mut(0).filter(|o| o.len() > i) {
                    o[i] = y;
                }
            }
            self.tick_pos += n;
            if self.tick_pos >= flen {
                self.s.tick_end();
                self.tick_pos = 0;
            }
            return;
        }
        self.tick_pos = 0;
        let mut b = Block::new();
        // non-finite samples (a broken patch upstream) enter as 0: the
        // devices' loops (PLLs, AGCs, clamps, servo filters) would keep them
        // ((v0.8.157) into the wires' buffers of the frame before (`bufs`), `fin_into`: not a
        // new 1.9 MB Vec per wire per frame made on one thread — the same samples)
        b.video = match io.input(0) {
            Some(s) => fin_into(s, self.bufs.pop().unwrap_or_default()),
            None => {
                let mut v = self.bufs.pop().unwrap_or_default();
                v.clear();
                v.resize(n, 0.0);
                v
            }
        };
        for (i, w) in self.in_wires.iter().enumerate().skip(1) {
            if let Some(s) = io.input(i) {
                b.set_wire(w, fin_into(s, self.bufs.pop().unwrap_or_default()));
            }
        }
        b.audio2 = io.audio2.cloned();
        b.audio = std::mem::take(&mut io.audio.0);
        b.audio_r = std::mem::take(&mut io.audio.1);
        if b.audio_r.len() != b.audio.len() {
            b.audio_r = b.audio.clone();
        }
        // Audio L / R in: when patched, the sound the device carries (one
        // alone on both sides), instead of the programme audio; Mono in
        // (where there is one): the sides L / R leave unpatched
        if self.audio_jacks > 0 {
            let na = b.audio.len();
            let nv = self.in_wires.len();
            let l = io.input(nv).map(|x| crate::patch::signal_to_audio(x, na, &mut self.a_hp[0]));
            let r = io.input(nv + 1).map(|x| crate::patch::signal_to_audio(x, na, &mut self.a_hp[1]));
            let m = if self.audio_jacks > 2 { io.input(nv + 2).map(|x| crate::patch::signal_to_audio(x, na, &mut self.a_hp[2])) } else { None };
            match (l, r, m) {
                (Some(l), Some(r), _) => (b.audio, b.audio_r) = (l, r),
                (Some(l), None, Some(m)) => (b.audio, b.audio_r) = (l, m),
                (None, Some(r), Some(m)) => (b.audio, b.audio_r) = (m, r),
                (None, None, Some(m)) => (b.audio, b.audio_r) = (m.clone(), m),
                (Some(l), None, None) => (b.audio, b.audio_r) = (l.clone(), l),
                (None, Some(r), None) => (b.audio, b.audio_r) = (r.clone(), r),
                (None, None, None) => {}
            }
        }
        let ctx = Ctx { std: io.std, frame: io.frame, abs_start: io.abs };
        // (v0.8.121) which of its outputs something takes (video first, then the interface ones)
        let n_if = self.out_wires.len();
        if n_if > 0 {
            let used: Vec<bool> = std::iter::once(io.used.first().copied().unwrap_or(true)).chain((0..n_if).map(|j| io.used.get(1 + j).copied().unwrap_or(false))).collect();
            self.s.set_outputs_used(&used);
        }
        // (v0.8.115) the cable plant's sound (≈ 2 ms a frame), (v0.8.119) the VCR's, only when
        // something takes it: otherwise the stage gets no audio and the programme audio passes
        // ((v0.8.122) the audio jacks only: an S-Video / component / RGB output took the sound too)
        let jacks_used = io.used.iter().skip(1 + n_if).take(self.audio_jacks).any(|&u| u);
        let held = (SOUND_ON_DEMAND.contains(&self.d.id) && !self.snd_wanted && !jacks_used).then(|| (std::mem::take(&mut b.audio), std::mem::take(&mut b.audio_r)));
        // ((v0.8.136, critic) the RF link keeps its programme sound for its transmitter and
        // skips only its receiver's sound when nothing takes it)
        self.s.set_sound_wanted(self.snd_wanted || jacks_used);
        self.s.process(&ctx, &mut b);
        if let Some((a, ar)) = held {
            (b.audio, b.audio_r) = (a, ar);
        }
        // line alignment: delay by spl - latency mod spl
        let spl = io.std.spl;
        let pad = (spl - self.s.latency() % spl) % spl;
        if pad > 0 && b.video.len() == n && n >= pad && io.outs[0].len() == n {
            // (v0.8.157) the delay and the copy out in one step: the output is the history
            // then the frame's first n − pad samples, the history its last pad samples —
            // what `delay_by` makes in place (history reset to 0 V when pad changes) and was
            // then copied out (a whole-frame `copy_within`, an extend / drain and a copy
            // saved). `b.video` stays undelayed: nothing reads it after this (the interface
            // outputs are other wires).
            if self.pad_hist.len() != pad {
                self.pad_hist.clear();
                self.pad_hist.resize(pad, 0.0);
            }
            let o = &mut io.outs[0];
            o[..pad].copy_from_slice(&self.pad_hist);
            o[pad..].copy_from_slice(&b.video[..n - pad]);
            self.pad_hist.copy_from_slice(&b.video[n - pad..]);
        } else {
            // (no delay, or a block / output of another length: as before)
            delay_by(&mut b.video, &mut self.pad_hist, pad);
            if io.outs[0].len() == n {
                io.outs[0].copy_from_slice(&b.video[..n]);
            }
        }
        // Audio L / R (and mono) out: the sound after the device, at the
        // video rate
        if self.audio_jacks > 0 {
            let r_src = if b.audio_r.len() == b.audio.len() { &b.audio_r } else { &b.audio };
            let mono: Vec<f32> = if self.audio_jacks > 2 { b.audio.iter().zip(r_src).map(|(&l, &r)| 0.5 * (l + r)).collect() } else { Vec::new() };
            for (k, a) in [&b.audio, r_src, &mono].into_iter().enumerate().take(self.audio_jacks) {
                if let Some(o) = io.outs.get_mut(1 + n_if + k).filter(|o| o.len() >= n) {
                    crate::patch::audio_to_signal(a, &mut self.a_prev[k], &mut o[..n]);
                }
            }
        }
        // (v0.8.121) the interface outputs: on the line grid already (the stage pads them as
        // the video is padded here)
        for (j, w) in self.out_wires.iter().enumerate() {
            if let Some(o) = io.outs.get_mut(1 + j).filter(|o| o.len() >= n) {
                match b.wire(w).filter(|v| v.len() >= n) {
                    Some(v) => o[..n].copy_from_slice(&v[..n]),
                    None => o[..n].fill(0.0),
                }
            }
        }
        // (v0.8.157) the block's wire buffers back for the next frame's inputs (at most one
        // per input wire kept; their contents are all written again before use)
        self.bufs.push(std::mem::take(&mut b.video));
        self.bufs.extend(b.wires.drain(..).map(|w| w.1));
        self.bufs.truncate(self.in_wires.len());
        *io.audio = (b.audio, b.audio_r);
    }
    fn as_any(&mut self) -> &mut dyn std::any::Any {
        self
    }
}

/// (v0.8.157) `s` with its non-finite samples as 0 (what a device's input takes) into the
/// recycled buffer `v` (resized to `s` only when its length differs; every sample then
/// written), in parallel chunks: the same values as a fresh `collect`.
fn fin_into(s: &[f32], mut v: Vec<f32>) -> Vec<f32> {
    use rayon::prelude::*;
    if v.len() != s.len() {
        v.clear();
        v.resize(s.len(), 0.0);
    }
    v.par_chunks_mut(1 << 15).zip(s.par_chunks(1 << 15)).for_each(|(d, s)| {
        for (d, &x) in d.iter_mut().zip(s) {
            *d = if x.is_finite() { x } else { 0.0 };
        }
    });
    v
}

/// Delay `buf` by `d` samples (history in `hist`, starts at 0 V).
pub fn delay_by(buf: &mut [f32], hist: &mut Vec<f32>, d: usize) {
    let n = buf.len();
    if d == 0 || n < d {
        return;
    }
    if hist.len() != d {
        hist.clear();
        hist.resize(d, 0.0);
    }
    hist.extend_from_slice(&buf[n - d..]);
    buf.copy_within(0..n - d, d);
    buf[..d].copy_from_slice(&hist[..d]);
    hist.drain(..d);
}

const RGB_IN: [Port; 3] = [port("r", "R"), port("g", "G"), port("b", "B")];
const RGB_OUT: [Port; 3] = [port("r", "R"), port("g", "G"), port("b", "B")];

pub struct PictureM {
    d: Desc,
    s: Box<dyn ImageStage>,
    raster: Option<Raster>,
    fields: [FieldImage; 2],
    planes: [Vec<f32>; 3],
    s525: bool,
    field: u64,
}

impl PictureM {
    fn new(kind: &'static str, s: Box<dyn ImageStage>) -> Self {
        let mut d = desc(kind, Category::Picture, "Picture-domain device model (camera / film) on R, G, B.", &RGB_IN, &RGB_OUT, Some(0));
        d.frame_only = true;
        d.modulatable = false;
        PictureM {
            d,
            s,
            raster: None,
            fields: [FieldImage::black(0, 0), FieldImage::black(0, 0)],
            planes: Default::default(),
            s525: true,
            field: 0,
        }
    }
}

impl Module for PictureM {
    fn desc(&self) -> &Desc {
        &self.d
    }
    fn params(&self) -> &ParamSet {
        self.s.params()
    }
    fn params_mut(&mut self) -> &mut ParamSet {
        self.s.params_mut()
    }
    fn reset(&mut self, std: &Standard) {
        self.s.reset(std);
        self.raster = Some(Raster::new(std));
        self.s525 = std.scan == Scan::L525;
    }
    fn set_salt(&mut self, salt: u64) {
        self.s.set_salt(salt);
    }
    fn process(&mut self, io: &mut Io) {
        let r = self.raster.as_ref().unwrap();
        // ((v0.8.157) zeros for an unpatched input only, from the shared frame of zeros
        // (`patch::zeros`): no new zeroed frame each frame — the same values)
        let zc = crate::patch::zeros(if (0..3).any(|c| io.input(c).is_none()) { io.n } else { 0 });
        let z: &[f32] = &zc;
        let pl = [io.input(0).unwrap_or(z), io.input(1).unwrap_or(z), io.input(2).unwrap_or(z)];
        let mut pm = crate::prof::start();
        r.to_fields(pl, &mut self.fields);
        pm.lap(52, "pic to_fields");
        for (i, img) in self.fields.iter_mut().enumerate() {
            // both fields carry this frame's picture: new only in the first
            // (stages with their own cadence — the telecine's pulldown —
            // then repeat the second instead of rendering it again)
            let ictx = ImageCtx { std: io.std, field: self.field, parity: i, new_picture: i == 0 };
            self.s.process(&ictx, img);
            self.field += 1;
        }
        pm.lap(53, "pic process");
        // straight into the outputs (whole frames: frame_only module)
        if io.outs.len() == 3 && io.outs.iter().all(|o| o.len() == r.frame_len) {
            let [o0, o1, o2] = &mut io.outs[..] else { unreachable!() };
            r.rasterize_into(self.s525, [&self.fields[0], &self.fields[1]], [&mut o0[..], &mut o1[..], &mut o2[..]]);
        } else {
            r.rasterize(self.s525, [&self.fields[0], &self.fields[1]], &mut self.planes);
            for (o, p) in io.outs.iter_mut().zip(&self.planes) {
                let n = o.len().min(p.len());
                o[..n].copy_from_slice(&p[..n]);
            }
        }
        pm.lap(54, "pic rasterize");
    }
    fn as_any(&mut self) -> &mut dyn std::any::Any {
        self
    }
}
