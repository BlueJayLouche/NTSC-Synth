//! Audio source: a sound file or the desktop's audio as signals, for
//! modulation. The audio (48 kHz) is interpolated to the video sample
//! rate, so its outputs patch into any modulation jack like an LFO: L, R
//! and mono. Gain and Offset apply to every output. The sound also rides
//! along with the outputs (programme audio): the Envelope follower module
//! (`envf`) listens to it for levels, beats and tempo (the old Envelope
//! output; presets that used it get one).

use super::desc;
use crate::audio::{AudioIn, DesktopIn};
use crate::patch::{port, Category, Desc, Io, Module, Port};
use crate::stage::{Param, ParamSet};
use crate::standard::Standard;
use std::path::PathBuf;

const OUTS: [Port; 3] = [port("l", "L"), port("r", "R"), port("m", "Mono")];

pub struct AudioSrc {
    d: Desc,
    p: ParamSet,
    file: Option<PathBuf>,
    /// (source, file, loop) currently open.
    opened: Option<(usize, Option<PathBuf>, bool)>,
    file_in: Option<AudioIn>,
    desk: Option<DesktopIn>,
    /// Last audio sample of the previous frame (L, R, mono): the
    /// interpolation runs on from it.
    prev: [f32; 3],
    buf: [Vec<f32>; 3],
}

impl AudioSrc {
    pub fn new(_std: &Standard) -> Self {
        let d = Desc {
            frame_only: true,
            modulatable: true,
            ..desc(
                "audio_src",
                Category::Io,
                "Audio source: a sound file (or a video's sound) or the desktop's audio (what the computer plays; Windows) as signals: L, R and Mono at the video sample rate — patch them into any modulation jack. Gain and Offset scale every output (1 V = full scale). For levels, beats and tempo patch an output into an Envelope follower (it hears the sound the cable carries).",
                &[],
                &OUTS,
                None,
            )
        };
        let p = ParamSet::new(vec![
            Param::choice("source", "Source", &["File", "Desktop audio"], 0),
            Param::float("gain", "Gain", 0.0, 8.0, 1.0, "×"),
            Param::float("offset", "Offset", -1.0, 1.0, 0.0, "V"),
            Param::toggle("loop", "Loop file", true),
        ]);
        AudioSrc { d, p, file: None, opened: None, file_in: None, desk: None, prev: [0.0; 3], buf: Default::default() }
    }
}

impl Module for AudioSrc {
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
        self.prev = [0.0; 3];
    }
    fn set_data(&mut self, data: &str) {
        let f = if data.is_empty() { None } else { Some(PathBuf::from(data)) };
        if f != self.file {
            self.file = f;
            self.opened = None;
        }
    }
    fn process(&mut self, io: &mut Io) {
        let n = io.n;
        let na = io.audio.0.len();
        let src = self.p.idx("source").min(1);
        let looped = self.p.on("loop");
        let key = (src, self.file.clone(), looped);
        if self.opened.as_ref() != Some(&key) {
            self.file_in = None;
            self.desk = None;
            match src {
                0 => self.file_in = self.file.as_ref().and_then(|f| AudioIn::open(f, looped).ok()),
                _ => self.desk = Some(DesktopIn::open()),
            }
            self.opened = Some(key);
        }
        // this frame's audio (48 kHz)
        let [l, r, m] = &mut self.buf;
        l.clear();
        r.clear();
        if let Some(a) = self.file_in.as_mut() {
            a.take_stereo(na, l, r);
        } else if let Some(d) = self.desk.as_mut() {
            d.take_stereo(na, l, r);
        }
        l.resize(na, 0.0);
        r.resize(na, 0.0);
        m.clear();
        m.extend(l.iter().zip(r.iter()).map(|(a, b)| 0.5 * (a + b)));
        // knobs once per frame (their jacks too)
        let gain = io.pv(&self.p, 1).at(0);
        let off = io.pv(&self.p, 2).at(0);
        // to the video rate: video sample j sits at audio position j·na/n,
        // between the samples around it (the previous frame's last first)
        // (unpatched outputs are skipped)
        for (o, out) in io.outs.iter_mut().enumerate().take(3) {
            let a = &self.buf[o];
            if out.len() < n || na == 0 || !io.used.get(o).copied().unwrap_or(true) {
                continue;
            }
            crate::patch::lerp_audio(a, self.prev[o], &mut out[..n], |v| gain * v + off);
        }
        for o in 0..3 {
            if let Some(&last) = self.buf[o].last() {
                self.prev[o] = last;
            }
        }
        // the sound rides along with the outputs (programme audio)
        io.audio.0.clone_from(&self.buf[0]);
        io.audio.1.clone_from(&self.buf[1]);
    }
    fn as_any(&mut self) -> &mut dyn std::any::Any {
        self
    }
}
