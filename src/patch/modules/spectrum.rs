//! Audio analysis modules beside the envelope follower:
//!
//! - **Spectrum bands** (`spectrum`): eight band levels, log-spaced
//!   between two frequencies (band-pass filter bank, 2 or 4 poles; the
//!   outer bands optionally open: low-pass / high-pass), each with its own
//!   follower (peak or RMS, attack / release, linear or dB, auto-gain per
//!   band or for all together, floor, curve, spectral tilt, smoothing
//!   across bands, output range), plus the loudest band, the spectral
//!   centroid (brightness of the sound) and the spectral flux (how much the
//!   spectrum is changing: rises only).
//! - **Pitch follower** (`pitch`): the fundamental frequency of the sound
//!   (YIN: cumulative mean normalised difference function, on the sound
//!   decimated to 12 kHz), as a log-scaled Pitch voltage, a Note (quantised
//!   to a scale), the Pitch class (0…1 around the octave: C = 0, for hue),
//!   Hz ÷ 1000, the Confidence, a voiced Gate, a Note on pulse and the
//!   Level. Glide, hold while unvoiced, tuning reference.
//!
//! Both listen like the envelope follower (the sound a cable carries, or
//! the cable's voltage) and produce their outputs at the audio rate, then
//! interpolate (levels) or hold (pulses, notes) them to the video rate.

use super::desc;
use super::envf::{hold_audio, listen};
use crate::patch::{port, Category, Desc, Io, Module, Port, Viz};
use crate::stage::{Param, ParamSet, AUDIO_RATE};
use crate::standard::Standard;

/// Number of spectrum bands.
pub const NB: usize = 8;

/// RBJ biquad, transposed direct form II (f64).
#[derive(Clone, Copy, Default)]
struct Bq {
    b: [f64; 3],
    a: [f64; 2],
    z: [f64; 2],
}

#[derive(Clone, Copy)]
enum Kind {
    Low,
    High,
    Band,
}

impl Bq {
    /// New coefficients; the state carries on (no click when a knob turns).
    fn set(&mut self, kind: Kind, f: f64, q: f64, fs: f64) {
        let f = f.clamp(1.0, 0.45 * fs);
        let w = std::f64::consts::TAU * f / fs;
        let (s, c) = w.sin_cos();
        let al = s / (2.0 * q.max(0.05));
        let b = match kind {
            Kind::Low => [(1.0 - c) / 2.0, 1.0 - c, (1.0 - c) / 2.0],
            Kind::High => [(1.0 + c) / 2.0, -(1.0 + c), (1.0 + c) / 2.0],
            Kind::Band => [al, 0.0, -al],
        };
        let a0 = 1.0 + al;
        self.b = b.map(|v| v / a0);
        self.a = [-2.0 * c / a0, (1.0 - al) / a0];
    }
    #[inline(always)]
    fn run(&mut self, x: f64) -> f64 {
        let y = self.b[0] * x + self.z[0];
        self.z[0] = self.b[1] * x - self.a[0] * y + self.z[1];
        self.z[1] = self.b[2] * x - self.a[1] * y;
        y
    }
    /// (a non-finite input poisons the state for ever: clear it)
    fn sane(&mut self) {
        if !(self.z[0].is_finite() && self.z[1].is_finite()) {
            self.z = [0.0; 2];
        }
    }
}

/// One-pole coefficient for a time constant `ms` at `fs`.
fn pole(ms: f64, fs: f64) -> f64 {
    (-1.0 / (ms.max(0.01) * 1e-3 * fs)).exp()
}

/// Mono / left / right / side from a stereo pair.
fn mix(l: &[f32], r: &[f32], ch: usize, gain: f64) -> Vec<f64> {
    l.iter()
        .zip(r)
        .map(|(&a, &b)| {
            let (a, b) = (a as f64, b as f64);
            gain * match ch {
                1 => a,
                2 => b,
                3 => 0.5 * (a - b),
                _ => 0.5 * (a + b),
            }
        })
        .map(|v| if v.is_finite() { v } else { 0.0 })
        .collect()
}

/// Write one frame's audio-rate outputs to the video rate: levels are
/// interpolated from the previous frame's last value, `held` ones held.
fn to_video(io: &mut Io, buf: &[Vec<f32>], prev: &mut [f32], held: &[bool]) {
    let n = io.n;
    for (o, outb) in io.outs.iter_mut().enumerate().take(buf.len()) {
        let a = &buf[o];
        if outb.len() < n || a.is_empty() || !io.used.get(o).copied().unwrap_or(true) {
            continue;
        }
        if held[o] {
            hold_audio(a, &mut outb[..n]);
        } else {
            crate::patch::lerp_audio(a, prev[o], &mut outb[..n], |v| v);
        }
    }
    for (o, a) in buf.iter().enumerate() {
        if let Some(&last) = a.last() {
            prev[o] = last;
        }
    }
}

// =================================================================
// Spectrum bands

const SP_INS: [Port; 2] = [port("in", "In"), port("in_r", "In R")];
const SP_OUTS: [Port; NB + 3] = [
    port("b1", "Band 1 (low)"),
    port("b2", "Band 2"),
    port("b3", "Band 3"),
    port("b4", "Band 4"),
    port("b5", "Band 5"),
    port("b6", "Band 6"),
    port("b7", "Band 7"),
    port("b8", "Band 8 (high)"),
    port("peak", "Loudest band"),
    port("centroid", "Centroid"),
    port("flux", "Flux"),
];
const SP_HELD: [bool; NB + 3] = [false; NB + 3];

/// Spectrum-bands parameter indices (the order of `sp_params`).
mod sx {
    pub const LISTEN: usize = 0;
    pub const CHANNEL: usize = 1;
    pub const GAIN: usize = 2;
    pub const F_LO: usize = 3;
    pub const F_HI: usize = 4;
    pub const SLOPE: usize = 5;
    pub const WIDTH: usize = 6;
    pub const OPEN: usize = 7;
    pub const TILT: usize = 8;
    pub const DETECTOR: usize = 9;
    pub const ATTACK: usize = 10;
    pub const RELEASE: usize = 11;
    pub const SCALE: usize = 12;
    pub const RANGE_DB: usize = 13;
    pub const AUTO: usize = 14;
    pub const AUTO_T: usize = 15;
    pub const AUTO_MAX: usize = 16;
    pub const FLOOR: usize = 17;
    pub const CURVE: usize = 18;
    pub const SMOOTH: usize = 19;
    pub const FLUX_K: usize = 20;
    pub const OUT_MIN: usize = 21;
    pub const OUT_MAX: usize = 22;
}

fn sp_params() -> Vec<Param> {
    vec![
        Param::choice("listen", "Listen to", &["Sound carried by the cable", "Cable voltage"], 0).in_group("Input"),
        Param::choice("channel", "Channel", &["Mono (L+R)", "Left", "Right", "Side (L−R)"], 0).in_group("Input"),
        Param::float("gain", "Gain", -24.0, 48.0, 0.0, "dB").in_group("Input"),
        Param::log("f_lo", "Lowest band from", 20.0, 2000.0, 50.0, "Hz").in_group("Bands"),
        Param::log("f_hi", "Highest band to", 500.0, 20000.0, 14000.0, "Hz").in_group("Bands"),
        Param::choice("slope", "Band filters", &["2-pole (12 dB/oct)", "4-pole (24 dB/oct)"], 1).in_group("Bands"),
        // 1 = each band one 1/8 of the span wide (neighbours meet at −3 dB)
        Param::log("width", "Band width", 0.3, 3.0, 1.0, "×").in_group("Bands"),
        Param::toggle("open", "Outer bands open (low-pass / high-pass)", true).in_group("Bands"),
        // music falls ~3 dB per octave: a rising tilt evens the bands out
        Param::float("tilt", "Tilt (per octave, around 1 kHz)", -6.0, 9.0, 3.0, "dB").in_group("Bands"),
        Param::choice("detector", "Detector", &["Peak", "RMS"], 1).in_group("Follower"),
        Param::log("attack", "Attack", 0.1, 1000.0, 5.0, "ms").in_group("Follower"),
        Param::log("release", "Release", 1.0, 5000.0, 150.0, "ms").in_group("Follower"),
        Param::choice("scale", "Scale", &["Linear", "Decibels"], 1).in_group("Follower"),
        Param::float("range_db", "dB range", 12.0, 96.0, 48.0, "dB").in_group("Follower"),
        Param::choice("auto", "Auto-gain", &["Off", "Per band", "All bands together"], 0).in_group("Follower"),
        Param::log("auto_t", "Auto-gain memory", 0.5, 60.0, 8.0, "s").in_group("Follower"),
        Param::float("auto_max", "Auto-gain max", 0.0, 60.0, 24.0, "dB").in_group("Follower"),
        Param::float("floor", "Floor", 0.0, 0.9, 0.0, "").in_group("Follower"),
        Param::log("curve", "Curve", 0.25, 4.0, 1.0, "").in_group("Follower"),
        // each band mixed with its neighbours (a smoother spectrum)
        Param::float("smooth", "Smoothing across bands", 0.0, 1.0, 0.0, "").in_group("Follower"),
        // Flux 1 = the bands together rising by one full scale per 10 ms
        Param::log("flux_k", "Flux gain", 0.01, 100.0, 1.0, "").in_group("Follower"),
        Param::float("out_min", "Output min", -2.0, 2.0, 0.0, "V").in_group("Output"),
        Param::float("out_max", "Output max", -2.0, 2.0, 1.0, "V").in_group("Output"),
    ]
}

pub struct Spectrum {
    d: Desc,
    p: ParamSet,
    /// Per band: up to two filter sections.
    f: [[Bq; 2]; NB],
    /// Filter design the coefficients are for (f_lo, f_hi, slope, width, open).
    key: [f64; 5],
    /// Follower state: mean square, envelope, per-band auto-gain peak.
    ms: [f64; NB],
    e: [f64; NB],
    peak: [f64; NB],
    /// Previous band levels (flux) and the flux follower.
    last: [f64; NB],
    flux: f64,
    buf: Vec<Vec<f32>>,
    prev: [f32; NB + 3],
    viz: Option<Viz>,
}

/// Band edges (Hz): NB + 1 log-spaced from `lo` to `hi`.
fn edges(lo: f64, hi: f64) -> [f64; NB + 1] {
    let hi = hi.max(lo * 1.5);
    std::array::from_fn(|k| lo * (hi / lo).powf(k as f64 / NB as f64))
}

impl Spectrum {
    pub fn new() -> Self {
        let d = Desc {
            frame_only: true,
            modulatable: true,
            audio_in: Some(0),
            ..desc(
                "spectrum",
                Category::Process,
                "Spectrum bands: listens to the sound a cable carries (or, set to Cable voltage, to the cable's own signal) and splits it into eight log-spaced bands (from / to, 2- or 4-pole filters, band width, outer bands open as low-pass / high-pass, tilt per octave), each with its own level follower (peak or RMS, attack / release, linear or dB, auto-gain per band or for all bands, floor, curve, smoothing across bands, output range). Also: Loudest band (0 = band 1 … 1 = band 8), Centroid (the sound's brightness: 0 low … 1 high, in band steps) and Flux (how fast the spectrum is rising: hits, new notes).",
                &SP_INS,
                &SP_OUTS,
                None,
            )
        };
        Spectrum {
            d,
            p: ParamSet::new(sp_params()),
            f: [[Bq::default(); 2]; NB],
            key: [f64::NAN; 5],
            ms: [0.0; NB],
            e: [0.0; NB],
            peak: [0.0; NB],
            last: [0.0; NB],
            flux: 0.0,
            buf: vec![Vec::new(); NB + 3],
            prev: [0.0; NB + 3],
            viz: None,
        }
    }

    /// (Re)design the filter bank when its settings change.
    fn design(&mut self, p: &[f32]) {
        let open = p[sx::OPEN] >= 0.5;
        let key = [p[sx::F_LO] as f64, p[sx::F_HI] as f64, p[sx::SLOPE].round() as f64, p[sx::WIDTH] as f64, open as u8 as f64];
        if key == self.key {
            return;
        }
        self.key = key;
        let e = edges(key[0], key[1]);
        let four = key[2] >= 1.0;
        // bandwidth (octaves) of one band × width; Q of a band-pass of
        // that bandwidth: 1 / (2 sinh(ln2 / 2 · BW))
        let bw = (e[1] / e[0]).log2() * key[3];
        let q = 1.0 / (2.0 * (std::f64::consts::LN_2 / 2.0 * bw).sinh());
        // two cascaded sections are narrower: widen each by ~1.55 (keeps
        // the −3 dB width)
        let q = if four { q / 1.55 } else { q };
        for b in 0..NB {
            let fc = (e[b] * e[b + 1]).sqrt();
            let (kind, f, qq) = if open && b == 0 {
                (Kind::Low, e[1], std::f64::consts::FRAC_1_SQRT_2)
            } else if open && b == NB - 1 {
                (Kind::High, e[NB - 1], std::f64::consts::FRAC_1_SQRT_2)
            } else {
                (Kind::Band, fc, q)
            };
            for s in 0..2 {
                self.f[b][s].set(kind, f, qq, AUDIO_RATE);
            }
        }
    }

    /// Run one frame of audio (`x` mono, gain applied); fills `buf`.
    fn run(&mut self, x: &[f64], p: &[f32]) {
        self.design(p);
        let na = x.len();
        let four = p[sx::SLOPE] >= 0.5;
        let rms = p[sx::DETECTOR] >= 0.5;
        let fs = AUDIO_RATE;
        let att = pole(p[sx::ATTACK] as f64, fs);
        let rel = pole(p[sx::RELEASE] as f64, fs);
        // RMS window ≈ the attack (at least 2 ms: below that it is the peak)
        let rms_c = 1.0 - pole((p[sx::ATTACK] as f64).max(2.0), fs);
        let db = p[sx::SCALE] >= 0.5;
        let range = p[sx::RANGE_DB].max(1.0) as f64;
        let auto = p[sx::AUTO].round() as usize;
        let auto_c = pole(p[sx::AUTO_T] as f64 * 1000.0, fs);
        let auto_floor = 10f64.powf(-(p[sx::AUTO_MAX] as f64) / 20.0);
        let floor = p[sx::FLOOR].clamp(0.0, 0.9) as f64;
        let curve = p[sx::CURVE] as f64;
        let smooth = p[sx::SMOOTH].clamp(0.0, 1.0) as f64;
        // (rises per sample → per 10 ms)
        let flux_k = p[sx::FLUX_K] as f64 * 0.01 * fs;
        let (omin, omax) = (p[sx::OUT_MIN], p[sx::OUT_MAX]);
        // tilt: each band's gain by its centre's octaves from 1 kHz
        let e = edges(self.key[0], self.key[1]);
        let tilt: [f64; NB] = std::array::from_fn(|b| {
            let fc = (e[b] * e[b + 1]).sqrt();
            10f64.powf(p[sx::TILT] as f64 * (fc / 1000.0).log2() / 20.0)
        });
        let flux_rel = pole(50.0, fs);
        for o in self.buf.iter_mut() {
            o.clear();
            o.reserve(na);
        }
        let mut lv = [0.0f64; NB];
        for &v in x {
            // filter bank + followers
            for b in 0..NB {
                let mut y = self.f[b][0].run(v);
                if four {
                    y = self.f[b][1].run(y);
                }
                let l = if rms {
                    self.ms[b] += (y * y - self.ms[b]) * rms_c;
                    (2.0 * self.ms[b].max(0.0)).sqrt() // (a sine's peak)
                } else {
                    y.abs()
                };
                let c = if l > self.e[b] { att } else { rel };
                self.e[b] = l + (self.e[b] - l) * c;
                lv[b] = self.e[b] * tilt[b];
            }
            // scale
            for l in lv.iter_mut() {
                if db {
                    *l = ((20.0 * l.max(1e-12).log10() + range) / range).clamp(0.0, 1.0);
                }
            }
            // auto-gain
            match auto {
                1 => {
                    for b in 0..NB {
                        self.peak[b] = lv[b].max(self.peak[b] * auto_c);
                        lv[b] /= self.peak[b].max(auto_floor);
                    }
                }
                2 => {
                    let m = lv.iter().cloned().fold(0.0, f64::max);
                    self.peak[0] = m.max(self.peak[0] * auto_c);
                    let d = self.peak[0].max(auto_floor);
                    lv.iter_mut().for_each(|l| *l /= d);
                }
                _ => {}
            }
            // across bands
            let sm: [f64; NB] = if smooth > 0.0 {
                std::array::from_fn(|b| {
                    let (a, c) = (lv[b.saturating_sub(1)], lv[(b + 1).min(NB - 1)]);
                    (1.0 - smooth) * lv[b] + smooth * (0.25 * a + 0.5 * lv[b] + 0.25 * c)
                })
            } else {
                lv
            };
            // floor, curve; the loudest band, the centroid, the flux
            let (mut best, mut bi, mut sum, mut wsum, mut fl) = (-1.0, 0usize, 0.0, 0.0, 0.0);
            for b in 0..NB {
                let mut v = ((sm[b] - floor) / (1.0 - floor)).clamp(0.0, 1.0);
                if curve != 1.0 {
                    v = v.powf(curve);
                }
                if v > best {
                    best = v;
                    bi = b;
                }
                sum += v;
                wsum += v * b as f64;
                fl += (v - self.last[b]).max(0.0);
                self.last[b] = v;
                self.buf[b].push((omin as f64 + (omax - omin) as f64 * v) as f32);
            }
            let fl = fl * flux_k;
            self.flux = if fl > self.flux { fl } else { fl + (self.flux - fl) * flux_rel };
            self.buf[NB].push((bi as f64 / (NB - 1) as f64) as f32);
            self.buf[NB + 1].push(if sum > 1e-9 { (wsum / sum / (NB - 1) as f64) as f32 } else { 0.0 });
            self.buf[NB + 2].push(self.flux.min(4.0) as f32);
        }
        for b in 0..NB {
            for s in 0..2 {
                self.f[b][s].sane();
            }
            if !self.e[b].is_finite() || !self.ms[b].is_finite() {
                self.e[b] = 0.0;
                self.ms[b] = 0.0;
            }
            if !self.peak[b].is_finite() {
                self.peak[b] = 0.0;
            }
        }
        if !self.flux.is_finite() {
            self.flux = 0.0;
        }
        // face: the band levels (0…1), loudest band, centroid
        let span = (omax - omin).abs().max(1e-6);
        let mut v: Vec<f32> = (0..NB).map(|b| ((self.buf[b].last().copied().unwrap_or(omin) - omin.min(omax)) / span).clamp(0.0, 1.0)).collect();
        v.push(self.buf[NB].last().copied().unwrap_or(0.0));
        v.push(self.buf[NB + 1].last().copied().unwrap_or(0.0));
        self.viz = Some(Viz::Values(v));
    }
}

impl Default for Spectrum {
    fn default() -> Self {
        Self::new()
    }
}

impl Module for Spectrum {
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
        self.prev = [0.0; NB + 3];
    }
    fn take_viz(&mut self) -> Option<Viz> {
        self.viz.take()
    }
    fn process(&mut self, io: &mut Io) {
        if io.n == 0 {
            return;
        }
        let p: Vec<f32> = (0..self.p.0.len()).map(|i| io.pv(&self.p, i).at(0)).collect();
        let (l, r, _) = listen(io, p[sx::LISTEN] >= 0.5);
        let x = mix(&l, &r, p[sx::CHANNEL].round() as usize, 10f64.powf(p[sx::GAIN] as f64 / 20.0));
        self.run(&x, &p);
        let buf = std::mem::take(&mut self.buf);
        to_video(io, &buf, &mut self.prev, &SP_HELD);
        self.buf = buf;
    }
    fn as_any(&mut self) -> &mut dyn std::any::Any {
        self
    }
}

// =================================================================
// Pitch follower

const PT_INS: [Port; 2] = [port("in", "In"), port("in_r", "In R")];

/// Pitch-follower output indices.
pub mod pout {
    pub const PITCH: usize = 0;
    pub const NOTE: usize = 1;
    pub const CLASS: usize = 2;
    pub const HZ: usize = 3;
    pub const CONF: usize = 4;
    pub const GATE: usize = 5;
    pub const NOTE_ON: usize = 6;
    pub const LEVEL: usize = 7;
    pub const N: usize = 8;
}
const PT_OUTS: [Port; pout::N] = [
    port("pitch", "Pitch"),
    port("note", "Note"),
    port("class", "Pitch class"),
    port("hz", "Hz ÷1000"),
    port("conf", "Confidence"),
    port("gate", "Gate (voiced)"),
    port("note_on", "Note on"),
    port("level", "Level"),
];
const PT_HELD: [bool; pout::N] = [false, true, false, false, false, true, true, false];

/// What the pitch face shows (`Viz::Values`).
pub mod pviz {
    /// MIDI note number (fractional), −1 = none yet.
    pub const MIDI: usize = 0;
    pub const CONF: usize = 1;
    pub const GATE: usize = 2;
    /// Quantised note (MIDI), −1 = none.
    pub const NOTE: usize = 3;
    pub const LEVEL: usize = 4;
    pub const N: usize = 5;
}

pub const SCALES: &[&str] = &["Chromatic", "Major", "Natural minor", "Major pentatonic", "Minor pentatonic", "Blues"];
const SCALE_STEPS: [&[u8]; 6] = [
    &[0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11],
    &[0, 2, 4, 5, 7, 9, 11],
    &[0, 2, 3, 5, 7, 8, 10],
    &[0, 2, 4, 7, 9],
    &[0, 3, 5, 7, 10],
    &[0, 3, 5, 6, 7, 10],
];
pub const NOTE_NAMES: [&str; 12] = ["C", "C#", "D", "D#", "E", "F", "F#", "G", "G#", "A", "A#", "B"];

mod px {
    pub const LISTEN: usize = 0;
    pub const CHANNEL: usize = 1;
    pub const GAIN: usize = 2;
    pub const F_MIN: usize = 3;
    pub const F_MAX: usize = 4;
    pub const THRESH: usize = 5;
    pub const MIN_DB: usize = 6;
    pub const GLIDE: usize = 7;
    pub const HOLD: usize = 8;
    pub const SCALE: usize = 9;
    pub const ROOT: usize = 10;
    pub const TUNING: usize = 11;
    pub const NOTE_MIN: usize = 12;
    pub const PULSE: usize = 13;
    pub const OUT_MIN: usize = 14;
    pub const OUT_MAX: usize = 15;
}

fn pt_params() -> Vec<Param> {
    vec![
        Param::choice("listen", "Listen to", &["Sound carried by the cable", "Cable voltage"], 0).in_group("Input"),
        Param::choice("channel", "Channel", &["Mono (L+R)", "Left", "Right", "Side (L−R)"], 0).in_group("Input"),
        Param::float("gain", "Gain", -24.0, 48.0, 0.0, "dB").in_group("Input"),
        Param::log("f_min", "Lowest pitch", 30.0, 1000.0, 60.0, "Hz").in_group("Detector"),
        Param::log("f_max", "Highest pitch", 100.0, 3000.0, 1500.0, "Hz").in_group("Detector"),
        // YIN threshold: lower = only clearly periodic sound counts
        Param::float("thresh", "Periodicity threshold", 0.02, 0.6, 0.15, "").in_group("Detector"),
        Param::float("min_db", "Silence below", -90.0, 0.0, -50.0, "dBFS").in_group("Detector"),
        Param::log("glide", "Glide", 0.1, 2000.0, 20.0, "ms").in_group("Pitch"),
        Param::toggle("hold", "Hold the last pitch when unvoiced", true).in_group("Pitch"),
        Param::choice("scale", "Note scale", SCALES, 0).in_group("Pitch"),
        Param::choice("root", "Scale root", &NOTE_NAMES, 0).in_group("Pitch"),
        Param::float("tuning", "A4 tuning", 415.0, 466.0, 440.0, "Hz").in_group("Pitch"),
        Param::log("note_min", "Note on: shortest note", 10.0, 1000.0, 60.0, "ms").in_group("Pitch"),
        Param::log("pulse", "Note on pulse width", 1.0, 200.0, 20.0, "ms").in_group("Pitch"),
        // Pitch / Note: Lowest pitch → min, Highest pitch → max (log scale)
        Param::float("out_min", "Output min", -2.0, 2.0, 0.0, "V").in_group("Output"),
        Param::float("out_max", "Output max", -2.0, 2.0, 1.0, "V").in_group("Output"),
    ]
}

/// The decimated rate the detector runs at (48 kHz ÷ 4).
const PT_DEC: usize = 4;
const PT_FS: f64 = AUDIO_RATE / PT_DEC as f64;
/// Analysis hop (decimated samples): 10.7 ms.
const PT_HOP: usize = 128;

pub struct Pitch {
    d: Desc,
    p: ParamSet,
    /// Anti-alias low-pass (2 sections, 4.5 kHz) before decimation.
    aa: [Bq; 2],
    dec_n: usize,
    /// Decimated history (newest last).
    hist: Vec<f32>,
    since_hop: usize,
    /// Smoothed pitch (log2 Hz), raw estimate, confidence, voiced.
    lp: Option<f64>,
    target: Option<f64>,
    conf: f64,
    voiced: bool,
    level: f64,
    /// Quantised note being held (MIDI); a candidate new note and since
    /// when (samples).
    note: Option<i32>,
    cand: Option<(i32, usize)>,
    pulse_left: usize,
    t: usize,
    buf: Vec<Vec<f32>>,
    prev: [f32; pout::N],
    viz: Option<Viz>,
    /// YIN scratch.
    dbuf: Vec<f64>,
}

impl Pitch {
    pub fn new() -> Self {
        let d = Desc {
            frame_only: true,
            modulatable: true,
            audio_in: Some(0),
            ..desc(
                "pitch",
                Category::Process,
                "Pitch follower: the fundamental frequency of the sound a cable carries (or of the cable's voltage), by YIN. Pitch: log scale from Lowest to Highest pitch onto the output range (glide); Note: the same quantised to a scale (root, A4 tuning); Pitch class: where the note sits in the octave (C = 0 … B = 11/12: drive a hue with it); Hz ÷1000; Confidence (how periodic the sound is); Gate (voiced and above the silence level); Note on (a pulse on each new note, notes shorter than the shortest note ignored); Level. Unvoiced sound holds the last pitch (or drops it).",
                &PT_INS,
                &PT_OUTS,
                None,
            )
        };
        let mut aa = [Bq::default(); 2];
        for b in aa.iter_mut() {
            b.set(Kind::Low, 4500.0, std::f64::consts::FRAC_1_SQRT_2, AUDIO_RATE);
        }
        Pitch {
            d,
            p: ParamSet::new(pt_params()),
            aa,
            dec_n: 0,
            hist: Vec::with_capacity(4096),
            since_hop: 0,
            lp: None,
            target: None,
            conf: 0.0,
            voiced: false,
            level: 0.0,
            note: None,
            cand: None,
            pulse_left: 0,
            t: 0,
            buf: vec![Vec::new(); pout::N],
            prev: [0.0; pout::N],
            viz: None,
            dbuf: Vec::new(),
        }
    }

    /// YIN on the newest `w + τmax` decimated samples: (f0 Hz, confidence
    /// 0…1 = 1 − d′(τ)), or None (aperiodic: no dip under the threshold);
    /// also the confidence of the deepest dip (even when None) and the
    /// window's RMS.
    fn yin(&mut self, f_min: f64, f_max: f64, thresh: f64) -> (Option<(f64, f64)>, f64, f64) {
        let tmax = ((PT_FS / f_min).ceil() as usize).max(4);
        let tmin = ((PT_FS / f_max).floor() as usize).max(2);
        // window: at least two periods of the lowest pitch (≥ 20 ms)
        let w = (2 * tmax).max((0.02 * PT_FS) as usize);
        let need = w + tmax + 1;
        if self.hist.len() < need {
            return (None, 0.0, 0.0);
        }
        let x = &self.hist[self.hist.len() - need..];
        let rms = (x[..w].iter().map(|&v| (v as f64) * (v as f64)).sum::<f64>() / w as f64).sqrt();
        self.dbuf.clear();
        self.dbuf.resize(tmax + 2, 0.0);
        // difference function d(τ) = Σ (x[j] − x[j+τ])²
        for tau in 1..=tmax + 1 {
            let mut s = 0.0f32;
            let (a, b) = (&x[..w], &x[tau..tau + w]);
            for j in 0..w {
                let d = a[j] - b[j];
                s += d * d;
            }
            self.dbuf[tau] = s as f64;
        }
        // cumulative mean normalised difference d′(τ)
        let mut run = 0.0;
        let mut dn = vec![1.0f64; tmax + 2];
        for tau in 1..=tmax + 1 {
            run += self.dbuf[tau];
            dn[tau] = if run > 0.0 { self.dbuf[tau] * tau as f64 / run } else { 1.0 };
        }
        // first dip under the threshold (its local minimum), else none
        let mut pick = None;
        let mut tau = tmin;
        while tau <= tmax {
            if dn[tau] < thresh {
                while tau < tmax && dn[tau + 1] < dn[tau] {
                    tau += 1;
                }
                pick = Some(tau);
                break;
            }
            tau += 1;
        }
        let best = (tmin..=tmax).min_by(|&a, &b| dn[a].partial_cmp(&dn[b]).unwrap_or(std::cmp::Ordering::Equal)).unwrap_or(tmin);
        let conf_any = (1.0 - dn[best]).clamp(0.0, 1.0);
        let Some(t) = pick else { return (None, conf_any, rms) };
        // parabolic interpolation of the dip
        let (a, b, c) = (dn[t - 1], dn[t], dn[t + 1]);
        let den = a - 2.0 * b + c;
        let off = if den.abs() > 1e-12 { (0.5 * (a - c) / den).clamp(-0.5, 0.5) } else { 0.0 };
        let period = t as f64 + off;
        (Some((PT_FS / period, (1.0 - b).clamp(0.0, 1.0))), conf_any, rms)
    }

    /// Run one frame of audio (`x` mono at 48 kHz); fills `buf`.
    fn run(&mut self, x: &[f64], p: &[f32]) {
        let f_min = p[px::F_MIN] as f64;
        let f_max = (p[px::F_MAX] as f64).max(f_min * 1.5).min(0.4 * PT_FS);
        let thresh = p[px::THRESH] as f64;
        let min_lvl = 10f64.powf(p[px::MIN_DB] as f64 / 20.0);
        let glide = pole(p[px::GLIDE] as f64, AUDIO_RATE);
        let hold = p[px::HOLD] >= 0.5;
        let scale = SCALE_STEPS[(p[px::SCALE].round() as usize).min(SCALE_STEPS.len() - 1)];
        let root = (p[px::ROOT].round() as i32).rem_euclid(12);
        let a4 = p[px::TUNING] as f64;
        let note_min = (p[px::NOTE_MIN] as f64 * 1e-3 * AUDIO_RATE) as usize;
        let pulse_n = ((p[px::PULSE] as f64 * 1e-3 * AUDIO_RATE) as usize).max(1);
        let (omin, omax) = (p[px::OUT_MIN] as f64, p[px::OUT_MAX] as f64);
        let (l0, l1) = (f_min.log2(), f_max.log2());
        let map = |lf: f64| (omin + (omax - omin) * ((lf - l0) / (l1 - l0)).clamp(0.0, 1.0)) as f32;
        // MIDI note of log2(f)
        let midi = |lf: f64| 69.0 + 12.0 * (lf - a4.log2());
        let quant = |m: f64| -> i32 {
            // nearest note of the scale
            let base = m.round() as i32;
            (base - 6..=base + 6)
                .filter(|n| scale.contains(&((n - root).rem_euclid(12) as u8)))
                .min_by(|a, b| (*a as f64 - m).abs().partial_cmp(&(*b as f64 - m).abs()).unwrap())
                .unwrap_or(base)
        };
        let keep = 2 * ((PT_FS / 30.0) as usize + 1) + 64 + (0.04 * PT_FS) as usize;
        for o in self.buf.iter_mut() {
            o.clear();
            o.reserve(x.len());
        }
        for &v in x {
            // decimate ÷4 behind the anti-alias filter
            let y0 = self.aa[0].run(v);
            let y = self.aa[1].run(y0);
            self.dec_n += 1;
            if self.dec_n >= PT_DEC {
                self.dec_n = 0;
                self.hist.push(y as f32);
                self.since_hop += 1;
                if self.since_hop >= PT_HOP {
                    self.since_hop = 0;
                    let (est, conf, rms) = self.yin(f_min, f_max, thresh);
                    self.level = rms;
                    let loud = rms > min_lvl;
                    match est.filter(|_| loud) {
                        Some((f, c)) => {
                            self.target = Some(f.log2());
                            self.conf = c;
                            self.voiced = true;
                        }
                        None => {
                            self.conf = if loud { conf } else { 0.0 };
                            self.voiced = false;
                            if !hold {
                                self.target = None;
                            }
                        }
                    }
                    if self.hist.len() > 4 * keep {
                        let cut = self.hist.len() - keep;
                        self.hist.drain(..cut);
                    }
                }
            }
            // glide toward the estimate (log frequency)
            if let Some(tg) = self.target {
                self.lp = Some(match self.lp {
                    Some(l) => tg + (l - tg) * glide,
                    None => tg,
                });
            } else {
                self.lp = None;
            }
            // note tracking: a new quantised note held for note_min starts
            // a Note on pulse
            if self.voiced {
                if let Some(l) = self.lp {
                    let q = quant(midi(l));
                    if Some(q) != self.note {
                        match self.cand {
                            Some((c, t0)) if c == q => {
                                if self.t - t0 >= note_min {
                                    self.note = Some(q);
                                    self.cand = None;
                                    self.pulse_left = pulse_n;
                                }
                            }
                            _ => self.cand = Some((q, self.t)),
                        }
                    } else {
                        self.cand = None;
                    }
                }
            } else {
                self.cand = None;
                if !hold {
                    self.note = None;
                }
            }
            let lf = self.lp.unwrap_or(l0);
            let nlf = self.note.map(|n| a4.log2() + (n as f64 - 69.0) / 12.0).unwrap_or(lf);
            let m = midi(lf);
            self.buf[pout::PITCH].push(map(lf));
            self.buf[pout::NOTE].push(map(nlf));
            self.buf[pout::CLASS].push(if self.lp.is_some() { (m.rem_euclid(12.0) / 12.0) as f32 } else { 0.0 });
            self.buf[pout::HZ].push(if self.lp.is_some() { (2f64.powf(lf) / 1000.0) as f32 } else { 0.0 });
            self.buf[pout::CONF].push(self.conf as f32);
            self.buf[pout::GATE].push(if self.voiced { 1.0 } else { 0.0 });
            self.buf[pout::NOTE_ON].push(if self.pulse_left > 0 { 1.0 } else { 0.0 });
            self.pulse_left = self.pulse_left.saturating_sub(1);
            self.buf[pout::LEVEL].push(self.level.min(4.0) as f32);
            self.t += 1;
        }
        for b in self.aa.iter_mut() {
            b.sane();
        }
        let mut v = vec![0.0f32; pviz::N];
        v[pviz::MIDI] = self.lp.map(|l| midi(l) as f32).unwrap_or(-1.0);
        v[pviz::CONF] = self.conf as f32;
        v[pviz::GATE] = if self.voiced { 1.0 } else { 0.0 };
        v[pviz::NOTE] = self.note.map(|n| n as f32).unwrap_or(-1.0);
        v[pviz::LEVEL] = self.level as f32;
        self.viz = Some(Viz::Values(v));
    }
}

impl Default for Pitch {
    fn default() -> Self {
        Self::new()
    }
}

impl Module for Pitch {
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
        self.prev = [0.0; pout::N];
    }
    fn take_viz(&mut self) -> Option<Viz> {
        self.viz.take()
    }
    fn process(&mut self, io: &mut Io) {
        if io.n == 0 {
            return;
        }
        let p: Vec<f32> = (0..self.p.0.len()).map(|i| io.pv(&self.p, i).at(0)).collect();
        let (l, r, _) = listen(io, p[px::LISTEN] >= 0.5);
        let x = mix(&l, &r, p[px::CHANNEL].round() as usize, 10f64.powf(p[px::GAIN] as f64 / 20.0));
        self.run(&x, &p);
        let buf = std::mem::take(&mut self.buf);
        to_video(io, &buf, &mut self.prev, &PT_HELD);
        self.buf = buf;
    }
    fn as_any(&mut self) -> &mut dyn std::any::Any {
        self
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const FRAME: usize = 1602;

    fn sp_run(m: &mut Spectrum, x: &[f64]) -> Vec<Vec<f32>> {
        let p: Vec<f32> = m.p.0.iter().map(|q| q.value).collect();
        let mut all = vec![Vec::new(); NB + 3];
        for c in x.chunks(FRAME) {
            m.run(c, &p);
            for o in 0..NB + 3 {
                all[o].extend_from_slice(&m.buf[o]);
            }
        }
        all
    }

    fn sine(f: f64, secs: f64, a: f64) -> Vec<f64> {
        (0..(secs * AUDIO_RATE) as usize).map(|i| a * (std::f64::consts::TAU * f * i as f64 / AUDIO_RATE).sin()).collect()
    }

    #[test]
    fn spectrum_parameter_indices_match() {
        let p = sp_params();
        for (i, k) in [(sx::LISTEN, "listen"), (sx::F_LO, "f_lo"), (sx::OPEN, "open"), (sx::DETECTOR, "detector"), (sx::AUTO, "auto"), (sx::SMOOTH, "smooth"), (sx::OUT_MAX, "out_max")] {
            assert_eq!(p[i].key, k);
        }
        let p = pt_params();
        for (i, k) in [(px::F_MIN, "f_min"), (px::GLIDE, "glide"), (px::ROOT, "root"), (px::NOTE_MIN, "note_min"), (px::OUT_MAX, "out_max")] {
            assert_eq!(p[i].key, k);
        }
    }

    /// A sine lights its own band most; the loudest band and the centroid
    /// follow it from low to high.
    #[test]
    fn a_sine_lights_its_band() {
        let e = edges(50.0, 14000.0);
        let mut last_cent = -1.0;
        for b in 0..NB {
            let fc = (e[b] * e[b + 1]).sqrt();
            let mut m = Spectrum::new();
            let o = sp_run(&mut m, &sine(fc, 0.5, 0.5));
            let lv: Vec<f32> = (0..NB).map(|k| *o[k].last().unwrap()).collect();
            let top = (0..NB).max_by(|&a, &c| lv[a].partial_cmp(&lv[c]).unwrap()).unwrap();
            assert_eq!(top, b, "{fc:.0} Hz: {lv:?}");
            assert!((o[NB].last().unwrap() - b as f32 / 7.0).abs() < 1e-6);
            let c = *o[NB + 1].last().unwrap();
            assert!(c > last_cent, "centroid {c} after {last_cent}");
            last_cent = c;
        }
    }

    /// Flux rises on a new sound and falls while it holds.
    #[test]
    fn flux_marks_changes() {
        let mut x = vec![0.0; (0.3 * AUDIO_RATE) as usize];
        x.extend(sine(1000.0, 0.5, 0.5));
        let mut m = Spectrum::new();
        let o = sp_run(&mut m, &x);
        let f = &o[NB + 2];
        let at = |s: f64| f[(s * AUDIO_RATE) as usize];
        assert!(at(0.25) < 0.01 && at(0.32) > 0.5 && at(0.75) < 0.2, "{} {} {}", at(0.25), at(0.32), at(0.75));
    }

    fn pt_run(m: &mut Pitch, x: &[f64]) -> Vec<Vec<f32>> {
        let p: Vec<f32> = m.p.0.iter().map(|q| q.value).collect();
        let mut all = vec![Vec::new(); pout::N];
        for c in x.chunks(FRAME) {
            m.run(c, &p);
            for o in 0..pout::N {
                all[o].extend_from_slice(&m.buf[o]);
            }
        }
        all
    }

    /// Sines and a sawtooth (harmonics) read at their fundamental; the
    /// pitch class of A is 9/12; noise is unvoiced.
    #[test]
    fn follows_the_fundamental() {
        for f in [82.4, 220.0, 440.0, 1000.0] {
            let mut m = Pitch::new();
            let o = pt_run(&mut m, &sine(f, 0.5, 0.3));
            let hz = *o[pout::HZ].last().unwrap() as f64 * 1000.0;
            assert!((hz / f - 1.0).abs() < 0.005, "{f}: {hz}");
            assert_eq!(*o[pout::GATE].last().unwrap(), 1.0);
        }
        let saw: Vec<f64> = (0..(0.5 * AUDIO_RATE) as usize).map(|i| 0.3 * ((110.0 * i as f64 / AUDIO_RATE).fract() * 2.0 - 1.0)).collect();
        let mut m = Pitch::new();
        let o = pt_run(&mut m, &saw);
        let hz = *o[pout::HZ].last().unwrap() as f64 * 1000.0;
        assert!((hz / 110.0 - 1.0).abs() < 0.01, "saw: {hz}");
        assert!((o[pout::CLASS].last().unwrap() - 9.0 / 12.0).abs() < 0.01);
        let mut seed = 1u32;
        let nz: Vec<f64> = (0..(0.5 * AUDIO_RATE) as usize)
            .map(|_| {
                seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
                0.3 * ((seed >> 8) as f64 / (1u32 << 24) as f64 - 0.5)
            })
            .collect();
        let mut m = Pitch::new();
        let o = pt_run(&mut m, &nz);
        assert_eq!(*o[pout::GATE].last().unwrap(), 0.0);
    }

    /// Three notes in a row: three Note on pulses, the Note output steps;
    /// quantised to C major, a C# reads as C or D.
    #[test]
    fn note_on_per_note_and_scale() {
        let mut x = sine(261.63, 0.3, 0.3);
        x.extend(sine(329.63, 0.3, 0.3));
        x.extend(sine(392.0, 0.3, 0.3));
        let mut m = Pitch::new();
        let o = pt_run(&mut m, &x);
        let on = &o[pout::NOTE_ON];
        let pulses = on.windows(2).filter(|w| w[0] < 0.5 && w[1] >= 0.5).count() + (on[0] >= 0.5) as usize;
        assert_eq!(pulses, 3);
        let mut m = Pitch::new();
        m.p.set("scale", 1.0);
        let p: Vec<f32> = m.p.0.iter().map(|q| q.value).collect();
        for c in sine(277.18, 0.4, 0.3).chunks(FRAME) {
            m.run(c, &p);
        }
        assert!(matches!(m.note, Some(60) | Some(62)), "{:?}", m.note);
    }
}
