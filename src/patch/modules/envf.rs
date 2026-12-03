//! Envelope follower: audio reactivity as control signals.
//!
//! Listens to the sound a cable carries (the programme audio of the Audio
//! source / video Source it comes from) or to the cable's voltage itself,
//! at 48 kHz, and makes control signals at the video sample rate:
//!
//! - **Env**: the level of the chosen band (full / bass / mids / highs /
//!   a custom band-pass), peak or RMS, with attack, hold and release
//!   ballistics, linear or dB scale, optional auto-gain (normalised to a
//!   slowly decaying peak), a floor, a response curve, invert and an
//!   output range. **Low / Mid / High**: the same for each of the three
//!   crossover bands (all three always available).
//! - **Gate**: Env above a threshold (with hysteresis).
//! - **Onset**: a pulse on each detected hit (relative energy rise in the
//!   chosen band(s), adaptive threshold, minimum interval).
//! - **Beat**: the beat clock — a sync pulse on each beat (× a clock ratio:
//!   1/8 … 8 per beat), **Ramp** (0 → 1 over each clock period), **Bar** (a
//!   pulse every N beats) and **BPM** (tempo ÷ 100, volts). The tempo is
//!   detected (autocorrelation of the onset strength over the last 8 s,
//!   within a BPM range), tapped (Tap input / face button) or set by hand;
//!   the beat phase locks to the music (comb filter over the onset history,
//!   corrected gently: Beat alignment).
//! - **ADSR**: an attack / decay / sustain / release envelope triggered by
//!   onsets, beats, bars, the gate or the Trig input (held while high).
//! - **Drive**: a 0 → 1 ramp whose speed follows the level (louder = faster;
//!   the music drives a motion instead of a value).
//!
//! Onset / Beat sync / Bar leave as whole-frame pulses by default (Pulse
//! timing), so modules that look once per frame or at one line see each.
//!
//! The analysis runs at the audio rate; the outputs are interpolated
//! (levels) or held (pulses, ramps) to the video sample rate.

use super::adsr::{Adsr, AdsrK};
use super::desc;
use crate::patch::{port, Category, Desc, Io, Module, Port, Viz};
use crate::stage::{Param, ParamSet, AUDIO_RATE};
use crate::standard::Standard;

const INS: [Port; 4] = [port("in", "In"), port("in_r", "In R"), port("tap", "Tap / reset"), port("trig", "Trig")];

/// Output indices.
pub mod out {
    pub const ENV: usize = 0;
    pub const LOW: usize = 1;
    pub const MID: usize = 2;
    pub const HIGH: usize = 3;
    pub const GATE: usize = 4;
    pub const ONSET: usize = 5;
    pub const BEAT: usize = 6;
    pub const RAMP: usize = 7;
    pub const BAR: usize = 8;
    pub const BPM: usize = 9;
    pub const ADSR: usize = 10;
    pub const DRIVE: usize = 11;
    pub const N: usize = 12;
}

const OUTS: [Port; out::N] = [
    port("env", "Env"),
    port("low", "Low"),
    port("mid", "Mid"),
    port("high", "High"),
    port("gate", "Gate"),
    port("onset", "Onset"),
    port("beat", "Beat sync"),
    port("ramp", "Beat ramp"),
    port("bar", "Bar"),
    port("bpm", "BPM ÷100"),
    port("adsr", "ADSR"),
    port("drive", "Drive"),
];

/// Outputs held (not interpolated) to the video rate: pulses and ramps.
const HELD: [bool; out::N] = [false, false, false, false, true, true, true, true, true, false, false, true];

/// What the face shows (`Viz::Values`, in this order).
pub mod viz {
    pub const ENV: usize = 0;
    pub const LOW: usize = 1;
    pub const MID: usize = 2;
    pub const HIGH: usize = 3;
    pub const GATE: usize = 4;
    /// Onset / beat / bar pulses so far (counts: a change = a pulse).
    pub const ONSET: usize = 5;
    pub const BEAT: usize = 6;
    pub const BAR: usize = 7;
    pub const BPM: usize = 8;
    /// Tempo confidence (0…1), −1 = no estimate yet.
    pub const CONF: usize = 9;
    pub const ADSR: usize = 10;
    pub const RAMP: usize = 11;
    /// Beat within the bar (0-based).
    pub const BEAT_IN_BAR: usize = 12;
    pub const THRESH: usize = 13;
    pub const N: usize = 14;
}

pub const BANDS: &[&str] = &["Full", "Bass", "Mids", "Highs", "Custom band"];
pub const ONSET_BANDS: &[&str] = &["Full", "Bass", "Mids", "Highs", "All bands (sum)"];
pub const TEMPO_MODES: &[&str] = &["Detect", "Tap", "Manual"];
pub const RATIOS: &[&str] = &["1/8", "1/4", "1/2", "1", "2", "3", "4", "8"];
const RATIO_V: [f64; 8] = [0.125, 0.25, 0.5, 1.0, 2.0, 3.0, 4.0, 8.0];
pub const ADSR_SRC: &[&str] = &["Onset", "Beat", "Bar", "Gate", "Trig input"];
/// How the Onset / Beat sync / Bar pulses leave the module. Whole frames:
/// each pulse is high for whole frames (its width rounded to frames, at
/// least one), starting with the frame its event falls in — every module
/// reading it sees it, also those that look once per frame or at one line
/// (an Oscilloscope, a frame-rate parameter). Exact: high for the pulse
/// width from the event's audio time — a band of lines within a frame, so
/// a reader looking at one moment of the frame misses it whenever the band
/// is elsewhere (the beats seemed to skip).
pub const PULSE_TIMING: &[&str] = &["Whole frames (every module sees each pulse)", "Exact (audio time, part of a frame)"];

/// Onset analysis hop (audio samples): 2.7 ms at 48 kHz.
const HOP: usize = 128;
/// Onset-strength history kept for the tempo analysis (s).
const HIST_S: f64 = 8.0;
/// Tempo analysis interval (s) and the history needed first (s).
const ANALYSE_S: f64 = 0.5;
const MIN_HIST_S: f64 = 3.0;

/// The parameters (keys, in order; read by index once per frame).
fn params() -> Vec<Param> {
    vec![
        // input
        Param::choice("listen", "Listen to", &["Sound carried by the cable", "Cable voltage"], 0).in_group("Input"),
        Param::choice("channel", "Channel", &["Mono (L+R)", "Left", "Right", "Side (L−R)"], 0).in_group("Input"),
        Param::float("gain", "Gain", -24.0, 48.0, 0.0, "dB").in_group("Input"),
        // band
        Param::choice("band", "Band", BANDS, 0).in_group("Band"),
        Param::log("x_lo", "Bass / mids split", 40.0, 1000.0, 200.0, "Hz").in_group("Band"),
        Param::log("x_hi", "Mids / highs split", 500.0, 12000.0, 2500.0, "Hz").in_group("Band"),
        Param::log("bp_f", "Custom centre", 20.0, 16000.0, 1000.0, "Hz").in_group("Band"),
        Param::log("bp_q", "Custom Q", 0.3, 20.0, 1.0, "").in_group("Band"),
        // follower
        Param::choice("detector", "Detector", &["Peak", "RMS"], 0).in_group("Follower"),
        Param::log("rms_win", "RMS window", 1.0, 300.0, 20.0, "ms").in_group("Follower"),
        Param::log("attack", "Attack", 0.1, 1000.0, 5.0, "ms").in_group("Follower"),
        Param::float("hold", "Hold", 0.0, 1000.0, 0.0, "ms").in_group("Follower"),
        Param::log("release", "Release", 1.0, 5000.0, 150.0, "ms").in_group("Follower"),
        Param::choice("scale", "Scale", &["Linear", "Decibels"], 0).in_group("Follower"),
        Param::float("range_db", "dB range", 12.0, 96.0, 48.0, "dB").in_group("Follower"),
        Param::toggle("auto", "Auto-gain", false).in_group("Follower"),
        Param::log("auto_t", "Auto-gain memory", 0.5, 60.0, 8.0, "s").in_group("Follower"),
        Param::float("auto_max", "Auto-gain max", 0.0, 60.0, 24.0, "dB").in_group("Follower"),
        Param::float("floor", "Floor", 0.0, 0.9, 0.0, "").in_group("Follower"),
        Param::log("curve", "Curve", 0.25, 4.0, 1.0, "").in_group("Follower"),
        Param::toggle("invert", "Invert", false).in_group("Follower"),
        Param::float("out_min", "Output min", -2.0, 2.0, 0.0, "V").in_group("Follower"),
        Param::float("out_max", "Output max", -2.0, 2.0, 1.0, "V").in_group("Follower"),
        // gate
        Param::float("thresh", "Gate threshold", 0.0, 1.0, 0.3, "").in_group("Gate"),
        Param::float("hyst", "Gate hysteresis", 0.0, 0.5, 0.05, "").in_group("Gate"),
        // onsets
        Param::choice("onset_band", "Onset band", ONSET_BANDS, 4).in_group("Onsets"),
        Param::float("sens", "Onset sensitivity", 0.0, 1.0, 0.5, "").in_group("Onsets"),
        Param::log("retrig", "Onset min. interval", 20.0, 1000.0, 100.0, "ms").in_group("Onsets"),
        Param::log("pulse", "Pulse width", 1.0, 200.0, 20.0, "ms").in_group("Onsets"),
        Param::choice("pulse_t", "Pulse timing", PULSE_TIMING, 0).in_group("Onsets"),
        // tempo
        Param::choice("tempo", "Tempo", TEMPO_MODES, 0).in_group("Tempo"),
        Param::float("bpm", "Manual BPM", 30.0, 300.0, 120.0, "BPM").in_group("Tempo"),
        Param::float("bpm_min", "Detect from", 40.0, 240.0, 80.0, "BPM").in_group("Tempo"),
        Param::float("bpm_max", "Detect up to", 60.0, 300.0, 160.0, "BPM").in_group("Tempo"),
        Param::toggle("hold_bpm", "Hold tempo", false).in_group("Tempo"),
        Param::float("align", "Beat alignment", 0.0, 1.0, 0.5, "").in_group("Tempo"),
        Param::choice("ratio", "Clock ×", RATIOS, 3).in_group("Tempo"),
        Param::int("bar", "Beats per bar", 1, 16, 4).in_group("Tempo"),
        Param::float("nudge", "Phase offset", -0.5, 0.5, 0.0, "beat").in_group("Tempo"),
        // ADSR
        Param::choice("a_src", "ADSR trigger", ADSR_SRC, 0).in_group("ADSR"),
        Param::log("a_a", "Attack", 0.1, 5000.0, 5.0, "ms").in_group("ADSR"),
        Param::log("a_d", "Decay", 1.0, 5000.0, 200.0, "ms").in_group("ADSR"),
        Param::float("a_s", "Sustain", 0.0, 1.0, 0.5, "").in_group("ADSR"),
        Param::log("a_r", "Release", 1.0, 10000.0, 300.0, "ms").in_group("ADSR"),
        Param::log("a_gate", "Gate time (pulse triggers)", 1.0, 5000.0, 100.0, "ms").in_group("ADSR"),
        Param::choice("a_curve", "ADSR curve", &["Linear", "Exponential"], 1).in_group("ADSR"),
        Param::toggle("a_vel", "Velocity (level at trigger)", false).in_group("ADSR"),
        Param::choice("a_retrig", "Retrigger", &["From current level", "From zero"], 0).in_group("ADSR"),
        // drive
        Param::float("drive", "Drive speed (full level)", -10.0, 10.0, 1.0, "/s").in_group("Drive"),
    ]
}

/// Parameter indices (the order of `params()`).
mod ix {
    pub const LISTEN: usize = 0;
    pub const CHANNEL: usize = 1;
    pub const GAIN: usize = 2;
    pub const BAND: usize = 3;
    pub const X_LO: usize = 4;
    pub const X_HI: usize = 5;
    pub const BP_F: usize = 6;
    pub const BP_Q: usize = 7;
    pub const DETECTOR: usize = 8;
    pub const RMS_WIN: usize = 9;
    pub const ATTACK: usize = 10;
    pub const HOLD: usize = 11;
    pub const RELEASE: usize = 12;
    pub const SCALE: usize = 13;
    pub const RANGE_DB: usize = 14;
    pub const AUTO: usize = 15;
    pub const AUTO_T: usize = 16;
    pub const AUTO_MAX: usize = 17;
    pub const FLOOR: usize = 18;
    pub const CURVE: usize = 19;
    pub const INVERT: usize = 20;
    pub const OUT_MIN: usize = 21;
    pub const OUT_MAX: usize = 22;
    pub const THRESH: usize = 23;
    pub const HYST: usize = 24;
    pub const ONSET_BAND: usize = 25;
    pub const SENS: usize = 26;
    pub const RETRIG: usize = 27;
    pub const PULSE: usize = 28;
    pub const PULSE_T: usize = 29;
    pub const TEMPO: usize = 30;
    pub const BPM: usize = 31;
    pub const BPM_MIN: usize = 32;
    pub const BPM_MAX: usize = 33;
    pub const HOLD_BPM: usize = 34;
    pub const ALIGN: usize = 35;
    pub const RATIO: usize = 36;
    pub const BAR: usize = 37;
    pub const NUDGE: usize = 38;
    pub const A_SRC: usize = 39;
    pub const A_A: usize = 40;
    pub const A_D: usize = 41;
    pub const A_S: usize = 42;
    pub const A_R: usize = 43;
    pub const A_GATE: usize = 44;
    pub const A_CURVE: usize = 45;
    pub const A_VEL: usize = 46;
    pub const A_RETRIG: usize = 47;
    pub const DRIVE: usize = 48;
}

/// Second-order section (RBJ cookbook), transposed direct form II.
#[derive(Clone, Copy, Default)]
struct Bq {
    b0: f64,
    b1: f64,
    b2: f64,
    a1: f64,
    a2: f64,
    z1: f64,
    z2: f64,
}

#[derive(Clone, Copy)]
enum BqKind {
    Low,
    High,
    Band,
}

impl Bq {
    /// New coefficients (the state carries on: no click on a knob turn).
    fn set(&mut self, kind: BqKind, f: f64, q: f64, fs: f64) {
        let f = f.clamp(1.0, 0.45 * fs);
        let w = std::f64::consts::TAU * f / fs;
        let (s, c) = w.sin_cos();
        let al = s / (2.0 * q.max(0.05));
        let (b0, b1, b2) = match kind {
            BqKind::Low => ((1.0 - c) / 2.0, 1.0 - c, (1.0 - c) / 2.0),
            BqKind::High => ((1.0 + c) / 2.0, -(1.0 + c), (1.0 + c) / 2.0),
            // constant 0 dB peak gain
            BqKind::Band => (al, 0.0, -al),
        };
        let a0 = 1.0 + al;
        self.b0 = b0 / a0;
        self.b1 = b1 / a0;
        self.b2 = b2 / a0;
        self.a1 = -2.0 * c / a0;
        self.a2 = (1.0 - al) / a0;
    }
    #[inline]
    fn run(&mut self, x: f64) -> f64 {
        let y = self.b0 * x + self.z1;
        self.z1 = self.b1 * x - self.a1 * y + self.z2;
        self.z2 = self.b2 * x - self.a2 * y;
        if !y.is_finite() {
            self.z1 = 0.0;
            self.z2 = 0.0;
            return 0.0;
        }
        y
    }
}

/// Follower constants for this frame.
#[derive(Clone, Copy)]
struct Ballistics {
    rms: bool,
    rms_c: f64,
    att: f64,
    rel: f64,
    hold_n: u32,
    gain: f64,
    db: bool,
    range: f64,
    auto: bool,
    auto_c: f64,
    /// Auto-gain: the smallest peak it divides by (1 / its most gain).
    auto_floor: f64,
    floor: f64,
    curve: f64,
}

/// One band's follower (level detector, ballistics, auto-gain peak).
#[derive(Clone, Default)]
struct Follow {
    ms: f64,
    e: f64,
    hold: u32,
    peak: f64,
}

impl Follow {
    /// The level (detector + attack / hold / release).
    #[inline]
    fn level(&mut self, x: f64, k: &Ballistics) -> f64 {
        let lvl = if k.rms {
            self.ms += (x * x - self.ms) * k.rms_c;
            self.ms.max(0.0).sqrt()
        } else {
            x.abs()
        };
        if lvl > self.e {
            self.e = lvl + (self.e - lvl) * k.att;
            self.hold = k.hold_n;
        } else if self.hold > 0 {
            self.hold -= 1;
        } else {
            self.e = lvl + (self.e - lvl) * k.rel;
        }
        if !self.e.is_finite() {
            self.e = 0.0;
        }
        self.e
    }
    /// Level -> 0…1: gain, scale, auto-gain, floor, curve.
    #[inline]
    fn shape(&mut self, e: f64, k: &Ballistics) -> f64 {
        let mut v = e * k.gain;
        if k.db {
            v = ((20.0 * v.max(1e-12).log10() + k.range) / k.range).clamp(0.0, 1.0);
        }
        if k.auto {
            self.peak = v.max(self.peak * k.auto_c);
            // (at most Auto-gain max: quiet passages and the noise floor
            // are not pulled up to full scale)
            v /= self.peak.max(k.auto_floor);
        }
        let v = ((v - k.floor) / (1.0 - k.floor)).clamp(0.0, 1.0);
        if k.curve == 1.0 {
            v
        } else {
            v.powf(k.curve)
        }
    }
}

/// Tempo estimate from the onset-strength history `o` (oldest first) at
/// `hr` values per second, within [bmin, bmax] BPM: (BPM, confidence 0…1,
/// fraction of a beat elapsed since the last beat at the end of `o`).
fn analyse_tempo(o: &[f32], hr: f64, bmin: f64, bmax: f64, fixed_bpm: Option<f64>) -> Option<(f64, f64, f64)> {
    let n = o.len();
    if n < 64 {
        return None;
    }
    let mean = o.iter().map(|&v| v as f64).sum::<f64>() / n as f64;
    let x: Vec<f64> = o.iter().map(|&v| v as f64 - mean).collect();
    // the tempo search on the strength at half the rate (a quarter of the
    // work; the period is refined between lags below)
    let xa: Vec<f64> = x.chunks_exact(2).map(|c| 0.5 * (c[0] + c[1])).collect();
    let (na, ha) = (xa.len(), hr / 2.0);
    let (bmin, bmax) = (bmin.min(bmax).max(1.0), bmax.max(bmin).max(1.0));
    let lmin = ((60.0 * ha / bmax).floor() as usize).max(2);
    let lmax = ((60.0 * ha / bmin).ceil() as usize).min(na / 2 - 1);
    if lmax <= lmin + 1 {
        return None;
    }
    // autocorrelation up to twice the longest lag (harmonic enhancement)
    let top = (2 * lmax + 2).min(na - 1);
    let ac: Vec<f64> = (0..=top).map(|l| xa[l..].iter().zip(&xa[..na - l]).map(|(a, b)| a * b).sum::<f64>() / (na - l) as f64).collect();
    if ac[0] <= 1e-12 {
        return None;
    }
    let at = |l: f64| -> f64 {
        let i = l.floor() as usize;
        if i + 1 > top {
            return 0.0;
        }
        let f = l - i as f64;
        ac[i] + f * (ac[i + 1] - ac[i])
    };
    // a period that also repeats at twice its length and is split in half
    // by events scores higher (the beat over its subdivisions and over
    // 1½-beat lags of a half-beat pulse), weighted a little towards the
    // middle of the range (log-Gaussian, one octave wide)
    let mid = (bmin * bmax).sqrt();
    let score = |l: f64| {
        let b = 60.0 * ha / l;
        let prior = (-0.5 * (b / mid).log2().powi(2)).exp();
        prior * (at(l) + 0.5 * at(2.0 * l) + 0.5 * at(0.5 * l))
    };
    let (lf, conf) = match fixed_bpm {
        Some(b) => {
            let l = 60.0 * ha / b.max(1.0);
            (l, score(l) / (2.0 * ac[0]))
        }
        None => {
            let s: Vec<f64> = (lmin..=lmax).map(|l| score(l as f64)).collect();
            let (bi, &bs) = s.iter().enumerate().max_by(|a, b| a.1.partial_cmp(b.1).unwrap_or(std::cmp::Ordering::Equal))?;
            // parabolic refinement between the neighbours
            let mut lf = (lmin + bi) as f64;
            if bi > 0 && bi + 1 < s.len() {
                let (a, b, c) = (s[bi - 1], s[bi], s[bi + 1]);
                let den = a - 2.0 * b + c;
                if den < 0.0 {
                    lf += (0.5 * (a - c) / den).clamp(-0.5, 0.5);
                }
            }
            (lf, bs / (2.0 * ac[0]))
        }
    };
    // (back to full-rate hops)
    let lf = 2.0 * lf;
    // beat phase: the offset whose comb of beats (recent ones weighted
    // most) collects the most onset strength
    let oi = |t: f64| -> f64 {
        if t < 0.0 {
            return 0.0;
        }
        let i = t.floor() as usize;
        if i + 1 >= n {
            return x[n - 1];
        }
        let f = t - i as f64;
        x[i] + f * (x[i + 1] - x[i])
    };
    let steps = lf.ceil() as usize;
    let mut best = (f64::MIN, 0.0);
    for ph in 0..steps {
        let mut c = 0.0;
        let mut w = 1.0;
        let mut t = (n - 1) as f64 - ph as f64;
        while t >= 0.0 {
            c += w * oi(t);
            w *= 0.85;
            t -= lf;
        }
        if c > best.0 {
            best = (c, ph as f64);
        }
    }
    // hop t is centred half a hop before its end
    let frac = ((best.1 + 0.5) / lf).rem_euclid(1.0);
    Some((60.0 * hr / lf, conf.clamp(0.0, 1.0), frac))
}

pub struct EnvF {
    d: Desc,
    p: ParamSet,
    fs: f64,
    // filters: bass LP, mids HP + LP, highs HP, custom BP
    lp_lo: Bq,
    hp_lo: Bq,
    lp_hi: Bq,
    hp_hi: Bq,
    bp: Bq,
    /// Followers: full, bass, mids, highs, custom.
    fol: [Follow; 5],
    gate: bool,
    // onset analysis
    hop_n: usize,
    /// Per band (full, bass, mids, highs): the power smoothed by two 5 ms
    /// one-poles (no ripple from low tones: a hop is shorter than their
    /// period).
    pow1: [f64; 4],
    pow2: [f64; 4],
    e_ref: [f64; 4],
    e_lt: [f64; 4],
    hist: std::collections::VecDeque<f32>,
    od: [f32; 2],
    since_onset: u64,
    since_analyse: usize,
    // tempo
    bpm_det: Option<f64>,
    cand: (f64, u32),
    conf: f64,
    taps: Vec<f64>,
    last_tap: Option<u64>,
    bpm_tap: Option<f64>,
    /// Beats travelled (the beat clock), pending phase correction (beats).
    beats: f64,
    pending: f64,
    last_clock: i64,
    bar_ref: f64,
    last_bar: i64,
    // pulses left (samples)
    pul: [u32; 3],
    /// Onset / beat / bar pulses so far (the face lights one when its count
    /// changes: none stays lit while paused, none is missed between redraws).
    pulses: [u32; 3],
    adsr: Adsr,
    adsr_gate: u32,
    /// The ADSR trigger source of the last frame (a change releases).
    a_src_prev: usize,
    drive: f64,
    /// Audio samples processed (stream clock).
    t: u64,
    tap_prev: f32,
    trig_prev: f32,
    /// Face tap button: the last counter seen (set_data "tap:N").
    face_tap: Option<u64>,
    face_tap_new: bool,
    /// This frame's outputs at the audio rate and the last sample of the
    /// previous frame (the interpolation runs on from it).
    buf: Vec<Vec<f32>>,
    prev: [f32; out::N],
    /// Onset / beat / bar pulses as whole frames (Pulse timing: Whole frames).
    fpul: [FramePulse; 3],
    viz: Option<Viz>,
}

/// A pulse output made of whole frames: each event makes `w` frames high.
/// An event arriving while a pulse is high (or right after one) ends it:
/// one low frame, then its own pulse — every event gives its own rising
/// edge, at most a frame late (events faster than half the frame rate:
/// up to two wait, more are dropped).
#[derive(Clone, Copy, Default)]
struct FramePulse {
    /// High frames still to come of the current pulse.
    left: u32,
    /// Events not yet sent.
    queued: u32,
    was_high: bool,
}

impl FramePulse {
    /// This frame: `ev` new events, pulses `w` frames wide; true = high.
    fn frame(&mut self, ev: u32, w: u32) -> bool {
        self.queued = (self.queued + ev).min(2);
        let high = if self.queued > 0 {
            if self.was_high {
                // the gap before the next pulse
                self.left = 0;
                false
            } else {
                self.queued -= 1;
                self.left = w.max(1) - 1;
                true
            }
        } else if self.left > 0 {
            self.left -= 1;
            true
        } else {
            false
        };
        self.was_high = high;
        high
    }
}

impl EnvF {
    pub fn new() -> Self {
        let d = Desc {
            frame_only: true,
            modulatable: true,
            // the sound carried by the cable into In
            audio_in: Some(0),
            ..desc(
                "envf",
                Category::Process,
                "Envelope follower / beat detector: listens to the sound a cable carries (an Audio source's or a video Source's sound) — or, set to Cable voltage, to the cable's own signal — and makes control signals: Env (level of the chosen band, peak or RMS, attack / hold / release, linear or dB, auto-gain, floor, curve, invert, output range), Low / Mid / High band levels, Gate, Onset pulses, a Beat sync pulse with Ramp, Bar and BPM (detected, tapped or manual; the beat locks to the music), an ADSR envelope and Drive (a ramp that runs faster when louder). Tap / reset: tap tempo (Tap mode), otherwise a pulse puts the beat (and bar) here. Trig: ADSR gate (held while high).",
                &INS,
                &OUTS,
                None,
            )
        };
        EnvF {
            d,
            p: ParamSet::new(params()),
            fs: AUDIO_RATE,
            lp_lo: Bq::default(),
            hp_lo: Bq::default(),
            lp_hi: Bq::default(),
            hp_hi: Bq::default(),
            bp: Bq::default(),
            fol: Default::default(),
            gate: false,
            hop_n: 0,
            pow1: [0.0; 4],
            pow2: [0.0; 4],
            e_ref: [0.0; 4],
            e_lt: [0.0; 4],
            hist: std::collections::VecDeque::new(),
            od: [0.0; 2],
            since_onset: u64::MAX / 2,
            since_analyse: 0,
            bpm_det: None,
            cand: (0.0, 0),
            conf: -1.0,
            taps: Vec::new(),
            last_tap: None,
            bpm_tap: None,
            beats: 0.0,
            pending: 0.0,
            last_clock: -1,
            bar_ref: 0.0,
            last_bar: -1,
            pul: [0; 3],
            pulses: [0; 3],
            adsr: Adsr::default(),
            adsr_gate: 0,
            a_src_prev: 0,
            drive: 0.0,
            t: 0,
            tap_prev: 0.0,
            trig_prev: 0.0,
            face_tap: None,
            face_tap_new: false,
            buf: vec![Vec::new(); out::N],
            prev: [0.0; out::N],
            fpul: [FramePulse::default(); 3],
            viz: None,
        }
    }

    /// The tempo the clock runs at now.
    fn bpm_now(&self, mode: usize, manual: f64) -> f64 {
        match mode {
            0 => self.bpm_det.unwrap_or(manual),
            1 => self.bpm_tap.unwrap_or(manual),
            _ => manual,
        }
    }

    /// A tap (Tap input / face button) at stream sample `self.t`.
    fn tap(&mut self, tap_mode: bool, nudge: f64) {
        // a new run of taps (or a reset pulse outside Tap mode) restarts the
        // bar; the following taps only set the tempo and the beat
        let mut first = true;
        if tap_mode {
            if let Some(l) = self.last_tap {
                let iv = (self.t - l) as f64 / self.fs;
                if (0.15..2.5).contains(&iv) {
                    first = false;
                    self.taps.push(iv);
                    if self.taps.len() > 4 {
                        self.taps.remove(0);
                    }
                    let avg = self.taps.iter().sum::<f64>() / self.taps.len() as f64;
                    self.bpm_tap = Some((60.0 / avg).clamp(30.0, 300.0));
                } else {
                    self.taps.clear();
                }
            }
            self.last_tap = Some(self.t);
        }
        // the beat (and the bar) is here
        let b = (self.beats + nudge).round() - nudge;
        let back = b < self.beats;
        self.beats = b;
        self.pending = 0.0;
        if first {
            self.bar_ref = b + nudge;
            if back {
                // (a pulse already fired for this beat: no second one)
                self.last_bar = 0;
            } else {
                self.last_bar = -1;
            }
        }
    }

    /// Pulse timing Whole frames: after `run` of a frame `frame_s` long
    /// (`before` = the pulse counts before it), the Onset / Beat / Bar
    /// outputs become whole-frame pulses (width rounded to frames, at least
    /// one) for this frame's events.
    fn frame_pulses(&mut self, before: [u32; 3], frame_s: f64, p: &[f32]) {
        if p[ix::PULSE_T] >= 0.5 {
            return;
        }
        let w = ((p[ix::PULSE] as f64 / 1000.0 / frame_s).round() as u32).max(1);
        for (j, o) in [(0, out::ONSET), (1, out::BEAT), (2, out::BAR)] {
            let ev = self.pulses[j].wrapping_sub(before[j]) & 0xFF_FFFF;
            let high = self.fpul[j].frame(ev, w);
            self.buf[o].fill(if high { 1.0 } else { 0.0 });
        }
    }

    /// Feed one audio-rate frame (`l`, `r`: the input; `taps` / `trigs`:
    /// (audio sample, rising) edges of the Tap and Trig inputs); fills
    /// `self.buf`. `p` = the parameter values for this frame.
    fn run(&mut self, l: &[f32], r: &[f32], taps: &[usize], trigs: &[(usize, bool)], p: &[f32]) {
        let na = l.len();
        let fs = self.fs;
        let ms = fs / 1000.0;
        let pi = |i: usize| p.get(i).copied().unwrap_or(0.0) as f64;
        let ch = pi(ix::CHANNEL).round() as usize;
        let band = pi(ix::BAND).round() as usize;
        // filters (coefficients once per frame)
        let (x_lo, x_hi) = (pi(ix::X_LO), pi(ix::X_HI).max(pi(ix::X_LO) * 1.01));
        let bw = std::f64::consts::FRAC_1_SQRT_2;
        self.lp_lo.set(BqKind::Low, x_lo, bw, fs);
        self.hp_lo.set(BqKind::High, x_lo, bw, fs);
        self.lp_hi.set(BqKind::Low, x_hi, bw, fs);
        self.hp_hi.set(BqKind::High, x_hi, bw, fs);
        self.bp.set(BqKind::Band, pi(ix::BP_F), pi(ix::BP_Q), fs);
        let k = Ballistics {
            rms: pi(ix::DETECTOR) >= 0.5,
            rms_c: 1.0 - (-1.0 / (pi(ix::RMS_WIN).max(0.01) * ms)).exp(),
            att: (-1.0 / (pi(ix::ATTACK).max(0.01) * ms)).exp(),
            rel: (-1.0 / (pi(ix::RELEASE).max(0.01) * ms)).exp(),
            hold_n: (pi(ix::HOLD).max(0.0) * ms) as u32,
            gain: 10f64.powf(pi(ix::GAIN) / 20.0),
            db: pi(ix::SCALE) >= 0.5,
            range: pi(ix::RANGE_DB).max(1.0),
            auto: pi(ix::AUTO) >= 0.5,
            auto_c: (-1.0 / (pi(ix::AUTO_T).max(0.01) * fs)).exp(),
            auto_floor: 10f64.powf(-pi(ix::AUTO_MAX).max(0.0) / 20.0),
            floor: pi(ix::FLOOR).clamp(0.0, 0.99),
            curve: pi(ix::CURVE).max(0.01),
        };
        let invert = pi(ix::INVERT) >= 0.5;
        let (omin, omax) = (pi(ix::OUT_MIN), pi(ix::OUT_MAX));
        let range = |v: f64| (omin + (omax - omin) * if invert { 1.0 - v } else { v }) as f32;
        let (thr, hy) = (pi(ix::THRESH), pi(ix::HYST) * 0.5);
        // open above thr + hy, closed below thr − hy (kept above zero: a
        // low threshold's gate still closes on silence)
        let (g_open, g_close) = (thr + hy, (thr - hy).max(1e-4));
        let onset_band = pi(ix::ONSET_BAND).round() as usize;
        let sens = pi(ix::SENS).clamp(0.0, 1.0);
        let retrig = (pi(ix::RETRIG).max(1.0) * ms) as u64;
        let pulse_n = ((pi(ix::PULSE).max(0.1) * ms) as u32).max(1);
        let mode = pi(ix::TEMPO).round() as usize;
        let manual = pi(ix::BPM).clamp(1.0, 1000.0);
        let (bmin, bmax) = (pi(ix::BPM_MIN), pi(ix::BPM_MAX));
        let hold_bpm = pi(ix::HOLD_BPM) >= 0.5;
        let align = pi(ix::ALIGN).clamp(0.0, 1.0);
        let ratio = RATIO_V[(pi(ix::RATIO).round() as usize).min(RATIO_V.len() - 1)];
        let bar_n = pi(ix::BAR).round().max(1.0);
        let nudge = pi(ix::NUDGE);
        let a_src = pi(ix::A_SRC).round() as usize;
        let ak = AdsrK::new(pi(ix::A_A) * ms, pi(ix::A_D) * ms, pi(ix::A_S).clamp(0.0, 1.0), pi(ix::A_R) * ms, pi(ix::A_CURVE) >= 0.5, pi(ix::A_RETRIG) >= 0.5);
        let a_gate_n = (pi(ix::A_GATE).max(0.1) * ms) as u32;
        let a_vel = pi(ix::A_VEL) >= 0.5;
        // another trigger source: a gate held by the old one is let go
        if a_src != self.a_src_prev {
            self.adsr.gate_off(&ak);
            self.adsr_gate = 0;
            self.a_src_prev = a_src;
        }
        let drive = pi(ix::DRIVE);
        let hr = fs / HOP as f64;
        let hist_max = (HIST_S * hr) as usize;
        let analyse_every = (ANALYSE_S * hr) as usize;
        // phase corrections spread over ~a quarter second
        let corr_c = 1.0 - (-1.0 / (0.25 * fs)).exp();
        // onset energy smoothing per hop: reference ~30 ms, long-term ~2 s
        let ref_c = 1.0 - (-(HOP as f64) / (0.03 * fs)).exp();
        let lt_c = 1.0 - (-(HOP as f64) / (2.0 * fs)).exp();
        let pow_c = 1.0 - (-1.0 / (0.005 * fs)).exp();
        // onset threshold: mean + kσ + δ of the recent onset strength
        let (kk, dd) = (0.5 + 3.0 * (1.0 - sens), 0.02 + 0.4 * (1.0 - sens));
        let win = (0.4 * hr) as usize;

        for b in &mut self.buf {
            b.clear();
            b.reserve(na);
        }
        let (mut ti, mut gi) = (0usize, 0usize);
        for i in 0..na {
            let (a, b) = (l[i] as f64, r[i] as f64);
            let x = match ch {
                1 => a,
                2 => b,
                3 => 0.5 * (a - b),
                _ => 0.5 * (a + b),
            };
            // bands
            let bass = self.lp_lo.run(x);
            let mid = self.lp_hi.run(self.hp_lo.run(x));
            let high = self.hp_hi.run(x);
            let cust = if band == 4 { self.bp.run(x) } else { 0.0 };
            let lv = [x, bass, mid, high, cust];
            let mut v = [0.0f64; 5];
            for (j, &s) in lv.iter().enumerate() {
                if j == 4 && band != 4 {
                    continue;
                }
                let e = self.fol[j].level(s, &k);
                v[j] = self.fol[j].shape(e, &k);
            }
            let main = v[band.min(4)];
            // gate
            if self.gate {
                if main < g_close {
                    self.gate = false;
                }
            } else if main > g_open {
                self.gate = true;
            }
            let mut onset = false;
            // onset strength per hop
            for (j, &s) in lv[..4].iter().enumerate() {
                self.pow1[j] += (s * s - self.pow1[j]) * pow_c;
                self.pow2[j] += (self.pow1[j] - self.pow2[j]) * pow_c;
            }
            self.hop_n += 1;
            self.since_onset = self.since_onset.saturating_add(1);
            if self.hop_n == HOP {
                // onset strength per band: the rise of its amplitude over its
                // recent average, relative to the whole sound's long-term
                // level, log-compressed (loud hits count more than quiet
                // ones, quiet passages still register)
                let mut d = [0.0f64; 4];
                let e_full = self.pow2[0];
                self.e_lt[0] += (e_full - self.e_lt[0]) * lt_c;
                let lt = self.e_lt[0].sqrt() + 1e-5;
                for j in 0..4 {
                    let e = self.pow2[j];
                    if j > 0 {
                        self.e_lt[j] += (e - self.e_lt[j]) * lt_c;
                    }
                    let rise = (e.sqrt() - self.e_ref[j].sqrt()).max(0.0);
                    d[j] = (1.0 + 10.0 * rise / lt).ln();
                    self.e_ref[j] += (e - self.e_ref[j]) * ref_c;
                }
                self.hop_n = 0;
                let o = match onset_band {
                    0..=3 => d[onset_band],
                    _ => d[1] + d[2] + d[3],
                } as f32;
                // peak pick (one hop late): a local maximum above threshold
                let n = self.hist.len();
                let w = win.min(n);
                if w > 4 {
                    let s = self.hist.iter().skip(n - w).map(|&v| v as f64);
                    let mean = s.clone().sum::<f64>() / w as f64;
                    let var = s.map(|v| (v - mean) * (v - mean)).sum::<f64>() / w as f64;
                    let th = mean + kk * var.sqrt() + dd;
                    let p1 = self.od[1] as f64;
                    if p1 > th && p1 >= self.od[0] as f64 && p1 > o as f64 && self.since_onset >= retrig {
                        onset = true;
                        self.since_onset = 0;
                    }
                }
                self.od = [self.od[1], o];
                self.hist.push_back(o);
                while self.hist.len() > hist_max {
                    self.hist.pop_front();
                }
                // tempo / phase analysis
                self.since_analyse += 1;
                if self.since_analyse >= analyse_every && self.hist.len() as f64 >= MIN_HIST_S * hr && mode != 1 {
                    self.since_analyse = 0;
                    let o: Vec<f32> = self.hist.iter().copied().collect();
                    let fixed = if mode == 2 || hold_bpm { Some(self.bpm_now(mode, manual)) } else { None };
                    if let Some((est, conf, frac)) = analyse_tempo(&o, hr, bmin, bmax, fixed) {
                        self.conf = conf;
                        if fixed.is_none() && conf > 0.05 {
                            match self.bpm_det {
                                None => self.bpm_det = Some(est),
                                Some(cur) if (est / cur - 1.0).abs() < 0.03 => {
                                    self.bpm_det = Some(cur + 0.3 * (est - cur));
                                    self.cand.1 = 0;
                                }
                                Some(_) => {
                                    // a new tempo: taken when it persists
                                    if self.cand.1 > 0 && (est / self.cand.0 - 1.0).abs() < 0.03 {
                                        self.cand.1 += 1;
                                    } else {
                                        self.cand = (est, 1);
                                    }
                                    if self.cand.1 >= 3 {
                                        self.bpm_det = Some(est);
                                        self.cand.1 = 0;
                                    }
                                }
                            }
                        }
                        // the beat phase towards the music's
                        if conf > 0.05 && align > 0.0 {
                            let now = (self.beats + nudge).rem_euclid(1.0);
                            let e = (frac - now + 0.5).rem_euclid(1.0) - 0.5;
                            self.pending = e * align;
                        }
                    }
                }
            }
            // taps (Tap / reset input, face button)
            while ti < taps.len() && taps[ti] <= i {
                self.tap(mode == 1, nudge);
                ti += 1;
            }
            if i == 0 && self.face_tap_new {
                self.face_tap_new = false;
                self.tap(mode == 1, nudge);
            }
            // the beat clock
            let bpm = self.bpm_now(mode, manual);
            self.beats += bpm / 60.0 / fs;
            let dc = self.pending * corr_c;
            self.beats += dc;
            self.pending -= dc;
            let c = (self.beats + nudge) * ratio;
            let fc = c.floor() as i64;
            let mut beat = false;
            // Detect mode before a tempo is found: no beats, bars, ramp or
            // BPM (the clock runs on at the manual tempo, silent)
            let clock_on = mode != 0 || self.bpm_det.is_some();
            if !clock_on {
                self.last_clock = fc;
                self.last_bar = ((self.beats + nudge - self.bar_ref) / bar_n).floor() as i64;
            }
            if fc > self.last_clock {
                beat = self.last_clock >= 0 || fc == 0;
                self.last_clock = fc;
            } else if fc < self.last_clock - 1 {
                self.last_clock = fc;
            }
            let bars = ((self.beats + nudge - self.bar_ref) / bar_n).floor() as i64;
            let mut bar = false;
            if bars > self.last_bar {
                bar = true;
                self.last_bar = bars;
            } else if bars < self.last_bar - 1 {
                self.last_bar = bars;
            }
            for (j, ev) in [onset, beat, bar].into_iter().enumerate() {
                if ev {
                    self.pul[j] = pulse_n;
                    // (kept exact as f32 for the face)
                    self.pulses[j] = (self.pulses[j] + 1) % (1 << 24);
                }
            }
            // ADSR
            let vel = if a_vel { main } else { 1.0 };
            match a_src {
                3 => {
                    // follows the gate
                    if self.gate && self.adsr_gate == 0 {
                        self.adsr.gate_on(vel, &ak);
                        self.adsr_gate = 1;
                    } else if !self.gate && self.adsr_gate > 0 {
                        self.adsr.gate_off(&ak);
                        self.adsr_gate = 0;
                    }
                }
                4 => {
                    while gi < trigs.len() && trigs[gi].0 <= i {
                        if trigs[gi].1 {
                            self.adsr.gate_on(vel, &ak);
                        } else {
                            self.adsr.gate_off(&ak);
                        }
                        gi += 1;
                    }
                }
                s => {
                    let ev = [onset, beat, bar][s.min(2)];
                    if ev {
                        self.adsr.gate_on(vel, &ak);
                        self.adsr_gate = a_gate_n.max(1);
                    } else if self.adsr_gate > 0 {
                        self.adsr_gate -= 1;
                        if self.adsr_gate == 0 {
                            self.adsr.gate_off(&ak);
                        }
                    }
                }
            }
            let ad = self.adsr.step(&ak);
            self.drive = (self.drive + drive * main / fs).rem_euclid(1.0);
            // outputs
            let pv = |j: usize, pul: &mut [u32; 3]| {
                if pul[j] > 0 {
                    pul[j] -= 1;
                    1.0
                } else {
                    0.0
                }
            };
            let po = pv(0, &mut self.pul);
            let pb = pv(1, &mut self.pul);
            let pr = pv(2, &mut self.pul);
            let o = &mut self.buf;
            o[out::ENV].push(range(main));
            o[out::LOW].push(range(v[1]));
            o[out::MID].push(range(v[2]));
            o[out::HIGH].push(range(v[3]));
            o[out::GATE].push(if self.gate { 1.0 } else { 0.0 });
            o[out::ONSET].push(po);
            o[out::BEAT].push(pb);
            o[out::RAMP].push(if clock_on { c.rem_euclid(1.0) as f32 } else { 0.0 });
            o[out::BAR].push(pr);
            o[out::BPM].push(if clock_on { (bpm / 100.0) as f32 } else { 0.0 });
            o[out::ADSR].push(ad as f32);
            o[out::DRIVE].push(self.drive as f32);
            self.t += 1;
        }
        // the face
        let last = |o: usize| self.buf[o].last().copied().unwrap_or(0.0);
        let mut vz = vec![0.0f32; viz::N];
        // (shaped on a copy: the auto-gain peaks are not touched twice)
        let mut f = self.fol.clone();
        vz[viz::ENV] = f[band.min(4)].shape(self.fol[band.min(4)].e, &k) as f32;
        vz[viz::LOW] = f[1].shape(self.fol[1].e, &k) as f32;
        vz[viz::MID] = f[2].shape(self.fol[2].e, &k) as f32;
        vz[viz::HIGH] = f[3].shape(self.fol[3].e, &k) as f32;
        vz[viz::GATE] = last(out::GATE);
        vz[viz::ONSET] = self.pulses[0] as f32;
        vz[viz::BEAT] = self.pulses[1] as f32;
        vz[viz::BAR] = self.pulses[2] as f32;
        vz[viz::BPM] = self.bpm_now(mode, manual) as f32;
        vz[viz::CONF] = match mode {
            0 if self.bpm_det.is_none() => -1.0,
            1 if self.bpm_tap.is_none() => -1.0,
            0 => self.conf as f32,
            _ => 1.0,
        };
        vz[viz::ADSR] = last(out::ADSR);
        vz[viz::RAMP] = last(out::RAMP);
        vz[viz::BEAT_IN_BAR] = ((self.beats + nudge - self.bar_ref).rem_euclid(bar_n)).floor() as f32;
        vz[viz::THRESH] = thr as f32;
        self.viz = Some(Viz::Values(vz));
    }
}

impl Default for EnvF {
    fn default() -> Self {
        Self::new()
    }
}

impl Module for EnvF {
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
        self.prev = [0.0; out::N];
        self.fpul = [FramePulse::default(); 3];
    }
    fn set_data(&mut self, data: &str) {
        // the face's Tap button: "tap:N" (a new N = a tap; the first value
        // seen, e.g. from a loaded preset, is not)
        // (no count yet, e.g. a new module: 0, so its first press counts)
        let n = data.strip_prefix("tap:").and_then(|s| s.parse::<u64>().ok()).unwrap_or(0);
        if self.face_tap.is_some_and(|o| o != n) {
            self.face_tap_new = true;
        }
        self.face_tap = Some(n);
    }
    fn take_viz(&mut self) -> Option<Viz> {
        self.viz.take()
    }
    fn process(&mut self, io: &mut Io) {
        let n = io.n;
        if n == 0 {
            return;
        }
        let p: Vec<f32> = (0..self.p.0.len()).map(|i| io.pv(&self.p, i).at(0)).collect();
        let voltage = p[ix::LISTEN] >= 0.5;
        let (l, r, na) = listen(io, voltage);
        // video sample j <-> audio sample j·na/n
        let k = na as f64 / n as f64;
        // edges of the Tap and Trig inputs (audio sample index)
        let edges = |s: Option<&[f32]>, prev: &mut f32| -> Vec<(usize, bool)> {
            let mut v = Vec::new();
            if let Some(s) = s {
                for (j, &x) in s.iter().enumerate().take(n) {
                    let (was, is) = (*prev >= 0.5, x >= 0.5);
                    if was != is {
                        v.push((((j as f64 * k) as usize).min(na.saturating_sub(1)), is));
                    }
                    *prev = x;
                }
            }
            v
        };
        let taps: Vec<usize> = edges(io.input(2), &mut self.tap_prev).into_iter().filter(|e| e.1).map(|e| e.0).collect();
        let trigs = edges(io.input(3), &mut self.trig_prev);
        let before = self.pulses;
        self.run(&l, &r, &taps, &trigs, &p);
        self.frame_pulses(before, n as f64 / io.std.fs, &p);
        // to the video rate (unpatched outputs skipped)
        for (o, outb) in io.outs.iter_mut().enumerate().take(out::N) {
            let a = &self.buf[o];
            if outb.len() < n || a.is_empty() || !io.used.get(o).copied().unwrap_or(true) {
                continue;
            }
            if HELD[o] {
                hold_audio(a, &mut outb[..n]);
            } else {
                crate::patch::lerp_audio(a, self.prev[o], &mut outb[..n], |v| v);
            }
        }
        for o in 0..out::N {
            if let Some(&last) = self.buf[o].last() {
                self.prev[o] = last;
            }
        }
    }
    fn as_any(&mut self) -> &mut dyn std::any::Any {
        self
    }
}

/// What a listening module hears this frame (48 kHz, `na` samples): the
/// sound the cable carries, or (`voltage`) the cable's own signal (inputs
/// 0 / 1) averaged down to the audio rate. Shared by the envelope
/// follower, the spectrum bands and the pitch follower.
pub(crate) fn listen(io: &Io, voltage: bool) -> (Vec<f32>, Vec<f32>, usize) {
    let n = io.n;
    let na = if io.audio.0.is_empty() { ((n as f64) * AUDIO_RATE / io.std.fs).round() as usize } else { io.audio.0.len() };
    // video sample j <-> audio sample j·na/n
    let k = na as f64 / n as f64;
    let (l, r) = if voltage {
        // the cable's signal, averaged down to the audio rate
        let dec = |s: Option<&[f32]>| -> Vec<f32> {
            let Some(s) = s else { return vec![0.0; na] };
            (0..na)
                .map(|i| {
                    let j0 = ((i as f64 / k) as usize).min(n - 1);
                    let j1 = (((i + 1) as f64 / k) as usize).clamp(j0 + 1, n);
                    s[j0..j1].iter().sum::<f32>() / (j1 - j0) as f32
                })
                .collect()
        };
        let a = dec(io.input(0));
        let b = if io.input(1).is_some() { dec(io.input(1)) } else { a.clone() };
        (a, b)
    } else {
        let mut a = io.audio.0.clone();
        let mut b = io.audio.1.clone();
        a.resize(na, 0.0);
        b.resize(na, 0.0);
        (a, b)
    };
    (l, r, na)
}

/// Audio-rate values held to the video rate: video sample j takes audio
/// sample ⌊j · na / n⌋ (pulses stay square, ramps do not smear their wrap).
pub(crate) fn hold_audio(a: &[f32], out: &mut [f32]) {
    use rayon::prelude::*;
    let (na, n) = (a.len(), out.len());
    let k = na as f64 / n as f64;
    out.par_chunks_mut(16384).enumerate().for_each(|(c, o)| {
        let j0 = c * 16384;
        for (jj, v) in o.iter_mut().enumerate() {
            *v = a[(((j0 + jj) as f64 * k) as usize).min(na - 1)];
        }
    });
}

#[cfg(test)]
mod tests {
    use super::*;

    const FRAME: usize = 1602; // ≈ 48 kHz / 29.97

    /// Run `x` (mono, 48 kHz) through a follower in frames; returns every
    /// output at the audio rate, concatenated.
    fn run(m: &mut EnvF, x: &[f32], taps: &[usize], trigs: &[(usize, bool)]) -> Vec<Vec<f32>> {
        let p: Vec<f32> = m.p.0.iter().map(|q| q.value).collect();
        let mut all = vec![Vec::new(); out::N];
        for (fi, c) in x.chunks(FRAME).enumerate() {
            let base = fi * FRAME;
            let t: Vec<usize> = taps.iter().filter(|&&t| t >= base && t < base + c.len()).map(|t| t - base).collect();
            let g: Vec<(usize, bool)> = trigs.iter().filter(|t| t.0 >= base && t.0 < base + c.len()).map(|t| (t.0 - base, t.1)).collect();
            m.run(c, c, &t, &g, &p);
            for o in 0..out::N {
                all[o].extend_from_slice(&m.buf[o]);
            }
        }
        all
    }

    /// A kick-like click track: decaying 60 Hz bursts at `bpm` with a
    /// little noise between.
    fn clicks(bpm: f64, secs: f64, offset_s: f64) -> Vec<f32> {
        let n = (secs * AUDIO_RATE) as usize;
        let per = 60.0 / bpm;
        let mut seed = 12345u32;
        (0..n)
            .map(|i| {
                let t = i as f64 / AUDIO_RATE;
                let tb = (t - offset_s).rem_euclid(per);
                let kick = if t >= offset_s { (std::f64::consts::TAU * 60.0 * tb).sin() * (-tb * 30.0).exp() } else { 0.0 };
                seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
                let nz = (seed >> 8) as f64 / (1u32 << 24) as f64 - 0.5;
                (0.8 * kick + 0.02 * nz) as f32
            })
            .collect()
    }

    #[test]
    fn detects_the_tempo_and_locks_the_beat() {
        for &bpm in &[96.0, 120.0, 128.0, 150.0] {
            let mut m = EnvF::new();
            let off = 0.137;
            let x = clicks(bpm, 16.0, off);
            let o = run(&mut m, &x, &[], &[]);
            let det = m.bpm_det.expect("a tempo");
            assert!((det / bpm - 1.0).abs() < 0.01, "{bpm} BPM: detected {det}");
            // the beat pulses of the last 4 s fall on the clicks (±25 ms)
            let per = 60.0 / bpm;
            let mut seen = 0;
            for (i, w) in o[out::BEAT].windows(2).enumerate() {
                if w[0] < 0.5 && w[1] >= 0.5 && i as f64 / AUDIO_RATE > 12.0 {
                    let t = (i + 1) as f64 / AUDIO_RATE;
                    let e = ((t - off) / per + 0.5).rem_euclid(1.0) - 0.5;
                    assert!((e * per).abs() < 0.025, "{bpm} BPM: beat {:.1} ms off", e * per * 1e3);
                    seen += 1;
                }
            }
            assert!(seen as f64 >= 4.0 / per - 1.0, "{bpm} BPM: {seen} beats");
        }
    }

    /// A drum pattern: kick on beats 1 and 3, snare (noise burst) on 2 and
    /// 4, closed hats on every eighth note, a bass tone underneath.
    #[test]
    fn detects_the_tempo_of_a_drum_pattern() {
        for &bpm in &[90.0, 100.0, 113.0, 128.0, 140.0, 155.0] {
            let per = 60.0 / bpm;
            let n = (20.0 * AUDIO_RATE) as usize;
            let mut seed = 777u32;
            let x: Vec<f32> = (0..n)
                .map(|i| {
                    let t = i as f64 / AUDIO_RATE;
                    let beat = t / per;
                    let bi = beat.floor() as i64;
                    let tb = (beat - bi as f64) * per;
                    seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
                    let nz = (seed >> 8) as f64 / (1u32 << 24) as f64 - 0.5;
                    let kick = if bi % 2 == 0 { (std::f64::consts::TAU * 55.0 * tb).sin() * (-tb * 25.0).exp() } else { 0.0 };
                    let snare = if bi % 2 == 1 { nz * 1.2 * (-tb * 30.0).exp() } else { 0.0 };
                    let th = (beat * 2.0).fract() * per / 2.0;
                    let hat = nz * 0.3 * (-th * 120.0).exp();
                    let bass = 0.15 * (std::f64::consts::TAU * 82.4 * t).sin();
                    (0.6 * kick + 0.5 * snare + hat + bass) as f32
                })
                .collect();
            let mut m = EnvF::new();
            run(&mut m, &x, &[], &[]);
            let det = m.bpm_det.expect("a tempo");
            assert!((det / bpm - 1.0).abs() < 0.01, "{bpm} BPM: detected {det}");
        }
    }

    /// The parameter indices match the parameter list.
    #[test]
    fn parameter_indices_match() {
        let ps = params();
        assert_eq!(ps.len(), ix::DRIVE + 1);
        for (i, k) in [(ix::AUTO_T, "auto_t"), (ix::AUTO_MAX, "auto_max"), (ix::FLOOR, "floor"), (ix::OUT_MIN, "out_min"), (ix::THRESH, "thresh"), (ix::TEMPO, "tempo"), (ix::A_SRC, "a_src"), (ix::A_RETRIG, "a_retrig"), (ix::PULSE, "pulse"), (ix::PULSE_T, "pulse_t"), (ix::DRIVE, "drive")] {
            assert_eq!(ps[i].key, k);
        }
    }

    /// A new module's first face TAP counts (its data starts empty).
    #[test]
    fn first_face_tap_counts() {
        let mut m = EnvF::new();
        m.set_data("");
        m.set_data("tap:1");
        assert!(m.face_tap_new);
        // a loaded preset's count is not a tap
        let mut m = EnvF::new();
        m.set_data("tap:17");
        assert!(!m.face_tap_new);
    }

    /// A threshold below half the hysteresis: the gate still closes on
    /// silence.
    #[test]
    fn low_threshold_gate_closes() {
        let mut m = EnvF::new();
        m.p.set("thresh", 0.0);
        let n = (AUDIO_RATE * 2.0) as usize;
        let x: Vec<f32> = (0..n).map(|i| if i < n / 4 { 0.5 * (std::f64::consts::TAU * 440.0 * i as f64 / AUDIO_RATE).sin() as f32 } else { 0.0 }).collect();
        let o = run(&mut m, &x, &[], &[]);
        assert_eq!(o[out::GATE][n / 8], 1.0);
        assert_eq!(o[out::GATE][n - 1], 0.0);
    }

    /// Auto-gain lifts a quiet signal by at most Auto-gain max.
    #[test]
    fn auto_gain_has_a_ceiling() {
        let mut m = EnvF::new();
        m.p.set("auto", 1.0);
        m.p.set("auto_t", 0.5);
        m.p.set("auto_max", 20.0);
        // a 1 kHz tone at −60 dBFS for 6 s (12 memory times)
        let n = (AUDIO_RATE * 6.0) as usize;
        let x: Vec<f32> = (0..n).map(|i| 0.001 * (std::f64::consts::TAU * 1000.0 * i as f64 / AUDIO_RATE).sin() as f32).collect();
        let o = run(&mut m, &x, &[], &[]);
        // −60 dB + 20 dB = 0.01 (not 1)
        let e = o[out::ENV][n - 1];
        assert!(e > 0.005 && e < 0.02, "{e}");
    }

    /// In Tap mode the bar restarts at the first tap of a run only.
    #[test]
    fn tapping_restarts_the_bar_once() {
        let mut m = EnvF::new();
        m.p.set("tempo", 1.0);
        let x = vec![0.0f32; (AUDIO_RATE * 3.0) as usize];
        // (each tap a little early: the beat moves forward to it)
        let taps: Vec<usize> = [0.5, 0.95, 1.37, 1.77].iter().map(|t| (t * AUDIO_RATE) as usize).collect();
        let o = run(&mut m, &x, &taps, &[]);
        let rises: Vec<usize> = o[out::BAR].windows(2).enumerate().filter(|(_, w)| w[0] < 0.5 && w[1] >= 0.5).map(|(i, _)| i + 1).collect();
        // taps 2–4 fall inside the bar the first tap started (4 beats)
        let at_taps = rises.iter().filter(|&&r| taps[1..].iter().any(|&t| r.abs_diff(t) < 100)).count();
        assert_eq!(at_taps, 0, "bar pulses at {rises:?}, taps {taps:?}");
    }

    /// A gate held by the Trig input is let go when the trigger source
    /// changes.
    #[test]
    fn changing_the_adsr_trigger_releases() {
        let mut m = EnvF::new();
        m.p.set("a_src", 4.0);
        let frame = vec![0.0f32; FRAME];
        let p = |m: &EnvF| m.p.0.iter().map(|q| q.value).collect::<Vec<f32>>();
        let pp = p(&m);
        m.run(&frame, &frame, &[], &[(0, true)], &pp);
        for _ in 0..20 {
            m.run(&frame, &frame, &[], &[], &pp);
        }
        assert!(m.adsr.y > 0.4, "sustaining");
        m.p.set("a_src", 0.0);
        let pp = p(&m);
        for _ in 0..30 {
            m.run(&frame, &frame, &[], &[], &pp);
        }
        assert_eq!(m.adsr.y, 0.0, "released");
    }

    /// Detect mode: no beat pulses, ramp or BPM before a tempo is found.
    #[test]
    fn no_beats_before_a_tempo() {
        let mut m = EnvF::new();
        let x = vec![0.0f32; (AUDIO_RATE * 2.0) as usize];
        let o = run(&mut m, &x, &[], &[]);
        assert!(o[out::BEAT].iter().all(|&v| v == 0.0));
        assert!(o[out::BAR].iter().all(|&v| v == 0.0));
        assert!(o[out::RAMP].iter().all(|&v| v == 0.0));
        assert!(o[out::BPM].iter().all(|&v| v == 0.0));
    }

    #[test]
    fn onsets_fire_once_per_hit() {
        let mut m = EnvF::new();
        let x = clicks(120.0, 6.0, 0.25);
        let o = run(&mut m, &x, &[], &[]);
        let rises = o[out::ONSET].windows(2).filter(|w| w[0] < 0.5 && w[1] >= 0.5).count();
        // 12 hits (the first may be missed while the statistics settle)
        assert!((11..=12).contains(&rises), "{rises} onsets");
    }

    #[test]
    fn envelope_follows_attack_and_release() {
        let mut m = EnvF::new();
        // 0.5 s of a 1 kHz tone at 0.5, then silence
        let n = (AUDIO_RATE * 1.0) as usize;
        let x: Vec<f32> = (0..n).map(|i| if i < n / 2 { 0.5 * (std::f64::consts::TAU * 1000.0 * i as f64 / AUDIO_RATE).sin() as f32 } else { 0.0 }).collect();
        let o = run(&mut m, &x, &[], &[]);
        let env = &o[out::ENV];
        // up to the tone's peak within ~5 attack times; down after release
        assert!(env[(0.05 * AUDIO_RATE) as usize] > 0.45);
        let after = env[n / 2 + (0.15 * AUDIO_RATE) as usize];
        assert!(after > 0.12 && after < 0.25, "one release time later: {after}");
        assert!(env[n - 1] < 0.03);
        // the gate opened and closed
        assert_eq!(o[out::GATE][(0.2 * AUDIO_RATE) as usize], 1.0);
        assert_eq!(o[out::GATE][n - 1], 0.0);
    }

    #[test]
    fn tap_tempo_sets_the_bpm_and_the_beat() {
        let mut m = EnvF::new();
        m.p.set("tempo", 1.0);
        let x = vec![0.0f32; (AUDIO_RATE * 4.0) as usize];
        // taps at 100 BPM (0.6 s) from 0.3 s
        let taps: Vec<usize> = (0..5).map(|k| ((0.3 + 0.6 * k as f64) * AUDIO_RATE) as usize).collect();
        let o = run(&mut m, &x, &taps, &[]);
        assert!((m.bpm_tap.unwrap() - 100.0).abs() < 0.1);
        // a beat pulse starts at the last tap and 0.6 s after it
        let t_last = *taps.last().unwrap();
        assert_eq!(o[out::BEAT][t_last + 1], 1.0);
        let next = t_last + (0.6 * AUDIO_RATE) as usize;
        assert!(o[out::BEAT][next - 3] == 0.0 && o[out::BEAT][next + 3] == 1.0);
    }

    #[test]
    fn adsr_follows_its_trigger() {
        let mut m = EnvF::new();
        m.p.set("a_src", 4.0);
        m.p.set("a_curve", 0.0);
        m.p.set("a_a", 10.0);
        m.p.set("a_d", 10.0);
        m.p.set("a_s", 0.5);
        m.p.set("a_r", 100.0);
        let x = vec![0.0f32; (AUDIO_RATE * 0.5) as usize];
        let on = (0.1 * AUDIO_RATE) as usize;
        let off = (0.2 * AUDIO_RATE) as usize;
        let o = run(&mut m, &x, &[], &[(on, true), (off, false)]);
        let a = &o[out::ADSR];
        let ms = (AUDIO_RATE / 1000.0) as usize;
        assert_eq!(a[on - 1], 0.0);
        assert!((a[on + 5 * ms] - 0.5).abs() < 0.02, "half way up: {}", a[on + 5 * ms]);
        assert!((a[on + 50 * ms] - 0.5).abs() < 1e-6, "sustain");
        assert!((a[off + 50 * ms] - 0.25).abs() < 0.02, "half way down: {}", a[off + 50 * ms]);
        assert_eq!(a[off + 120 * ms], 0.0);
    }

    /// Whole-frame pulses (the default): every beat of the clock gives one
    /// frame-wide pulse — each frame's output is all high or all low, and
    /// the rising edges between frames match the beats one for one, also
    /// with a clock faster than the frame rate allows for the width.
    #[test]
    fn whole_frame_pulses_carry_every_beat() {
        for &(bpm, ratio, pulse) in &[(128.0f32, 3.0f32, 20.0f32), (150.0, 5.0, 100.0), (90.0, 6.0, 1.0)] {
            let mut m = EnvF::new();
            m.p.set("tempo", 2.0);
            m.p.set("bpm", bpm);
            m.p.set("ratio", ratio);
            m.p.set("pulse", pulse);
            let p: Vec<f32> = m.p.0.iter().map(|q| q.value).collect();
            let x = vec![0.0f32; FRAME * 600];
            let (mut beats, mut edges, mut prev) = (0u32, 0u32, 0.0f32);
            for c in x.chunks(FRAME) {
                let before = m.pulses;
                m.run(c, c, &[], &[], &p);
                beats += m.pulses[1] - before[1];
                m.frame_pulses(before, FRAME as f64 / AUDIO_RATE, &p);
                let b = &m.buf[out::BEAT];
                assert!(b.iter().all(|&v| v == b[0]), "a frame half high");
                if prev < 0.5 && b[0] >= 0.5 {
                    edges += 1;
                }
                prev = b[0];
            }
            assert!(beats > 30, "{beats} beats");
            // (the last beat may still be waiting)
            assert!(edges + 1 >= beats && edges <= beats, "{bpm} BPM ×{ratio}: {beats} beats, {edges} pulses");
        }
        // Exact timing keeps the audio-time pulses
        let mut m = EnvF::new();
        m.p.set("tempo", 2.0);
        m.p.set("pulse_t", 1.0);
        let p: Vec<f32> = m.p.0.iter().map(|q| q.value).collect();
        let x = vec![0.0f32; FRAME * 60];
        let mut part = false;
        for c in x.chunks(FRAME) {
            let before = m.pulses;
            m.run(c, c, &[], &[], &p);
            m.frame_pulses(before, FRAME as f64 / AUDIO_RATE, &p);
            let b = &m.buf[out::BEAT];
            part |= b.iter().any(|&v| v != b[0]);
        }
        assert!(part);
    }
}

