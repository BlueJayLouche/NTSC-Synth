//! VCR sound (v0.8.119: rebuilt as physical models, DECISIONS 323).
//!
//! One record / playback pass per generation (`AudioDeck`). The deck records the programme on
//! every sound track its format has and plays the one the output select picks:
//!
//! **Record.** The record level, then the deck's ALC (stereo-linked peak control: 2 ms attack,
//! 1.5 s release, at most +12 dB; on by default, as on consumer decks; it pumps).
//!
//! **Linear (longitudinal) track** — VHS / Betamax: one mono track, (L + R) / 2; U-matic: two;
//! Video8: none. Record pre-emphasis (+9.5 dB shelf, 2.5 → 7.5 kHz) into soft tape saturation
//! (the boosted treble saturates first); on the tape the old recording's residue (worn erase
//! head) and print-through; read back through the transport: wow & flutter as the transport
//! makes it — capstan eccentricity at the capstan's rotation rate v / πd (d 4.5 mm), the pinch
//! roller (13 mm), the drum's drag at the field rate, random flutter (~10 Hz) and slow tension
//! wander — scaled so the DIN-weighted figure at SP is the setting (× the decks' own); tape
//! snags (the pitch dips and rises) and wrong-speed playback (the pitch follows the tape: the
//! head loops over the last half second of tape, cross-fading at the jumps). The playback losses
//! of the recorded wavelength λ = v / f — gap sinc(π g / λ) (g 1.2 µm), spacing
//! exp(−2π d / λ) (0.5 µm with the record losses; a clogged head adds up to 3 µm), azimuth
//! sinc(π w tanθ / λ) (w the track width) — are made up by the deck's playback EQ for its own
//! speed (at most +12 dB, then its low-pass at the format's bandwidth for the speed): one FIR
//! from that response (so EP loses its treble: λ is a third of SP's). The head's low-frequency
//! loss (60 Hz); tape hiss through the playback EQ (bright where the EQ boosts: EP); modulation
//! noise (the signal's own fuzz, more on old tape); drop-outs (debris lifts the tape: the
//! treble goes, spacing loss; missing oxide: the level dips).
//!
//! **Hi-Fi (AFM)** — VHS / S-VHS: L and R on FM carriers 1.3 / 1.7 MHz (625 lines 1.4 /
//! 1.8 MHz), ±150 kHz, recorded deep by their own heads (±30° azimuth, 26 µm) under the video;
//! Betamax: four carriers (head A 1.38 / 1.68, head B 1.53 / 1.83 MHz) written by the video
//! heads, no compander (Audio, May 1983: 71 dB A-weighted); Video8: L + R at 1.5 MHz (and L − R
//! at 1.7 MHz on stereo decks), by the video heads. Record: 20 kHz band limit, pre-emphasis
//! (+20 dB shelf, 2 → 20 kHz), the 2:1 compander's compressor (80 dB in, 40 dB on tape: a
//! feedback compressor with a weighted RMS detector, 4 ms attack, 60 ms release), the deviation
//! limiter, the FM modulator. The channel, as complex baseband at 384 kHz around each carrier:
//! the carrier level follows the heads over their tracks down each field (tracking, track
//! linearity and bow, the decks' head-height differences, the servo's tracking offset, tape
//! snags; the overlap of head and track, as the video's RF envelope), tape condition, worn
//! heads, tape drop-outs (shallower than the video's: the long wavelength); at each head
//! switch a phase jump (the heads' timing difference × the carrier) and, where the record and
//! playback decks switch at different points, a gap with no carrier; the old recording's
//! carrier where the erase left it (co-channel FM: the capture effect); Gaussian noise at the
//! carrier-to-noise ratio. The discriminator (the phase step between samples, wrapped: so a
//! weak carrier gives the FM threshold's clicks); the deck's hold of the demodulated output
//! during its bridging pulse at every head switch (12 µs) and while its drop-out detector
//! sees no carrier; decimation to 48 kHz; the expander (the compressor's mirror: exact when
//! the channel is clean — noise, drop-outs and level errors make it breathe); de-emphasis.
//! Wrong speed / snags: the Hi-Fi keeps its pitch (it rides on the drum) but reads whatever
//! track the heads cross: chopped, jumping by fields.
//!
//! **Output select** (the deck's audio switch): Normal (the linear track), Auto (Hi-Fi while
//! its carrier is there; the deck falls back to the linear track within 2 ms of losing it and
//! returns after 300 ms of good carrier — on a marginal tape it stays in mono), Hi-Fi only
//! (muted when the carrier has been gone 50 ms; a marginal one plays, crackling and buzzing),
//! Mix (both). Video8 has no linear track: without carrier it is
//! silent. In the transport's other modes (still, search) the deck mutes.
//!
//! Tape history and damage (v0.8.61, kept): the old programme's sound under the new one
//! (incomplete erase), print-through (the linear track's post-echo one reel turn later; the
//! pre-echo is `print.rs`), tape snags, the linear head's azimuth, clog and track drop-outs.

use super::mech::{h01, hash64, snag};
use ntsc_base::dsp::{cubic_at, design_from_response, fir, lowpass_kaiser, Biquad, Rng};
use ntsc_base::stage::AUDIO_RATE;
use std::f64::consts::PI;
use std::sync::OnceLock;

const FS: f64 = AUDIO_RATE;
/// Hi-Fi FM simulation: 8 × the audio rate (complex baseband, ±192 kHz around the carrier:
/// Carson's band of ±150 kHz deviation and 20 kHz audio is ±170 kHz).
const OS: usize = 8;
const FS_BB: f64 = FS * OS as f64;
/// Transport model (wow & flutter, snags) control rate: every `CR` samples (1 ms).
const CR: usize = 48;
/// Tape history (samples) kept per linear track: plain / with tape snags or wrong-speed
/// playback (the sound then lags the undisturbed tape by up to ~0.6 s).
const HIST: usize = 4096;
const HIST_LONG: usize = 1 << 16;
/// Most lag a snag may add (s).
const SNAG_LAG_MAX: f64 = 0.6;
/// Wrong-speed playback: the stretch of tape behind the newest the linear head loops over (s),
/// and the cross-fade at its jumps (samples).
const WS_SPAN: f64 = 0.5;
const WS_FADE: usize = 240;
/// Linear track: playback head gap (m), effective spacing incl. the record losses (m), the
/// most a clogged head adds (m), the playback EQ's most boost (dB).
const GAP: f64 = 1.2e-6;
const D0: f64 = 0.5e-6;
const D_CLOG: f64 = 3.0e-6;
const EQ_MAX_DB: f64 = 12.0;
/// The linear playback FIR's longest (taps): 63 + the azimuth box.
const LIN_FIR_MAX: usize = 255;
/// Linear track: the nominal level (peak; the hiss S/N is re its sine) and the tape's
/// saturation (tanh(x / s)·s of the pre-emphasised signal: 1 % third harmonic at the nominal
/// level, 4 % at full scale).
const LIN_NOM: f32 = 0.5;
const LIN_SAT: f32 = 1.44;
/// Record ALC: target peak, most gain.
const ALC_TARGET: f32 = 0.5;
const ALC_MAX: f32 = 4.0;
/// Hi-Fi: 0 dB reference (rms at the modulator, full deviation = 1) and the compander's floor
/// (−40 dB on tape = −80 dB in).
const HF_REF: f32 = 0.25 * std::f32::consts::FRAC_1_SQRT_2;
const HF_FLOOR: f32 = 0.01;
/// The deck's bridging pulse at each head switch: it holds the demodulated sound after the
/// demodulator's low-pass (here the first decimator, 96 kHz, which shows a spike 16 FM samples
/// late) for 2 samples (21 µs) — part of the switch's spike leaks round it: the buzz.
/// (v0.8.119 critic: held at the FM rate, before any low-pass, it hid the switch completely.)
const BRIDGE96: i64 = 2;
/// The deck's drop-out hold (96 kHz samples) after its detector sees the carrier back: the
/// sound lags the carrier by the low-pass (4 samples); hold until it has come through.
const DROP_HOLDOFF: i32 = 8;
/// Hi-Fi carrier detector (power re a full carrier): lost below / back above (−15 / −12 dB:
/// ~20 dB C/N, still clean — the deck gives up before the FM threshold's clicks); its drop-out
/// hold engages 3 dB lower.
const DET_LO: f32 = 0.03;
const DET_HI: f32 = 0.06;
/// The Hi-Fi output's alignment ring (samples; > the path's most delay).
const HF_DL: usize = 2048;
/// The path's most delay (samples, 13 ms): the capstan servo keeps the tape within a few ms of
/// its place; more W&F excursion is soft-limited. Each generation's sound lags its picture by
/// the path's delay (5 ms at the defaults). (v0.8.119 critic: it grew with W&F to 80 ms a
/// generation.)
const BASE_MAX: f64 = 640.0;

/// The deck's sound output select.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Out {
    /// The linear track.
    Normal,
    /// Hi-Fi while its carrier is there, else the linear track.
    Auto,
    /// Hi-Fi only (muted when its carrier is gone for 50 ms).
    HiFi,
    /// Hi-Fi and the linear track together.
    Mix,
}

/// The format's sound tracks (`format::FormatSpec` gives them).
#[derive(Clone, Copy, Debug)]
pub struct Tracks {
    /// Linear tracks: 0 (Video8), 1 (mono: (L + R) / 2), 2 (U-matic).
    pub lin: u8,
    /// Linear track width (m).
    pub lin_w: f64,
    /// AFM carriers (Hz): [head A, head B] × [channel 0, channel 1]; 0 = no AFM.
    pub afm: [[f64; 2]; 2],
    /// Peak deviation (Hz).
    pub dev: f64,
    /// 2:1 compander.
    pub nr: bool,
    /// Video8: channel 0 carries (L + R) / 2, channel 1 (L − R) / 2 (stereo decks only).
    pub sum_diff: bool,
    /// Carrier-to-noise ratio (dB re the noise in the 384 kHz band) of a new tape, heads on
    /// track (at SP).
    pub cn_db: f64,
    /// (v0.8.123) The Hi-Fi has heads of its own on the drum (VHS, S-VHS); Betamax and Video8
    /// write and read the AFM with the video heads.
    pub own_heads: bool,
}

impl Tracks {
    pub fn has_afm(&self) -> bool {
        self.afm[0][0] > 0.0
    }
}

/// One frame's settings of an `AudioDeck`.
#[derive(Clone, Copy, Debug)]
pub struct AudioCfg {
    pub out: Out,
    pub tr: Tracks,
    /// Hi-Fi on this tape (the record deck has Hi-Fi, the format AFM) and the playback deck
    /// reads it; both decks stereo (Video8: the L − R carrier).
    pub hifi_rec: bool,
    pub hifi_play: bool,
    pub stereo: bool,
    /// Record level (dB) and ALC.
    pub level_db: f64,
    pub alc: bool,
    // ---- linear track
    /// Playback tape speed (m/s), tape speed / the recorded speed (wrong-speed play: 1 = right),
    /// the SP speed (the W&F figure is for SP).
    pub v_play: f64,
    pub ratio: f64,
    pub v_sp: f64,
    /// The playback amplifier's low-pass (Hz) for the speed; low-frequency corner (Hz).
    pub bw: f64,
    pub lf: f64,
    /// Hiss S/N (dB) re the nominal level.
    pub snr_db: f64,
    /// Wow & flutter (DIN-weighted rms at SP, fraction).
    pub wf: f64,
    /// Linear head azimuth error (deg, record vs playback), clog (0…1), track drop-outs (/s),
    /// modulation noise (dB re the signal).
    pub az_deg: f64,
    pub clog: f64,
    pub drop_rate: f64,
    pub mod_db: f64,
    // ---- Hi-Fi channel
    /// C/N change (dB): tape condition, worn heads, deck noise, the hiss setting.
    pub cn_off_db: f64,
    /// Tape drop-outs on the Hi-Fi tracks (/s).
    pub hf_drop_rate: f64,
    /// Heads vs tracks (track pitches): the offset, linearity (top → bottom), bow.
    pub x0: f64,
    pub skew: f64,
    pub bow: f64,
    /// (v0.8.123) The playback heads' output re new heads on a new tape (the video's `rf_fac`:
    /// worn heads, the tape's age); the video heads' clog now (A, B: 0 clean … 1 no output — the
    /// AFM rides them on Betamax and Video8); random clogs of the Hi-Fi's own heads (/s: VHS,
    /// S-VHS — the tape's debris strikes them as it strikes the video heads).
    pub head_gain: f64,
    pub clog_vid: [f64; 2],
    pub clog_rate: f64,
    /// Head width and recorded track width (µm), the recorded track pitch (µm), the on-track
    /// overlap a full carrier stands for (µm).
    pub w_head: f64,
    pub w_track: f64,
    pub pitch: f64,
    pub w_ref: f64,
    /// Record vs playback head-switch point (µs) and the two heads' timing difference (µs).
    pub sw_err_us: f64,
    pub skew_us: f64,
    // ---- common
    pub muted: bool,
    pub field_rate: f64,
    /// Stream time of the block's first sample (s): events (snags, drop-outs) and the head
    /// switches are in stream time.
    pub t0: f64,
    pub snag_rate: f64,
    pub snag_depth: f64,
    pub erase_left: f64,
    pub print_db: f64,
    pub print_turn_s: f64,
    /// (v0.8.124) A tape played on a deck of the other field rate (`super::speed`): each of the
    /// deck's Hi-Fi channels demodulates the tape's carrier that comes off inside its band
    /// (the tape's channel and the level, the deviation × r through the expander), or none
    /// (`None`: the deck mutes it). `None` here: the tape's own channels.
    pub hifi_map: Option<[Option<(usize, f32)>; 2]>,
}

impl Default for AudioCfg {
    /// A clean first generation: VHS SP (525 lines), Hi-Fi decks, Auto.
    fn default() -> Self {
        AudioCfg {
            out: Out::Auto,
            tr: Tracks { lin: 1, lin_w: 1.0e-3, afm: [[1.3e6, 1.7e6], [1.3e6, 1.7e6]], dev: 150e3, nr: true, sum_diff: false, cn_db: HIFI_CN_DB, own_heads: true },
            hifi_rec: true,
            hifi_play: true,
            stereo: true,
            level_db: 0.0,
            alc: false,
            v_play: 0.03335,
            ratio: 1.0,
            v_sp: 0.03335,
            bw: 10e3,
            lf: 60.0,
            snr_db: 44.0,
            wf: 0.0,
            az_deg: 0.0,
            clog: 0.0,
            drop_rate: 0.0,
            mod_db: -100.0,
            cn_off_db: 0.0,
            hf_drop_rate: 0.0,
            head_gain: 1.0,
            clog_vid: [0.0; 2],
            clog_rate: 0.0,
            x0: 0.0,
            skew: 0.0,
            bow: 0.0,
            w_head: 26.0,
            w_track: 26.0,
            pitch: 58.0,
            w_ref: 26.0,
            sw_err_us: 0.0,
            skew_us: 0.0,
            muted: false,
            field_rate: 60.0 / 1.001,
            t0: 0.0,
            snag_rate: 0.0,
            snag_depth: 0.0,
            erase_left: 0.0,
            print_db: -100.0,
            print_turn_s: 0.0,
            hifi_map: None,
        }
    }
}

/// VHS Hi-Fi carrier-to-noise in the simulation band (dB): the raw FM channel's noise ≈ 64 dB
/// under the 0 dB reference after de-emphasis (the compressed signal's hiss), ≈ 90 dB with the
/// expander in silence (`hifi_noise_floor`); the FM threshold (clicks) ~19 dB below a full
/// carrier — the deck's carrier detector gives up on Hi-Fi a little before (−15 dB).
pub const HIFI_CN_DB: f64 = 29.0;

// ------------------------------------------------------------------------------------------
// small DSP helpers
// ------------------------------------------------------------------------------------------

/// Unit-variance Gaussian noise (Box–Muller), shared by every deck, read at random offsets.
fn gauss_table() -> &'static [f32] {
    static T: OnceLock<Vec<f32>> = OnceLock::new();
    T.get_or_init(|| {
        let mut r = Rng(0x5EED_A0D1_0F00_D123);
        let mut v = Vec::with_capacity(1 << 17);
        while v.len() < 1 << 17 {
            let u1 = ((r.next_u64() >> 11) as f64 + 0.5) * (1.0 / (1u64 << 53) as f64);
            let u2 = (r.next_u64() >> 11) as f64 * (1.0 / (1u64 << 53) as f64);
            let m = (-2.0 * u1.ln()).sqrt();
            v.push((m * (2.0 * PI * u2).cos()) as f32);
            v.push((m * (2.0 * PI * u2).sin()) as f32);
        }
        v
    })
}
const GMASK: usize = (1 << 17) - 1;

/// First-order section (b0 + b1 z⁻¹) / (1 + a1 z⁻¹).
#[derive(Clone, Copy, Default, Debug)]
struct Fo {
    b0: f32,
    b1: f32,
    a1: f32,
    x1: f32,
    y1: f32,
}

impl Fo {
    /// Shelf (1 + s/ωz) / (1 + s/ωp), unity at DC, bilinear with the zero and the pole
    /// pre-warped.
    fn shelf(fz: f64, fp: f64) -> Self {
        let k = 2.0 * FS;
        let wz = k * (PI * fz / FS).tan();
        let wp = k * (PI * fp / FS).tan();
        let g = wp / wz;
        let (b0, b1, a0, a1) = (g * (k + wz), g * (wz - k), k + wp, wp - k);
        Fo { b0: (b0 / a0) as f32, b1: (b1 / a0) as f32, a1: (a1 / a0) as f32, ..Default::default() }
    }
    /// The exact inverse (de-emphasis of a pre-emphasis).
    fn inverse(&self) -> Self {
        Fo { b0: 1.0 / self.b0, b1: self.a1 / self.b0, a1: self.b1 / self.b0, ..Default::default() }
    }
    #[inline]
    fn tick(&mut self, x: f32) -> f32 {
        let y = self.b0 * x + self.b1 * self.x1 - self.a1 * self.y1;
        self.x1 = x;
        self.y1 = y;
        y
    }
    fn mag(&self, f: f64) -> f64 {
        let w = 2.0 * PI * f / FS;
        let (c, s) = (w.cos(), w.sin());
        let (b0, b1, a1) = (self.b0 as f64, self.b1 as f64, self.a1 as f64);
        (((b0 + b1 * c).powi(2) + (b1 * s).powi(2)) / ((1.0 + a1 * c).powi(2) + (a1 * s).powi(2))).sqrt()
    }
}

/// atan2 (max error ~1e-5 rad).
#[inline]
fn atan2f(y: f32, x: f32) -> f32 {
    let (ax, ay) = (x.abs(), y.abs());
    let swap = ay > ax;
    let (n, d) = if swap { (ax, ay) } else { (ay, ax) };
    let a = if d > 0.0 { n / d } else { 0.0 };
    let s = a * a;
    let mut r = a * (0.999_977_26 + s * (-0.332_623_47 + s * (0.193_543_46 + s * (-0.116_432_87 + s * (0.052_653_32 - 0.011_721_2 * s)))));
    if swap {
        r = std::f32::consts::FRAC_PI_2 - r;
    }
    if x < 0.0 {
        r = std::f32::consts::PI - r;
    }
    if y < 0.0 {
        -r
    } else {
        r
    }
}

/// Dot product in 8 lanes (vectorises; the decimators).
#[inline]
fn dot(a: &[f32], b: &[f32]) -> f32 {
    let n = a.len().min(b.len());
    let (a, b) = (&a[..n], &b[..n]);
    let mut acc = [0.0f32; 8];
    let (ca, cb) = (a.chunks_exact(8), b.chunks_exact(8));
    let (ra, rb) = (ca.remainder(), cb.remainder());
    for (x, y) in ca.zip(cb) {
        for k in 0..8 {
            acc[k] += x[k] * y[k];
        }
    }
    let mut s = (acc[0] + acc[4]) + (acc[1] + acc[5]) + ((acc[2] + acc[6]) + (acc[3] + acc[7]));
    for (x, y) in ra.iter().zip(rb) {
        s += x * y;
    }
    s
}

#[inline]
fn sinc(x: f64) -> f64 {
    if x.abs() < 1e-9 {
        1.0
    } else {
        x.sin() / x
    }
}

/// DIN 45507 / IEC 386 wow & flutter weighting (peak 4 Hz), as a fitted band-pass.
fn din_weight(f: f64) -> f64 {
    let u = f / 4.0 - 4.0 / f.max(1e-3);
    1.0 / (1.0 + 0.35 * u * u).sqrt()
}

/// Least-squares symmetric FIR (`2m + 1` taps) whose response is `target(f)` over 0..f_hi.
fn ls_fir(m: usize, f_hi: f64, target: impl Fn(f64) -> f64) -> Vec<f32> {
    let k = m + 1;
    let mut a = vec![0.0f64; k * k];
    let mut b = vec![0.0f64; k];
    let n = 400;
    for i in 0..=n {
        let f = f_hi * i as f64 / n as f64;
        let w = 2.0 * PI * f / FS;
        let basis: Vec<f64> = (0..k).map(|j| if j == 0 { 1.0 } else { 2.0 * (w * j as f64).cos() }).collect();
        let t = target(f);
        for r in 0..k {
            b[r] += basis[r] * t;
            for c in 0..k {
                a[r * k + c] += basis[r] * basis[c];
            }
        }
    }
    // Gaussian elimination with partial pivoting
    for col in 0..k {
        let p = (col..k).max_by(|&i, &j| a[i * k + col].abs().total_cmp(&a[j * k + col].abs())).unwrap();
        if p != col {
            for c in 0..k {
                a.swap(col * k + c, p * k + c);
            }
            b.swap(col, p);
        }
        let d = a[col * k + col];
        for r in col + 1..k {
            let f = a[r * k + col] / d;
            for c in col..k {
                a[r * k + c] -= f * a[col * k + c];
            }
            b[r] -= f * b[col];
        }
    }
    let mut x = vec![0.0f64; k];
    for r in (0..k).rev() {
        let s: f64 = (r + 1..k).map(|c| a[r * k + c] * x[c]).sum();
        x[r] = (b[r] - s) / a[r * k + r];
    }
    let mut h = vec![0.0f32; 2 * m + 1];
    h[m] = x[0] as f32;
    for j in 1..=m {
        h[m + j] = x[j] as f32;
        h[m - j] = x[j] as f32;
    }
    h
}

/// The Hi-Fi FM simulation's fixed filters: the modulator's inverse hold (its staircase is the
/// audio sample held for 8 FM samples), the decimators 384 → 96 → 48 kHz; the path's delay.
struct HfFilters {
    isinc: Vec<f32>,
    dec1: Vec<f32>,
    dec2: Vec<f32>,
    delay: usize,
}

fn hf_filters() -> &'static HfFilters {
    static F: OnceLock<HfFilters> = OnceLock::new();
    F.get_or_init(|| {
        let dec1 = lowpass_kaiser(48e3, FS_BB, 33, 7.0);
        let dec2 = lowpass_kaiser(24e3, 2.0 * FS, 63, 7.0);
        let mag = |h: &[f32], f: f64, fs: f64| ntsc_base::dsp::fir_mag(h, f, fs);
        // flat to 20 kHz: 1 / (hold × decimators)
        let isinc = ls_fir(5, 21.5e3, |f| 1.0 / (sinc(PI * f / FS) * mag(&dec1, f, FS_BB) * mag(&dec2, f, 2.0 * FS)));
        // isinc 5 + hold 3.5 / 8 + dec1 16 / 8 + dec2 31 / 2 samples, + ~4 of the record
        // band limit and the emphasis (measured: an impulse's peak)
        let delay = (5.0 + 3.5 / 8.0 + 2.0 + 15.5f64 + 4.0).round() as usize;
        HfFilters { isinc, dec1, dec2, delay }
    })
}

/// The Hi-Fi carrier off a head `x` track pitches from its track (re a full carrier: `w_ref`
/// µm of overlap): the head reads its own azimuth's tracks (every second pitch); the others
/// are rejected (±30° Hi-Fi heads; the video azimuth at the carriers' long wavelength).
pub fn carrier_level(x: f64, pitch: f64, w_head: f64, w_track: f64, w_ref: f64) -> f64 {
    let xm = (x + 1.0).rem_euclid(2.0) - 1.0;
    let ov = overlap(xm * pitch, w_head, w_track) + overlap((xm - 2.0) * pitch, w_head, w_track) + overlap((xm + 2.0) * pitch, w_head, w_track);
    ov / w_ref
}

/// The carrier level (re a full one) under which the deck's detector gives up on Hi-Fi (Auto:
/// the linear track).
pub const HIFI_LOST: f64 = 0.173; // √DET_LO

/// (v0.8.119 critic) Print-through's spectrum: a layer's field reaches the next one ∝ kd·e^−kd
/// (k = 2π / λ, d the layer spacing ≈ the tape's thickness, 19 µm): it peaks at λ = 2πd —
/// ~280 Hz at VHS SP, ~90 Hz at EP — and falls steeply above (a dull boom, not a bright echo).
/// A band-pass at the peak and a low-pass at twice it.
pub fn print_filter(v_tape: f64) -> [Biquad; 2] {
    let fp = (v_tape / (2.0 * PI * 19e-6)).clamp(20.0, 4000.0);
    [Biquad::bandpass(fp, 0.5, FS), Biquad::lowpass(2.0 * fp, 0.6, FS)]
}

/// Overlap (µm) of a head (width w) centred x µm off a track (width wt).
#[inline]
fn overlap(x: f64, w: f64, wt: f64) -> f64 {
    ((x + 0.5 * w).min(0.5 * wt) - (x - 0.5 * w).max(-0.5 * wt)).max(0.0)
}

// ------------------------------------------------------------------------------------------
// record ALC
// ------------------------------------------------------------------------------------------

#[derive(Clone, Copy)]
struct Alc {
    g: f32,
    pk: f32,
}

impl Alc {
    /// Level and (when on) the ALC, in place, stereo-linked.
    fn process(&mut self, l: &mut [f32], r: &mut [f32], level: f32, on: bool) {
        if !on {
            for v in l.iter_mut().chain(r.iter_mut()) {
                *v *= level;
            }
            return;
        }
        let ka = (1.0 - (-1.0 / (0.002 * FS)).exp()) as f32;
        let kr = (1.0 - (-1.0 / (1.5 * FS)).exp()) as f32;
        let dec = (-1.0 / (0.05 * FS)).exp() as f32;
        for (a, b) in l.iter_mut().zip(r.iter_mut()) {
            let (x, y) = (*a * level, *b * level);
            self.pk = (self.pk * dec).max(x.abs().max(y.abs()));
            let gd = (ALC_TARGET / self.pk.max(1e-6)).clamp(0.03, ALC_MAX);
            self.g += if gd < self.g { ka } else { kr } * (gd - self.g);
            *a = x * self.g;
            *b = y * self.g;
        }
    }
}

// ------------------------------------------------------------------------------------------
// linear track
// ------------------------------------------------------------------------------------------

/// Wow & flutter components (`Wf::tick`).
#[derive(Clone, Copy, Default)]
struct WfPar {
    /// Capstan, pinch roller, drum: frequency (Hz) and displacement amplitude (samples).
    f: [f64; 3],
    amp: [f64; 3],
    /// Random flutter: resonator (control rate) coefficients, unit-variance gain, amplitude.
    fl: (f64, f64, f64, f64),
    /// Tension wander: 2nd-order low-pass coefficient, unit-variance gain, amplitude.
    wa: (f64, f64, f64),
}

impl WfPar {
    fn new(c: &AudioCfg, wf: f64) -> Self {
        // capstan d 4.5 mm, pinch roller 13 mm (rotation rates scale with the tape speed),
        // the drum's drag at the field rate; random flutter ~10 Hz, wander ~0.3 Hz
        let fr = |v: f64| [v / (PI * 4.5e-3), v / (PI * 13e-3), c.field_rate];
        let rel = [1.0, 0.5, 0.3];
        let (rnd, wan) = (0.4, 0.6);
        let fsp = fr(c.v_sp);
        let ms: f64 = (0..3).map(|i| 0.5 * (rel[i] * din_weight(fsp[i])).powi(2)).sum::<f64>()
            + (rnd * din_weight(10.0)).powi(2)
            + (wan * din_weight(0.3)).powi(2);
        let s = wf / ms.sqrt();
        let f = fr(c.v_play.max(1e-4));
        let amp = [0, 1, 2].map(|i| rel[i] * s * FS / (2.0 * PI * f[i]));
        // resonator at 10 Hz, 10 Hz wide (1 kHz control rate)
        let fc = FS / CR as f64;
        let rr = (-PI * 10.0 / fc).exp();
        let w = 2.0 * PI * 10.0 / fc;
        let (c1, c2) = (2.0 * rr * w.cos(), -rr * rr);
        let var = (1.0 - c2) / ((1.0 + c2) * ((1.0 - c2).powi(2) - c1 * c1));
        let fl = (c1, c2, 1.0 / var.sqrt(), rnd * s * FS / (2.0 * PI * 10.0));
        // wander: two one-poles at 0.3 Hz
        let a = 1.0 - (-2.0 * PI * 0.3 / fc).exp();
        // variance of two cascaded one-poles y += a (x − y) on unit white: a / (2 − a) · (…)
        let p = 1.0 - a;
        let var2 = a.powi(4) * (1.0 + p * p) / ((1.0 - p * p).powi(3));
        let wa = (a, 1.0 / var2.sqrt(), wan * s * FS / (2.0 * PI * 0.3));
        WfPar { f, amp, fl, wa }
    }
    /// The largest excursion (samples) to expect.
    fn reach(&self) -> f64 {
        self.amp.iter().sum::<f64>() + 3.5 * (self.fl.3 + self.wa.2)
    }
}

#[derive(Clone, Copy, Default)]
struct Wf {
    ph: [f64; 3],
    fl: [f64; 2],
    wa: [f64; 2],
}

impl Wf {
    /// One control tick: the displacement (samples) now.
    fn tick(&mut self, p: &WfPar, rng: &mut Rng) -> f64 {
        let dt = CR as f64 / FS;
        let mut d = 0.0;
        for i in 0..3 {
            self.ph[i] = (self.ph[i] + p.f[i] * dt).fract();
            d += p.amp[i] * (2.0 * PI * self.ph[i]).cos();
        }
        let y = p.fl.0 * self.fl[0] + p.fl.1 * self.fl[1] + rng.gauss() as f64;
        self.fl = [y, self.fl[0]];
        d += p.fl.3 * p.fl.2 * y;
        self.wa[0] += p.wa.0 * (rng.gauss() as f64 - self.wa[0]);
        self.wa[1] += p.wa.0 * (self.wa[0] - self.wa[1]);
        d + p.wa.2 * p.wa.1 * self.wa[1]
    }
}

/// A linear-track drop-out in stream time.
#[derive(Clone, Copy)]
struct LinDrop {
    start: f64,
    len: f64,
    /// Debris (spacing, m) or missing oxide (depth 0…1).
    spacing: f64,
    depth: f64,
}

/// Linear-track drop-outs at `rate` /s touching [t0, t1): one possible per 10 ms slot, 5–60 ms
/// long; 70 % debris (0.3–3.3 µm: treble loss), 30 % missing oxide (6–30 dB dips).
fn lin_drops(t0: f64, t1: f64, rate: f64, seed: u64, out: &mut Vec<LinDrop>) {
    out.clear();
    if rate <= 0.0 {
        return;
    }
    let p = (rate * 0.01).min(1.0);
    for k in (t0 * 100.0).floor() as i64 - 6..=(t1 * 100.0).floor() as i64 {
        let hk = hash64(seed ^ (k as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15));
        if h01(hk) >= p {
            continue;
        }
        let start = (k as f64 + h01(hk ^ 1)) * 0.01;
        let len = 0.005 + 0.055 * h01(hk ^ 2);
        if start + len < t0 || start >= t1 {
            continue;
        }
        let u = h01(hk ^ 3);
        let (spacing, depth) = if h01(hk ^ 4) < 0.7 { ((0.3 + 3.0 * u) * 1e-6, 0.0) } else { (0.0, 1.0 - 10f64.powf(-(6.0 + 24.0 * u) / 20.0)) };
        out.push(LinDrop { start, len, spacing, depth });
    }
}

struct Lin {
    /// Record pre-emphasis per track, the old programme's.
    pre: [Fo; 2],
    pre_old: [Fo; 2],
    /// Tape history per track (oldest first) and the block's work buffer.
    hist: [Vec<f32>; 2],
    buf: [Vec<f32>; 2],
    /// Playback FIR (losses × EQ) and its design key; hiss (shaped by the EQ) and
    /// modulation-noise tables.
    fir: Vec<f32>,
    key: [i64; 6],
    hiss: Vec<f32>,
    modn: Vec<f32>,
    /// FIR input (its history + the block) per track, output scratch.
    fx: [Vec<f32>; 2],
    fy: Vec<f32>,
    hp: [Biquad; 2],
    dlp: [f32; 2],
    /// Print-through ring per track, write position, echo low-pass.
    pt: [Vec<f32>; 2],
    pt_w: usize,
    pt_f: [[Biquad; 2]; 2],
    /// Transport: W&F state, its displacement at the last control tick, samples into the tick;
    /// the snag lag (samples) likewise.
    wf: Wf,
    wfp: WfPar,
    wf_key: [i64; 4],
    d_prev: f64,
    d_next: f64,
    lag_prev: f64,
    lag_next: f64,
    k: usize,
    /// Wrong-speed read offset (samples behind the newest) and the cross-fade's old offset.
    ws: f64,
    ws_old: f64,
    ws_fade: usize,
    ws_on: bool,
    drops: Vec<LinDrop>,
    pos: Vec<f64>,
}

impl Lin {
    fn new() -> Self {
        Lin {
            pre: [Fo::default(); 2],
            pre_old: [Fo::default(); 2],
            hist: [vec![0.0; HIST], vec![0.0; HIST]],
            buf: [Vec::new(), Vec::new()],
            fir: Vec::new(),
            key: [i64::MIN; 6],
            hiss: Vec::new(),
            modn: Vec::new(),
            fx: [Vec::new(), Vec::new()],
            fy: Vec::new(),
            hp: [Biquad::default(); 2],
            dlp: [0.0; 2],
            pt: [Vec::new(), Vec::new()],
            pt_w: 0,
            pt_f: [[Biquad::default(); 2]; 2],
            wf: Wf::default(),
            wfp: WfPar::default(),
            wf_key: [i64::MIN; 4],
            d_prev: 0.0,
            d_next: 0.0,
            lag_prev: 0.0,
            lag_next: 0.0,
            k: CR,
            ws: 0.0,
            ws_old: 0.0,
            ws_fade: 0,
            ws_on: false,
            drops: Vec::new(),
            pos: Vec::new(),
        }
    }

    /// The playback FIR for the speed, clog and azimuth; the hiss table through the EQ.
    fn design(&mut self, c: &AudioCfg, rng: &mut Rng) {
        let v = c.v_play.max(1e-4);
        let w_tan = c.tr.lin_w * c.az_deg.to_radians().tan().abs();
        let d = D0 + D_CLOG * c.clog.clamp(0.0, 1.0);
        let key = [(v * 1e6) as i64, (w_tan * 1e9) as i64, (d * 1e9) as i64, c.bw as i64, c.lf as i64, 1];
        if key == self.key && !self.fir.is_empty() {
            return;
        }
        self.key = key;
        let pre = Fo::shelf(2500.0, 7500.0);
        self.pre = [pre; 2];
        self.pre_old = [pre; 2];
        let loss = |f: f64, d: f64, wt: f64| {
            let lam = v / f.max(1.0);
            sinc(PI * GAP / lam) * (-2.0 * PI * d / lam).exp() * sinc(PI * wt / lam)
        };
        let boost = 10f64.powf(EQ_MAX_DB / 20.0);
        let bw = c.bw;
        // the deck's playback EQ: makes up the nominal losses at its speed (the record
        // pre-emphasis did part), at most +12 dB, then its low-pass. (v0.8.119 critic: by the
        // losses' size — past the gap's null, f > v / g, they turn negative and the cap missed
        // them: EP's hiss was a 9 kHz whistle)
        let eq = move |f: f64| (1.0 / (pre.mag(f) * loss(f, D0, 0.0).abs()).max(1e-12)).min(boost) / (1.0 + (f / bw).powi(8)).sqrt();
        let box_len = (w_tan / v * FS).ceil() as usize;
        let taps = ((63 + 2 * box_len).min(LIN_FIR_MAX)) | 1;
        let (h, _) = design_from_response(|f| (loss(f.abs(), d, w_tan) * eq(f.abs()), 0.0), FS, taps);
        self.fir = h;
        // hiss: the tape's own noise read through the playback head (its gap, 0.25 µm spacing,
        // the azimuth) and the EQ, with the head amplifier's noise through the EQ alone (12 dB
        // under the tape's at mid band): broadband up to the deck's low-pass, a little bright
        // where the EQ boosts (the slow speeds)
        let tape = move |f: f64| {
            let lam = v / f.max(1.0);
            (sinc(PI * GAP / lam) * (-2.0 * PI * 0.25e-6 / lam).exp() * sinc(PI * w_tan / lam)).abs()
        };
        let (hh, _) = design_from_response(|f| (eq(f.abs()) * (tape(f.abs()).powi(2) + 0.063).sqrt(), 0.0), FS, 63);
        // (unit rms)
        let n = 1 << 15;
        let g = gauss_table();
        let o = (rng.next_u64() as usize) & GMASK;
        let x: Vec<f32> = (0..n + hh.len() - 1).map(|i| g[(o + i) & GMASK]).collect();
        let mut y = vec![0.0f32; n];
        fir(&x, &hh, &mut y);
        let rms = (y.iter().map(|&v| (v as f64).powi(2)).sum::<f64>() / n as f64).sqrt().max(1e-12);
        self.hiss = y.into_iter().map(|v| (v as f64 / rms) as f32).collect();
        if self.modn.is_empty() {
            // modulation noise: 300 Hz – 4 kHz, unit rms
            let mut bp = [Biquad::highpass(300.0, 0.7, FS), Biquad::lowpass(4000.0, 0.7, FS)];
            let o = (rng.next_u64() as usize) & GMASK;
            let mut m: Vec<f32> = (0..1 << 14).map(|i| bp.iter_mut().fold(g[(o + i) & GMASK], |v, b| b.tick(v))).collect();
            let rms = (m.iter().map(|&v| (v as f64).powi(2)).sum::<f64>() / m.len() as f64).sqrt().max(1e-12);
            m.iter_mut().for_each(|v| *v = (*v as f64 / rms) as f32);
            self.modn = m;
        }
        let lf = c.lf;
        self.hp = [Biquad::highpass(lf, 0.6, FS); 2];
        self.pt_f = [print_filter(v); 2];
        for fx in self.fx.iter_mut() {
            fx.clear();
        }
    }

    /// Record, the tape, playback; `x` the programme per track (the block), `old` the old
    /// programme's; returns into `out` per track. `base` is the read delay (samples) the path
    /// keeps on average; `extra` how far it must reach beyond it.
    #[allow(clippy::too_many_arguments)]
    fn process(&mut self, c: &AudioCfg, x: [&[f32]; 2], old: Option<[&[f32]; 2]>, nt: usize, base: (f64, f64), rng: &mut Rng, seeds: (u64, u64), mut out: [&mut [f32]; 2]) {
        let n = x[0].len();
        self.design(c, rng);
        let snags = c.snag_rate > 0.0 && c.snag_depth > 0.0;
        let ws_on = (c.ratio - 1.0).abs() > 1e-6;
        // (the reads reach back the delay and as far again with W&F: v0.8.119 critic)
        let bmax = base.0.max(base.1);
        let hl = if snags || ws_on || 2.0 * bmax + 64.0 > HIST as f64 { HIST_LONG } else { HIST };
        for h in self.hist.iter_mut() {
            if h.len() != hl {
                let keep = h.len().min(hl);
                let mut nh = vec![0.0f32; hl];
                nh[hl - keep..].copy_from_slice(&h[h.len() - keep..]);
                *h = nh;
            }
        }
        // ---- record: pre-emphasis, saturation; the old recording's residue
        for t in 0..nt {
            let b = &mut self.buf[t];
            b.clear();
            b.extend_from_slice(&self.hist[t]);
            let pre = &mut self.pre[t];
            b.extend(x[t].iter().map(|&v| (pre.tick(v) / LIN_SAT).tanh() * LIN_SAT));
            if let Some(o) = old.filter(|_| c.erase_left > 0.0) {
                let g = c.erase_left as f32;
                let po = &mut self.pre_old[t];
                for (v, &ov) in b[hl..].iter_mut().zip(o[t]) {
                    *v += g * (po.tick(ov) / LIN_SAT).tanh() * LIN_SAT;
                }
            }
        }
        // ---- print-through: the layer one reel turn earlier, through the print's spectrum
        // (`print_filter`: long wavelengths print best)
        if c.print_db > -80.0 && c.print_turn_s > 0.0 {
            let dly = (c.print_turn_s * FS) as usize;
            let need = (2 * dly + 2 * n).next_power_of_two();
            let lvl = 10f32.powf(c.print_db as f32 / 20.0);
            let w0 = self.pt_w;
            for t in 0..nt {
                if self.pt[t].len() < need {
                    self.pt[t] = vec![0.0; need];
                    self.pt_w = 0;
                }
                let m = self.pt[t].len() - 1;
                let (ring, pf) = (&mut self.pt[t], &mut self.pt_f[t]);
                for (i, v) in self.buf[t][hl..].iter_mut().enumerate() {
                    let w = w0.wrapping_add(i);
                    ring[w & m] = *v;
                    let e0 = pf[0].tick(ring[w.wrapping_sub(dly) & m]);
                    let e = pf[1].tick(e0);
                    *v += lvl * e;
                }
            }
            self.pt_w = w0.wrapping_add(n);
        }
        // ---- transport: W&F (+ snag lag) per control tick, wrong-speed offset per sample
        let wkey = [(c.wf * 1e7) as i64, (c.v_play * 1e6) as i64, (c.v_sp * 1e6) as i64, (c.field_rate * 1e3) as i64];
        if wkey != self.wf_key {
            self.wf_key = wkey;
            self.wfp = WfPar::new(c, c.wf);
        }
        let ffir = self.fir.len();
        // the read delay: the path's (`base`, gliding from .0 to .1 over the block) less the
        // FIR's own
        let m_fir = ((ffir - 1) / 2) as f64;
        let reach = (base.0.min(base.1) - m_fir - 8.0).max(0.0);
        let span = (WS_SPAN * FS).min((hl as f64) - 2.0 * bmax - 64.0 - WS_FADE as f64).max(0.0);
        // jump before the cross-fade's old read leaves the recorded stretch
        let (ws_lo, ws_hi) = ((c.ratio - 1.0).max(0.0) * WS_FADE as f64, span - (1.0 - c.ratio).max(0.0) * WS_FADE as f64);
        for t in 0..nt {
            let fx = &mut self.fx[t];
            if fx.len() < ffir - 1 {
                fx.clear();
                fx.resize(ffir - 1, 0.0);
            }
        }
        let mut pos = std::mem::take(&mut self.pos);
        pos.clear();
        pos.resize(n, 0.0);
        let mut pos_old: Vec<f64> = Vec::new();
        let mut fade: Vec<f32> = Vec::new();
        for i in 0..n {
            if self.k >= CR {
                self.k = 0;
                self.d_prev = self.d_next;
                let d = self.wf.tick(&self.wfp, rng);
                // the capstan servo keeps the tape near its place: soft limit
                self.d_next = if reach > 0.0 { reach * (d / reach).tanh() } else { 0.0 };
                self.lag_prev = self.lag_next;
                self.lag_next = if snags { snag(seeds.0, c.t0 + (i + CR) as f64 / FS, c.snag_rate, c.snag_depth).1.min(SNAG_LAG_MAX) * FS } else { 0.0 };
            }
            let u = self.k as f64 / CR as f64;
            self.k += 1;
            let rd = base.0 + (base.1 - base.0) * i as f64 / n as f64 - m_fir;
            let d = rd + self.d_prev + u * (self.d_next - self.d_prev) + self.lag_prev + u * (self.lag_next - self.lag_prev);
            if ws_on {
                // the tape moves at `ratio` × the recording's speed: the head runs ahead of
                // (or falls behind) the recording; it loops back over the last `span`
                if !self.ws_on {
                    self.ws_on = true;
                    self.ws = if c.ratio > 1.0 { span } else { 0.0 };
                }
                self.ws += 1.0 - c.ratio;
                if self.ws < ws_lo || self.ws > ws_hi {
                    self.ws_old = self.ws;
                    self.ws = if self.ws < ws_lo { span } else { 0.0 };
                    self.ws_fade = WS_FADE;
                }
                if self.ws_fade > 0 {
                    self.ws_old += 1.0 - c.ratio;
                    if pos_old.is_empty() {
                        pos_old = vec![0.0; n];
                        fade = vec![1.0; n];
                    }
                    pos_old[i] = (hl + i) as f64 - d - self.ws_old;
                    fade[i] = 1.0 - self.ws_fade as f32 / WS_FADE as f32;
                    self.ws_fade -= 1;
                }
            } else {
                self.ws_on = false;
                self.ws = 0.0;
                self.ws_fade = 0;
            }
            pos[i] = (hl + i) as f64 - d - self.ws;
        }
        // ---- playback: read, losses + EQ (FIR), LF loss, hiss, modulation noise, drop-outs
        let lin_snr = (LIN_NOM as f64) * std::f64::consts::FRAC_1_SQRT_2 * 10f64.powf(-c.snr_db / 20.0);
        let mod_g = if c.mod_db > -90.0 { 10f32.powf(c.mod_db as f32 / 20.0) } else { 0.0 };
        lin_drops(c.t0, c.t0 + n as f64 / FS, c.drop_rate, seeds.1, &mut self.drops);
        self.fy.resize(n, 0.0);
        let mut mo = (rng.next_u64() as usize) % self.modn.len().max(1);
        for t in 0..nt {
            let b = &self.buf[t];
            let fx = &mut self.fx[t];
            let h0 = fx.len();
            fx.reserve(n);
            for i in 0..n {
                let mut v = cubic_at(b, pos[i]);
                if !pos_old.is_empty() && fade[i] < 1.0 {
                    v = fade[i] * v + (1.0 - fade[i]) * cubic_at(b, pos_old[i]);
                }
                fx.push(v);
            }
            fir(&fx[..], &self.fir, &mut self.fy);
            fx.drain(..h0 + n - (ffir - 1));
            let mut ho = (rng.next_u64() as usize) % self.hiss.len();
            let hs = &self.hiss;
            let hp = &mut self.hp[t];
            let dlp = &mut self.dlp[t];
            let o = &mut out[t];
            let (ml, hl2) = (self.modn.len(), hs.len());
            for i in 0..n {
                let mut v = hp.tick(self.fy[i]);
                if mod_g > 0.0 {
                    v += mod_g * v * self.modn[mo];
                    mo = if mo + 1 == ml { 0 } else { mo + 1 };
                }
                v += lin_snr as f32 * hs[ho];
                ho = if ho + 1 == hl2 { 0 } else { ho + 1 };
                if !self.drops.is_empty() {
                    let ts = c.t0 + i as f64 / FS;
                    let (mut sp, mut g) = (0.0f64, 1.0f64);
                    for e in &self.drops {
                        let q = (ts - e.start) / e.len;
                        if (0.0..1.0).contains(&q) {
                            let s = (PI * q).sin();
                            sp += e.spacing * s;
                            g *= 1.0 - e.depth * s;
                        }
                    }
                    if sp > 0.0 {
                        // spacing loss ≈ a one-pole at 0.055 v / d
                        let fc = (0.055 * c.v_play / sp).clamp(150.0, 20e3);
                        let a = (1.0 - (-2.0 * PI * fc / FS).exp()) as f32;
                        *dlp += a * (v - *dlp);
                        v = *dlp;
                    } else {
                        *dlp = v;
                    }
                    v *= g as f32;
                } else {
                    *dlp = v;
                }
                o[i] = v;
            }
        }
        for t in 0..nt {
            let b = &self.buf[t];
            let lb = b.len();
            self.hist[t].copy_from_slice(&b[lb - hl..]);
        }
        self.pos = pos;
    }
}

// ------------------------------------------------------------------------------------------
// Hi-Fi (AFM)
// ------------------------------------------------------------------------------------------

#[derive(Clone)]
struct HfChan {
    rec_hp: Biquad,
    rec_lp: [Biquad; 2],
    pre: Fo,
    de: Fo,
    wc: Fo,
    we: Fo,
    pc: f32,
    pe: f32,
    /// The modulator's input history (inverse hold FIR).
    ih: Vec<f32>,
    /// The recorded modulation (for field jumps), its write position.
    ring: Vec<f32>,
    rw: usize,
    /// Carrier-relative noise phase of the last FM sample; the held sound (96 kHz), the
    /// bridging pulse's and the drop-out hold's samples left, bridging pulses due in the next
    /// block (96 kHz samples from its start); the drop-out detector.
    th: f32,
    held: f32,
    bh: i64,
    dh: i32,
    pend: Vec<i64>,
    holding: bool,
    env: f32,
    /// Decimator histories (FM rate, 96 kHz).
    d1: Vec<f32>,
    d2: Vec<f32>,
    /// The old programme's record chain and its carrier's phasor relative to the new one.
    o_hp: Biquad,
    o_lp: [Biquad; 2],
    o_pre: Fo,
    o_wc: Fo,
    o_pc: f32,
    o_ih: Vec<f32>,
    o_rot: (f32, f32),
    /// Output delay (aligns with the linear track's path: a ring read at a fractional delay
    /// that follows the path's) and its write position.
    dl: Vec<f32>,
    dw: usize,
}

impl HfChan {
    fn new() -> Self {
        let pre = Fo::shelf(2000.0, 20000.0);
        let wt = Fo::shelf(1000.0, 3000.0);
        let lp = [Biquad::lowpass(20e3, 0.541, FS), Biquad::lowpass(20e3, 1.307, FS)];
        let f = hf_filters();
        HfChan {
            rec_hp: Biquad::highpass(10.0, 0.7, FS),
            rec_lp: lp,
            pre,
            de: pre.inverse(),
            wc: wt,
            we: wt,
            pc: HF_REF * HF_REF,
            pe: HF_REF * HF_REF,
            ih: vec![0.0; f.isinc.len() - 1],
            ring: vec![0.0; 1 << 16],
            rw: 0,
            th: 0.0,
            held: 0.0,
            bh: 0,
            dh: 0,
            pend: Vec::new(),
            holding: false,
            env: 1.0,
            d1: vec![0.0; f.dec1.len() - 1],
            d2: vec![0.0; f.dec2.len() - 1],
            o_hp: Biquad::highpass(10.0, 0.7, FS),
            o_lp: lp,
            o_pre: pre,
            o_wc: wt,
            o_pc: HF_REF * HF_REF,
            o_ih: vec![0.0; f.isinc.len() - 1],
            o_rot: (1.0, 0.0),
            dl: vec![0.0; HF_DL],
            dw: 0,
        }
    }

    /// Record chain at 48 kHz: band limit, pre-emphasis, compressor, the modulator's inverse
    /// hold, deviation limiter.
    #[allow(clippy::too_many_arguments)]
    fn record(x: &[f32], nr: bool, hp: &mut Biquad, lp: &mut [Biquad; 2], pre: &mut Fo, wc: &mut Fo, pc: &mut f32, ih: &mut Vec<f32>, out: &mut Vec<f32>) {
        let (ka, kr) = (det_k(0.004), det_k(0.060));
        let f = hf_filters();
        let h0 = ih.len();
        for &v in x {
            let y0 = lp[0].tick(hp.tick(v));
            let mut y = pre.tick(lp[1].tick(y0));
            if nr {
                // feedback 2:1: y = x · ref / L(y)
                let l = pc.max(HF_REF * HF_REF * HF_FLOOR * HF_FLOOR).sqrt();
                y *= HF_REF / l;
                let w = wc.tick(y);
                let p = w * w;
                *pc += if p > *pc { ka } else { kr } * (p - *pc);
            }
            ih.push(y);
        }
        out.resize(x.len(), 0.0);
        fir(&ih[..], &f.isinc, out);
        ih.drain(..ih.len() - h0);
        for v in out.iter_mut() {
            // the deviation limiter (soft above 0.9)
            let a = v.abs();
            if a > 0.9 {
                *v = (0.9 + 0.1 * ((a - 0.9) / 0.1).tanh()).copysign(*v);
            }
        }
    }
}

fn det_k(tau: f64) -> f32 {
    (1.0 - (-1.0 / (tau * FS)).exp()) as f32
}

/// A head switch inside a block (FM-sample index), its phase jump and the gap with no
/// recorded carrier next to it.
#[derive(Clone, Copy)]
struct Switch {
    k: i64,
    jump: f32,
    gap: (i64, i64),
}

struct HiFi {
    ch: [HfChan; 2],
    /// Carrier level per FM sample per channel (block scratch), demodulator output, the
    /// modulation at 48 kHz (block), the 96 kHz stage.
    amp: [Vec<f32>; 2],
    fm: Vec<f32>,
    m: [Vec<f32>; 2],
    mo: [Vec<f32>; 2],
    y96: Vec<f32>,
    /// The deck's carrier detector: power (smoothed), Hi-Fi on (Auto), how long good / bad
    /// (s); the Hi-Fi mute (squelch: only a carrier gone for a while — a marginal one plays,
    /// crackling).
    pow: f32,
    ok: bool,
    good: f64,
    bad: f64,
    slow: f32,
    alive: bool,
    s_good: f64,
    s_bad: f64,
    /// Field timing: the field the last block ended in; tape lag in fields (snags, wrong
    /// speed) and the wrong-speed head offset (pitches) at its start.
    field: i64,
    lag_f: f64,
    ws_x: f64,
    sw: Vec<Switch>,
    drops: Vec<(f64, f64, f64)>,
    started: bool,
    /// The drop-out detector per 96 kHz sample of the block (scratch).
    low: Vec<bool>,
    /// (v0.8.123) The heads' clogs: the Hi-Fi's own heads (VHS) — loss now, its target, time
    /// left (s), their random events' generator — and the video heads' at the last block's end
    /// (the AFM on the video heads: Betamax, Video8).
    clog: [f64; 2],
    clog_tgt: [f64; 2],
    clog_left: [f64; 2],
    clog_rng: Rng,
    clog_vid0: [f64; 2],
}

impl HiFi {
    fn new() -> Self {
        HiFi {
            ch: [HfChan::new(), HfChan::new()],
            amp: [Vec::new(), Vec::new()],
            fm: Vec::new(),
            m: [Vec::new(), Vec::new()],
            mo: [Vec::new(), Vec::new()],
            y96: Vec::new(),
            pow: 0.0,
            ok: false,
            good: 0.0,
            bad: 0.0,
            slow: 0.0,
            alive: false,
            s_good: 0.0,
            s_bad: 0.0,
            field: i64::MIN,
            lag_f: 0.0,
            ws_x: 0.0,
            sw: Vec::new(),
            drops: Vec::new(),
            started: false,
            low: Vec::new(),
            clog: [0.0; 2],
            clog_tgt: [0.0; 2],
            clog_left: [0.0; 2],
            clog_rng: Rng(0xC106_5EED_0A1F_u64),
            clog_vid0: [0.0; 2],
        }
    }

    /// (v0.8.123) The Hi-Fi's own heads' random clogs over `dt` s (as the video heads'
    /// `mech::Servo`: the tape's debris builds up on a head and it loses most of its output for
    /// 0.15–3 s — a fifth of the time both heads; built up and cleared over a couple of fields).
    fn step_clogs(&mut self, rate: f64, dt: f64) {
        for hd in 0..2 {
            if self.clog_left[hd] > 0.0 {
                self.clog_left[hd] -= dt;
                if self.clog_left[hd] <= 0.0 {
                    self.clog_tgt[hd] = 0.0;
                }
            } else if rate > 0.0 && (self.clog_rng.uniform() as f64) < rate * dt * 0.5 {
                let both = self.clog_rng.uniform() < 0.2;
                let d = 0.15 * 20f64.powf(self.clog_rng.uniform() as f64);
                let depth = 0.9 + 0.1 * self.clog_rng.uniform() as f64;
                for h2 in 0..2 {
                    if h2 == hd || both {
                        self.clog_left[h2] = d;
                        self.clog_tgt[h2] = depth;
                    }
                }
            }
            self.clog[hd] += (self.clog_tgt[hd] - self.clog[hd]) * (dt / 0.03).min(1.0);
        }
    }

    /// Carrier level (re a full carrier) for the head geometry at field phase `frac` with the
    /// extra offset `dx` (pitches).
    #[inline]
    fn level(c: &AudioCfg, frac: f64, dx: f64) -> f64 {
        let x = c.x0 + dx + c.skew * (frac - 0.5) + c.bow * (4.0 * frac * (1.0 - frac) - 2.0 / 3.0);
        carrier_level(x, c.pitch, c.w_head, c.w_track, c.w_ref)
    }

    /// Record → tape → playback of the Hi-Fi tracks for a block. `src`: the programme per AFM
    /// channel (48 kHz), `old` the old programme's. Writes the demodulated, expanded sound per
    /// channel into `out` (delayed by `base` samples in all), and the carrier detector's view
    /// per sample into `det`: (Hi-Fi on for Auto, carrier there for the Hi-Fi mute).
    #[allow(clippy::too_many_arguments)]
    fn process(&mut self, c: &AudioCfg, src: [&[f32]; 2], old: Option<[&[f32]; 2]>, nch: usize, base: (f64, f64), rng: &mut Rng, seeds: (u64, u64), mut out: [&mut [f32]; 2], det: &mut [(bool, bool)]) {
        let n = src[0].len();
        let nf = n * OS;
        let f = hf_filters();
        let fr = c.field_rate;
        // ---- record (48 kHz)
        for k in 0..nch {
            let ch = &mut self.ch[k];
            HfChan::record(src[k], c.tr.nr, &mut ch.rec_hp, &mut ch.rec_lp, &mut ch.pre, &mut ch.wc, &mut ch.pc, &mut ch.ih, &mut self.m[k]);
            if let Some(o) = old.filter(|_| c.erase_left > 0.0) {
                HfChan::record(o[k], c.tr.nr, &mut ch.o_hp, &mut ch.o_lp, &mut ch.o_pre, &mut ch.o_wc, &mut ch.o_pc, &mut ch.o_ih, &mut self.mo[k]);
            }
        }
        // ---- geometry: the field phase (head switches), the tape lag in fields (snags; wrong
        // speed), the carrier level per audio sample
        let snags = c.snag_rate > 0.0 && c.snag_depth > 0.0;
        let ws_on = (c.ratio - 1.0).abs() > 1e-6;
        let spf = FS / fr;
        let max_lag = (WS_SPAN * fr).floor();
        self.sw.clear();
        let mut lvl = vec![0.0f32; n + 1];
        let mut lag_s = vec![0usize; n];
        let phase0 = c.t0 * fr;
        if !self.started {
            self.field = phase0.floor() as i64;
            self.started = true;
        }
        let fc = c.tr.afm;
        // the snag lag (fields) at the control rate, linear in between
        // (the VCR's snag sequence, as the picture's and the linear track's: v0.8.119 critic)
        let snag_f = |i: usize| -> f64 { if snags { snag(seeds.0, c.t0 + i as f64 / FS, c.snag_rate, c.snag_depth).1.min(SNAG_LAG_MAX) * fr } else { 0.0 } };
        let (mut sl0, mut sl1, mut si) = (snag_f(0), snag_f(CR), 0usize);
        // (v0.8.123) the heads' output: worn heads, an old tape (`head_gain`), and their clogs
        // — the Hi-Fi's own heads (stepped at the control rate) or, the AFM on the video heads,
        // theirs (from the last block's to now across the block)
        let own = c.tr.own_heads;
        let vid1 = c.clog_vid;
        let vid0 = std::mem::replace(&mut self.clog_vid0, vid1);
        let clogs_on = (own && (c.clog_rate > 0.0 || self.clog.iter().any(|&x| x > 1e-6))) || (!own && (vid0.iter().chain(&vid1).any(|&x| x > 0.0)));
        let mut hg = [c.head_gain; 2];
        for i in 0..=n {
            if i >= si + CR {
                si += CR;
                sl0 = sl1;
                sl1 = snag_f(si + CR);
            }
            if clogs_on && i % CR == 0 {
                if own {
                    if i < n {
                        self.step_clogs(c.clog_rate, CR as f64 / FS);
                    }
                    hg = [c.head_gain * (1.0 - self.clog[0]), c.head_gain * (1.0 - self.clog[1])];
                } else {
                    let u = i as f64 / n.max(1) as f64;
                    hg = [0, 1].map(|h| c.head_gain * (1.0 - (vid0[h] + (vid1[h] - vid0[h]) * u).clamp(0.0, 1.0)));
                }
            }
            let sl = sl0 + (sl1 - sl0) * (i - si) as f64 / CR as f64;
            let t = c.t0 + i as f64 / FS;
            let ph = t * fr;
            let fi = ph.floor() as i64;
            let frac = ph - fi as f64;
            if i < n && fi != self.field {
                // a head switch (each field boundary passed in this sample)
                let ks = (((fi as f64 / fr - c.t0) * FS_BB).round() as i64).max(0);
                if ws_on {
                    self.ws_x = (self.ws_x + (c.ratio - 1.0) * (fi - self.field) as f64).rem_euclid(2.0);
                    self.lag_f += (1.0 - c.ratio) * (fi - self.field) as f64;
                    if self.lag_f < 0.0 || self.lag_f > max_lag {
                        self.lag_f = if self.lag_f < 0.0 { max_lag } else { 0.0 };
                    }
                } else {
                    self.ws_x = 0.0;
                    self.lag_f = 0.0;
                }
                let head = fi.rem_euclid(2) as usize;
                // the heads' timing difference × the carrier, tape tension (20 ns rms); Beta:
                // the heads use different carriers (no phase relation)
                let jump = if (fc[0][0] - fc[1][0]).abs() > 1.0 {
                    2.0 * PI * h01(hash64(seeds.0 ^ fi as u64))
                } else {
                    let dt = c.skew_us * 1e-6 * if head == 1 { 1.0 } else { -1.0 } + 20e-9 * (rng.gauss() as f64);
                    (2.0 * PI * fc[head][0] * dt).rem_euclid(2.0 * PI)
                };
                // the record deck switched elsewhere: no carrier written for |err| (beyond
                // the record heads' few µs of overlap) after (later) or before the switch
                let g = ((c.sw_err_us.abs() - 4.0).max(0.0) * 1e-6 * FS_BB).round() as i64;
                let gap = if c.sw_err_us > 0.0 { (ks, ks + g) } else { (ks - g, ks) };
                self.sw.push(Switch { k: ks, jump: jump as f32, gap });
                self.field = fi;
            }
            // the tape lags: the heads leave the tracks (as the video's servo sees it); wrong
            // speed: they cross (ratio − 1) tracks a field
            let mut dx = sl;
            if ws_on {
                dx += self.ws_x + (c.ratio - 1.0) * frac;
            }
            lvl[i] = (Self::level(c, frac, dx) * hg[fi.rem_euclid(2) as usize]) as f32;
            if i < n {
                lag_s[i] = ((sl.round() + self.lag_f.floor()) * spf).round() as usize;
            }
        }
        // (a record deck that switched earlier left no carrier before the switch: the gap
        // before the next field's switch can start inside this block — v0.8.119 critic)
        let g = ((c.sw_err_us.abs() - 4.0).max(0.0) * 1e-6 * FS_BB).round() as i64;
        if c.sw_err_us < 0.0 && g > 0 {
            let ks = (((self.field + 1) as f64 / fr - c.t0) * FS_BB).round() as i64;
            if ks - g < nf as i64 && ks >= nf as i64 {
                self.sw.push(Switch { k: i64::MAX / 4, jump: 0.0, gap: (ks - g, ks) });
            }
        }
        // ---- the modulation read from the tape (field jumps) and the carrier per FM sample
        let rmask = self.ch[0].ring.len() - 1;
        for k in 0..nch {
            let ch = &mut self.ch[k];
            for i in 0..n {
                ch.ring[(ch.rw + i) & rmask] = self.m[k][i];
            }
            if lag_s.iter().any(|&l| l > 0) {
                for i in 0..n {
                    self.m[k][i] = ch.ring[(ch.rw + i).wrapping_sub(lag_s[i].min(rmask - n)) & rmask];
                }
            }
            ch.rw = (ch.rw + n) & rmask;
        }
        // tape drop-outs (one possible per 2 ms slot, 5–80 µs, 6–18 dB at 1.3 MHz: a third of
        // the video's in dB — the AFM wavelength is three times longer)
        self.drops.clear();
        if c.hf_drop_rate > 0.0 {
            let p = (c.hf_drop_rate * 0.002).min(1.0);
            let (t0, t1) = (c.t0, c.t0 + n as f64 / FS);
            for s in (t0 * 500.0).floor() as i64 - 1..=(t1 * 500.0).floor() as i64 {
                let hk = hash64(seeds.1 ^ 0xD20F ^ (s as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15));
                if h01(hk) >= p {
                    continue;
                }
                let st = (s as f64 + h01(hk ^ 1)) * 0.002;
                let len = 5e-6 * 16f64.powf(h01(hk ^ 2));
                if st + len < t0 || st >= t1 {
                    continue;
                }
                self.drops.push((st, len, 6.0 + 12.0 * h01(hk ^ 3)));
            }
        }
        for k in 0..nch {
            let a = &mut self.amp[k];
            a.resize(nf, 0.0);
            for i in 0..n {
                let (l0, l1) = (lvl[i], lvl[i + 1]);
                let d = (l1 - l0) / OS as f32;
                for j in 0..OS {
                    a[i * OS + j] = l0 + d * j as f32;
                }
            }
            for s in &self.sw {
                for q in s.gap.0.max(0)..s.gap.1.min(nf as i64) {
                    a[q as usize] = 0.0;
                }
            }
            // a drop-out's depth (dB) scales with the carrier frequency (spacing loss)
            let fk = fc[0][k] / fc[0][0].max(1.0);
            for &(st, len, db) in &self.drops {
                let k0 = (((st - c.t0) * FS_BB).floor() as i64).max(0);
                let k1 = (((st + len - c.t0) * FS_BB).ceil() as i64).min(nf as i64);
                for q in k0..k1 {
                    let u = ((q as f64 / FS_BB + c.t0 - st) / len).clamp(0.0, 1.0);
                    a[q as usize] *= 10f32.powf(-(db * fk * (PI * u).sin()) as f32 / 20.0);
                }
            }
        }
        // ---- the channel and the discriminator (FM rate), per channel
        let kdev = (2.0 * PI * c.tr.dev / FS_BB) as f32;
        let sig = (10f64.powf(-(c.tr.cn_db + c.cn_off_db) / 20.0) * std::f64::consts::FRAC_1_SQRT_2) as f32;
        let ke = (1.0 - (-1.0 / (2e-6 * FS_BB)).exp()) as f32;
        let g = gauss_table();
        let er = (c.erase_left * 0.3) as f32;
        let mut pw = vec![0.0f32; n];
        for k in 0..nch {
            let ch = &mut self.ch[k];
            let m = &self.m[k];
            let a = &self.amp[k];
            let fm = &mut self.fm;
            fm.resize(nf, 0.0);
            let mut gi = (rng.next_u64() as usize) & GMASK & !1;
            let mut swi = 0;
            let use_old = old.is_some() && er > 0.0;
            let (thr_lo, thr_hi) = (DET_LO * 0.5, DET_LO);
            let next_sw = |swi: usize| self.sw.get(swi).map_or(i64::MAX, |s| s.k);
            let mut nxt = next_sw(0);
            // the drop-out detector's verdict per 96 kHz sample (carrier time)
            self.low.clear();
            self.low.resize(2 * n, false);
            for i in 0..n {
                let dphi = kdev * m[i];
                let rot = if use_old {
                    let dd = kdev * (self.mo[k][i] - m[i]);
                    (dd.cos(), dd.sin())
                } else {
                    (1.0, 0.0)
                };
                let mut pacc = 0.0f32;
                for j in 0..OS {
                    let q = (i * OS + j) as i64;
                    let ak = a[q as usize];
                    let (nr, ni) = (g[gi], g[gi + 1]);
                    gi = (gi + 2) & GMASK;
                    let (mut re, mut im) = (ak + sig * nr, sig * ni);
                    if use_old {
                        let (r0, i0) = ch.o_rot;
                        ch.o_rot = (r0 * rot.0 - i0 * rot.1, r0 * rot.1 + i0 * rot.0);
                        re += er * ch.o_rot.0;
                        im += er * ch.o_rot.1;
                    }
                    // the noise's phase against the carrier (a strong carrier: the series to
                    // the 3rd order, error < 1e-5 rad for |im| < re / 8)
                    let th = if re > 8.0 * im.abs() {
                        let z = im / re;
                        z * (1.0 - z * z * (1.0 / 3.0))
                    } else {
                        atan2f(im, re)
                    };
                    let mut d = dphi + th - ch.th;
                    ch.th = th;
                    // the head switch: the two heads' signals meet with a phase step
                    if q == nxt {
                        d += self.sw[swi].jump;
                        swi += 1;
                        nxt = next_sw(swi);
                    }
                    while d > std::f32::consts::PI {
                        d -= std::f32::consts::TAU;
                    }
                    while d < -std::f32::consts::PI {
                        d += std::f32::consts::TAU;
                    }
                    let p = re * re + im * im;
                    pacc += p;
                    ch.env += ke * (p - ch.env);
                    ch.holding = if ch.holding { ch.env < thr_hi } else { ch.env < thr_lo };
                    if ch.holding {
                        self.low[q as usize >> 2] = true;
                    }
                    fm[q as usize] = d;
                }
                if k == 0 {
                    pw[i] = pacc / OS as f32;
                } else {
                    pw[i] = pw[i].min(pacc / OS as f32);
                }
                if use_old {
                    // keep the phasor on the unit circle
                    let (r0, i0) = ch.o_rot;
                    let s = 1.0 / (r0 * r0 + i0 * i0).sqrt();
                    ch.o_rot = (r0 * s, i0 * s);
                }
            }
            // ---- decimate 384 → 96 → 48 kHz (normalised: full deviation = 1)
            let inv = 1.0 / kdev;
            let h1 = ch.d1.len();
            ch.d1.extend_from_slice(&fm[..nf]);
            self.y96.resize(2 * n, 0.0);
            for (o, y) in self.y96.iter_mut().enumerate() {
                *y = dot(&ch.d1[o * 4..o * 4 + f.dec1.len()], &f.dec1) * inv;
            }
            ch.d1.drain(..nf);
            debug_assert_eq!(ch.d1.len(), h1);
            // ---- the deck's holds, after the low-pass: the bridging pulse at each switch (its
            // spike shows 16 FM samples late: centred on (k + 16) / 4), the drop-out hold
            // while the detector sees no carrier (it sees the carrier 4 samples before its
            // sound comes through) and DROP_HOLDOFF after: the held value is the sound from
            // before the drop
            let n96 = 2 * n as i64;
            let mut starts: Vec<i64> = std::mem::take(&mut ch.pend);
            for sw in self.sw.iter().filter(|s| s.k < nf as i64) {
                starts.push((sw.k + 16 + 2) / 4 - 1);
            }
            starts.sort_unstable();
            ch.pend = starts.iter().filter(|&&c| c >= n96).map(|&c| c - n96).collect();
            let mut si = 0;
            for (o, y) in self.y96.iter_mut().enumerate() {
                let o = o as i64;
                while si < starts.len() && starts[si] <= o {
                    if starts[si] == o {
                        ch.bh = BRIDGE96;
                    }
                    si += 1;
                }
                if self.low[o as usize] {
                    ch.dh = DROP_HOLDOFF;
                }
                if ch.bh > 0 || ch.dh > 0 {
                    *y = ch.held;
                    ch.bh -= (ch.bh > 0) as i64;
                    ch.dh -= (ch.dh > 0 && !self.low[o as usize]) as i32;
                } else {
                    ch.held = *y;
                }
            }
            let h2 = ch.d2.len();
            ch.d2.extend_from_slice(&self.y96);
            // ---- expander, de-emphasis, the alignment delay
            let (ka, kr) = (det_k(0.004), det_k(0.060));
            let o = &mut out[k];
            for i in 0..n {
                let mut y = dot(&ch.d2[i * 2..i * 2 + f.dec2.len()], &f.dec2);
                if c.tr.nr {
                    let l = ch.pe.max(HF_REF * HF_REF * HF_FLOOR * HF_FLOOR).sqrt();
                    let w = ch.we.tick(y);
                    y *= l / HF_REF;
                    let p = w * w;
                    ch.pe += if p > ch.pe { ka } else { kr } * (p - ch.pe);
                }
                y = ch.de.tick(y);
                // (the ring holds the sound; read `base` (less this path's own delay) back, the
                // delay gliding with the linear track's when the settings move it)
                let w = ch.dw;
                ch.dl[w] = y;
                let dly = (base.0 + (base.1 - base.0) * i as f64 / n as f64 - f.delay as f64).clamp(1.0, (HF_DL - 4) as f64);
                let rp = w as f64 + HF_DL as f64 - dly;
                let (ri, fr2) = (rp.floor() as usize, (rp - rp.floor()) as f32);
                let (a0, a1) = (ch.dl[ri % HF_DL], ch.dl[(ri + 1) % HF_DL]);
                o[i] = a0 + fr2 * (a1 - a0);
                ch.dw = (w + 1) % HF_DL;
            }
            ch.d2.drain(..2 * n);
            debug_assert_eq!(ch.d2.len(), h2);
        }
        // ---- the deck's carrier detector (Auto / Hi-Fi mute)
        // Auto: the carrier level (1 ms) under the threshold for 2 ms → the linear track;
        // back after 300 ms over it. The mute (Hi-Fi only, Video8): the level over 30 ms gone
        // for 50 ms; back after 30 ms
        let (kp, ks) = (det_k(0.001), det_k(0.03));
        for i in 0..n {
            self.pow += kp * (pw[i] - self.pow);
            self.slow += ks * (pw[i] - self.slow);
            if self.pow < DET_LO {
                self.bad += 1.0 / FS;
                self.good = 0.0;
                self.ok &= self.bad < 0.002;
            } else if self.pow > DET_HI {
                self.good += 1.0 / FS;
                self.bad = 0.0;
                self.ok |= self.good > 0.3;
            }
            if self.slow < 0.5 * DET_LO {
                self.s_bad += 1.0 / FS;
                self.s_good = 0.0;
                self.alive &= self.s_bad < 0.05;
            } else if self.slow > DET_LO {
                self.s_good += 1.0 / FS;
                self.s_bad = 0.0;
                self.alive |= self.s_good > 0.03;
            }
            det[i] = (self.ok, self.alive);
        }
    }
}

// ------------------------------------------------------------------------------------------
// the deck
// ------------------------------------------------------------------------------------------

/// One record / playback pass of the sound (see the module docs).
pub struct AudioDeck {
    /// Tape snag sequence (the VCR's, as its video decks) and the drop-out sequence (salted
    /// per VCR instance).
    pub snag_seed: u64,
    pub drop_seed: u64,
    rng: Rng,
    alc: Alc,
    lin: Lin,
    hifi: HiFi,
    /// Output state: Hi-Fi share (cross-fade), Hi-Fi gate (mute without carrier), transport
    /// mute.
    xf: f32,
    gate: f32,
    mute: f32,
    /// Block scratch.
    rec: [Vec<f32>; 2],
    lo: [Vec<f32>; 2],
    ho: [Vec<f32>; 2],
    det: Vec<(bool, bool)>,
    /// The path's delay (samples) as it glides to a new setting (0: not yet), the stream time
    /// the next block should start at (a gap: the sound was not made for a while — start
    /// clean, v0.8.119 critic).
    base_s: f64,
    t_next: f64,
    /// (v0.8.120) What the last block played (the face's status): 0 nothing (not made,
    /// muted, no carrier), 1 the linear track, 2 Hi-Fi / AFM, 3 both mixed.
    pub heard: u8,
}

impl AudioDeck {
    pub fn new(seed: u64) -> Self {
        AudioDeck {
            snag_seed: super::mech::SNAG_SEED,
            drop_seed: 0xD20B_0A7D,
            rng: Rng(seed | 1),
            alc: Alc { g: 1.0, pk: 0.0 },
            lin: Lin::new(),
            hifi: HiFi::new(),
            xf: 1.0,
            gate: 1.0,
            mute: 1.0,
            rec: [Vec::new(), Vec::new()],
            lo: [Vec::new(), Vec::new()],
            ho: [Vec::new(), Vec::new()],
            det: Vec::new(),
            base_s: 0.0,
            t_next: f64::NAN,
            heard: 0,
        }
    }

    /// The path's delay (samples): the linear track's read delay (W&F reach + its FIR) and the
    /// Hi-Fi path aligned to it.
    fn base(&self, c: &AudioCfg) -> f64 {
        let wfp = WfPar::new(c, c.wf);
        (LIN_FIR_MAX as f64 / 2.0 + 16.0 + 1.25 * wfp.reach()).clamp(256.0, BASE_MAX).ceil()
    }

    /// Process the programme sound in place (`r` may be empty: mono). `old`: the programme
    /// recorded over (incomplete erase).
    pub fn process(&mut self, l: &mut [f32], r: &mut Vec<f32>, old: Option<(&[f32], &[f32])>, c: &AudioCfg) {
        let n = l.len();
        if n == 0 {
            self.heard = 0;
            return;
        }
        if r.len() != n {
            r.clear();
            r.extend_from_slice(l);
        }
        // ---- record level, ALC
        self.alc.process(l, r, 10f32.powf(c.level_db as f32 / 20.0), c.alc);
        // a gap in the stream (the sound was not taken for a while; a seek): what the tracks
        // and the Hi-Fi channel hold is stale — start them clean
        if self.t_next.is_finite() && (c.t0 - self.t_next).abs() > 0.005 {
            self.lin = Lin::new();
            self.hifi = HiFi::new();
            self.base_s = 0.0;
        }
        self.t_next = c.t0 + n as f64 / FS;
        // the path's delay glides to a new setting (0.4 % at most: a slight pitch bend, no
        // holes or clicks when W&F or the decks change, v0.8.119 critic)
        let target = self.base(c);
        let b0 = if self.base_s > 0.0 { self.base_s } else { target };
        let step = 0.004 * n as f64;
        let b1 = b0 + (target - b0).clamp(-step, step);
        self.base_s = b1;
        let base = (b0, b1);
        let has_lin = c.tr.lin > 0;
        // the playback deck reads AFM; the tape has it; the deck listens to it
        let afm_play = c.tr.has_afm() && c.hifi_play;
        let run_hifi = afm_play && c.hifi_rec && (c.out != Out::Normal || !has_lin);
        let seeds = (self.snag_seed, self.drop_seed);
        for v in self.lo.iter_mut().chain(self.ho.iter_mut()) {
            v.clear();
            v.resize(n, 0.0);
        }
        // ---- the linear track(s)
        if has_lin {
            let nt = c.tr.lin.min(2) as usize;
            let (r0, r1) = self.rec.split_at_mut(1);
            let (a, b) = (&mut r0[0], &mut r1[0]);
            a.clear();
            b.clear();
            if nt == 1 {
                a.extend(l.iter().zip(r.iter()).map(|(&x, &y)| 0.5 * (x + y)));
            } else {
                a.extend_from_slice(l);
                b.extend_from_slice(r);
            }
            let om: Vec<f32>;
            let old_t = match old {
                Some((ol, or)) if c.erase_left > 0.0 && ol.len() >= n && or.len() >= n => {
                    if nt == 1 {
                        om = ol.iter().zip(or).take(n).map(|(&x, &y)| 0.5 * (x + y)).collect();
                        Some([&om[..], &om[..]])
                    } else {
                        Some([&ol[..n], &or[..n]])
                    }
                }
                _ => None,
            };
            let (lo0, lo1) = self.lo.split_at_mut(1);
            let x1: &[f32] = if nt == 2 { b } else { a };
            // (also while not heard: Auto falls back to it at once)
            self.lin.process(c, [a, x1], old_t, nt, base, &mut self.rng, seeds, [&mut lo0[0], &mut lo1[0]]);
            if nt == 1 {
                let (a, b) = self.lo.split_at_mut(1);
                b[0].copy_from_slice(&a[0]);
            }
        }
        // ---- Hi-Fi
        self.det.resize(n, (false, false));
        if run_hifi {
            let stereo = c.stereo && (!c.tr.sum_diff || c.tr.afm[0][1] > 0.0);
            let nch = if c.tr.sum_diff && !stereo { 1 } else { 2 };
            let (r0, r1) = self.rec.split_at_mut(1);
            let (a, b) = (&mut r0[0], &mut r1[0]);
            a.clear();
            b.clear();
            if c.tr.sum_diff {
                a.extend(l.iter().zip(r.iter()).map(|(&x, &y)| 0.5 * (x + y)));
                b.extend(l.iter().zip(r.iter()).map(|(&x, &y)| 0.5 * (x - y)));
            } else {
                a.extend_from_slice(l);
                b.extend_from_slice(r);
            }
            let ob: Vec<f32>;
            let oa: Vec<f32>;
            let old_c = match old {
                Some((ol, or)) if c.erase_left > 0.0 && ol.len() >= n && or.len() >= n => {
                    if c.tr.sum_diff {
                        oa = ol.iter().zip(or).take(n).map(|(&x, &y)| 0.5 * (x + y)).collect();
                        ob = ol.iter().zip(or).take(n).map(|(&x, &y)| 0.5 * (x - y)).collect();
                        Some([&oa[..], &ob[..]])
                    } else {
                        Some([&ol[..n], &or[..n]])
                    }
                }
                _ => None,
            };
            let (h0, h1) = self.ho.split_at_mut(1);
            self.hifi.process(c, [a, b], old_c, nch, base, &mut self.rng, seeds, [&mut h0[0], &mut h1[0]], &mut self.det);
            if c.tr.sum_diff {
                if nch == 1 {
                    let (x, y) = self.ho.split_at_mut(1);
                    y[0].copy_from_slice(&x[0]);
                } else {
                    let (x, y) = self.ho.split_at_mut(1);
                    for (s, d) in x[0].iter_mut().zip(y[0].iter_mut()) {
                        let (p, q) = (*s, *d);
                        *s = p + q;
                        *d = p - q;
                    }
                }
            }
            // (v0.8.124) another field rate's deck: its channels hear the tape's carriers that
            // land in their bands, or nothing; with no carrier in either it finds no Hi-Fi
            if let Some(map) = c.hifi_map {
                let src = [self.ho[0].clone(), self.ho[1].clone()];
                for (ch, m) in map.iter().enumerate() {
                    match *m {
                        Some((k, g)) => {
                            for (o, &v) in self.ho[ch].iter_mut().zip(&src[k.min(1)]) {
                                *o = g * v;
                            }
                        }
                        None => self.ho[ch].fill(0.0),
                    }
                }
                if map.iter().all(|m| m.is_none()) {
                    self.det.fill((false, false));
                }
            }
        } else {
            self.det.fill((false, false));
        }
        // ---- the output select, cross-fades, mutes
        let k5 = (1.0 / (0.005 * FS)) as f32;
        let km = 0.01f32;
        let target_mute = if c.muted { 0.0 } else { 1.0 };
        let r_out: &mut [f32] = r;
        for i in 0..n {
            let (ok, alive) = self.det[i];
            let (hl, hr) = (self.ho[0][i], self.ho[1][i]);
            let (ll, lr) = (self.lo[0][i], self.lo[1][i]);
            self.mute += km * (target_mute - self.mute);
            let (ol, or) = if !has_lin {
                // Video8: AFM or nothing
                self.gate += (if alive { k5 } else { -k5 }).clamp(-self.gate, 1.0 - self.gate);
                (hl * self.gate, hr * self.gate)
            } else if !afm_play {
                (ll, lr)
            } else {
                match c.out {
                    Out::Normal => (ll, lr),
                    Out::HiFi => {
                        self.gate += (if alive { k5 } else { -k5 }).clamp(-self.gate, 1.0 - self.gate);
                        (hl * self.gate, hr * self.gate)
                    }
                    Out::Mix => {
                        self.gate += (if alive { k5 } else { -k5 }).clamp(-self.gate, 1.0 - self.gate);
                        (0.5 * (hl * self.gate + ll), 0.5 * (hr * self.gate + lr))
                    }
                    Out::Auto => {
                        self.xf += (if ok { k5 } else { -k5 }).clamp(-self.xf, 1.0 - self.xf);
                        (self.xf * hl + (1.0 - self.xf) * ll, self.xf * hr + (1.0 - self.xf) * lr)
                    }
                }
            };
            l[i] = ol * self.mute;
            r_out[i] = or * self.mute;
        }
        // (v0.8.120) what is heard now, for the face
        let on = |g: f32| g > 0.5;
        self.heard = if c.muted {
            0
        } else if !has_lin {
            if on(self.gate) { 2 } else { 0 }
        } else if !afm_play {
            1
        } else {
            match c.out {
                Out::Normal => 1,
                Out::HiFi => if on(self.gate) { 2 } else { 0 },
                Out::Mix => if on(self.gate) { 3 } else { 1 },
                Out::Auto => if on(self.xf) { 2 } else { 1 },
            }
        };
    }
}

/// The Hi-Fi channel's noise floor in silence (dB re the 0 dB reference), with or without the
/// expander — for the docs and the tests.
#[cfg(test)]
fn hifi_noise_floor(nr: bool) -> f64 {
    let mut d = AudioDeck::new(7);
    let c = AudioCfg { out: Out::HiFi, tr: Tracks { nr, ..AudioCfg::default().tr }, ..AudioCfg::default() };
    let mut acc = 0.0f64;
    let mut cnt = 0usize;
    for k in 0..40 {
        let mut l = vec![0.0f32; 1601];
        let mut r = vec![0.0f32; 1601];
        d.process(&mut l, &mut r, None, &AudioCfg { t0: (k * 1601) as f64 / FS, ..c });
        if k >= 20 {
            acc += l.iter().map(|&v| (v as f64).powi(2)).sum::<f64>();
            cnt += l.len();
        }
    }
    10.0 * (acc / cnt as f64).log10() - 20.0 * (HF_REF as f64).log10()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Play `x` (mono, in 1601-sample blocks) through a deck; returns L (and R).
    fn play2(c: &AudioCfg, xl: &[f32], xr: &[f32], old: Option<&[f32]>) -> (Vec<f32>, Vec<f32>) {
        let mut d = AudioDeck::new(1);
        let (mut ol, mut or) = (Vec::new(), Vec::new());
        for (k, (bl, br)) in xl.chunks(1601).zip(xr.chunks(1601)).enumerate() {
            let mut l = bl.to_vec();
            let mut r = br.to_vec();
            let o = old.map(|o| &o[k * 1601..k * 1601 + bl.len()]);
            let c = AudioCfg { t0: (k * 1601) as f64 / FS, ..*c };
            d.process(&mut l, &mut r, o.map(|o| (o, o)), &c);
            ol.extend_from_slice(&l);
            or.extend_from_slice(&r);
        }
        (ol, or)
    }

    fn play(c: &AudioCfg, x: &[f32], old: Option<&[f32]>) -> Vec<f32> {
        play2(c, x, x, old).0
    }

    fn tone(f: f64, secs: f64, a: f64) -> Vec<f32> {
        (0..(secs * FS) as usize).map(|i| (a * (2.0 * PI * f * i as f64 / FS).sin()) as f32).collect()
    }

    fn rms(x: &[f32]) -> f64 {
        (x.iter().map(|&v| (v as f64).powi(2)).sum::<f64>() / x.len().max(1) as f64).sqrt()
    }

    /// Amplitude of the `f` component of `x` (single-bin DFT).
    fn amp_at(x: &[f32], f: f64) -> f64 {
        let (mut s, mut c) = (0.0, 0.0);
        for (i, &v) in x.iter().enumerate() {
            let w = 2.0 * PI * f * i as f64 / FS;
            s += v as f64 * w.sin();
            c += v as f64 * w.cos();
        }
        2.0 * (s * s + c * c).sqrt() / x.len() as f64
    }

    /// `x` less its `f` component (sine and cosine fitted).
    fn residual(x: &[f32], f: f64) -> Vec<f32> {
        let (mut a, mut b) = (0.0, 0.0);
        for (i, &v) in x.iter().enumerate() {
            let w = 2.0 * PI * f * i as f64 / FS;
            a += v as f64 * w.sin();
            b += v as f64 * w.cos();
        }
        let (a, b) = (2.0 * a / x.len() as f64, 2.0 * b / x.len() as f64);
        x.iter().enumerate().map(|(i, &v)| {
            let w = 2.0 * PI * f * i as f64 / FS;
            v - (a * w.sin() + b * w.cos()) as f32
        }).collect()
    }

    fn lin_cfg() -> AudioCfg {
        AudioCfg { out: Out::Normal, snr_db: 200.0, ..AudioCfg::default() }
    }

    #[test]
    fn atan2_is_accurate() {
        let mut worst = 0.0f64;
        for k in 0..20000 {
            let a = -PI + 2.0 * PI * k as f64 / 20000.0;
            for r in [1e-3, 1.0, 50.0] {
                let (y, x) = ((r * a.sin()) as f32, (r * a.cos()) as f32);
                let e = (atan2f(y, x) as f64 - (y as f64).atan2(x as f64)).abs();
                worst = worst.max(e.min(2.0 * PI - e));
            }
        }
        assert!(worst < 2e-5, "atan2 error {worst}");
    }

    #[test]
    fn hifi_is_flat_and_clean() {
        let c = AudioCfg { out: Out::HiFi, ..AudioCfg::default() };
        let mut worst: f64 = 0.0;
        for f in [50.0, 400.0, 1000.0, 5000.0, 12000.0, 18000.0] {
            let x = tone(f, 0.6, 0.25);
            let y = play(&c, &x, None);
            let g = amp_at(&y[14400..], f) / 0.25;
            worst = worst.max((20.0 * g.log10()).abs());
        }
        assert!(worst < 1.0, "Hi-Fi response within ±1 dB 50 Hz – 18 kHz: worst {worst:.2} dB");
        // the compander tracks: −40 dB in, −40 dB out
        let x = tone(1000.0, 0.8, 0.0025);
        let y = play(&c, &x, None);
        let g = 20.0 * (amp_at(&y[19200..], 1000.0) / 0.0025).log10();
        assert!(g.abs() < 1.0, "−40 dB tone: {g:.2} dB");
    }

    #[test]
    fn hifi_noise_and_compander() {
        let raw = hifi_noise_floor(false);
        let nr = hifi_noise_floor(true);
        eprintln!("Hi-Fi noise re 0 dB: raw {raw:.1} dB, expanded {nr:.1} dB");
        assert!((-70.0..-58.0).contains(&raw), "raw FM channel noise {raw:.1} dB re 0 dB");
        assert!(nr < -85.0, "with the expander {nr:.1} dB");
    }

    #[test]
    fn linear_ep_loses_treble() {
        let at = |v: f64, bw: f64, f: f64| {
            let c = AudioCfg { v_play: v, bw, ..lin_cfg() };
            let y = play(&c, &tone(f, 0.5, 0.1), None);
            amp_at(&y[12000..], f) / 0.1
        };
        let sp = 20.0 * (at(0.03335, 10e3, 5000.0) / at(0.03335, 10e3, 1000.0)).log10();
        let ep = 20.0 * (at(0.01112, 6e3, 5000.0) / at(0.01112, 6e3, 1000.0)).log10();
        let ep8 = 20.0 * (at(0.01112, 6e3, 8000.0) / at(0.01112, 6e3, 1000.0)).log10();
        assert!(sp.abs() < 1.5 && ep > -6.0 && ep8 < -15.0, "5 kHz: SP {sp:.1} dB, EP {ep:.1} dB; 8 kHz EP {ep8:.1} dB");
    }

    #[test]
    fn azimuth_error_loses_treble() {
        // 0.3° on a 1 mm track at SP: the first null at v / (w tan θ) = 6.4 kHz
        let c = AudioCfg { az_deg: 0.3, ..lin_cfg() };
        let lo = amp_at(&play(&c, &tone(500.0, 0.5, 0.1), None)[12000..], 500.0) / amp_at(&play(&lin_cfg(), &tone(500.0, 0.5, 0.1), None)[12000..], 500.0);
        let hi = amp_at(&play(&c, &tone(5000.0, 0.5, 0.1), None)[12000..], 5000.0) / amp_at(&play(&lin_cfg(), &tone(5000.0, 0.5, 0.1), None)[12000..], 5000.0);
        assert!(lo > 0.97 && hi < 0.4, "sinc(π w tanθ f / v): 500 Hz ×{lo:.2}, 5 kHz ×{hi:.2}");
    }

    #[test]
    fn print_through_echoes_one_turn_later() {
        // a burst of tone near the print's peak (`print_filter`: 280 Hz at SP), then silence:
        // its echo one turn (0.5 s) later
        let mut x = tone(250.0, 1.5, 0.3);
        x[24000..].fill(0.0);
        x[4800..24000].fill(0.0);
        let c = AudioCfg { print_db: -30.0, print_turn_s: 0.5, ..lin_cfg() };
        let y = play(&c, &x, None);
        let at = |s: f64| rms(&y[(s * FS) as usize..((s + 0.05) * FS) as usize]);
        assert!(at(0.52) > 2e-3 && at(0.52) < 0.02, "echo {}", at(0.52));
        assert!(at(0.35) < 2e-4, "silence before {}", at(0.35));
    }

    #[test]
    fn old_sound_left_under_the_new() {
        let old = tone(700.0, 0.3, 0.3);
        let c = AudioCfg { erase_left: 0.5, ..lin_cfg() };
        let y = play(&c, &vec![0.0; old.len()], Some(&old));
        assert!(rms(&y[4800..]) > 0.05);
        let c = AudioCfg { erase_left: 0.0, ..lin_cfg() };
        let y = play(&c, &vec![0.0; old.len()], Some(&old));
        assert!(rms(&y[4800..]) < 1e-5);
    }

    #[test]
    fn snags_bend_the_linear_pitch_and_cut_hifi() {
        let x = tone(1000.0, 8.0, 0.3);
        let c = AudioCfg { snag_rate: 20.0, snag_depth: 1.0, ..lin_cfg() };
        let y = play(&c, &x, None);
        let base = play(&lin_cfg(), &x, None);
        assert!(y != base, "pitch changes");
        let ch = AudioCfg { out: Out::HiFi, snr_db: 200.0, ..c };
        let yh = play(&ch, &x, None);
        let w = 2400;
        let mn = (w..yh.len() - w).step_by(w).map(|k| rms(&yh[k..k + w])).fold(1.0, f64::min);
        assert!(mn < 0.1, "Hi-Fi drops: {mn}");
    }

    #[test]
    fn auto_falls_back_to_linear_off_track() {
        // heads 0.45 track off: no Hi-Fi carrier — Auto plays the linear track (mono, 10 kHz),
        // Hi-Fi only is muted
        let xl = tone(1000.0, 1.5, 0.2);
        let xr = vec![0.0f32; xl.len()];
        let off = AudioCfg { x0: 0.45, snr_db: 200.0, ..AudioCfg::default() };
        let (l, r) = play2(&off, &xl, &xr, None);
        let (al, ar) = (amp_at(&l[48000..], 1000.0), amp_at(&r[48000..], 1000.0));
        assert!((al - ar).abs() < 0.01 && al > 0.05, "linear (mono) in Auto: L {al:.3} R {ar:.3}");
        let (l, _) = play2(&AudioCfg { out: Out::HiFi, ..off }, &xl, &xr, None);
        assert!(rms(&l[48000..]) < 1e-3, "Hi-Fi only: muted ({})", rms(&l[48000..]));
        // on track: stereo Hi-Fi
        let (l, r) = play2(&AudioCfg { snr_db: 200.0, ..AudioCfg::default() }, &xl, &xr, None);
        let (al, ar) = (amp_at(&l[48000..], 1000.0), amp_at(&r[48000..], 1000.0));
        assert!(al > 0.15 && ar < 1e-3, "Hi-Fi stereo: L {al:.3} R {ar:.4}");
    }

    /// (v0.8.123) The heads: a clogged video head takes the AFM off its fields where the video
    /// heads carry it (Betamax: Auto falls back to the linear track, Hi-Fi only is chopped), and
    /// leaves VHS's Hi-Fi (heads of its own) alone; random clogs strike the Hi-Fi's own heads
    /// (Auto drops to the linear track while one lasts); worn heads give less carrier (the
    /// deck gives up on Hi-Fi at a smaller tracking error).
    #[test]
    fn clogged_and_worn_heads_reach_the_hifi() {
        let xl = tone(1000.0, 1.5, 0.2);
        let xr = vec![0.0f32; xl.len()];
        let stereo = |c: &AudioCfg| {
            let (l, r) = play2(c, &xl, &xr, None);
            (amp_at(&l[48000..], 1000.0), amp_at(&r[48000..], 1000.0))
        };
        let clean = AudioCfg { snr_db: 200.0, ..AudioCfg::default() };
        let beta = AudioCfg { tr: Tracks { afm: [[1.38e6, 1.68e6], [1.53e6, 1.83e6]], dev: 100e3, nr: false, own_heads: false, ..clean.tr }, ..clean };
        // Betamax, head A clogged: Hi-Fi gone every other field — Auto plays the linear track
        // (mono: R carries the tone too)
        let (al, ar) = stereo(&AudioCfg { clog_vid: [1.0, 0.0], ..beta });
        assert!((al - ar).abs() < 0.01 && al > 0.05, "Betamax clogged, Auto: linear L {al:.3} R {ar:.3}");
        let (al, ar) = stereo(&beta);
        assert!(al > 0.15 && ar < 1e-3, "Betamax clean: Hi-Fi stereo L {al:.3} R {ar:.4}");
        // ... and Hi-Fi only: the sound held through the dead fields (not the clean tone)
        let (l, _) = play2(&AudioCfg { out: Out::HiFi, clog_vid: [1.0, 0.0], ..beta }, &xl, &xr, None);
        let s = &l[48000..];
        assert!(rms(&residual(s, 1000.0)) > 0.05 * rms(s), "Betamax clogged, Hi-Fi only: chopped ({:.3} of {:.3})", rms(&residual(s, 1000.0)), rms(s));
        // VHS: the video heads' clogs leave its Hi-Fi heads
        let (a, b) = (play2(&clean, &xl, &xr, None).0, play2(&AudioCfg { clog_vid: [1.0, 1.0], ..clean }, &xl, &xr, None).0);
        assert!(a == b, "VHS Hi-Fi follows the video heads' clogs");
        // random clogs on the Hi-Fi heads: Auto plays the linear track part of the time
        let mut d = AudioDeck::new(3);
        let mut heard = [0usize; 4];
        for k in 0..400 {
            let mut l = vec![0.0f32; 1601];
            let mut r = vec![0.0f32; 1601];
            d.process(&mut l, &mut r, None, &AudioCfg { t0: (k * 1601) as f64 / FS, clog_rate: 0.5, ..clean });
            heard[d.heard as usize] += 1;
        }
        assert!(heard[1] > 20 && heard[2] > 100, "Hi-Fi head clogs: blocks heard (none, linear, Hi-Fi, both) {heard:?}");
        // worn heads (−6 dB of carrier): Auto gives up nearer the track
        let on_hifi = |x0: f64, g: f64| {
            let (al, ar) = stereo(&AudioCfg { x0, head_gain: g, ..clean });
            al > 0.15 && ar < 1e-3
        };
        assert!(on_hifi(0.25, 1.0) && !on_hifi(0.25, 0.5), "worn heads: Hi-Fi at 0.25 track");
    }

    #[test]
    fn switch_point_error_buzzes() {
        // a 1 kHz tone: the buzz at the field rate's harmonics grows with the switching-point
        // mismatch (no carrier in the gap: the hold bridges it with a step)
        let x = tone(1000.0, 1.2, 0.3);
        let buzz = |e: f64| {
            let y = play(&AudioCfg { out: Out::HiFi, sw_err_us: e, ..AudioCfg::default() }, &x, None);
            let s = &y[24000..];
            // energy away from 1 kHz: the residual after removing the tone
            rms(&residual(s, 1000.0))
        };
        let (b0, b1) = (buzz(0.0), buzz(60.0));
        assert!(b1 > 4.0 * b0, "buzz {b0:.2e} → {b1:.2e}");
    }

    #[test]
    fn wow_and_flutter_is_the_setting() {
        // a 3.15 kHz tone (the W&F test tone) through the linear track at 0.15 % (DIN): the
        // tone's frequency deviation, DIN-weighted, is the setting
        let c = AudioCfg { wf: 0.0015, ..lin_cfg() };
        let y = play(&c, &tone(3150.0, 12.0, 0.2), None);
        let x: Vec<f64> = y[48000..].iter().map(|&v| v as f64).collect();
        let n = x.len();
        // instantaneous frequency by quadrature demodulation at 3.15 kHz, low-passed (1 ms)
        let (mut ph, mut prev) = (Vec::with_capacity(n / 48), None::<f64>);
        let (mut si, mut co) = (0.0, 0.0);
        for (i, &v) in x.iter().enumerate() {
            let w = 2.0 * PI * 3150.0 * i as f64 / FS;
            si += v * w.sin();
            co += v * w.cos();
            if i % 48 == 47 {
                let a = co.atan2(si);
                let mut d = a - prev.unwrap_or(a);
                d -= 2.0 * PI * (d / (2.0 * PI)).round();
                prev = Some(a);
                ph.push(d);
                si = 0.0;
                co = 0.0;
            }
        }
        // phase step per ms → speed deviation; DIN weighting by DFT
        let dev: Vec<f64> = ph[1..].iter().map(|&d| d * 1000.0 / (2.0 * PI * 3150.0)).collect();
        let m = dev.len();
        let mean = dev.iter().sum::<f64>() / m as f64;
        let mut acc = 0.0;
        for k in 1..m / 2 {
            let f = k as f64 * 1000.0 / m as f64;
            if f > 200.0 {
                break;
            }
            let (mut s, mut c2) = (0.0, 0.0);
            for (i, &d) in dev.iter().enumerate() {
                let w = 2.0 * PI * k as f64 * i as f64 / m as f64;
                s += (d - mean) * w.sin();
                c2 += (d - mean) * w.cos();
            }
            acc += 2.0 * (s * s + c2 * c2) / (m as f64 * m as f64) * din_weight(f).powi(2);
        }
        let wrms = acc.sqrt() * 100.0;
        assert!((0.11..0.19).contains(&wrms), "DIN-weighted W&F {wrms:.3} % (set 0.15 %)");
    }

    #[test]
    fn wrong_speed_shifts_the_linear_pitch() {
        // an EP recording played at SP: 3× the pitch
        let c = AudioCfg { ratio: 3.0, ..lin_cfg() };
        let y = play(&c, &tone(500.0, 1.0, 0.2), None);
        let s = &y[24000..];
        assert!(amp_at(s, 1500.0) > 5.0 * amp_at(s, 500.0), "1.5 kHz {:.3} vs 500 Hz {:.3}", amp_at(s, 1500.0), amp_at(s, 500.0));
    }

    #[test]
    fn alc_brings_quiet_sound_up() {
        let c = AudioCfg { alc: true, out: Out::HiFi, ..AudioCfg::default() };
        let y = play(&c, &tone(1000.0, 4.0, 0.05), None);
        let a = amp_at(&y[3 * 48000..], 1000.0);
        assert!(a > 0.15, "ALC: 0.05 → {a:.3}");
    }

    #[test]
    fn video8_has_no_linear_track() {
        let tr = Tracks { lin: 0, afm: [[1.5e6, 1.7e6]; 2], dev: 100e3, sum_diff: true, cn_db: HIFI_CN_DB + 3.5, ..AudioCfg::default().tr };
        let x = tone(1000.0, 1.0, 0.2);
        let on = play(&AudioCfg { tr, out: Out::Normal, ..AudioCfg::default() }, &x, None);
        assert!(amp_at(&on[24000..], 1000.0) > 0.15, "AFM plays in any mode");
        let off = play(&AudioCfg { tr, x0: 1.0, ..AudioCfg::default() }, &x, None);
        assert!(rms(&off[24000..]) < 1e-3, "no carrier: silence");
    }

    #[test]
    fn muted_in_still() {
        let c = AudioCfg { muted: true, ..AudioCfg::default() };
        let y = play(&c, &tone(1000.0, 0.3, 0.3), None);
        assert!(rms(&y[4800..]) < 1e-4);
    }
}

#[cfg(test)]
mod bench {
    use super::*;
    /// Cost of the sound (run with `--ignored --nocapture`).
    #[test]
    #[ignore]
    fn bench_audio() {
        let x: Vec<f32> = (0..(10.0 * FS) as usize).map(|i| (0.3 * (i as f64 * 0.13).sin()) as f32).collect();
        let cases: [(&str, AudioCfg); 5] = [
            ("linear", AudioCfg { out: Out::Normal, wf: 0.0015, ..AudioCfg::default() }),
            ("linear damaged", AudioCfg { out: Out::Normal, wf: 0.0015, snag_rate: 10.0, snag_depth: 0.5, print_db: -40.0, print_turn_s: 3.0, az_deg: 0.3, clog: 0.3, drop_rate: 3.0, mod_db: -40.0, ..AudioCfg::default() }),
            ("auto (hi-fi + linear)", AudioCfg { wf: 0.0015, hf_drop_rate: 1.0, ..AudioCfg::default() }),
            ("hi-fi only", AudioCfg { out: Out::HiFi, ..AudioCfg::default() }),
            // (v0.8.125) the owner's settings (heads and tracking at their worst, clogs 20/min,
            // Hi-Fi only)
            ("hi-fi only, heads / tracking at worst", AudioCfg { out: Out::HiFi, x0: 0.0, skew: 1.0, bow: 0.78 * 3.0, head_gain: 0.4, clog_rate: 20.0 / 60.0, hf_drop_rate: 0.3, cn_off_db: -12.0, ..AudioCfg::default() }),
        ];
        for (name, c) in cases {
            let mut d = AudioDeck::new(1);
            let t = std::time::Instant::now();
            for (k, blk) in x.chunks(1601).enumerate() {
                let mut l = blk.to_vec();
                let mut r = blk.to_vec();
                d.process(&mut l, &mut r, None, &AudioCfg { t0: (k * 1601) as f64 / FS, ..c });
            }
            eprintln!("{name}: {:.3} ms per s of sound", t.elapsed().as_secs_f64() * 100.0);
        }
    }
}

