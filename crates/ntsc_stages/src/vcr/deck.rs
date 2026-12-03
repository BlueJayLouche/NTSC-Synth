//! One record/playback pass of a helical-scan colour-under VCR (video part).
//!
//! RECORD (input time base, u = abs sample - deck input offset)
//!   composite ─┬─ chroma band-pass (fsc ± bw) ──── × 2cos(2π(fsc+fcu)t + φrot) ─ LPF ─▶ colour-under
//!              └─ (delayed composite − chroma) ─ LPF(luma bw) ─ pre-emphasis ─ white/dark clip
//!                                                ─ FM modulator (phase accumulator) ─▶ FM phase φ(t)
//!   The tape stores the FM *phase* (exact representation of the constant-
//!   amplitude FM waveform, so it can be re-read at any fractional position
//!   and oversampled without aliasing) and the colour-under waveform, in a
//!   ring buffer indexed by tape position. Tracks are field-long segments
//!   that start at the head-switch point, 6.5 H before vertical sync.
//!
//! TAPE / HEADS (per half-line segment)
//!   The playback head (width W) sits at lateral position x (track pitches)
//!   over the tracks: RF from each track ∝ overlap / track width; tracks of
//!   the other azimuth are attenuated by the azimuth loss sinc(π w tanθ f / v)
//!   (strong at FM frequencies, weak at the colour-under frequency).
//!   Tracking error, track skew, still (pause) and search shift x per line,
//!   which gives the noise bars. Dropouts are stored with the tape position.
//!
//! TIME BASE: the tape is read at p = r − D0 − τ(r): τ = line-rate random-walk
//!   jitter + drum wow + per-head skew (jump at the head switch) + switching
//!   transient + top-of-field flagging.
//!
//! PLAYBACK
//!   RF = Σ tracks g·cos(2πφ) + colour-under + head/amp noise
//!   ─ analytic RF band-pass (head response + playback HPF, Hilbert pair)
//!   ─ ideal limiter + delay-line discriminator: Δφ = 2·atan(Im/(|z||z'|+Re)) of z·z'*
//!     (no per-sample atan2) ─ LPF ─ de-emphasis ─ dropout compensation (1H)
//!   colour-under ─ LPF ─ × 2cos(2π((fsc+fcu)t + φrot − fcu·τ_lp(t))) ─ BPF(fsc)
//!     ─ comb (1H NTSC / 2H PAL: cancels adjacent-track chroma) ─ ACC ─ + luma.
//!   τ_lp is τ through the AFC/APC loop low-pass: the up-converted chroma is
//!   jitter-free where the loop tracks, leaving residual hue jitter elsewhere.
//!   The off-tape sync is kept with all its time-base errors.

use crate::filt::*;
use super::decks::{DeckType, TapeColour};
use super::format::FormatSpec;
use super::mech::{EvKind, Servo, ServoCfg, TapeCfg, TapeEvents};
use ntsc_base::dsp::{Biquad, Rng};
use ntsc_base::standard::Standard;
use rayon::prelude::*;
use std::collections::VecDeque;
use std::f64::consts::PI;
use std::sync::Arc;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Mode {
    Play,
    Pause,
    /// Legacy search: constant lag of N fields, N-1 tracks crossed per field.
    Search,
    /// Tape moving at `Cfg::v` × normal speed (slow motion, reverse,
    /// shuttle, wrong-speed playback): the read position follows the tape
    /// through the stored recording (see `transport_ensure`).
    Moving,
    /// Still frame that steps to the newest recording every `adv_frames`.
    Advance,
}

#[derive(Clone, Debug)]
pub struct Cfg {
    pub mode: Mode,
    /// The transport is in Play (also wrong-speed playback, which reads the
    /// tape as `Mode::Moving`): sound, servo lock-up and the play servos /
    /// tracking apply.
    pub transport_play: bool,
    pub search_n: i64,
    pub pause_bar: f64,
    pub heads4: bool,
    pub tracking: f64,
    pub track_skew: f64,
    /// The head path's residual bow against the tracks (track pitches; tape tension).
    pub path_res: f64,
    /// Extra tape/head noise relative to the format nominal (dB).
    pub noise_db: f64,
    pub dropout_rate: f64,
    pub doc: bool,
    pub comb: bool,
    pub jitter_ns: f64,
    /// (v0.8.117) Time-base flutter: band-limited 40 Hz – 1 kHz error (ns RMS).
    pub flutter_ns: f64,
    pub wow_ns: f64,
    pub skew_us: f64,
    pub switch_us: f64,
    pub flag_us: f64,
    pub apc_khz: f64,
    /// Moving mode: tape speed (× normal; < 0 = reverse).
    pub v: f64,
    /// Frame-advance step interval (frames).
    pub adv_frames: u64,
    /// Record / playback deck types and the interchange-error scale.
    pub rec: DeckType,
    pub play: DeckType,
    pub interchange: f64,
    pub auto_track: bool,
    pub rec_agc: bool,
    /// Servo lock-up at play start, lock-time scale, CTL drop-outs (/s).
    pub lockup: bool,
    pub lock_scale: f64,
    pub ctl_rate: f64,
    /// Head wear (0..1, incl. the deck's), forced clog (bits), clogs (/s).
    pub head_wear: f64,
    pub clog_force: u8,
    pub clog_rate: f64,
    /// Tape condition and editing history.
    pub tape: TapeCfg,
    /// Events (servo, transport, tape condition, edits, clogs) apply to this
    /// deck (only the last deck of a dubbing chain: the one being watched).
    pub events: bool,
    /// Incomplete erase: fraction of the old recording (the deck's `old`
    /// tape) left under the new one (0 = erased).
    pub erase_left: f64,
    /// Tape snags per minute and their severity (0…1); the stream time of
    /// the deck's output is `abs / fs` (stateless events, see `mech::snag`).
    pub snag_rate: f64,
    pub snag_depth: f64,
    /// Playback picture control: −1 soft … +1 sharp (a peaking band on the
    /// luma). (v0.8.121, DECISIONS 330) Noise reduction as analog decks did it, with no frame
    /// store: `nc` the noise canceller every VHS deck has (the luma's high band limited and
    /// taken off: what is smaller than the limiter — noise — goes); `nr` HQ's line-correlation
    /// noise reduction (0…1: the luma and the chroma against the line before through the 1 H
    /// delay line, the difference limited at `nr_thr` V and half of it taken off at 1).
    pub sharp: f64,
    pub nc: bool,
    /// (v0.8.117) The chroma path's delay error against the luma (ns, chroma late).
    pub yc_delay_ns: f64,
    pub nr: f64,
    pub nr_thr: f64,
    /// (v0.8.124) The decks' TV systems (`super::Systems`): the record deck records the colour
    /// (its chroma circuits lock to the input's burst: same colour system and line rate), the
    /// playback deck decodes the tape's colour (else its colour killer: black and white), the
    /// playback capstan can lock to the control track (`mech::ServoCfg::ctl_lock`).
    pub rec_colour: bool,
    pub play_colour: bool,
    pub ctl_lock: bool,
    /// (v0.8.131) The playback drum's lock point against an external sync (the TBC's advanced
    /// sync on the Ext sync jack): the phase lag (samples, 0 … a frame) that puts the deck's
    /// vertical sync on the reference's; None: its own reference.
    pub ext_ref: Option<f64>,
}

pub const NOISE_BITS: usize = 20;

/// (v0.8.121) HQ's recursive line NR: the feedback at full setting (DECISIONS 330; JVC's
/// US4575760 gives 0.5–0.8).
const YNR_K: f32 = 0.6;
/// (v0.8.122) The line NR works on the high band of the line difference: a two-pole split at
/// this corner (Hz) takes the low band out before the limiter (JVC US4641206, Panasonic AN3501:
/// the NR's gain is given at 1 and 2 MHz against 150 kHz), so a full-width level change from
/// one line to the next — the first picture line under the blanking, a horizontal bar — passes
/// untouched (DECISIONS 331).
const YNR_HP: f64 = 0.5e6;
const TBE_BITS: usize = 13;
/// Largest time-base excursion the tape read buffer allows (s).
const TAU_MAX: f64 = 8e-6;
/// Sub-block length after which the playback oscillator phase is re-anchored.
const MIXB: usize = 64;
/// Lines the dropout compensator may repeat in a row (v0.8.117: 16 → 3; the 1H delay line
/// recirculating a position much longer made vertical bars of copied picture).
const DOC_MAX: u8 = 3;
/// The dropout detector (v0.8.117, as on a deck): the RF envelope (re nominal) under DOC_ON
/// (−26 dB) starts a dropout, which lasts until the envelope is back over DOC_OFF (−20 dB:
/// hysteresis) and is held DOC_HOLD longer (the detector's monostable). Shallower losses get
/// through: noisy, white-sparkling streaks (the carrier near the FM threshold), as on a deck.
const DOC_ON: f32 = 0.05;
const DOC_OFF: f32 = 0.1;
const DOC_HOLD: f64 = 1.5e-6;
/// The detector's reaction time (its envelope detector's integration): the envelope must stay
/// under DOC_ON this long. Shorter losses (mould, specks) are not compensated, and a longer one
/// shows a white blip at its start, as on a deck.
const DOC_DELAY: f64 = 1.0e-6;
/// A line more than this fraction of which dropouts spoil is left uncompensated (a noise bar,
/// blank tape, a clogged head: the noise shows, as on a deck, not a mosaic of repeated lines).
const DOC_GIVE_UP: f32 = 0.4;
/// Level of a line through the 1H delay line (against blanking): a compensated dropout shows
/// as a faint darker streak, as on a deck, not as nothing.
const DOC_LOSS: f32 = 0.96;

/// Random head clogs (/s) for the tape being played: the setting, the tape's debris (shedding,
/// mould) and worn heads (their contact is poorer). (v0.8.123) The Hi-Fi's own heads (VHS) get
/// the same rate (`audio`): the debris strikes every head on the drum.
pub fn clog_rate(cfg: &Cfg) -> f64 {
    let tc = &cfg.tape;
    cfg.clog_rate + (4.0 * tc.wear + 3.0 * tc.mould + 2.0 * cfg.head_wear) / 60.0
}

/// x[k] *= g * cos(theta0 + w k), from the cos/sin tables of w k.
#[inline]
fn mix_run(x: &mut [f32], th0: f64, g: f32, ct: &[f32], st: &[f32]) {
    let (s0, c0) = (2.0 * PI * th0).sin_cos();
    let (c0, s0) = (g * c0 as f32, g * s0 as f32);
    for ((v, &c), &s) in x.iter_mut().zip(ct).zip(st) {
        *v *= c0 * c - s0 * s;
    }
}

/// Exact phase arithmetic of the heterodyne oscillators (fsc + k8/8 fH).
#[derive(Clone, Copy)]
struct Osc {
    sc_num: u64,
    sc_den: u64,
    spl: i64,
    k8: i64,
}

impl Osc {
    /// Phase (cycles, fractional) at sample u.
    #[inline]
    fn phase(&self, u: i64) -> f64 {
        // 64-bit fast path (same integers as the 128-bit form when nothing overflows)
        if let (Ok(den), Ok(num)) = (i64::try_from(self.sc_den), i64::try_from(self.sc_num)) {
            let m8 = 8 * self.spl;
            if let (Some(a), Some(b)) = (u.rem_euclid(den).checked_mul(num), u.checked_mul(self.k8)) {
                return (a % den) as f64 / den as f64 + b.rem_euclid(m8) as f64 / m8 as f64;
            }
        }
        let den = self.sc_den as i128;
        let a = (u as i128).rem_euclid(den) * self.sc_num as i128 % den;
        let m8 = 8 * self.spl as i128;
        let b = (u as i128 * self.k8 as i128).rem_euclid(m8);
        a as f64 / den as f64 + b as f64 / m8 as f64
    }

    /// Colour-under (k8/8 fH) phase (cycles, fractional) after an integer delay of d samples.
    #[inline]
    fn cu_phase(&self, d: i64) -> f64 {
        let m8 = 8 * self.spl as i128;
        (d as i128 * self.k8 as i128).rem_euclid(m8) as f64 / m8 as f64
    }
}

/// Parallel chunk of the deck (samples at the base rate). Smaller than the
/// shared filter kit's default so a strip spreads over more tasks (better
/// balance on many cores); the output depends on it only at rounding level
/// (tape-read runs split at chunk starts, exact IIR carries).
const CHUNK: usize = 4096;

/// Tracks read per half-line (up to 3 by the head + 1 old-recording residue
/// at edits + 1 incompletely erased old recording).
const NTR: usize = 5;

/// One half-line of playback geometry.
#[derive(Clone, Copy, Default)]
struct Seg {
    n: usize,
    /// Tape-position offset of each track read (relative to the nominal
    /// read position of this half-line).
    d: [i64; NTR],
    gf: [f32; NTR],
    gc: [f32; NTR],
    /// Bit k set: track k has a dropout within this segment.
    drop: u8,
    /// Main track: offset and chroma phase rotation (cycles).
    dmain: i64,
    rot: f64,
    /// The servo phase remainder delays the read by up to a half-line, so
    /// the first `split` samples of this segment still read the previous
    /// tape half-line, whose rotation is `rot_prev`.
    rot_prev: f64,
    split: u32,
    /// Time-base error (samples) and its APC-low-passed copy at start/end.
    tau0: f32,
    tau1: f32,
    lp0: f32,
    lp1: f32,
    /// First half-line after a head switch.
    first: bool,
    /// Azimuth (head) reading this half-line: 0 = A, 1 = B.
    head: u8,
    /// Bit k set: track k is read from the old recording's tape (`Deck::old`).
    old: u8,
}

/// State of `Deck::drop_env_run` (dropout envelope along one read run).
#[derive(Default)]
struct DropRun {
    /// Dropout ends (+ ramp) inside the run, sorted; next one to cross.
    es: Vec<f64>,
    cur: usize,
    init: bool,
    /// Current search result and position, run upper bound.
    i: usize,
    p: f64,
    pmax: f64,
    /// Longest dropout (lower bound of the start-ordered search).
    maxlen: f64,
}

#[derive(Clone, Copy)]
struct Dropout {
    start: f64,
    len: f64,
    depth: f32,
}


/// Time-base-error generator, one knot per half-line (index h).
struct Tbe {
    cont_next: i64,
    tau_next: i64,
    init: bool,
    cont: Vec<f32>,
    tau0: Vec<f32>,
    tau1: Vec<f32>,
    lp: Vec<f32>,
    /// Servo state per half-line: drum phase lag σ (samples), capstan
    /// tracking offset + auto-tracking offset (pitches), clog of head A / B.
    sig: Vec<f64>,
    trk: Vec<f32>,
    clog: Vec<[f32; 2]>,
    jit: f64,
    /// (v0.8.117) the flutter band-pass (two one-pole low-passes, 1 kHz and 40 Hz)
    flut: (f64, f64),
    lp_state: f64,
    rng: Rng,
}

impl Tbe {
    fn new(seed: u64) -> Self {
        let n = 1 << TBE_BITS;
        Tbe {
            cont_next: 0,
            tau_next: 0,
            init: false,
            cont: vec![0.0; n],
            tau0: vec![0.0; n],
            tau1: vec![0.0; n],
            lp: vec![0.0; n],
            sig: vec![0.0; n],
            trk: vec![0.0; n],
            clog: vec![[0.0; 2]; n],
            jit: 0.0,
            flut: (0.0, 0.0),
            lp_state: 0.0,
            rng: Rng(seed),
        }
    }
    #[inline]
    fn ix(h: i64) -> usize {
        (h & ((1 << TBE_BITS) - 1)) as usize
    }
}

pub struct Deck {
    /// Tape snag sequence (`mech::snag`): the VCR's, shared with its audio
    /// decks (salted per VCR instance).
    pub snag_seed: u64,
    /// (v0.8.119) The servo's tracking offset (track pitches: capstan phase + auto tracking)
    /// at the last half-line processed: the Hi-Fi heads ride the same drum (`audio`).
    pub trk_now: f64,
    /// (v0.8.123) The video heads' clogs (A, B) at the last half-line processed: on Betamax and
    /// Video8 the AFM rides those heads (`audio`).
    pub clog_now: [f64; 2],
    // ---- constants
    /// Playback deck's format parameters (speed of the playback deck,
    /// colour-under frequency / rotation / comb of its colour decoding).
    pub spec: FormatSpec,
    /// Recording: format parameters at the recorded speed, the tape's colour
    /// system, its colour-under frequency (×8 fH) and per-line rotation.
    rec: FormatSpec,
    rec_cu_k8: i64,
    rec_rot: [i64; 2],
    /// Recording heterodyne oscillator tables (fsc + fcu_rec).
    roc: Vec<f32>,
    rosn: Vec<f32>,
    /// SECAM ÷4: analytic chroma band-pass (record), analytic colour-under
    /// band-pass (playback), divided-phase accumulator, scratch.
    s4_rec: Option<CFir>,
    s4_play: Option<CFir>,
    s4_phase: f64,
    /// Last analytic chroma sample of the previous strip (its phase step
    /// into the next strip's first sample).
    s4_last: (f32, f32),
    s4_amp: f32,
    rzr: Vec<f32>,
    rzi: Vec<f32>,
    /// Tape capacity of the ring (fields).
    ring_fields: f64,
    spl: i64,
    half: i64,
    lines: i64,
    fl: i64,
    g0: i64,
    hsw0: i64,
    vbi_len: [i64; 2],
    fs: f64,
    os: usize,
    sc_num: u64,
    sc_den: u64,
    fo_step: f64,
    cu_step: f64,
    k_cu: f32,
    d_rec: i64,
    d0: i64,
    ly: usize,
    lc: usize,
    pub latency: usize,
    pub in_offset: i64,
    v_sync: f32,
    v_white: f32,
    /// ACC target: nominal burst amplitude as seen through the chroma filters.
    burst_amp: f32,
    /// Playback burst gate gain (burst de-emphasis trim) and gate position/length.
    burst_gate: f32,
    burst_pre: usize,
    burst_gl: usize,
    burst_off: f64,
    burst_len: usize,
    frame_rate: f64,
    mask: i64,
    /// cos/sin(2 pi k (fsc+fcu)/fs), k = 0..=half+MIXB: heterodyne oscillator tables
    oc: Vec<f32>,
    osn: Vec<f32>,
    // ---- record
    rbp: SFir,
    rxd: Delay,
    rylp: SFir,
    rculp: SFir,
    rcud: Delay,
    pre: Iir1,
    phase: f64,
    // ---- tape
    /// FM track: fractional phase (cycles) per sample. The increment to the
    /// next sample is the wrapped difference (always in (0, 1) cycle), and
    /// phase(t + f) = phf[t] + f * inc[t] is exact for the piecewise-constant
    /// frequency of the modulator.
    phf: Vec<f32>,
    cut: Vec<f32>,
    written: i64,
    first_written: i64,
    frozen: Option<i64>,
    drops: VecDeque<Dropout>,
    /// Longest dropout in `drops` (the start-ordered searches look back by it).
    drop_max: f64,
    next_drop: f64,
    rng: Rng,
    // ---- time base, servos, tape history
    tbe: Tbe,
    servo: Servo,
    tape_ev: TapeEvents,
    /// Moving transport: tape position T (in tracks = recorded fields) at the
    /// start of output field s, ring indexed by s.
    tr_t: Vec<f64>,
    tr_next: i64,
    tr_on: bool,
    /// (v0.8.120) the moving transport's loop ends (tracks), for the face
    tr_span: (f64, f64),
    last_play: Option<bool>,
    /// Frame advance: input time of the last step (samples).
    adv_last: i64,
    /// Record AGC: gain, peak detector, scratch.
    agc_gain: f32,
    /// (v0.8.122) The record AGC has settled on its input (its first block).
    agc_started: bool,
    agc_peak: f32,
    /// (v0.8.120) the AGC detector's averaged amplitude
    agc_avg: f32,
    agc_buf: Vec<f32>,
    /// (v0.8.121) the S-Video chroma recorded (after the AGC's gain)
    yc_buf: Vec<f32>,
    /// (v0.8.120) record comb: line delay (samples; 0 = the standard has no
    /// comb: SECAM, monochrome), the input's last `rcomb_d` samples, scratch
    rcomb_d: usize,
    rcomb_hist: Vec<f32>,
    rcomb_buf: Vec<f32>,
    /// Playback RF response upper edge scale currently built into `zf`.
    rf_fac: f32,
    /// (v0.8.124) The FM carriers (sync tip, white) the azimuth losses are figured at: the
    /// playback figures' (as before), the tape's own when the playback figures are restated
    /// for another speed (`set_time_scaled`); the carrier the demodulator puts at the sync
    /// level (the deck's sync tip; the tape's then).
    az_f: (f64, f64),
    fm_zero: f64,
    /// Deck colour killer: consecutive bad-burst lines, chroma gain.
    kill_cnt: i32,
    kill_g: f32,
    /// Azimuth-error output loss (interchange) of the FM tracks.
    az_err: f32,
    /// The output standard has a colour burst (deck colour killer active).
    has_burst: bool,
    /// Offset (samples) of the off-tape sync from the nominal line grid,
    /// carried over lines without H sync (vertical interval).
    burst_shift: i64,
    lead: usize,
    // ---- playback
    zf: CFir,
    zprev: (f32, f32),
    ylp: SFir,
    de: Iir1,
    flag_hist: Vec<u8>,
    doc_hist: Vec<f32>,
    /// Recirculation count per line position (dropout compensator limit).
    doc_rep: Vec<u8>,
    /// Scratch: flagged positions of the dropout-detector stream.
    doc_flags: Vec<u32>,
    /// Scratch: the detector's dropout flags of this block (dense).
    doc_dense: Vec<u8>,
    /// The detector's state across blocks: in a dropout, hold samples left.
    doc_ev: bool,
    doc_hold: u32,
    /// Samples the envelope has been under DOC_ON (the detector's reaction time).
    doc_below: u32,
    /// (v0.8.131) The RF dropout pulse wanted (the deck being watched, its jack patched), and
    /// the pulse of the last strip (1 where the detector's dropouts spoil the luma, aligned
    /// with the deck's output), with the luma delay's history.
    pub want_do: bool,
    pub do_out: Vec<f32>,
    do_hist: Vec<f32>,
    clp: SFir,
    cbp: SFir,
    comb_hist: Vec<f32>,
    acc: f32,
    ydel: Delay,
    cdel: Delay,
    /// (v0.8.120) the chroma alignment's fraction of a sample: cubic
    /// Lagrange taps after `cdel` (None: whole samples only) and the last
    /// three samples into them
    cfr: Option<[f32; 4]>,
    cfr_hist: [f32; 3],
    noise: Arc<Vec<f32>>,
    // ---- scratch
    a: Vec<f32>,
    b: Vec<f32>,
    c: Vec<f32>,
    d: Vec<f32>,
    e: Vec<f32>,
    tt: Vec<f32>,
    inc: Vec<f32>,
    rf: Vec<f32>,
    env: Vec<f32>,
    segs: Vec<Seg>,
    // ---- incomplete erase, picture controls
    /// The programme recorded on this tape before (incomplete erase): a deck
    /// that only records (same geometry and ring), read under the new
    /// recording.
    pub old: Option<Box<Deck>>,
    /// Sharpness peaking band (luma) and the noise reducer's frame memory.
    /// (v0.8.117) The sharpness peaking band (a 2.5 MHz, Q 0.8 band-pass biquad) as its
    /// impulse response, h[0] first, cut where it has died to 1e-6 of its peak: a causal FIR
    /// with the biquad's response (its ringing after edges) that runs vectorised in parallel
    /// chunks, where the recurrence ran one sample at a time.
    pk_taps: Vec<f32>,
    /// The sharpness filter's input history (the last taps − 1 samples of the previous block).
    pk_hist: Vec<f32>,
    /// (v0.8.121) Noise reduction (DECISIONS 330, 331): the noise canceller's RC low-pass ((v0.8.122)
    /// two exact first-order sections in parallel chunks, the format's corner), its limiter (V,
    /// the format's) and scratch; the line NR's 1 H histories (luma, chroma) and its
    /// difference's high-pass split.
    nc_lp: (Iir1, Iir1),
    nc_limit: f32,
    nc_t: Vec<f32>,
    nc_u: Vec<f32>,
    ynr_hist: Vec<f32>,
    ynr_lp: Biquad,
    cnr_hist: Vec<f32>,
}

/// (v0.8.122) One of the noise canceller's two equal RC poles at `fc` (bilinear first-order
/// low-pass, exact in parallel chunks).
fn nc_section(fc: f64, fs: f64) -> Iir1 {
    let k = (PI * fc / fs).tan();
    let b = (k / (1.0 + k)) as f32;
    Iir1::new(b, b, ((k - 1.0) / (k + 1.0)) as f32).exact(CHUNK)
}

impl Deck {
    /// `rec` / `spec`: format parameters at the recorded / playback speed;
    /// `tc` / `pc`: the tape's colour system / the playback deck's decoding.
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        std: &Standard,
        rec: FormatSpec,
        mut spec: FormatSpec,
        tc: TapeColour,
        pc: TapeColour,
        os: usize,
        ring_bits: u32,
        noise: Arc<Vec<f32>>,
        seed: u64,
    ) -> Self {
        let fs = std.fs;
        // colour-under method: guard-band formats (U-matic) never rotate
        let (tc, pc) = if spec.guard_band { (TapeColour::Plain, TapeColour::Plain) } else { (tc, pc) };
        let rec_cu_k8 = tc.cu_k8(std, rec.cu_k8_525, rec.cu_k8_625);
        let rec_rot = tc.rot_q(rec.beta);
        spec.cu_k8 = pc.cu_k8(std, spec.cu_k8_525, spec.cu_k8_625);
        spec.rot_q = pc.rot_q(spec.beta);
        spec.comb_lines = pc.comb_lines(std);
        // SECAM ÷4 chroma centre (between the Db / Dr rest frequencies)
        let fc_chroma = if std.color == ntsc_base::standard::ColorSystem::Secam { 0.5 * (std.secam_fob + std.secam_for) } else { std.fsc };
        let fsr = fs * os as f64;
        let spl = std.spl as i64;
        let half = spl / 2;
        let lines = std.lines as i64;
        let g0 = std.lead as i64 + (2e-6 * fs).round() as i64;
        let hsw0 = std.broad_h[0] as i64 - 13;
        let vbi_len = [
            2 * (std.active[0].0 as i64 - 1) - hsw0,
            2 * (std.active[1].0 as i64 - 1) - (hsw0 + lines),
        ];
        // record filters
        let t_rb = ntaps(3.6e-6, fs, 1);
        let t_rl = ntaps(2.8e-6, fs, 1);
        // (v0.8.117) Gaussian chroma band-passes (`gauss_bp_taps`): about the old single-pass
        // colour resolution (two windowed-sinc band-passes ≈ one of chroma_bw + 0.05 MHz:
        // 10–90 % rise 0.44 / B; a Gaussian's 0.34 / f3, √2 wider for two in series), but
        // without a band edge every dub smears the colour further, as analog filters do
        let cbw = |s: &FormatSpec| 1.09 * (s.chroma_bw + 0.05e6);
        let rbp = SFir::new(gauss_bp_taps(std.fsc, cbw(&rec), fs, t_rb), 1).with_chunk(CHUNK);
        let rylp = SFir::new(lp_taps(rec.luma_bw, fs, t_rl), 1).with_chunk(CHUNK);
        // SECAM ÷4 record: analytic band-pass of the FM chroma (same length,
        // hence same delay, as the chroma band-pass it replaces)
        let s4_rec = (tc == TapeColour::Secam4).then(|| {
            let (re, im) = analytic_taps(move |f: f64| if (f - fc_chroma).abs() < 0.9e6 { 1.0 } else { 0.0 }, fs, t_rb);
            CFir::new(re, im).with_chunk(CHUNK)
        });
        // The chroma is already band-limited around fsc, so after the heterodyne
        // the LPF only has to reject the far sum product (2fsc+fcu, aliased
        // >= 5.9 MHz): a short filter does, delay-matched to the luma path.
        let t_cu = ntaps(0.8e-6, fs, 1);
        let rculp = SFir::new(lp_taps(0.25 * fs, fs, t_cu), 1).with_chunk(CHUNK);
        let rcud = Delay::new(rylp.delay() - rculp.delay());
        let d_rec = (rbp.delay() + rylp.delay()) as i64;
        let rxd = Delay::new(rbp.delay());
        let pre = Iir1::shelf(1.0 / (2.0 * PI * rec.emph_tz), 1.0 / (2.0 * PI * rec.emph_tp), fs).exact(CHUNK);
        let de = Iir1::shelf(1.0 / (2.0 * PI * spec.emph_tp), 1.0 / (2.0 * PI * spec.emph_tz), fs).exact(CHUNK);
        let d0 = d_rec + (TAU_MAX * fs).ceil() as i64 + 4;
        // playback filters: analytic RF band-pass = playback high-pass (6th
        // order, keeps the colour-under out of the FM limiter) x head/tape response (spacing + gap loss
        // ~ 4th-order Butterworth roll-off at rf_hi).
        let (lo, hi) = (spec.rf_lo, spec.rf_hi);
        let mag = move |f: f64| {
            let h = 1.0 / (1.0 + (lo / f.max(1.0)).powi(12)).sqrt();
            let l = 1.0 / (1.0 + (f / hi).powi(8)).sqrt();
            h * l
        };
        let t_z = ntaps(2.4e-6, fsr, os);
        let (zre, zim) = analytic_taps(mag, fsr, t_z);
        let zf = CFir::new(zre, zim).with_chunk(CHUNK);
        let t_l = ntaps(2.2e-6, fsr, os);
        let ylp = SFir::new(lp_taps(spec.luma_bw * 1.05, fsr, t_l), os).with_chunk(CHUNK);
        // playback colour-under LPF: noise between ~1.2 and 6 MHz is rejected
        // by the band-pass after up-conversion, only the band that would alias
        // onto fsc (>= 6 MHz) must go here.
        let t_cl = ntaps(0.8e-6, fs, 1);
        // (v0.8.122) the chroma band-pass after the up-converter: the Gaussian, cut off beyond
        // ±1.6 × its −3 dB width (≥ 0.8 MHz, a 0.3 MHz raised-cosine edge) so the converter's
        // other product, fsc + 2 fcu, does not come through (U-matic, uncombed, showed it as a
        // 1.4 MHz line-alternating pattern at −32 dB: chroma AM 25 dB; DECISIONS 331); longer
        // (6 µs) for the steeper edge, the passband the same
        let t_cb = ntaps(6.0e-6, fs, 1);
        let clp = SFir::new(lp_taps(0.25 * fs, fs, t_cl), 1).with_chunk(CHUNK);
        // (its low-pass prototype: the Gaussian with the cut; the band-pass is it moved to fsc,
        // and the ACC's burst reference below runs the burst's envelope through it)
        let cb_lp: Vec<f32> = {
            let f3 = cbw(&spec);
            let cut0 = (1.6 * f3).max(0.8e6);
            let cut1 = cut0 + 0.3e6;
            let mag = move |f: f64| {
                let g = (-(2f64.ln()) * (f / f3).powi(2)).exp();
                let c = if f <= cut0 {
                    1.0
                } else if f >= cut1 {
                    0.0
                } else {
                    0.5 + 0.5 * (PI * (f - cut0) / (cut1 - cut0)).cos()
                };
                g * c
            };
            // (the analytic design's real part is half the real filter; unity gain at DC)
            let (re, _) = analytic_taps(mag, fs, t_cb);
            let g0: f64 = re.iter().map(|&v| 2.0 * v as f64).sum();
            re.iter().map(|&v| (2.0 * v as f64 / g0) as f32).collect()
        };
        let cbp = {
            let m = (cb_lp.len() / 2) as f64;
            let taps = cb_lp.iter().enumerate().map(|(i, &v)| (v as f64 * 2.0 * (2.0 * PI * std.fsc / fs * (i as f64 - m)).cos()) as f32).collect();
            SFir::new(taps, 1).with_chunk(CHUNK)
        };
        // SECAM ÷4 playback: analytic band-pass of the colour-under around fc/4
        let s4_play = (pc == TapeColour::Secam4).then(|| {
            let f4 = fc_chroma / 4.0;
            let t_c4 = ntaps(2.0e-6, fs, 1);
            let (re, im) = analytic_taps(move |f: f64| if (f - f4).abs() < 0.35e6 { 1.0 } else { 0.0 }, fs, t_c4);
            CFir::new(re, im).with_chunk(CHUNK)
        });
        let ly = (zf.delay() + ylp.delay()) / os;
        let lc = clp.delay() + cbp.delay() + s4_play.as_ref().map_or(0, |z| z.delay());
        let lout = ly.max(lc);
        let dl = ylp.delay() / os;
        let tail = (2.5e-6 * fs) as usize;
        let k_cu = rec.cu_level / std.burst_amp;
        // ACC calibration: the burst is only ~2.5 us long, so after the chroma
        // band-pass filters (record + playback) its amplitude inside the ACC
        // gate is below the steady-state value. A real deck's ACC is trimmed so
        // that a standard signal plays back at unity chroma gain; do the same by
        // passing the burst envelope through the low-pass prototypes of the two
        // band-pass filters and measuring it in the gate.
        let acc_ref = {
            let env_lp = [gauss_lp_taps(cbw(&rec), fs, t_rb), cb_lp.clone()];
            let n = std.spl;
            let b1 = std.burst_start + std.burst_cycles / std.fsc;
            let mut e: Vec<f64> = (0..n)
                .map(|k| {
                    let t = std.t_of(k as f64);
                    ntsc_base::dsp::rc_step(t - std.burst_start, std.burst_rise) - ntsc_base::dsp::rc_step(t - b1, std.burst_rise)
                })
                .collect();
            for h in &env_lp {
                let m = h.len() / 2;
                e = (0..n)
                    .map(|k| {
                        h.iter().enumerate().map(|(j, &c)| c as f64 * e.get((k + j).wrapping_sub(m)).copied().unwrap_or(0.0)).sum()
                    })
                    .collect();
            }
            let g0 = (std.lead as f64 + (std.burst_start + 1.5 / std.fsc) * fs).round() as usize;
            let gl = (((std.burst_cycles - 3.0) / std.fsc) * fs) as usize;
            let ms: f64 = e[g0..g0 + gl].iter().map(|v| v * v).sum::<f64>() / gl as f64;
            (ms.sqrt() as f32).clamp(0.5, 1.0)
        };
        let ring = 1usize << ring_bits;
        let (nc_fc, nc_limit) = (spec.nc_fc, spec.nc_limit);
        let mut d = Deck {
            spl,
            half,
            lines,
            fl: lines * half,
            g0,
            hsw0,
            vbi_len,
            fs,
            os,
            sc_num: std.sc_num,
            sc_den: std.sc_den,
            fo_step: std.sc_num as f64 / std.sc_den as f64 + spec.cu_k8 as f64 / (8 * spl) as f64,
            rec_cu_k8,
            rec_rot,
            roc: Vec::new(),
            rosn: Vec::new(),
            s4_rec,
            s4_play,
            s4_phase: 0.0,
            s4_last: (0.0, 0.0),
            s4_amp: 0.119 * (std.v_white - std.v_black),
            rzr: Vec::new(),
            rzi: Vec::new(),
            ring_fields: ring as f64 / (lines * half) as f64,
            cu_step: spec.cu_k8 as f64 / (8 * spl) as f64,
            k_cu,
            d_rec,
            d0,
            ly,
            lc,
            latency: d0 as usize + lout,
            in_offset: 0,
            v_sync: std.v_sync,
            v_white: std.v_white,
            burst_amp: std.burst_amp * acc_ref,
            burst_gate: 1.0 / acc_ref,
            burst_pre: ((1.5 / std.fsc + 0.4e-6) * fs) as usize,
            burst_gl: ((std.burst_cycles / std.fsc + 1.2e-6) * fs) as usize,
            burst_off: std.lead as f64 + (std.burst_start + 1.5 / std.fsc) * fs,
            burst_len: (((std.burst_cycles - 3.0) / std.fsc) * fs) as usize,
            frame_rate: std.frame_rate,
            mask: ring as i64 - 1,
            oc: Vec::new(),
            osn: Vec::new(),
            rbp,
            rxd,
            rylp,
            rculp,
            rcud,
            pre,
            phase: 0.0,
            phf: vec![0.0; ring],
            cut: vec![0.0; ring],
            written: i64::MIN,
            first_written: i64::MIN,
            frozen: None,
            drops: VecDeque::new(),
            drop_max: 0.0,
            next_drop: f64::INFINITY,
            rng: Rng(seed ^ 0x5DEE_CE66_D1CE_4E5B),
            tbe: Tbe::new(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1),
            servo: Servo::new(seed ^ 0x5E70, (2 * lines * half) as f64, fs),
            tape_ev: TapeEvents::new(seed ^ 0x7A9E),
            snag_seed: super::mech::SNAG_SEED,
            trk_now: 0.0,
            clog_now: [0.0; 2],
            tr_t: vec![0.0; 64],
            tr_next: i64::MIN,
            tr_on: false,
            tr_span: (0.0, 0.0),
            last_play: None,
            adv_last: i64::MIN / 4,
            agc_gain: 1.0,
            agc_started: false,
            agc_peak: -std.v_sync,
            agc_avg: -std.v_sync,
            agc_buf: Vec::new(),
            yc_buf: Vec::new(),
            rcomb_d: std.comb_lines * std.spl,
            rcomb_hist: vec![0.0; std.comb_lines * std.spl],
            rcomb_buf: Vec::new(),
            rf_fac: 1.0,
            az_f: (spec.f_tip, spec.f_white),
            fm_zero: spec.f_tip,
            kill_cnt: 0,
            kill_g: 1.0,
            az_err: 1.0,
            has_burst: std.color != ntsc_base::standard::ColorSystem::Secam,
            burst_shift: 0,
            lead: std.lead,
            zf,
            zprev: (0.0, 0.0),
            ylp,
            de,
            flag_hist: vec![0; 2 * dl + tail + 2],
            doc_hist: vec![0.0; spl as usize],
            doc_rep: vec![0; spl as usize],
            doc_flags: Vec::new(),
            doc_dense: Vec::new(),
            doc_ev: false,
            doc_hold: 0,
            doc_below: 0,
            want_do: false,
            do_out: Vec::new(),
            do_hist: Vec::new(),
            clp,
            cbp,
            comb_hist: vec![0.0; spec.comb_lines * spl as usize],
            acc: 1.0,
            ydel: Delay::new(lout - ly),
            cdel: Delay::new(lout - lc),
            cfr: None,
            cfr_hist: [0.0; 3],
            noise,
            spec,
            rec,
            a: Vec::new(),
            b: Vec::new(),
            c: Vec::new(),
            d: Vec::new(),
            e: Vec::new(),
            tt: Vec::new(),
            inc: Vec::new(),
            rf: Vec::new(),
            env: Vec::new(),
            segs: Vec::new(),
            old: None,
            pk_taps: peaking_taps(fs),
            pk_hist: vec![0.0; peaking_taps(fs).len() - 1],
            nc_lp: (nc_section(nc_fc, std.fs), nc_section(nc_fc, std.fs)),
            nc_limit,
            nc_t: Vec::new(),
            nc_u: Vec::new(),
            ynr_hist: Vec::new(),
            ynr_lp: Biquad::lowpass(YNR_HP, 0.5, std.fs),
            cnr_hist: Vec::new(),
        };
        d.build_tables();
        d
    }

    /// (v0.8.124) Tracks of another length than the input's fields: a record deck of the other
    /// field rate (525/60 against 625/50) cannot lock its drum to the input's vertical sync (17 %
    /// away: no phase loop pulls that far), so the drum turns at the deck's own rate and every
    /// track holds `lines` half-lines of the input (its field length's worth at the deck's
    /// rate, to the half-line): the head switch then runs through the picture. `frame_rate`:
    /// the drum's revolutions a second. The tracks, the servo's frame and every slot-keyed
    /// effect (heads A / B, skew, flagging, the switch's disturbance, clogs, the colour-under
    /// rotation) follow. Call before the first `process`.
    pub fn set_tracks(&mut self, lines: i64, frame_rate: f64) {
        let lines = lines.max(8);
        self.lines = lines;
        self.fl = lines * self.half;
        self.ring_fields = self.phf.len() as f64 / self.fl as f64;
        self.frame_rate = frame_rate;
        self.servo.set_frame((2 * self.fl) as f64);
    }

    /// (v0.8.124) The playback figures are restated for a tape played at another speed
    /// (`format::time_scaled`): the head losses go by the tape's own carriers (wavelengths),
    /// and the sync tip is clamped.
    pub fn set_time_scaled(&mut self) {
        self.az_f = (self.rec.f_tip, self.rec.f_white);
        // (the demodulated luma's DC: off the deck's own figures by r × the tape's sync tip −
        // its own — a 625-line tape on a 525-line deck sits 1.16 of the sync-to-white span up,
        // a 525 on a 625 0.96 down; a deck clamps its playback luma at the sync tip before the
        // 1 H delay line of its dropout compensator and line NR, so what comes out has its
        // sync where it should be and the contrast of the deviation × r)
        self.fm_zero = self.rec.f_tip;
    }

    /// Grow the tape ring to at least 2^bits samples, keeping the stored
    /// recording (each sample moves to its tape position in the larger ring),
    /// so switching to a moving transport mode needs no new deck.
    pub fn ensure_ring(&mut self, bits: u32) {
        let ring = 1usize << bits;
        let old = self.phf.len();
        if ring <= old {
            return;
        }
        let (om, nm) = (self.mask, ring as i64 - 1);
        let mut phf = vec![0.0f32; ring];
        let mut cut = vec![0.0f32; ring];
        if self.written != i64::MIN {
            let a = (self.written - old as i64).max(self.first_written);
            for t in a..self.written {
                phf[(t & nm) as usize] = self.phf[(t & om) as usize];
                cut[(t & nm) as usize] = self.cut[(t & om) as usize];
            }
        }
        self.phf = phf;
        self.cut = cut;
        self.mask = nm;
        self.ring_fields = ring as f64 / self.fl as f64;
        if let Some(o) = self.old.as_mut() {
            o.ensure_ring(bits);
        }
    }

    /// Tape ring size (log2 samples).
    pub fn ring_bits(&self) -> u32 {
        self.phf.len().trailing_zeros()
    }

    fn build_tables(&mut self) {
        let n = self.half as usize + MIXB + 1;
        let w = 2.0 * PI * self.fo_step;
        self.oc = (0..n).map(|k| (w * k as f64).cos() as f32).collect();
        self.osn = (0..n).map(|k| (w * k as f64).sin() as f32).collect();
        let wr = 2.0 * PI * (self.sc_num as f64 / self.sc_den as f64 + self.rec_cu_k8 as f64 / (8 * self.spl) as f64);
        self.roc = (0..n).map(|k| (wr * k as f64).cos() as f32).collect();
        self.rosn = (0..n).map(|k| (wr * k as f64).sin() as f32).collect();
    }

    /// Oscillator phase helper (plain copyable data, usable in parallel closures).
    #[inline]
    fn osc(&self) -> Osc {
        Osc { sc_num: self.sc_num, sc_den: self.sc_den, spl: self.spl, k8: self.spec.cu_k8 }
    }


    #[inline]
    fn slot_of_h(&self, h: i64) -> (i64, i64) {
        let s = floor_div(h - self.hsw0, self.lines);
        (s, h - self.hsw0 - s * self.lines)
    }

    /// Chroma phase rotation (cycles) the playback deck assumes for tape
    /// half-line h (its own colour system's pattern).
    #[inline]
    fn rot_of_h(&self, h: i64) -> f64 {
        Self::rot_with(&self.spec.rot_q, self.slot_of_h(h).0, h)
    }


    #[inline]
    fn rot_with(q: &[i64; 2], s: i64, h: i64) -> f64 {
        let line = floor_div(h, 2);
        (q[(s & 1) as usize] * line).rem_euclid(4) as f64 * 0.25
    }

    /// One strip: record `x` (input at stream sample `abs0`) and play back
    /// into it. `old`: the old programme at the same stream time (incomplete
    /// erase; recorded onto `self.old`, which then must exist).
    /// (v0.8.120) The face's status: servos locked, the RF channel's upper-edge factor (worn
    /// heads / aged tape), the moving transport's place in its loop (0 … 1; None: not moving).
    pub fn servo_locked(&self) -> bool {
        self.servo.locked()
    }
    pub fn rf_factor(&self) -> f32 {
        self.rf_fac
    }
    pub fn loop_pos(&self) -> Option<f32> {
        let (lo, hi) = self.tr_span;
        (self.tr_on && hi > lo).then(|| ((self.tr_at(self.tr_next) - lo) / (hi - lo)).clamp(0.0, 1.0) as f32)
    }

    /// (v0.8.121) `yc`: the deck's S-Video side, the luma and chroma of this strip (DECISIONS
    /// 329): with `rec_yc` they are what it records (no Y/C split of `x`), and whenever given
    /// the deck plays into them as well (luma and chroma before their sum into `x`).
    pub fn process(&mut self, x: &mut [f32], yc: Option<(&mut [f32], &mut [f32])>, rec_yc: bool, old: Option<&[f32]>, abs0: u64, cfg: &Cfg) {
        let u0 = abs0 as i64 - self.in_offset;
        let n = x.len();
        for v in [&mut self.a, &mut self.b, &mut self.c, &mut self.d] {
            v.resize(n, 0.0);
        }
        // servo lock-up when playback starts (deck switched on, or back to
        // Play from a special transport mode)
        // (wrong-speed playback is Play too: `transport_play`)
        if cfg.events && cfg.lockup && cfg.transport_play && self.last_play != Some(true) {
            self.servo.pending = 1.0;
        }
        self.last_play = Some(cfg.transport_play);
        let sw = self.g0 + self.hsw0 * self.half;
        match cfg.mode {
            Mode::Pause => {
                // freeze once a few fields are on tape (otherwise keep recording)
                if self.frozen.is_none() && self.written != i64::MIN && self.written - self.first_written > 5 * self.fl {
                    self.frozen = Some(floor_div(self.written - 1 - sw, self.fl) - 3);
                }
            }
            Mode::Advance => {
                // still frame; every `adv_frames` frames the tape steps on:
                // it runs (and records) for one frame, then stops again (the
                // first freeze waits for a few fields of tape, see below)
                let frame = 2 * self.fl;
                let since = u0 - self.adv_last;
                if self.frozen.is_some() && since >= cfg.adv_frames.max(1) as i64 * frame {
                    self.frozen = None;
                    self.adv_last = u0;
                } else if self.frozen.is_none()
                    && self.written != i64::MIN
                    && self.written - self.first_written > 5 * self.fl
                    && since >= frame
                {
                    self.frozen = Some(floor_div(self.written - 1 - sw, self.fl) - 3);
                    self.adv_last = u0;
                }
            }
            _ => self.frozen = None,
        }
        // The tape is stopped in pause: nothing is recorded.
        let mut pm = ntsc_base::prof::start();
        let mut yc = yc;
        if self.frozen.is_none() {
            let src = if rec_yc { yc.as_ref().map(|(y, c)| (&y[..], &c[..])) } else { None };
            self.record(x, src, u0, cfg);
            // the old programme, at its own input time (no dubbing delay):
            // tape position t holds input time t + d_rec on both tapes
            if let (Some(xo), Some(od)) = (old, self.old.as_mut()) {
                if xo.len() == x.len() {
                    let quiet = Cfg { events: false, dropout_rate: 0.0, ..cfg.clone() };
                    od.record_only(xo, abs0 as i64, &quiet);
                }
            }
        }
        pm.lap(0, "record");
        self.playback(x, yc.as_mut().map(|(y, c)| (&mut y[..], &mut c[..])), u0, cfg);
    }

    /// Record only (the old recording's deck): `x` at input time `u0`.
    fn record_only(&mut self, x: &[f32], u0: i64, cfg: &Cfg) {
        for v in [&mut self.a, &mut self.b, &mut self.c, &mut self.d] {
            v.resize(x.len(), 0.0);
        }
        self.record(x, None, u0, cfg);
    }

    // =====================================================================
    // RECORD
    // =====================================================================
    /// `yc`: (v0.8.121) the S-Video input's luma and chroma, recorded instead of `x`'s Y/C split.
    fn record(&mut self, x: &[f32], yc: Option<(&[f32], &[f32])>, u0: i64, cfg: &Cfg) {
        let n = x.len();
        // Record AGC (the deck's video input AGC, ahead of everything else)
        let mut xin = std::mem::take(&mut self.agc_buf);
        let agc = cfg.rec_agc;
        // (S-Video: the AGC reads the luma's sync and sets the chroma by the same gain)
        let mut yc_in = std::mem::take(&mut self.yc_buf);
        if let Some((y, c)) = yc {
            xin.clear();
            xin.extend_from_slice(y);
            yc_in.clear();
            yc_in.extend_from_slice(c);
            if agc {
                let gains = self.record_agc(&mut xin);
                let spl = self.spl as usize;
                yc_in.par_chunks_mut(spl).zip(gains.par_iter()).for_each(|(l, &g)| l.iter_mut().for_each(|v| *v *= g));
            }
        } else if agc {
            xin.clear();
            xin.extend_from_slice(x);
            self.record_agc(&mut xin);
        }
        let mut pm = ntsc_base::prof::start();
        pm.lap(16, "rec agc");
        let xr: &[f32] = if agc || yc.is_some() { &xin } else { x };
        // Y/C split: chroma band-pass; luma = composite − chroma, low-passed.
        // a: chroma, delay dbp; b: composite delayed by dbp, minus the
        // chroma (computed per chunk right after the band-pass)
        // (v0.8.120) S-VHS and pro decks comb first: the chroma is the
        // band-passed half difference with the line(s) before (NTSC 1 H,
        // PAL 2 H: the subcarrier there is in antiphase), so the luma keeps
        // its detail around fsc where it does not change from line to line
        // (the notch took it all: S-VHS came out no sharper than VHS).
        let comb = self.rcomb_d > 0 && (self.rec.luma_bw >= 4.0e6 || cfg.rec.rec_comb);
        if yc.is_some() {
            // (v0.8.121) S-Video: the chroma through the deck's chroma band-pass, the luma
            // delayed to meet it — no split, so no luma lost around fsc and no cross-colour
            self.rbp.run(&yc_in, &mut self.a);
            self.rxd.run(xr, &mut self.b);
        } else if comb {
            let (d, n) = (self.rcomb_d, xr.len());
            let mut cd = std::mem::take(&mut self.rcomb_buf);
            cd.clear();
            cd.extend((0..n).map(|i| 0.5 * (xr[i] - if i < d { self.rcomb_hist[i] } else { xr[i - d] })));
            self.rbp.run(&cd, &mut self.a);
            self.rxd.run_sub(xr, &self.a, &mut self.b);
            // keep the last d input samples
            if n >= d {
                self.rcomb_hist.copy_from_slice(&xr[n - d..]);
            } else {
                self.rcomb_hist.copy_within(n.., 0);
                self.rcomb_hist[d - n..].copy_from_slice(xr);
            }
            self.rcomb_buf = cd;
        } else if xr.len() >= self.rxd.delay() {
            let rxd = &self.rxd;
            let (hist, body) = rxd.slices(xr);
            let d = hist.len();
            self.rbp.run_pair(xr, &mut self.a, &mut self.b, |st, ac, bc| {
                // delayed input: hist[i] for i < d, else xr[i - d]
                let e = st + ac.len();
                let h_end = d.min(e).max(st);
                for (k, (o, &c)) in bc[..h_end - st].iter_mut().zip(&ac[..h_end - st]).enumerate() {
                    *o = hist[st + k] - c;
                }
                if e > h_end {
                    let src = &body[h_end - d..e - d];
                    for ((o, &c), &v) in bc[h_end - st..].iter_mut().zip(&ac[h_end - st..]).zip(src) {
                        *o = v - c;
                    }
                }
            });
            self.rxd.commit(xr);
        } else {
            self.rbp.run(xr, &mut self.a);
            self.rxd.run_sub(xr, &self.a, &mut self.b);
        }
        pm.lap(17, "rec y/c split");
        // Luma path (low-pass, pre-emphasis, FM increments) and chroma path
        // (heterodyne / SECAM ÷4, low-pass, delay) run concurrently.
        let ub = u0 - self.rbp.delay() as i64;
        let osc = Osc { k8: self.rec_cu_k8, ..self.osc() };
        let (g0, half, hsw0, lines, rec_rot) = (self.g0, self.half, self.hsw0, self.lines, self.rec_rot);
        let span = self.v_white - self.v_sync;
        let vlo = self.v_sync - self.rec.dark_clip * span;
        let vhi = self.v_white + self.rec.white_clip * span;
        let kf = ((self.rec.f_white - self.rec.f_tip) / span as f64 / self.fs) as f32;
        let f0 = (self.rec.f_tip / self.fs) as f32 - self.v_sync * kf;
        // Exact-sum condition: every increment is >= 2^-17 (an f32 that is
        // a multiple of 2^-40) and a chunk's sum stays below 2^13 cycles, so
        // every f64 partial sum is exact and the summation order is free
        // (vector accumulators give the bit-identical result of the
        // sequential sum). The increments are a monotonic function of the
        // clamped input, so the bounds hold for all samples when they hold
        // at the clamp limits.
        let (inc_lo, inc_hi) = (f0 + kf * vlo, f0 + kf * vhi);
        let exact = inc_lo >= EXACT_MIN && (inc_hi as f64) * CHUNK as f64 + 2.0 < EXACT_SPAN;
        let burst_rec = self.burst_amp_rec();
        let s4_amp = self.s4_amp;
        let mut cu = std::mem::take(&mut self.e);
        cu.resize(n, 0.0);
        let (sums, ()) = rayon::join(
            || {
                let mut pm = ntsc_base::prof::start();
                self.rylp.run(&self.b, &mut self.c); // c: luma, delay d_rec
                pm.lap(18, "rec luma lpf");
                // Pre-emphasis, clip, FM increments: per chunk, the
                // emphasised luma is turned into increments in place
                self.inc.resize(n, 0.0);
                let sums = self.pre.run_with(&self.c, &mut self.inc, |_, o| {
                    for o in o.iter_mut() {
                        *o = f0 + kf * o.clamp(vlo, vhi);
                    }
                    if exact {
                        sum_f64_any_order(o)
                    } else {
                        o.iter().fold(0f64, |s, &d| s + d as f64)
                    }
                });
                pm.lap(24, "rec pre-emph + FM inc");
                sums
            },
            || {
                let mut pm = ntsc_base::prof::start();
                if let Some(z) = self.s4_rec.as_mut() {
                    // SECAM ÷4: limiter + frequency divider on the analytic
                    // chroma: its phase is unwrapped sample to sample, divided
                    // by 4 and re-synthesised at constant amplitude (the
                    // limiter), gated by the chroma envelope so silent lines
                    // do not record limiter noise. Result in `a` (delay =
                    // chroma BPF).
                    self.rzr.resize(n, 0.0);
                    self.rzi.resize(n, 0.0);
                    // (v0.8.122) the S-Video input's chroma when the input is Y/C (it read the
                    // luma: a ÷4 deck recorded no colour from S-Video, component or RGB)
                    let cin: &[f32] = if yc.is_some() { &yc_in } else { xr };
                    z.run(cin, &mut self.rzr, &mut self.rzi);
                    // phase increments (cycles): tan(dφ/2) per sample, chunk sums
                    let (zr, zi) = (&self.rzr, &self.rzi);
                    self.tt.resize(n, 0.0);
                    self.tt.par_chunks_mut(CHUNK).enumerate().for_each(|(ci, tc)| {
                        let jb = ci * CHUNK;
                        let l = tc.len();
                        tc[0] = 0.0;
                        disc_half_tan(&zr[jb + 1..jb + l], &zi[jb + 1..jb + l], &zr[jb..jb + l - 1], &zi[jb..jb + l - 1], &mut tc[1..]);
                        for v in tc.iter_mut() {
                            *v = atan_fast(*v) * (1.0 / std::f32::consts::PI); // dφ in cycles
                        }
                    });
                    // boundary increments between chunks (first sample of each
                    // chunk; the first one from the previous strip's last
                    // sample, else every strip would start with a phase step;
                    // zero before the first strip)
                    let nch = n.div_ceil(CHUNK);
                    {
                        let (lr, li) = self.s4_last;
                        let mut t = [0f32];
                        disc_half_tan(&zr[..1], &zi[..1], &[lr], &[li], &mut t);
                        self.tt[0] = atan_fast(t[0]) * (1.0 / std::f32::consts::PI);
                        self.s4_last = (zr[n - 1], zi[n - 1]);
                    }
                    for ci in 1..nch {
                        let j = ci * CHUNK;
                        let mut t = [0f32];
                        disc_half_tan(&zr[j..j + 1], &zi[j..j + 1], &zr[j - 1..j], &zi[j - 1..j], &mut t);
                        self.tt[j] = atan_fast(t[0]) * (1.0 / std::f32::consts::PI);
                    }
                    let sums: Vec<f64> = self.tt.par_chunks(CHUNK).map(|c| c.iter().map(|&v| v as f64).sum::<f64>()).collect();
                    let mut offs = Vec::with_capacity(nch);
                    let mut acc = self.s4_phase;
                    for sm in &sums {
                        offs.push(acc);
                        acc += sm * 0.25;
                    }
                    self.s4_phase = acc - ffloor(acc);
                    let amp = burst_rec;
                    let a_ref = 0.25 * s4_amp;
                    let tt = &self.tt;
                    self.a.par_chunks_mut(CHUNK).enumerate().for_each(|(ci, o)| {
                        let jb = ci * CHUNK;
                        let mut ph = offs[ci];
                        for (k, v) in o.iter_mut().enumerate() {
                            ph += 0.25 * tt[jb + k] as f64;
                            let m = (zr[jb + k] * zr[jb + k] + zi[jb + k] * zi[jb + k]).sqrt();
                            let gate = (m / a_ref).min(1.0);
                            *v = amp * gate * cos2pi((ph - ffloor(ph)) as f32);
                        }
                    });
                } else {
                    // Chroma heterodyne down to the colour-under band (with the
                    // tape's per-line phase rotation).
                    let (roc, rosn) = (&self.roc, &self.rosn);
                    self.a.par_chunks_mut(CHUNK).enumerate().for_each(|(ci, ch)| {
                        let mut i = 0usize;
                        let base = ub + (ci * CHUNK) as i64;
                        while i < ch.len() {
                            let u = base + i as i64;
                            let h = floor_div(u - g0, half);
                            let end = ((g0 + (h + 1) * half - base) as usize).min(ch.len());
                            let slot = floor_div(h - hsw0, lines);
                            // oscillator anchored at the half-line start (the
                            // result does not depend on where chunks begin)
                            let uh = g0 + h * half;
                            let k0 = (u - uh) as usize;
                            let th = osc.phase(uh) + Self::rot_with(&rec_rot, slot, h);
                            mix_run(&mut ch[i..end], th, 2.0, &roc[k0..], &rosn[k0..]);
                            i = end;
                        }
                    });
                }
                pm.lap(19, "rec heterodyne");
                // cu <- colour-under (delay d_rec)
                self.rculp.run(&self.a, &mut self.d);
                self.rcud.run(&self.d, &mut cu);
                pm.lap(20, "rec cu lpf/delay");
            },
        );
        self.agc_buf = xin;
        self.yc_buf = yc_in;
        let mut offs = Vec::with_capacity(sums.len());
        let mut acc = self.phase;
        for s in &sums {
            offs.push(acc);
            // kept below one cycle: with exact chunk sums the phases are
            // then exact and independent of the chunking
            acc += s;
            acc -= ffloor(acc);
        }
        self.phase = acc - ffloor(acc);
        // write tape (ring, indexed by tape position t = u - d_rec); the block
        // maps to at most two contiguous ring ranges
        let t0 = u0 - self.d_rec;
        let mask = self.mask;
        // (v0.8.124) a record deck of another colour system (or line rate): its chroma
        // circuits cannot lock to the input's burst and its colour killer keeps the
        // colour-under off — the tape has none (the playback deck's killer then gives black and
        // white)
        let kcu = if cfg.rec_colour { self.k_cu } else { 0.0 };
        let i0 = (t0 & mask) as usize;
        let ring = self.phf.len();
        let n1 = n.min(ring - i0);
        let (inc, cur) = (&self.inc, &cu);
        for (seg_a, seg_b, ra) in [(0, n1, i0), (n1, n, 0)] {
            if seg_a >= seg_b {
                continue;
            }
            let len = seg_b - seg_a;
            let (pf, pc) = (&mut self.phf[ra..ra + len], &mut self.cut[ra..ra + len]);
            // colour-under track, and the fractional FM phase: running sum
            // of the increments (f64), per parallel chunk from its exact
            // start phase
            pf.par_chunks_mut(CHUNK)
                .zip(pc.par_chunks_mut(CHUNK))
                .zip(inc[seg_a..seg_b].par_chunks(CHUNK))
                .zip(cur[seg_a..seg_b].par_chunks(CHUNK))
                .enumerate()
                .for_each(|(ci, (((o, oc), ic), cc))| {
                oc.iter_mut().zip(cc).for_each(|(o, &c)| *o = kcu * c);
                let k = seg_a + ci * CHUNK; // block index of this chunk's first sample
                let c = k / CHUNK;
                let mut ph = offs[c] + inc[c * CHUNK..k].iter().map(|&d| d as f64).sum::<f64>();
                ph -= ffloor(ph);
                // unwrapped within the chunk (< 1e4 cycles: f64 keeps ~1e-12 cycle
                // resolution); the fraction is taken off the dependency chain
                // (f64::floor == ffloor for finite values; one instruction
                // on the target CPU where ffloor takes three). (Four
                // interleaved add chains were tried in v0.8.116: no faster —
                // the loop is bound by the ring's cache misses, not the chain.)
                for (o, &d) in o.iter_mut().zip(ic) {
                    *o = (ph - ph.floor()) as f32;
                    ph += d as f64;
                }
            });
        }
        self.e = cu;
        pm.lap(22, "rec FM+tape write");
        if self.written == i64::MIN {
            self.first_written = t0;
        }
        self.written = t0 + n as i64;
        self.make_dropouts(t0, t0 + n as i64, cfg);
        if cfg.events {
            let fl = self.fl as f64;
            self.tape_ev.generate(&cfg.tape, t0, t0 + n as i64, self.fs, fl);
        }
        self.tape_ev.prune((t0 + n as i64 - self.mask - 1) as f64);
        pm.lap(23, "rec dropouts/events");
    }

    /// Record AGC of the deck: a sync-tip / back-porch keyed amplitude
    /// detector. After every sync-level pulse (H sync, equalising — and any
    /// pseudo-sync, which is how Macrovision-style AGC pulses fool it) the
    /// level 0.3–1.8 µs after the rising edge is compared with the pulse
    /// level; the detector averages that amplitude (~50 ms), and a pulse
    /// well above the average charges a peak (fast attack, ~0.3 s release);
    /// the larger of the two sets the gain so the sync amplitude is
    /// nominal. Normal
    /// signals: gain ≈ 1. AGC pulses (super-white right after a pseudo-sync)
    /// make the amplitude look 3–4× too big → the recording gets dark, and
    /// pumps when the pulses cycle.
    fn record_agc(&mut self, x: &mut [f32]) -> Vec<f32> {
        let spl = self.spl as usize;
        let fs = self.fs;
        let thr = 0.5 * self.v_sync; // half sync (blanking = 0 V)
        let (w0, w1) = ((0.3e-6 * fs) as usize, (1.8e-6 * fs) as usize);
        let wmin = (1.0e-6 * fs) as usize;
        let wmax = (6.0e-6 * fs) as usize;
        // per line: the largest porch-minus-tip amplitude (input volts)
        // ((v0.8.126 critic) the chunks of a line are the buffer's, not the input's lines: each
        // deck delays the picture by its latency (263 samples at 625 lines), so a dub deck's line
        // syncs sit anywhere in them — the fifth deck of a 625-line chain had every one across a
        // chunk's end, in neither chunk (its AGC off by ~5 %). The scan now runs on past the
        // chunk by a pulse and its porch: a pulse is measured whole in the chunk it starts in;
        // one already under way at a chunk's start is the chunk before's.)
        let xs: &[f32] = x;
        let n = xs.len();
        let amps: Vec<f32> = (0..n.div_ceil(spl))
            .into_par_iter()
            .map(|c| {
                let a0 = c * spl;
                let own = (a0 + spl).min(n) - a0;
                let l = &xs[a0..(a0 + own + wmax + w1 + 1).min(n)];
                let under_way = a0 > 0 && xs[a0 - 1] < thr;
                // coarse scan every 4th sample (pulses are ≥ 1 µs = 14+
                // samples), refine the edges only where a pulse is found
                let mut best = 0f32;
                // pulses are found on the AGC's input (sync detector ahead
                // of the gain-controlled stage)
                let gt = thr;
                let len = l.len();
                let mut k = 0usize;
                while k < own {
                    if l[k] >= gt {
                        k += 4;
                        continue;
                    }
                    let mut a = k;
                    while a > 0 && l[a - 1] < gt {
                        a -= 1;
                    }
                    while k < len && l[k] < gt {
                        k += 1;
                    }
                    let w = k - a;
                    if (wmin..=wmax).contains(&w) && k + w1 < len && !(a == 0 && under_way) {
                        // (v0.8.120) mean over the slice's own length: dividing
                        // by w / 2 read the tip ~3 % deep at odd widths and the
                        // AGC took that much off every pass
                        let t = &l[a + w / 4..a + 3 * w / 4];
                        let tip = t.iter().sum::<f32>() / t.len().max(1) as f32;
                        let porch = l[k + w0..k + w1].iter().sum::<f32>() / (w1 - w0) as f32;
                        best = best.max(porch - tip);
                    }
                    k += 4;
                }
                best
            })
            .collect();
        let nominal = -self.v_sync;
        let rel = (-1.0 / (0.3 * fs / spl as f64)).exp() as f32; // ~0.3 s release
        let mut peak = self.agc_peak;
        let mut avg = self.agc_avg;
        let mut gain = self.agc_gain;
        let kg = (1.0 - (-1.0 / (0.05 * fs / spl as f64)).exp()) as f32; // ~50 ms gain loop
        // (v0.8.122) a recording began long before what is seen of it: the AGC starts settled
        // on its input (the median sync of the first block), not from nominal — a dub chain's
        // AGCs pumped the picture ±20 % for most of a second as each settled behind the other
        if !self.agc_started {
            let mut v: Vec<f32> = amps.iter().copied().filter(|&a| a > 0.05 * nominal).collect();
            if v.len() > 20 {
                let m = v.len() / 2;
                let med = *v.select_nth_unstable_by(m, |a, b| a.total_cmp(b)).1;
                (avg, peak) = (med, med);
                gain = (nominal / med.max(0.05)).clamp(0.15, 3.0);
                self.agc_started = true;
            }
        }
        let gains: Vec<f32> = amps
            .iter()
            .map(|&a| {
                // (v0.8.120) small departures are averaged (the keyed
                // detector's capacitor); only a pulse well above that
                // average (copy-protection AGC pulses) charges the peak. A
                // peak on every line read playback noise as amplitude, and
                // each dub came back ~1 % darker.
                avg += kg * (a - avg);
                if a > 1.15 * avg && a > peak {
                    peak += 0.2 * (a - peak);
                } else {
                    // release toward the average (with no sync at all both
                    // fall and the gain creeps up)
                    peak = avg + (peak - avg) * rel;
                }
                gain += kg * ((nominal / peak.max(avg).max(0.05)).clamp(0.15, 3.0) - gain);
                gain
            })
            .collect();
        self.agc_peak = peak;
        self.agc_avg = avg;
        self.agc_gain = gain;

        x.par_chunks_mut(spl).zip(gains.par_iter()).for_each(|(l, &g)| l.iter_mut().for_each(|v| *v *= g));
        gains
    }

    /// Nominal chroma (burst) amplitude at the record input.
    #[inline]
    fn burst_amp_rec(&self) -> f32 {
        self.rec.cu_level / self.k_cu
    }

    /// Poisson dropouts along the tape (stored by tape position, so a paused
    /// or re-read tape shows the same dropouts).
    fn make_dropouts(&mut self, t0: i64, t1: i64, cfg: &Cfg) {
        let rate = cfg.dropout_rate / self.fs; // per sample
        let mut new: Vec<Dropout> = Vec::new();
        if rate <= 0.0 {
            self.next_drop = f64::INFINITY;
        } else {
            // also re-drawn when the next one lies far beyond what the current
            // rate gives (the rate was raised: a draw made at 0.01/s would
            // otherwise leave the tape clean for ~100 s); memoryless, so a
            // fresh draw from t0 is exact
            if !self.next_drop.is_finite() || self.next_drop < t0 as f64 - self.fs || self.next_drop > t1 as f64 + 10.0 / rate {
                self.next_drop = t0 as f64 - (self.rng.uniform() as f64).max(1e-9).ln() / rate;
            }
            while self.next_drop < t1 as f64 {
                let r = self.rng.uniform();
                let us = if r < 0.85 {
                    50f64.powf(self.rng.uniform() as f64) // 1..50 us, log-uniform
                } else {
                    50.0 * 8f64.powf(self.rng.uniform() as f64) // occasional long ones
                };
                // (v0.8.117: 0.01–0.13 → 0.005–0.15: the deep ones the dropout compensator hides,
                // the rest show as sparkling streaks)
                let depth = 0.005 + 0.145 * self.rng.uniform();
                new.push(Dropout { start: self.next_drop, len: us * 1e-6 * self.fs, depth });
                self.next_drop += -(self.rng.uniform() as f64).max(1e-9).ln() / rate;
            }
        }
        // Tape wear (oxide shedding) and mould: extra dropouts whose density
        // follows the condition along the tape. Shedding: like ordinary
        // dropouts, but more and longer, clustering where the tape is worst.
        // Mould: dense, very short, almost total losses (white flecks /
        // "sparkle") in patches where the fungus grew.
        let tc = &cfg.tape;
        if cfg.events && (tc.wear > 0.0 || tc.mould > 0.0) {
            let fs = self.fs;
            let max_rate = (tc.wear * tc.wear * 1200.0 + tc.mould * 6000.0) / fs;
            let mut p = t0 as f64 - (self.rng.uniform() as f64).max(1e-9).ln() / max_rate;
            let seed = self.tape_ev.seed;
            while p < t1 as f64 {
                let c = self.tape_ev.cond(tc, p, fs);
                let r_wear = tc.wear * tc.wear * 1200.0 * (0.3 + 1.4 * c) * 0.5;
                // mould patches: value noise over ~4 s of tape
                let patch = super::mech::vnoise(seed ^ 0x3017D, p / fs / 4.0);
                let r_mould = tc.mould * 6000.0 * if patch > 1.0 - 0.6 * tc.mould { 1.0 } else { 0.15 };
                let u = self.rng.uniform() as f64 * (tc.wear * tc.wear * 1200.0 + tc.mould * 6000.0);
                if u < r_wear {
                    let us = if self.rng.uniform() < 0.8 { 2.0 * 40f64.powf(self.rng.uniform() as f64) } else { 80.0 * 10f64.powf(self.rng.uniform() as f64) };
                    new.push(Dropout { start: p, len: us * 1e-6 * fs, depth: 0.005 + 0.1 * self.rng.uniform() });
                } else if u < r_wear + r_mould {
                    let us = 0.5 + 3.5 * self.rng.uniform() as f64;
                    new.push(Dropout { start: p, len: us * 1e-6 * fs, depth: 0.02 * self.rng.uniform() });
                }
                p += -(self.rng.uniform() as f64).max(1e-9).ln() / max_rate;
            }
        }
        if !new.is_empty() {
            new.sort_by(|a, b| a.start.partial_cmp(&b.start).unwrap());
            let unsorted = self.drops.back().is_some_and(|d| d.start > new[0].start);
            self.drops.extend(new);
            if unsorted {
                self.drops.make_contiguous().sort_by(|a, b| a.start.partial_cmp(&b.start).unwrap());
            }
        }
        let keep_from = (t1 - self.mask - 1) as f64;
        while self.drops.front().is_some_and(|d| d.start + d.len < keep_from) {
            self.drops.pop_front();
        }
        self.drop_max = self.drops.iter().fold(0f64, |m, d| m.max(d.len));
    }

    /// First dropout that can reach tape position p. `drops` is sorted by
    /// start only (the ends are not monotonic: a long dropout can end after
    /// later short ones), so a binary search on the end could skip a long
    /// dropout covering p: search on the start (p − longest − ramp) and let
    /// the callers scan forward (dropouts already ended contribute nothing).
    #[inline]
    fn drop_first(&self, p: f64, maxlen: f64) -> usize {
        let rs = self.drop_ramp();
        self.drops.partition_point(|d| d.start < p - maxlen - rs - 1.0)
    }

    #[inline]
    fn drop_ramp(&self) -> f64 {
        0.3e-6 * self.fs
    }

    fn drop_in(&self, lo: f64, hi: f64) -> bool {
        let rs = self.drop_ramp();
        // start-ordered search + forward scan (see `drop_first`)
        let i = self.drop_first(lo, self.drop_max);
        self.drops.range(i..).take_while(|d| d.start - rs <= hi).any(|d| d.start + d.len + rs >= lo)
    }

    /// Prepare `drop_env_run` for a run of increasing tape positions in
    /// [p0, pmax]. The binary search in `drop_env` (first dropout whose end
    /// is not yet passed) only depends on which dropout ends lie below p, so
    /// it can only change where p crosses one of them: the crossings inside
    /// the run are listed, and the search is redone only there (giving the
    /// identical index; the dropout ends need not be sorted).
    fn drop_run(&self, p0: f64, pmax: f64, maxlen: f64, r: &mut DropRun) {
        let rs = self.drop_ramp();
        r.es.clear();
        let lo = self.drops.partition_point(|d| d.start < p0 - maxlen - 2.0 * rs - 2.0);
        for d in self.drops.range(lo..) {
            if d.start > pmax {
                break;
            }
            let e = d.start + d.len + rs;
            if e >= p0 && e <= pmax {
                r.es.push(e);
            }
        }
        r.es.sort_by(|a, b| a.partial_cmp(b).unwrap());
        r.init = false;
        r.pmax = pmax;
        r.maxlen = maxlen;
    }

    /// `drop_env(p)` for the run prepared by `drop_run` (p non-decreasing).
    #[inline]
    fn drop_env_run(&self, p: f64, r: &mut DropRun) -> f32 {
        let rs = self.drop_ramp();
        if !(p <= r.pmax) || (r.init && p < r.p) {
            return self.drop_env(p);
        }
        if !r.init || r.es.get(r.cur).is_some_and(|&e| e < p) {
            // start-ordered lower bound (see `drop_first`): dropouts already
            // ended in the scan below give a = 0, i.e. no effect
            r.i = self.drop_first(p, r.maxlen);
            if !r.init {
                r.cur = 0;
                r.init = true;
            }
            while r.es.get(r.cur).is_some_and(|&e| e < p) {
                r.cur += 1;
            }
        }
        r.p = p;
        let mut e = 1.0f32;
        let mut i = r.i;
        while let Some(d) = self.drops.get(i) {
            if d.start - rs > p {
                break;
            }
            let a = ((p - (d.start - rs)) / rs).clamp(0.0, 1.0).min(((d.start + d.len + rs - p) / rs).clamp(0.0, 1.0));
            e = e.min(1.0 - (1.0 - d.depth) * a as f32);
            i += 1;
        }
        e
    }

    /// RF envelope factor at tape position p (1 = no dropout).
    fn drop_env(&self, p: f64) -> f32 {
        let rs = self.drop_ramp();
        let mut e = 1.0f32;
        let mut i = self.drop_first(p, self.drop_max);
        while let Some(d) = self.drops.get(i) {
            if d.start - rs > p {
                break;
            }
            let a = ((p - (d.start - rs)) / rs).clamp(0.0, 1.0).min(((d.start + d.len + rs - p) / rs).clamp(0.0, 1.0));
            e = e.min(1.0 - (1.0 - d.depth) * a as f32);
            i += 1;
        }
        e
    }

    // =====================================================================
    // TIME BASE + GEOMETRY
    // =====================================================================
    /// Servo settings for this frame.
    fn servo_cfg(&self, cfg: &Cfg) -> ServoCfg {
        let tc = &cfg.tape;
        let dh = (cfg.play.h_off - cfg.rec.h_off) * cfg.interchange;
        ServoCfg {
            lock_s: cfg.play.lock_s * cfg.lock_scale,
            auto_track: cfg.auto_track,
            static_trk: cfg.tracking + dh,
            hunt: cfg.play.hunt,
            // a creased bottom edge damages the control track too
            ctl_rate: cfg.ctl_rate + if tc.crease_top { 0.0 } else { 0.3 * tc.crease },
            clog_rate: clog_rate(cfg),
            clog_force: cfg.clog_force,
            ctl_lock: cfg.ctl_lock,
            ref_off: cfg.ext_ref,
        }
    }

    fn tbe_ensure(&mut self, h_lo: i64, h_hi: i64, cfg: &Cfg) {
        // ---- servos / clogs, stepped sequentially per half-line
        {
            let first = !self.tbe.init || h_lo > self.tbe.tau_next + 2000 || h_lo + (1 << TBE_BITS) / 2 < self.tbe.tau_next;
            let mut h = if first { h_lo } else { self.tbe.cont_next };
            let sc = self.servo_cfg(cfg);
            let dt = self.half as f64 / self.fs;
            // Play servos (edit / blank crossings) also in wrong-speed
            // playback, where the tape position read follows the moving
            // transport (track T + (v − 1)·frac at this half-line)
            let play = cfg.events && cfg.transport_play;
            let snag_on = play && cfg.snag_rate > 0.0 && cfg.snag_depth > 0.0;
            let moving = cfg.mode == Mode::Moving;
            let tape_off = |me: &Self, h: i64| -> f64 {
                if moving {
                    let (s, lam) = me.slot_of_h(h);
                    (me.tr_at(s) + (cfg.v - 1.0) * lam as f64 / me.lines as f64 - s as f64) * me.fl as f64
                } else {
                    0.0
                }
            };
            let mut p_prev = (self.g0 + (h - 1) * self.half) as f64 + tape_off(self, h - 1) - self.servo.sig;
            while h <= h_hi + 1 {
                if cfg.events {
                    let p = (self.g0 + h * self.half) as f64 + tape_off(self, h) - self.servo.sig;
                    let (cross, blank) = if play {
                        (self.tape_ev.crossing(p_prev, p), self.tape_ev.blank(p))
                    } else {
                        (None, false)
                    };
                    self.servo.step(dt, &sc, cross, blank);
                    p_prev = (self.g0 + h * self.half) as f64 + tape_off(self, h) - self.servo.sig;
                } else {
                    self.servo.sig = 0.0;
                }
                let i = Tbe::ix(h);
                self.tbe.sig[i] = self.servo.sig;
                // a tape snag: the tape lags behind (the capstan catches up),
                // so the heads cross lag × field rate tracks: noise bars
                let snag_x = if snag_on { super::mech::snag(self.snag_seed, (self.g0 + h * self.half + self.in_offset) as f64 / self.fs, cfg.snag_rate, cfg.snag_depth).1 * 2.0 * self.frame_rate } else { 0.0 };
                self.tbe.trk[i] = if cfg.events { (self.servo.x + self.servo.auto_off + snag_x) as f32 } else { 0.0 };
                self.trk_now = if cfg.events { self.servo.x + self.servo.auto_off } else { 0.0 };
                self.tbe.clog[i] = [self.servo.clog(0) as f32, self.servo.clog(1) as f32];
                self.clog_now = [self.servo.clog(0), self.servo.clog(1)];
                h += 1;
            }
        }
        let tbc = (1.0 - cfg.play.tbc) as f32;
        let t = &mut self.tbe;
        if !t.init || h_lo > t.tau_next + 2000 || h_lo + (1 << TBE_BITS) / 2 < t.tau_next {
            t.init = true;
            t.cont_next = h_lo;
            t.tau_next = h_lo;
            t.lp_state = 0.0;
        }
        let fs = self.fs;
        let half = self.half;
        let rho = 0.96f64;
        let sig = cfg.jitter_ns * 1e-9 * fs;
        // flutter: white noise through 1 kHz and 40 Hz one-pole low-passes, their difference
        // (≈ 40 Hz – 1 kHz); scaled for `flutter_ns` RMS (a first-order low-pass of white
        // noise has variance a / (2 − a); the 40 Hz part removes ~3 % of it)
        let fh = fs / half as f64;
        let (a1, a2) = (1.0 - (-2.0 * PI * 1000.0 / fh).exp(), 1.0 - (-2.0 * PI * 40.0 / fh).exp());
        let fl_in = cfg.flutter_ns * 1e-9 * fs * ((2.0 - a1) / a1).sqrt();
        let wow = cfg.wow_ns * 1e-9 * fs;
        let fr = self.frame_rate;
        let snag_tb = cfg.events && cfg.transport_play && cfg.snag_rate > 0.0 && cfg.snag_depth > 0.0;
        let snag_seed = self.snag_seed;
        while t.cont_next <= h_hi + 1 {
            let h = t.cont_next;
            t.jit = rho * t.jit + (1.0 - rho * rho).sqrt() * sig * t.rng.gauss() as f64;
            let fl = if fl_in > 0.0 {
                t.flut.0 += a1 * (fl_in * t.rng.gauss() as f64 - t.flut.0);
                t.flut.1 += a2 * (t.flut.0 - t.flut.1);
                t.flut.0 - t.flut.1
            } else {
                0.0
            };
            let tt = h as f64 * half as f64 / fs;
            // drum eccentricity (once per revolution = per frame) + slow capstan/tension wander
            let w = wow
                * ((2.0 * PI * fr * tt + 0.7).sin() + 0.35 * (4.0 * PI * fr * tt + 2.1).sin() + 0.6 * (2.0 * PI * 0.31 * tt).sin());
            // tape snag: the tension changes with the speed → the picture
            // bends / wobbles at the drum rate while the tape slips
            let sn = if snag_tb {
                super::mech::snag(snag_seed, (self.g0 + h * half + self.in_offset) as f64 / fs, cfg.snag_rate, cfg.snag_depth).0 * 2.0e-6 * fs * (2.0 * PI * fr * tt).sin()
            } else {
                0.0
            };
            t.cont[Tbe::ix(h)] = (t.jit + fl + w + sn) as f32;
            t.cont_next += 1;
        }
        let lmax = (TAU_MAX * fs) as f32;
        let alpha = 1.0 - (-2.0 * PI * cfg.apc_khz * 1e3 * half as f64 / fs).exp();
        let skew = (cfg.skew_us * 1e-6 * fs) as f32;
        let flag = (cfg.flag_us * 1e-6 * fs) as f32;
        let swd = (cfg.switch_us * 1e-6 * fs) as f32;
        let (hsw0, lines) = (self.hsw0, self.lines);
        let slot_part = |s: i64, lam: i64| -> f32 {
            let l = lam as f32;
            let head = if s & 1 == 1 { skew } else { 0.0 };
            head + flag * (-l / 24.0).exp() + swd * (-l / 4.0).exp() * (2.0 * std::f32::consts::PI * l / 6.0).sin()
        };
        while t.tau_next <= h_hi {
            let h = t.tau_next;
            // (v0.8.119 critic) the head switch is where the heads are: on the tape's
            // half-line (the drum servo's phase, as `geom` reads the RF) — keyed to the
            // output's, the time-base step landed in the vertical interval, not at the bottom
            let ht = h - (t.sig[Tbe::ix(h)] / half as f64).floor() as i64;
            let s = floor_div(ht - hsw0, lines);
            let lam = ht - hsw0 - s * lines;
            // (a deck with a built-in TBC removes most of the time-base error)
            let a = (tbc * (t.cont[Tbe::ix(h)] + slot_part(s, lam))).clamp(-lmax, lmax);
            let b = (tbc * (t.cont[Tbe::ix(h + 1)] + slot_part(s, lam + 1))).clamp(-lmax, lmax);
            t.tau0[Tbe::ix(h)] = a;
            t.tau1[Tbe::ix(h)] = b;
            t.lp_state += alpha * (a as f64 - t.lp_state);
            t.lp[Tbe::ix(h)] = t.lp_state as f32;
            t.tau_next += 1;
        }
    }

    /// Azimuth loss of a strip `w_um` wide read with the wrong azimuth at f.
    fn az_loss(&self, w_um: f64, f: f64) -> f32 {
        let x = PI * w_um * 1e-6 * (self.spec.azimuth_deg * PI / 180.0).tan() * f / self.spec.v_write;
        if x < 1e-6 {
            1.0
        } else if x < PI {
            (x.sin() / x) as f32
        } else {
            (0.7 / x) as f32 // envelope of the sinc nulls (frequency-averaged)
        }
    }

    /// Moving transport: tape track coordinate T_s (fractional, in recorded
    /// fields / tracks) at the start of output field s. The tape advances by
    /// `v` tracks per field through the recording stored on the deck's tape
    /// buffer; recording continues live, so when T runs out of stored tape
    /// (slow / reverse: too old; fast: catching up with the newest) it jumps
    /// to the other end of the buffer (a cut, like a real tape skipping).
    fn transport_ensure(&mut self, s_hi: i64, cfg: &Cfg) {
        if cfg.mode != Mode::Moving {
            self.tr_on = false;
            return;
        }
        let sw = self.g0 + self.hsw0 * self.half;
        if self.written == i64::MIN {
            return;
        }
        let newest = floor_div(self.written - 1 - sw, self.fl) as f64 - 3.0;
        // oldest recorded track still on the tape buffer (never before the
        // start of the recording)
        let first = floor_div(self.first_written - sw, self.fl) as f64 + 2.0;
        let oldest = (newest - self.ring_fields + 7.0).max(first).min(newest);
        let v = cfg.v;
        // The heads do not read track T only: across a field they reach
        // T + (v − 1)·frac, plus the tracking offsets (manual, linearity,
        // crinkle; in wrong-speed Play the head-height offset and the wrapped
        // capstan offset, see `geom_tape`) and the head / track half-widths
        // with the fractional part of T (2.5). Keep that whole reach inside
        // the stored tape (`newest` has 2 fields of slack beyond the last
        // complete track), else shuttle / reverse read unrecorded or already
        // overwritten ring content.
        let dh = (cfg.play.h_off - cfg.rec.h_off) * cfg.interchange;
        let bow = (cfg.play.bow - cfg.rec.bow) * cfg.interchange + cfg.path_res;
        let trk = cfg.tracking.abs() + 0.5 * cfg.track_skew.abs() + 0.67 * bow.abs() + 1.5 * cfg.tape.crinkle + if cfg.transport_play { dh.abs() + 1.0 } else { 0.0 };
        let reach = trk + 2.5;
        let lo = (oldest + (1.0 - v).max(0.0) + reach).min(newest);
        let hi = (newest + 2.0 - (v - 1.0).max(0.0) - reach).max(lo);
        let (oldest, newest) = (lo, hi);
        self.tr_span = (lo, hi);
        // (v0.8.120) The capstan stays phase-locked to the control track,
        // as in play: the tape starts, and every loop back lands, on the
        // track grid with field s on a track of its own azimuth (t − s
        // even; a loop jumps whole frames). At whole speeds the azimuth
        // nulls then fall inside the picture: x3 one bar, reverse x3 two
        // (they sat on the field's edges, one bar short).
        let grid_dn = |t: f64, s: i64| -> f64 {
            let f = t.floor();
            if (f as i64 - s).rem_euclid(2) == 1 { f - 1.0 } else { f }
        };
        let grid_up = |t: f64, s: i64| -> f64 {
            let c = t.ceil();
            if (c as i64 - s).rem_euclid(2) == 1 { c + 1.0 } else { c }
        };
        if !self.tr_on || s_hi < self.tr_next - 32 || s_hi > self.tr_next + 32 {
            self.tr_on = true;
            self.tr_next = s_hi - 2;
            self.tr_t[(self.tr_next & 63) as usize] = grid_dn(newest, self.tr_next);
        }
        while self.tr_next < s_hi {
            let s1 = self.tr_next + 1;
            let mut t = self.tr_t[(self.tr_next & 63) as usize] + v;
            if t > newest {
                t = if v > 1.0 { grid_up(oldest.max(newest - 2.0 * v), s1).min(grid_dn(newest, s1)) } else { grid_dn(newest, s1) };
            }
            if t < oldest {
                t = grid_dn(newest, s1);
            }
            self.tr_next = s1;
            self.tr_t[(s1 & 63) as usize] = t;
        }
    }

    fn tr_at(&self, s: i64) -> f64 {
        let k = s.clamp(self.tr_next - 60, self.tr_next);
        self.tr_t[(k & 63) as usize]
    }

    /// Geometry of output half-line h. The drum servo's phase lag σ shifts
    /// the whole track structure in time: the head reads tape half-line
    /// ht = h − ⌊σ/half⌋ (so the head-switch point and the vertical
    /// interval move through the output frame while σ changes — rolling),
    /// the remainder joins the time-base error.
    fn geom(&self, h: i64, cfg: &Cfg) -> Seg {
        let half = self.half as f64;
        let sig0 = self.tbe.sig[Tbe::ix(h)];
        let mut sig1 = self.tbe.sig[Tbe::ix(h + 1)];
        // a frame skip between the two ends of this half-line happens at
        // the next segment, not inside this one
        let fr = (2 * self.fl) as f64;
        if sig1 - sig0 > 0.5 * fr {
            sig1 -= fr;
        } else if sig0 - sig1 > 0.5 * fr {
            sig1 += fr;
        }
        let sh = (sig0 / half).floor() as i64;
        let ht = h - sh;
        let (fr0, fr1) = ((sig0 - sh as f64 * half) as f32, (sig1 - sh as f64 * half) as f32);
        let (mut seg, p_est, xtau) = self.geom_tape(ht, h, cfg);
        seg.split = (fr0.round().max(0.0) as u32).min(self.half as u32);
        let dsh = -sh * self.half;
        for k in 0..seg.n {
            seg.d[k] += dsh;
        }
        seg.dmain += dsh;
        // time base (output time h) + servo phase remainder + tape crinkle
        let t = &self.tbe;
        seg.tau0 = t.tau0[Tbe::ix(h)] + fr0 + xtau[0];
        seg.tau1 = t.tau1[Tbe::ix(h)] + fr1 + xtau[1];
        seg.lp0 = t.lp[Tbe::ix(h)] + fr0 + xtau[0];
        seg.lp1 = t.lp[Tbe::ix(h + 1)] + fr1 + xtau[1];
        // head chosen against the drum's field head (4-head still/search): its skew
        let s = self.slot_of_h(ht).0;
        let dsk = (cfg.skew_us * 1e-6 * self.fs) as f32 * (seg.head as f32 - (s & 1) as f32);
        seg.tau0 += dsk;
        seg.tau1 += dsk;
        // The read p = r − D0 + d − τ must stay behind the newest recorded
        // sample: D0 leaves TAU_MAX of head-room, which the time-base error,
        // the servo phase (σ < 0 reads up to 60 samples early), crinkle and
        // the 4-head skew together can exceed. Limit the total early
        // displacement to it (the TBE then saturates, like a deck's read
        // timing at the end of its range).
        let dmax = seg.d[..seg.n].iter().copied().max().unwrap_or(0).max(seg.dmain) as f32;
        let tmin = dmax - (TAU_MAX * self.fs) as f32;
        if seg.tau0 < tmin || seg.tau1 < tmin {
            seg.tau0 = seg.tau0.max(tmin);
            seg.tau1 = seg.tau1.max(tmin);
            seg.lp0 = seg.lp0.max(tmin);
            seg.lp1 = seg.lp1.max(tmin);
        }
        // clogged head
        let cl = t.clog[Tbe::ix(h)][(seg.head & 1) as usize].min(1.0);
        if cl > 0.0 {
            for k in 0..seg.n {
                seg.gf[k] *= 1.0 - cl;
                seg.gc[k] *= 1.0 - cl;
            }
        }
        // unrecorded tape: no RF at all
        if cfg.events && self.tape_ev.blank(p_est) {
            seg.gf = [0.0; NTR];
            seg.gc = [0.0; NTR];
        }
        // dropouts on any track read here
        if !self.drops.is_empty() {
            let m = (TAU_MAX * self.fs) + half + 4.0;
            let base = (self.g0 + h * self.half) as f64;
            for k in 0..seg.n {
                let lo = base + seg.d[k] as f64 - m;
                if self.drop_in(lo, lo + half + 2.0 * m) {
                    seg.drop |= 1 << k;
                }
            }
        }
        seg
    }

    /// Track geometry for tape half-line ht (head position, which tracks
    /// are read with which gains). Returns the segment (offsets relative to
    /// ht), the tape position of the main track (for tape events) and the
    /// extra time-base displacement from tape damage (samples).
    fn geom_tape(&self, ht: i64, h: i64, cfg: &Cfg) -> (Seg, f64, [f32; 2]) {
        let h_out = h;
        let h = ht;
        let (s, lam) = self.slot_of_h(h);
        let q = (s & 1) as usize;
        let lines = self.lines;
        let frac = lam as f64 / lines as f64;
        let nn = cfg.search_n.max(2);
        let special = cfg.mode != Mode::Play;
        let fz = self.frozen.unwrap_or(s - 3);
        let ic = cfg.interchange;
        let bow = ((cfg.play.bow - cfg.rec.bow) * ic + cfg.path_res) * (4.0 * frac * (1.0 - frac) - 2.0 / 3.0);
        let tm = if cfg.mode == Mode::Moving { self.tr_at(s) } else { 0.0 };
        let tbase = tm.floor();
        let mut x = match cfg.mode {
            Mode::Play => {
                // ((v0.8.126 critic) a dub's deck — no servo stepped, `events` off — with auto
                // tracking has settled: the static error (the tracking setting, the head height)
                // taken off, as the watched deck's servo takes it; before, it stayed in every copy)
                let stat = if !cfg.events && cfg.auto_track { 0.0 } else { cfg.tracking + (cfg.play.h_off - cfg.rec.h_off) * ic };
                stat + self.tbe.trk[Tbe::ix(h_out)] as f64 + cfg.track_skew * (frac - 0.5) + bow
            }
            // Still: tape stopped, the head path crosses one track pitch per
            // field. (v0.8.120) A 4-head deck centres it on the frozen track
            // (its same-azimuth pair reads that track every field: no bar);
            // a 2-head deck parks the wrong head's azimuth null at
            // `pause_bar` (the bar's height in the field).
            Mode::Pause | Mode::Advance if cfg.heads4 => frac - 0.5 + cfg.tracking,
            Mode::Pause | Mode::Advance => frac - cfg.pause_bar + cfg.tracking,
            // Search xN: the head crosses N-1 track pitches per field.
            // (v0.8.120) It starts on a track of its own azimuth (one track
            // back: the tracks ahead are not recorded yet): the nulls fall
            // inside the picture, N-1 tracks giving (N-1)/2 bars (x3: one,
            // x5: two), not on the field's edges.
            Mode::Search => (nn - 1) as f64 * frac - 1.0 + cfg.tracking,
            // Moving tape at v × speed: v - 1 track pitches per field
            Mode::Moving => {
                // wrong-speed playback keeps the play deck's head-height
                // offset and its capstan / auto-tracking offset (taken modulo
                // 2 tracks: an even-track offset only reads a frame earlier)
                let ply = if cfg.transport_play {
                    let trk = self.tbe.trk[Tbe::ix(h_out)] as f64;
                    (cfg.play.h_off - cfg.rec.h_off) * ic + trk - 2.0 * (0.5 * trk).round()
                } else {
                    0.0
                };
                (tm - tbase) + (cfg.v - 1.0) * frac + cfg.tracking + cfg.track_skew * (frac - 0.5) + bow + ply
            }
        };
        let track_of = |k: i64| -> i64 {
            match cfg.mode {
                // Both neighbours are taken from the previous field (no extra latency).
                Mode::Play => s - k.abs(),
                Mode::Pause | Mode::Advance => fz + k,
                Mode::Search => s - nn + k,
                Mode::Moving => tbase as i64 + k,
            }
        };
        let d_of = |t: i64| floor_div((t - s) * lines, 2) * self.spl;
        // ---- tape condition at the main track's position
        let tc = &cfg.tape;
        let main_t = track_of(x.round() as i64);
        let p_est = (self.g0 + h * self.half + d_of(main_t)) as f64;
        let mut g_all = 1.0f32;
        // extra time-base displacement at the start / end of this half-line
        // (linear in between, so the line stays continuous)
        let mut xt = [0.0f32; 2];
        let frac1 = (lam + 1) as f64 / lines as f64;
        if cfg.events {
            let cond = self.tape_ev.cond(tc, p_est, self.fs) as f32;
            // stretched / crinkled tape: wavy displacement + tracking offset
            for e in self.tape_ev.at(p_est) {
                if let EvKind::Crinkle { amp, cyc, trk, ph } = e.kind {
                    // Irregular: the crumpled tape is a random shape, not a
                    // wave. Two octaves of smooth value noise along the
                    // field (scale set by `cyc`), evolving from field to
                    // field as different parts of the damaged stretch pass
                    // the heads; the envelope itself is lumpy too.
                    use super::mech::vnoise;
                    let u = ((p_est - e.start) / e.len) as f32;
                    let sd = (ph.to_bits() as u64).wrapping_mul(0x9E37_79B9);
                    let tf = (p_est - e.start) / self.fl as f64; // fields into the event
                    let lump = 0.4 + 1.2 * vnoise(sd ^ 0x77, tf / 6.0) as f32;
                    let env = (std::f32::consts::PI * u).sin().powi(2) * lump;
                    for (o, fr) in xt.iter_mut().zip([frac, frac1]) {
                        let fy = fr * cyc as f64;
                        let n1 = 2.0 * vnoise(sd, fy + 0.9 * tf) - 1.0;
                        let n2 = 2.0 * vnoise(sd ^ 0xA5A5, 2.7 * fy - 1.7 * tf) - 1.0;
                        let n3 = 2.0 * vnoise(sd ^ 0x5A5A, 7.3 * fy + 3.1 * tf) - 1.0;
                        *o += amp * env * (n1 + 0.5 * n2 + 0.2 * n3) as f32 / 0.85;
                    }
                    let tw = 2.0 * vnoise(sd ^ 0x1234, tf / 4.0) - 1.0;
                    x += (trk * env) as f64 * (0.5 + tw);
                }
            }
            // creased tape edge: a band with a crumpled, field-varying
            // boundary. (v0.8.120) The heads enter at the tape's lower edge
            // (the control track's: the start of the field, the vertical
            // interval and the top of the picture) and leave at the upper
            // (the sound track's: the bottom of the picture); was swapped.
            if tc.crease > 0.0 {
                let c = tc.crease as f32 * (0.4 + 1.2 * cond);
                let fld = super::mech::h01(self.tape_ev.seed ^ (s as u64).wrapping_mul(0x51ED));
                let width = (6.0 + 34.0 * c) * (0.75 + 0.5 * fld as f32);
                let pos = if tc.crease_top { (lines - 1 - lam) as f32 } else { lam as f32 };
                if pos < width {
                    let depth = ((width - pos) / 6.0f32).min(1.0);
                    let hl = super::mech::h01(self.tape_ev.seed ^ (h as u64).wrapping_mul(0x2545_F491));
                    // the head barely touches the crumpled tape: deep RF loss
                    // (v0.8.120: 34-54 dB at full crease, ~20-30 at 0.3; was
                    // 12-38 at full: it stayed above the FM threshold)
                    let att_db = depth * c.min(1.2).sqrt() * (34.0 + 20.0 * hl as f32);
                    g_all *= 10f32.powf(-att_db / 20.0);
                    let hl1 = super::mech::h01(self.tape_ev.seed ^ ((h + 1) as u64).wrapping_mul(0x2545_F491));
                    let k = depth * c * 0.4e-6 * self.fs as f32;
                    xt[0] += k * (hl as f32 - 0.5);
                    xt[1] += k * (hl1 as f32 - 0.5);
                    x += (depth * c * 0.4 * (hl as f32 - 0.5)) as f64;
                }
            }
        }
        let mut seg = Seg { first: lam == 0, head: (s & 1) as u8, ..Default::default() };
        let mut tracks: [(i64, f32, f32); NTR] = [(0, 0.0, 0.0); NTR];
        let mut nt = 0usize;
        let mut push = |d: i64, gf: f32, gc: f32| {
            for t in tracks.iter_mut().take(nt) {
                if t.0 == d {
                    t.1 += gf;
                    t.2 += gc;
                    return;
                }
            }
            if nt < 3 {
                tracks[nt] = (d, gf, gc);
                nt += 1;
            }
        };
        let in_vbi = special && lam < self.vbi_len[q] - 2;
        if in_vbi {
            // Still/search: the vertical interval comes from a track of the
            // right field parity (the deck's quasi-V-sync), so the TV keeps interlace.
            let mut t = track_of(x.round() as i64);
            if (t - s).rem_euclid(2) == 1 {
                t += if t < s { 1 } else { -1 };
            }
            push(d_of(t), 1.0, 1.0);
        } else {
            // head width relative to the recorded track pitch (a deck at
            // another speed has other head widths)
            let w = self.spec.head_frac * self.spec.pitch_um / self.rec.pitch_um;
            let wt = self.rec.track_frac;
            let fmid = 0.5 * (self.az_f.0 + self.az_f.1);
            let fcu = self.cu_step * self.fs;
            let k0 = (x - 0.5 * w - 0.5 * wt).floor() as i64;
            let k1 = (x + 0.5 * w + 0.5 * wt).ceil() as i64;
            let mut ovs: [(i64, f64); 6] = [(0, 0.0); 6];
            let mut no = 0;
            for k in k0..=k1 {
                let ov = (x + 0.5 * w).min(k as f64 + 0.5 * wt) - (x - 0.5 * w).max(k as f64 - 0.5 * wt);
                if ov > 1e-3 && no < 6 {
                    ovs[no] = (k, ov);
                    no += 1;
                }
            }
            // Which azimuth is reading: the drum's head for this field, or, on a
            // 4-head (double-azimuth) deck in still/search, the head matching
            // the track with the largest overlap.
            let trec_of = |k: i64| floor_div(h + d_of(track_of(k)) / self.half - self.hsw0, lines);
            let mut head_par = s & 1;
            if cfg.heads4 && matches!(cfg.mode, Mode::Pause | Mode::Advance) {
                // (v0.8.120) a still: the pair matching the frozen track
                // reads it all field (no changeover, no colour band)
                head_par = trec_of(0) & 1;
            } else if cfg.heads4 && special && no > 0 {
                let kb = ovs[..no].iter().fold(ovs[0], |m, &o| if o.1 > m.1 { o } else { m }).0;
                head_par = trec_of(kb) & 1;
            }
            seg.head = head_par as u8;
            let az = self.az_err;
            for &(k, ov) in &ovs[..no] {
                let g = (ov / wt) as f32;
                let d = d_of(track_of(k));
                if (trec_of(k) & 1) == head_par {
                    push(d, g * az, g);
                } else {
                    let w_um = ov * self.rec.pitch_um;
                    push(d, g * self.az_loss(w_um, fmid), g * self.az_loss(w_um, fcu));
                }
            }
        }
        // main track = strongest FM contribution
        let mut best = 0;
        for k in 0..nt {
            seg.d[k] = tracks[k].0;
            seg.gf[k] = tracks[k].1 * g_all;
            seg.gc[k] = tracks[k].2 * g_all;
            if tracks[k].1 > tracks[best].1 {
                best = k;
            }
        }
        seg.n = nt;
        seg.dmain = if nt > 0 { tracks[best].0 } else { 0 };
        seg.rot = self.rot_of_h(h + seg.dmain / self.half);
        seg.rot_prev = self.rot_of_h(h - 1 + seg.dmain / self.half);
        // edit points: the old recording under the new one (no flying erase)
        if cfg.events && nt > 0 && nt < NTR {
            for e in self.tape_ev.at(p_est) {
                if let EvKind::Edit(kind) = e.kind {
                    let u = (p_est - e.start) / self.fs;
                    let (a0, tau) = match kind {
                        2 => (0.55, 1.2),
                        1 => (0.35, 0.03),
                        _ => (0.0, 1.0),
                    };
                    let g = (a0 * (-u / tau).exp()) as f32;
                    if g > 0.01 {
                        // the old programme: other content at another phase
                        let dold = seg.dmain - 2 * self.fl + 37 * self.spl + 113;
                        seg.d[seg.n] = dold;
                        seg.gf[seg.n] = g;
                        seg.gc[seg.n] = g;
                        seg.n += 1;
                    }
                    if kind == 3 && u < (self.fl as f64 / self.fs) {
                        // insert edit: one field of switching disturbance
                        seg.first = lam < 2;
                    }
                    break;
                }
            }
        }
        // incomplete erase: the old recording under the new one, at the main
        // track. The new FM carrier overwrites most of the old FM (short
        // wavelengths sit near the surface); the old colour-under (long
        // wavelength, deep in the oxide) survives much better.
        if cfg.erase_left > 0.0 && self.old.is_some() && seg.n > 0 && seg.n < NTR {
            let mut best = 0;
            for k in 0..seg.n {
                if seg.gf[k] > seg.gf[best] {
                    best = k;
                }
            }
            let g = cfg.erase_left as f32;
            let k = seg.n;
            seg.d[k] = seg.dmain;
            seg.gf[k] = 0.3 * g * seg.gf[best];
            seg.gc[k] = 0.9 * g * seg.gc[best];
            seg.old |= 1 << k;
            seg.n += 1;
        }
        (seg, p_est, xt)
    }

    // =====================================================================
    // PLAYBACK
    // =====================================================================
    /// Per-frame playback adjustments: azimuth-error loss (interchange) and
    /// the RF response of worn heads / aged tape (short wavelengths lost:
    /// the upper edge of the head/tape response drops → softer picture,
    /// more FM noise near white). The RF band-pass is rebuilt only when the
    /// quantised edge changes (the filter keeps its history).
    fn update_playback_eq(&mut self, cfg: &Cfg) {
        // (v0.8.117) the chroma path's delay error: the chroma's alignment delay lengthened by
        // it (chroma late; the luma, and with it the output timing, untouched)
        // (v0.8.120) to a fraction of a sample: the luma also leaves the FM
        // discriminator half an RF sample later than its filters say, and
        // whole samples made 100 ns come out as 70 (and the chroma ~50 ns
        // early at 0). Whole samples in `cdel`, the rest by a cubic
        // Lagrange interpolator (the ACC after it restores its small loss).
        let yc = cfg.yc_delay_ns.max(0.0) * 1e-9 * self.fs;
        // (the luma's filter delay exactly: `ly` is whole samples, half a
        // sample short when oversampled)
        let ly = (self.zf.delay() + self.ylp.delay()) as f64 / self.os as f64;
        let tot = ly - self.lc as f64 + 0.5 / self.os as f64 + yc;
        let (cd, cfr) = if self.ly >= self.lc && tot >= 1.0 {
            let d = tot.floor();
            let x = 1.0 + (tot - d);
            let h = |k: f64| -> f32 { (0..4).filter(|&j| j as f64 != k).map(|j| (x - j as f64) / (k - j as f64)).product::<f64>() as f32 };
            (d as usize - 1, Some([h(0.0), h(1.0), h(2.0), h(3.0)]))
        } else {
            (self.ly.max(self.lc) - self.lc + yc.round() as usize, None)
        };
        if self.cdel.delay() != cd {
            self.cdel = Delay::new(cd);
        }
        self.cfr = cfr;
        let err = (cfg.play.az_err_deg - cfg.rec.az_err_deg).abs() * cfg.interchange;
        self.az_err = if err > 1e-4 {
            // a full-width track read with an azimuth error of `err` degrees
            let fmid = 0.5 * (self.az_f.0 + self.az_f.1);
            let w = self.rec.pitch_um * self.rec.track_frac;
            let xx = PI * w * 1e-6 * (err * PI / 180.0).tan() * fmid / self.spec.v_write;
            if xx < 1e-6 { 1.0 } else { (xx.sin() / xx).abs().max(0.05) as f32 }
        } else {
            1.0
        };
        let fac = super::rf_fac(cfg.tape.age, cfg.head_wear) as f32;
        let fac = (fac * 50.0).round() / 50.0;
        if fac != self.rf_fac {
            self.rf_fac = fac;
            let (lo, hi) = (self.spec.rf_lo, self.spec.rf_hi * fac as f64);
            let mag = move |f: f64| {
                let h = 1.0 / (1.0 + (lo / f.max(1.0)).powi(12)).sqrt();
                let l = 1.0 / (1.0 + (f / hi).powi(8)).sqrt();
                h * l
            };
            let fsr = self.fs * self.os as f64;
            let t_z = ntaps(2.4e-6, fsr, self.os);
            let (zre, zim) = analytic_taps(mag, fsr, t_z);
            let mut zf = CFir::new(zre, zim).with_chunk(CHUNK);
            zf.take_history(&self.zf);
            self.zf = zf;
        }
    }

    /// `yc`: (v0.8.121) also the luma and chroma apart (S-Video out), as they are summed into `x`.
    fn playback(&mut self, x: &mut [f32], yc: Option<(&mut [f32], &mut [f32])>, r0: i64, cfg: &Cfg) {
        let n = x.len();
        let os = self.os;
        let lout = self.ly.max(self.lc) as i64;
        let (d0, g0, half) = (self.d0, self.g0, self.half);
        let h_lo = floor_div(r0 - lout - 8 - d0 - g0, half) - 1;
        let h_hi = floor_div(r0 + n as i64 - d0 - g0, half) + 1;
        // (transport first: the servos of wrong-speed playback read its position)
        self.transport_ensure(self.slot_of_h(h_hi + 2).0 + 1, cfg);
        self.tbe_ensure(h_lo, h_hi + 1, cfg);
        self.update_playback_eq(cfg);
        let mut pm = ntsc_base::prof::start();
        let mut segs = std::mem::take(&mut self.segs);
        segs.clear();
        for h in h_lo..=h_hi {
            segs.push(self.geom(h, cfg));
        }

        // a change of reading head inside a field is a head switch too
        for k in 1..segs.len() {
            if segs[k].head != segs[k - 1].head {
                segs[k].first = true;
            }
        }

        pm.lap(1, "servo/geom");
        // ---- 1. read the tape: RF (FM tracks + colour-under) and colour-under
        self.rf.resize(n * os, 0.0);
        self.env.resize(n, 0.0);
        let glitch = (0.6e-6 * self.fs) as i64;
        let drop_maxlen = self.drop_max;
        let mut rf = std::mem::take(&mut self.rf);
        let mut cuo = std::mem::take(&mut self.a);
        // ---- 2. (fused into the read, per chunk) head-amplifier / tape
        // noise: worn heads and old / shedding tape give less output (lower C/N)
        let tc = &cfg.tape;
        // (v0.8.117: 8 / 6 / 3 dB → 12 / 8 / 5 dB per unit: half-worn heads or a half-aged or
        // half-worn tape look worn, not near new)
        let cn = self.spec.cn_db - RF_NR_DB - cfg.noise_db - cfg.play.noise_db - 12.0 * cfg.head_wear - 8.0 * tc.age - 5.0 * tc.wear;
        let sig = (0.5 * 10f64.powf(-cn / 10.0)).sqrt() as f32;
        let o1 = self.rng.next_u64() as usize;
        let o2 = self.rng.next_u64() as usize;
        let s1 = sig * (os as f32).sqrt();
        // the RF noise's tilt (`noise_tilt_into`), its level kept at the FM carrier's mid frequency
        let wc = 2.0 * PI * 0.5 * (self.spec.f_tip + self.spec.f_white) / (self.fs * os as f64);
        let tilt_g = (1.0 / (1.0 + RF_TILT * RF_TILT - 2.0 * RF_TILT * wc.cos()).sqrt()) as f32;
        {
            let me = &*self;
            let segs = &segs;
            let mask = me.mask;
            let (phf_new, cut_new) = (&me.phf, &me.cut);
            let old_tape = me.old.as_ref().map(|o| (&o.phf, &o.cut));
            let osf = os as f64;
            rf.par_chunks_mut(CHUNK * os).zip(cuo.par_chunks_mut(CHUNK)).enumerate().for_each(|(ci, (rfc, cuc))| {
                rfc.fill(0.0);
                cuc.fill(0.0);
                // scratch: one track's contribution (os > 1), per-sample tape
                // fraction and contiguous runs of the index-slip path, kept
                // per thread (every use clears / overwrites what it reads;
                // nothing below re-enters rayon while it is borrowed)
                READ.with(|sc| {
                    let sc = &mut *sc.borrow_mut();
                    let ReadScratch { tmp, ffr, runs, dr, gfv, gcv } = sc;
                    let ib = (ci * CHUNK) as i64;
                    let mut i = 0usize;
                    while i < cuc.len() {
                        let r = r0 + ib + i as i64;
                        let h = floor_div(r - d0 - g0, half);
                        let sg = &segs[(h - h_lo) as usize];
                        let rs = d0 + g0 + h * half;
                        let end = ((rs + half - r0 - ib) as usize).min(cuc.len());
                        let len = end - i;
                        // tape position advances by (1 - dtau/dr) per output sample
                        let dt = (sg.tau1 - sg.tau0) as f64 / half as f64;
                        let step = 1.0 - dt;
                        let pin = (r - rs) as f64;
                        for k in 0..sg.n {
                            let (gf, gc) = (sg.gf[k], sg.gc[k]);
                            let (phf, cut) = match old_tape {
                                Some(t) if sg.old & (1 << k) != 0 => t,
                                _ => (phf_new, cut_new),
                            };
                            let dropk = sg.drop & (1 << k) != 0;
                            for q in 0..os {
                                let fq = q as f64 / osf;
                                // fractional tape position of the first sample of this run
                                let p0 = (r - d0 + sg.d[k]) as f64 + fq - (sg.tau0 as f64 + dt * (pin + fq));
                                let mut ip = ffloor(p0);
                                let mut f = p0 - ip;
                                let mut ix = ip as i64;
                                let df = step - 1.0;
                                let out = &mut rfc[i * os..end * os];
                                let i0 = (ix & mask) as usize;
                                let f_end = f + df * (len as f64 - 1.0);
                                if !dropk && i0 + len + 1 < phf.len() && (0.0..1.0).contains(&f_end) {
                                    // fast path: contiguous tape, no index slip, no dropout (all f32, vectorises)
                                    let fa = &phf[i0..i0 + len + 1];
                                    let (f0, d1) = (f as f32, df as f32);
                                    if os == 1 {
                                        fm_read_run(out, fa, f0, d1, gf);
                                    } else {
                                        // contiguous kernel, then the strided add
                                        // (out += g·cos either way: same rounding)
                                        tmp.resize(len, 0.0);
                                        fm_read_run_set(tmp, fa, f0, d1, gf);
                                        for (o, &t) in out.chunks_exact_mut(os).zip(tmp.iter()) {
                                            o[q] += t;
                                        }
                                    }
                                    if q == 0 {
                                        let ca = &cut[i0..i0 + len + 1];
                                        let cc = &mut cuc[i..end];
                                        for j in 0..len {
                                            let ff = f0 + d1 * j as f32;
                                            cc[j] += gc * (ca[j] + ff * (ca[j + 1] - ca[j]));
                                        }
                                    }
                                    continue;
                                }
                                {
                                    // index slip inside the run (or a dropout): the
                                    // tape fraction f steps in f64 and re-normalises
                                    // where it leaves [0, 1); record it per sample
                                    // (and the dropout envelope as per-sample
                                    // gains) and split the run where the tape
                                    // index jumps
                                    ffr.clear();
                                    runs.clear();
                                    runs.push((0, ix));
                                    if dropk {
                                        // positions advance by step (> 0) per sample
                                        let pmax = ix as f64 + f + step.max(1.0) * (len as f64 + 2.0) + 4.0;
                                        me.drop_run(ix as f64 + f, pmax, drop_maxlen, dr);
                                        gfv.clear();
                                        gcv.clear();
                                    }
                                    for j in 0..len {
                                        if dropk {
                                            let env = me.drop_env_run(ix as f64 + f, dr);
                                            gfv.push(gf * env);
                                            gcv.push(gc * env);
                                        }
                                        ffr.push(f as f32);
                                        ix += 1;
                                        f += df;
                                        if !(0.0..1.0).contains(&f) {
                                            ip = ffloor(f);
                                            ix += ip as i64;
                                            f -= ip;
                                            if j + 1 < len {
                                                runs.push((j + 1, ix));
                                            }
                                        }
                                    }
                                    for r in 0..runs.len() {
                                        let (ja, sx) = runs[r];
                                        let jb = if r + 1 < runs.len() { runs[r + 1].0 } else { len };
                                        let rl = jb - ja;
                                        let s0 = (sx & mask) as usize;
                                        let ffs = &ffr[ja..jb];
                                        if s0 + rl + 1 <= phf.len() {
                                            let fa = &phf[s0..s0 + rl + 1];
                                            if os == 1 {
                                                if dropk {
                                                    fm_read_ffg(&mut out[ja..jb], fa, ffs, &gfv[ja..jb]);
                                                } else {
                                                    fm_read_ff(&mut out[ja..jb], fa, ffs, gf);
                                                }
                                            } else {
                                                tmp.resize(rl, 0.0);
                                                if dropk {
                                                    fm_read_ffg_set(tmp, fa, ffs, &gfv[ja..jb]);
                                                } else {
                                                    fm_read_ff_set(tmp, fa, ffs, gf);
                                                }
                                                for (o, &t) in out[ja * os..jb * os].chunks_exact_mut(os).zip(tmp.iter()) {
                                                    o[q] += t;
                                                }
                                            }
                                            if q == 0 {
                                                let ca = &cut[s0..s0 + rl + 1];
                                                let cc = &mut cuc[i + ja..i + jb];
                                                if dropk {
                                                    let gs = &gcv[ja..jb];
                                                    for j in 0..rl {
                                                        cc[j] += gs[j] * (ca[j] + ffs[j] * (ca[j + 1] - ca[j]));
                                                    }
                                                } else {
                                                    for j in 0..rl {
                                                        cc[j] += gc * (ca[j] + ffs[j] * (ca[j + 1] - ca[j]));
                                                    }
                                                }
                                            }
                                        } else {
                                            // ring wrap: per sample
                                            for j in 0..rl {
                                                let x = sx + j as i64;
                                                let ii = (x & mask) as usize;
                                                let i1 = ((x + 1) & mask) as usize;
                                                let d = phf[i1] - phf[ii];
                                                let d = if d < 0.0 { d + 1.0 } else { d };
                                                let (g1, g2) = if dropk { (gfv[ja + j], gcv[ja + j]) } else { (gf, gc) };
                                                out[(ja + j) * os + q] += g1 * cos2pi(phf[ii] + ffs[j] * d);
                                                if q == 0 {
                                                    let (c0, c1) = (cut[ii], cut[i1]);
                                                    cuc[i + ja + j] += g2 * (c0 + ffs[j] * (c1 - c0));
                                                }
                                            }
                                        }
                                    }
                                    continue;
                                }
                            }
                        }
                        // head-switch transient: RF collapses briefly while the heads hand over
                        if sg.first && pin < glitch as f64 {
                            let m = ((glitch as f64 - pin) as usize).min(len);
                            rfc[i * os..(i + m) * os].iter_mut().for_each(|v| *v *= 0.15);
                            cuc[i..i + m].iter_mut().for_each(|v| *v *= 0.15);
                        }
                        // colour-under also reaches the FM playback chain (removed there by its HPF)
                        let (rr, cc) = (&mut rfc[i * os..end * os], &cuc[i..end]);
                        if os == 1 {
                            rr.iter_mut().zip(cc).for_each(|(r, c)| *r += *c);
                        } else {
                            rr.chunks_exact_mut(2).zip(cc).for_each(|(r, c)| {
                                r[0] += *c;
                                r[1] += *c;
                            });
                        }
                        i = end;
                    }
                });
                noise_tilt_into(rfc, &me.noise, o1.wrapping_add(ci * CHUNK * os), s1 * tilt_g, RF_TILT as f32);
                noise_into(cuc, &me.noise, o2.wrapping_add(ci * CHUNK), sig * CU_NOISE);
            });
        }
        self.rf = rf;
        self.a = cuo;

        pm.lap(2, "tape read+noise");
        // The luma path (3–5) and the chroma path (6) are independent from
        // here on: run them concurrently (their parallel chunks share the
        // thread pool, which keeps every core busy).
        let osc = self.osc();
        let (fs, spec_f_white, spec_f_tip, v_white, v_sync) = (self.fs, self.spec.f_white, self.spec.f_tip, self.v_white, self.v_sync);
        let fm_zero = self.fm_zero;
        let (spl_u, doc_on, comb_on) = (self.spl as usize, cfg.doc, cfg.comb);
        // (v0.8.117) the sharpness knob's centre is the deck's own enhancement (`sharp0`): the
        // knob's halves map 0..1 onto sharp0..1 and 0..−1 onto sharp0..−1
        let sharp = {
            let (k, s0) = (cfg.sharp.clamp(-1.0, 1.0), cfg.play.sharp0);
            (if k >= 0.0 { s0 + k * (1.0 - s0) } else { s0 + k * (1.0 + s0) }) as f32
        };
        let (nr, nr_thr) = (cfg.nr.clamp(0.0, 1.0) as f32, cfg.nr_thr.max(0.0) as f32);
        let nc_on = cfg.nc;
        let (cu_step, k_cu, s4_amp, cu_level) = (self.cu_step, self.k_cu, self.s4_amp, self.rec.cu_level);
        let mut ec = std::mem::take(&mut self.e);
        ec.resize(n, 0.0);
        let segs_r = &segs;
        rayon::join(
            || {
                let mut pm = ntsc_base::prof::start();
                // ---- 3. analytic RF band-pass, limiter + discriminator, fused
                // per chunk (CHUNK base-rate samples; the analytic RF z is
                // never stored whole):
                // 1: z * conj(z_prev) = c + j s  ->  t = tan(dphi/2) = s / (|z||z_prev| + c)
                // 2: instantaneous frequency -> video volts (into `tt`)
                // 3: RF envelope (min over the oversampled points) for dropout detection
                {
                    let fsr = fs * os as f64;
                    let span = v_white - v_sync;
                    let kv = (fsr / (2.0 * PI) / (spec_f_white - spec_f_tip)) as f32 * span;
                    // ((v0.8.124) the carrier that comes out at the sync level: the deck's own
                    // sync tip — or, a tape played at another speed, the tape's: the playback
                    // luma's sync-tip clamp before the 1 H delay line restores it, the gain stays
                    // the deviation's)
                    let v0 = v_sync - (fm_zero / (spec_f_white - spec_f_tip)) as f32 * span;
                    let (vlo, vhi) = (v_sync - 0.6 * span, v_white + 0.8 * span);
                    self.tt.resize(n * os, 0.0);
                    let zp = self.zprev;
                    self.zprev = self.zf.run_chunks(&self.rf, CHUNK * os, zp, &mut self.tt, &mut self.env, CHUNK, |_, zr, zi, vc, ec| {
                        let l = vc.len();
                        DISC.with(|t| {
                            let mut t = t.borrow_mut();
                            t.resize(l, 0.0);
                            disc_half_tan(&zr[1..], &zi[1..], &zr[..l], &zi[..l], &mut t);
                            disc_to_video(&t, vc, v0, kv, vlo, vhi);
                        });
                        let (r, i) = (&zr[1..], &zi[1..]);
                        if os == 1 {
                            for ((e, &a), &b) in ec.iter_mut().zip(r).zip(i) {
                                *e = a * a + b * b;
                            }
                        } else {
                            for (k, e) in ec.iter_mut().enumerate() {
                                let m0 = r[2 * k] * r[2 * k] + i[2 * k] * i[2 * k];
                                let m1 = r[2 * k + 1] * r[2 * k + 1] + i[2 * k + 1] * i[2 * k + 1];
                                *e = m0.min(m1);
                            }
                        }
                    });
                }
                pm.lap(4, "RF bandpass + discriminator");
                // ---- 4. luma low-pass (decimating when oversampled) + de-emphasis
                self.ylp.run(&self.tt, &mut self.b);
                pm.lap(14, "luma lpf");
                self.de.run(&self.b, &mut self.c); // c: playback luma (delay ly from read)
                pm.lap(6, "deemph");

                // ---- 5. dropout compensation (v0.8.117): the detector's dropouts (see DOC_ON)
                // replace the luma they spoil by the line above (the 1H delay line)
                {
                    // Flag stream ext = [flag_hist | dropout flags] (length hlen + n),
                    // kept as the sorted list of its flagged positions (sparse).
                    // Luma sample i depends on discriminator samples [i - 2 dl -
                    // tail, i] (dl = luma LPF delay, tail = de-emphasis decay), i.e.
                    // on ext[i + 1 ..= i + hlen]: it is replaced when that window
                    // holds a flag.
                    let hlen = self.flag_hist.len();
                    let (on, off) = (DOC_ON * DOC_ON, DOC_OFF * DOC_OFF);
                    let hold = (DOC_HOLD * fs) as u32;
                    let delay = ((DOC_DELAY * fs) as u32).max(1);
                    // the detector, sequential (its state), skipping chunks with nothing
                    // under `off` while no dropout runs (flags are rare)
                    let mut df = std::mem::take(&mut self.doc_dense);
                    df.clear();
                    df.resize(n, 0);
                    let quiet: Vec<bool> = self.env.par_chunks(CHUNK).map(|c| c.iter().all(|&e| e >= off)).collect();
                    let (mut ev, mut hl, mut below) = (self.doc_ev, self.doc_hold, self.doc_below);
                    for ((ec, fc), &q) in self.env.chunks(CHUNK).zip(df.chunks_mut(CHUNK)).zip(&quiet) {
                        if q && !ev && hl == 0 {
                            below = 0;
                            continue;
                        }
                        for (&e, f) in ec.iter().zip(fc.iter_mut()) {
                            below = if e < on { below + 1 } else { 0 };
                            if ev {
                                if e >= off {
                                    ev = false;
                                    hl = hold;
                                }
                            } else if below >= delay {
                                ev = true;
                            }
                            if ev {
                                *f = 1;
                            } else if hl > 0 {
                                *f = 1;
                                hl -= 1;
                            }
                        }
                    }
                    (self.doc_ev, self.doc_hold, self.doc_below) = (ev, hl, below);
                    let mut fl = std::mem::take(&mut self.doc_flags);
                    fl.clear();
                    fl.extend(self.flag_hist.iter().enumerate().filter(|(_, &f)| f != 0).map(|(k, _)| k as u32));
                    fl.extend(df.iter().enumerate().filter(|(_, &f)| f != 0).map(|(k, _)| (hlen + k) as u32));
                    if !fl.is_empty() && doc_on {
                        let spl = spl_u;
                        let give_up = (DOC_GIVE_UP * spl as f32) as usize;
                        let y = &mut self.c;
                        // the 1H delay line recirculates a position at most DOC_MAX lines
                        let rep = &mut self.doc_rep;
                        // is luma sample i spoilt (a flag in ext[i + 1 ..= i + hlen])?
                        // `q`: the first flag >= i + 1 (moves forward only)
                        let hit = |i: usize, q: &mut usize| -> bool {
                            while *q < fl.len() && (fl[*q] as usize) < i + 1 {
                                *q += 1;
                            }
                            *q < fl.len() && fl[*q] as usize <= i + hlen
                        };
                        let mut p = 0usize;
                        let mut ls = 0usize;
                        while ls < n {
                            let le = (ls + spl).min(n);
                            while p < fl.len() && (fl[p] as usize) < ls + 1 {
                                p += 1;
                            }
                            if p == fl.len() || fl[p] as usize > le - 1 + hlen {
                                // no flag reaches this line: nothing replaced
                                rep[..le - ls].fill(0);
                            } else {
                                let mut q = p;
                                let spoilt = (ls..le).filter(|&i| hit(i, &mut q)).count();
                                if spoilt > give_up {
                                    // mostly lost: left as it is (the noise shows)
                                    rep[..le - ls].fill(0);
                                } else {
                                    let mut q = p;
                                    for i in ls..le {
                                        let j = i - ls;
                                        if hit(i, &mut q) && rep[j] < DOC_MAX {
                                            y[i] = DOC_LOSS * if i >= spl { y[i - spl] } else { self.doc_hist[i] };
                                            rep[j] += 1;
                                        } else {
                                            rep[j] = 0;
                                        }
                                    }
                                }
                            }
                            ls = le;
                        }
                    }
                    // new history: ext[n .. n + hlen]
                    if n >= hlen {
                        self.flag_hist.copy_from_slice(&df[n - hlen..]);
                    } else {
                        self.flag_hist.rotate_left(n);
                        self.flag_hist[hlen - n..].copy_from_slice(&df[..n]);
                    }
                    // (v0.8.131) the RF dropout pulse: luma sample i is spoilt when a flag lies in
                    // ext[i + 1 ..= i + hlen] (as `hit` above), i.e. flag f marks [f − hlen, f)
                    if self.want_do {
                        let dp = &mut self.do_out;
                        dp.clear();
                        dp.resize(n, 0.0);
                        let mut done_to = 0usize;
                        for &f in &fl {
                            let (lo, hi) = ((f as usize).saturating_sub(hlen).max(done_to), (f as usize).min(n));
                            if hi > lo {
                                dp[lo..hi].fill(1.0);
                                done_to = hi;
                            }
                        }
                    }
                    self.doc_dense = df;
                    self.doc_flags = fl;
                    if n >= spl_u {
                        self.doc_hist.copy_from_slice(&self.c[n - spl_u..]);
                    }
                }
                pm.lap(7, "DOC");
                // ---- 5b. playback picture controls: sharpness (a peaking band
                // added / taken away: halos and ringing after edges when
                // sharp, a soft picture below 0) and HQ-style recursive noise
                // reduction (each sample pulled towards the previous frame's
                // output by at most the threshold: noise is averaged away,
                // moving edges leave faint trails)
                if sharp != 0.0 {
                    // (v0.8.117) the peaking band as a causal FIR (`pk_taps`), in parallel
                    // chunks: y = x + k · Σ h[j] x[i − j], the products summed tap by tap over
                    // the chunk (vectorised). Into `b` (free after the de-emphasis), then
                    // swapped into `c`.
                    let k = 1.5 * sharp;
                    let h = &self.pk_taps;
                    let nh = h.len();
                    let hist = &self.pk_hist;
                    let src = &self.c[..n];
                    self.b.resize(n, 0.0);
                    self.b[..n].par_chunks_mut(CHUNK).enumerate().for_each(|(ci, o)| {
                        let a = ci * CHUNK;
                        let len = o.len();
                        PEAK.with(|t| {
                            let mut t = t.borrow_mut();
                            let (xs, acc) = &mut *t;
                            // the chunk's input with the nh − 1 samples before it
                            xs.clear();
                            if a + 1 >= nh {
                                xs.extend_from_slice(&src[a + 1 - nh..a + len]);
                            } else {
                                xs.extend_from_slice(&hist[a..]);
                                xs.extend_from_slice(&src[..a + len]);
                            }
                            acc.clear();
                            acc.resize(len, 0.0);
                            for (jj, &hj) in h.iter().enumerate() {
                                let x = &xs[nh - 1 - jj..nh - 1 - jj + len];
                                for (s, &v) in acc.iter_mut().zip(x) {
                                    *s += hj * v;
                                }
                            }
                            for ((ov, &v), &s) in o.iter_mut().zip(&xs[nh - 1..]).zip(acc.iter()) {
                                *ov = v + k * s;
                            }
                        });
                    });
                    // the history for the next block: the last nh − 1 inputs
                    if n >= nh - 1 {
                        self.pk_hist.copy_from_slice(&src[n - (nh - 1)..]);
                    } else {
                        self.pk_hist.rotate_left(n);
                        let l = self.pk_hist.len();
                        self.pk_hist[l - n..].copy_from_slice(src);
                    }
                    std::mem::swap(&mut self.b, &mut self.c);
                } else {
                    // (the history follows the input while off: no step when it is turned on)
                    let nh1 = self.pk_hist.len();
                    if n >= nh1 {
                        self.pk_hist.copy_from_slice(&self.c[n - nh1..n]);
                    } else {
                        self.pk_hist.rotate_left(n);
                        self.pk_hist[nh1 - n..].copy_from_slice(&self.c[..n]);
                    }
                }
                // (v0.8.121) noise reduction as the decks did it, in analog circuits: no frame
                // store (that came with digital decks), a 1 H delay line at most (DECISIONS 330).
                // The noise canceller (every VHS deck): the luma's high band (above ~1 MHz, an RC
                // network's) through a limiter and off the luma — noise, smaller than the limiter,
                // goes; detail, larger, loses only the limiter's few millivolts.
                // ((v0.8.122) the format's corner and limiter, `FormatSpec::nc_fc` / `nc_limit`;
                // the RC network's two poles as two exact first-order sections, in parallel)
                if nc_on {
                    self.nc_t.resize(n, 0.0);
                    self.nc_u.resize(n, 0.0);
                    self.nc_lp.0.run(&self.c[..n], &mut self.nc_t[..n]);
                    self.nc_lp.1.run(&self.nc_t[..n], &mut self.nc_u[..n]);
                    let lim = self.nc_limit;
                    self.c[..n].par_chunks_mut(CHUNK).zip(self.nc_u[..n].par_chunks(CHUNK)).for_each(|(y, l)| {
                        for (y, &l) in y.iter_mut().zip(l) {
                            let hf = *y - l;
                            *y -= hf.clamp(-lim, lim);
                        }
                    });
                }
                // HQ's line-correlation NR, the recursive kind: each line against the NR's own
                // output a line before (the 1 H delay line in its feedback, same field): what
                // differs by less than the limiter (noise: no correlation from line to line) is
                // pulled toward it by K (0.6 at 1: noise power to (1 − K)/(1 + K), −6 dB); vertical
                // detail, which differs by more, keeps all but K × the limiter. (v0.8.122) Only
                // the difference's high band (above `YNR_HP`): the low band — a level change
                // from line to line — goes through as it is
                if nr > 0.0 {
                    let spl = spl_u;
                    if self.ynr_hist.len() != spl {
                        self.ynr_hist = vec![f32::NAN; spl];
                    }
                    let k = YNR_K * nr;
                    let hist = &mut self.ynr_hist;
                    let lp = &mut self.ynr_lp;
                    let y = &mut self.c[..n];
                    for i in 0..n {
                        let p = if i >= spl { y[i - spl] } else { hist[i] };
                        if p.is_finite() {
                            let d = y[i] - p;
                            let dh = d - lp.tick(d);
                            y[i] -= k * dh.clamp(-nr_thr, nr_thr);
                        }
                    }
                    if n >= spl {
                        hist.copy_from_slice(&y[n - spl..]);
                    } else {
                        hist.rotate_left(n);
                        hist[spl - n..].copy_from_slice(y);
                    }
                } else {
                    self.ynr_hist.clear();
                }
                pm.lap(25, "picture controls");
            },
            || {
                let mut pm = ntsc_base::prof::start();
                // ---- 6. colour-under -> fsc up-conversion (AFC/APC-tracked oscillator)
                if let Some(z4) = self.s4_play.as_mut() {
                    self.clp.run(&self.a, &mut ec); // ec: colour-under, delay dcl
                    pm.lap(8, "cu lpf");
                    let cb = &mut ec;
                    // SECAM ÷4 deck: multiply the colour-under frequency by 4: the
                    // analytic colour-under's unit phasor to the 4th power (no
                    // phase tracking needed: SECAM chroma is FM)
                    self.rzr.resize(n, 0.0);
                    self.rzi.resize(n, 0.0);
                    z4.run(cb, &mut self.rzr, &mut self.rzi);
                    let (zr, zi) = (&self.rzr, &self.rzi);
                    let amp = s4_amp;
                    let a_ref = 0.3 * cu_level;
                    cb.par_chunks_mut(CHUNK).enumerate().for_each(|(ci, o)| {
                        let jb = ci * CHUNK;
                        for (k, v) in o.iter_mut().enumerate() {
                            let (a, b) = (zr[jb + k], zi[jb + k]);
                            let m2 = a * a + b * b;
                            let m = m2.sqrt();
                            if m < 1e-9 {
                                *v = 0.0;
                                continue;
                            }
                            // (a + jb)^4 / m^4 real part = (a² − b²)² − 4a²b² over m⁴
                            let (a2, b2) = (a * a, b * b);
                            let re = ((a2 - b2) * (a2 - b2) - 4.0 * a2 * b2) / (m2 * m2);
                            *v = amp * (m / a_ref).min(1.0) * re;
                        }
                    });
                } else {
                    // colour-under low-pass (delay dcl) and the up-conversion
                    // mix, per chunk
                    let dcl = self.clp.delay() as i64;
                    let segs = segs_r;
                    let g = 2.0 / k_cu;
                    let (oc, osn) = (&self.oc, &self.osn);
                    self.clp.run_aligned_with(&self.a, &mut ec, |ci, ch| {
                        let ib = (ci * CHUNK) as i64;
                        let mut i = 0usize;
                        while i < ch.len() {
                            let r = r0 + ib + i as i64 - dcl;
                            let h = floor_div(r - d0 - g0, half);
                            let sg = &segs[(h - h_lo) as usize];
                            let rs = d0 + g0 + h * half;
                            let end = ((rs + half + dcl - r0 - ib) as usize).min(ch.len());
                            let dlp = (sg.lp1 - sg.lp0) as f64 / half as f64;
                            // psi = (fsc+fcu) r + rot - fcu*(D0 - dmain + tau_lp(r)); tau_lp is
                            // linear in the segment, re-anchor the phase every MIXB samples.
                            // anchors at segment positions that are multiples
                            // of MIXB (and at the rotation split), with the
                            // exact oscillator phase there: the result does
                            // not depend on where chunks begin
                            let cup = osc.cu_phase(d0 - sg.dmain);
                            let pos0 = (r - rs) as usize; // offset of sample i in the segment
                            let split = sg.split as usize;
                            let mut j = i;
                            while j < end {
                                let pos = pos0 + (j - i);
                                let mut e = (j + MIXB - pos % MIXB).min(end);
                                if pos < split && pos0 + (e - i) > split {
                                    e = i + split - pos0; // rotation changes here
                                }
                                let rot = if pos < split { sg.rot_prev } else { sg.rot };
                                let rj = r + (j - i) as i64;
                                let psi = osc.phase(rj) - cup + rot - cu_step * (sg.lp0 as f64 + dlp * pos as f64);
                                mix_run(&mut ch[j..e], psi, g, oc, osn);
                                j = e;
                            }
                            i = end;
                        }
                    });
                }
                pm.lap(9, "upconvert");
                self.cbp.run(&ec, &mut self.a); // a: chroma at fsc, delay lc
                pm.lap(10, "chroma bpf");
                // comb: crosstalk from the adjacent (other-azimuth) track alternates in
                // phase line to line after de-rotation and cancels; wanted chroma adds.
                let kl = self.comb_hist.len();
                if kl > 0 && comb_on {
                    let (a, hst) = (&self.a, &self.comb_hist);
                    self.d.par_chunks_mut(CHUNK).enumerate().for_each(|(c, o)| {
                        let a0 = c * CHUNK;
                        let split = kl.saturating_sub(a0).min(o.len());
                        for (j, ov) in o[..split].iter_mut().enumerate() {
                            *ov = 0.5 * (a[a0 + j] - hst[a0 + j]);
                        }
                        let (cur, prev) = (&a[a0 + split..a0 + o.len()], &a[a0 + split - kl..a0 + o.len() - kl]);
                        for ((ov, &v), &p) in o[split..].iter_mut().zip(cur).zip(prev) {
                            *ov = 0.5 * (v - p);
                        }
                    });
                    self.comb_hist.copy_from_slice(&self.a[n - kl..]);
                    std::mem::swap(&mut self.a, &mut self.d);
                } else if kl > 0 {
                    self.comb_hist.copy_from_slice(&self.a[n - kl..]);
                }
                // (v0.8.121) HQ's chroma NR, recursive like the luma's: the chroma (combed, or
                // (v0.8.122) not: the NR has its own 1 H / 2 H line) against the NR's own output
                // the comb's distance before (there in antiphase), the difference limited, pulled
                // by K: colour noise streaks thin out, colour edges stay. SECAM / MESECAM has no
                // such line (FM chroma, Db / Dr alternating): luma only
                if nr > 0.0 && kl > 0 {
                    if self.cnr_hist.len() != kl {
                        self.cnr_hist = vec![f32::NAN; kl];
                    }
                    let (k, lim) = (YNR_K * nr, 0.5 * nr_thr);
                    let hist = &mut self.cnr_hist;
                    let c = &mut self.a[..n];
                    for i in 0..n {
                        let p = if i >= kl { c[i - kl] } else { hist[i] };
                        if p.is_finite() {
                            c[i] -= k * (c[i] + p).clamp(-lim, lim);
                        }
                    }
                    if n >= kl {
                        hist.copy_from_slice(&c[n - kl..]);
                    } else {
                        hist.rotate_left(n);
                        hist[kl - n..].copy_from_slice(c);
                    }
                } else {
                    self.cnr_hist.clear();
                }
            },
        );
        self.e = ec;
        pm.lap(11, "luma || chroma (wall)");
        // ---- 7. align luma/chroma, ACC (burst-keyed chroma gain), sum
        // luma / chroma aligned at lout: one of the two delays is zero
        // (lout = max(ly, lc)), that path is used in place
        if self.ydel.delay() > 0 {
            self.ydel.run(&self.c, &mut self.b);
        }
        let c_in_e = self.cdel.delay() > 0 || self.cfr.is_some();
        if c_in_e {
            self.e.resize(n, 0.0);
            if self.cdel.delay() > 0 {
                self.cdel.run(&self.a, &mut self.e);
            } else {
                self.e.copy_from_slice(&self.a);
            }
            if let Some(h) = self.cfr {
                // the fraction (in place, from the end: each output reads
                // only samples at or before its own)
                let hist = self.cfr_hist;
                let last: [f32; 3] = std::array::from_fn(|k| {
                    // the three newest raw samples, oldest first
                    let i = n as i64 - 3 + k as i64;
                    if i >= 0 { self.e[i as usize] } else { hist[(3 + i) as usize] }
                });
                let e = &mut self.e;
                for i in (0..n).rev() {
                    let at = |j: i64, e: &Vec<f32>| -> f32 { if j >= 0 { e[j as usize] } else { hist[(3 + j) as usize] } };
                    let i = i as i64;
                    e[i as usize] = h[0] * at(i, e) + h[1] * at(i - 1, e) + h[2] * at(i - 2, e) + h[3] * at(i - 3, e);
                }
                self.cfr_hist = last;
            }
        }
        if self.want_do {
            // (v0.8.131) the pulse delayed as the luma is (`ydel`), so it marks the output
            let d = self.ydel.delay();
            if d > 0 {
                if self.do_hist.len() != d {
                    self.do_hist = vec![0.0; d];
                }
                let mut ext = std::mem::take(&mut self.do_hist);
                ext.extend_from_slice(&self.do_out);
                let m = ext.len();
                self.do_out.copy_from_slice(&ext[..m - d]);
                self.do_hist = ext[m - d..].to_vec();
            }
        }
        pm.lap(12, "align delays");
        {
            let spl = self.spl as usize;
            let off = (self.burst_off + (d0 + lout) as f64).round() as i64;
            let first = (off - r0).rem_euclid(spl as i64) as usize;
            let bl = self.burst_len.max(4);
            let target = self.burst_amp;
            let yb = if self.ydel.delay() > 0 { &self.b } else { &self.c };
            let cb = if c_in_e { &self.e } else { &self.a };
            // Burst windows are keyed by the off-tape H sync, as in a real
            // deck (the playback time base moves with the servo phase and
            // the time-base error). Sync edge expected `soff` samples before
            // the window; within ±2 samples the nominal grid is kept.
            let soff = (self.burst_off - self.lead as f64).round() as i64;
            let thr = 0.5 * self.v_sync;
            let (wmin, wmax) = ((3.5e-6 * self.fs) as usize, (6.5e-6 * self.fs) as usize);
            let nl = if first < n { (n - first).div_ceil(spl) } else { 0 };
            // the sync edge nearest the expected one (the earlier on a
            // tie), within half a line: a falling edge through `thr` whose
            // pulse is wmin..=wmax wide. (v0.8.116: searched outward from
            // the expected edge, so a line with its sync in place costs a
            // few samples instead of a whole line; the same edge is found.)
            let find = |wn: i64| -> Option<i64> {
                let e_nom = wn - soff;
                let lo = (e_nom - spl as i64 / 2).max(1);
                let hi = (e_nom + spl as i64 / 2).min(n as i64 - wmax as i64 - 1);
                let edge = |k: i64| -> bool {
                    if k < lo || k >= hi {
                        return false;
                    }
                    let ku = k as usize;
                    if !(yb[ku] < thr && yb[ku - 1] >= thr) {
                        return false;
                    }
                    let mut e = ku;
                    while e < n && e - ku <= wmax && yb[e] < thr {
                        e += 1;
                    }
                    (wmin..=wmax).contains(&(e - ku))
                };
                let reach = (e_nom - lo).max(hi - 1 - e_nom);
                (0..=reach).find_map(|d| {
                    if edge(e_nom - d) {
                        Some(e_nom - d)
                    } else if d > 0 && edge(e_nom + d) {
                        Some(e_nom + d)
                    } else {
                        None
                    }
                })
                .map(|b| b + soff - wn)
            };
            let deltas: Vec<Option<i64>> = (0..nl).into_par_iter().map(|j| find((first + j * spl) as i64)).collect();
            let mut ws: Vec<usize> = Vec::with_capacity(nl);
            let mut carry = self.burst_shift;
            for (j, d) in deltas.iter().enumerate() {
                if let Some(d) = d {
                    carry = if d.abs() <= 2 { 0 } else { *d };
                }
                let w = (first + j * spl) as i64 + carry;
                ws.push(w.clamp(0, n as i64) as usize);
            }
            self.burst_shift = carry;
            // ACC: one gain update per line from the burst amplitude (sequential, cheap);
            // gains[j + 1] applies from burst window j onwards.
            let mut gains = Vec::with_capacity(nl + 2);
            let mut gain = self.acc;
            // deck colour killer (burst systems): if the burst stays far
            // below nominal (no colour, or a tape of another colour system
            // whose wrong de-rotation / comb cancels it) the deck switches
            // its chroma off — black and white — and back on when it returns
            let killer = self.has_burst;
            let (mut kc, mut kg) = (self.kill_cnt, self.kill_g);
            gains.push(gain * kg);
            for &w in &ws {
                if w + bl <= n {
                    let ms: f32 = cb[w..w + bl].iter().map(|v| v * v).sum::<f32>() / bl as f32;
                    let amp = (2.0 * ms).sqrt();
                    if amp > 0.15 * target {
                        gain += 0.3 * ((target / amp).clamp(0.25, 4.0) - gain);
                    }
                    if killer {
                        if amp * gain < 0.35 * target {
                            kc = (kc + 1).min(60);
                        } else {
                            kc = (kc - 2).max(0);
                        }
                        let tk = if kc > 30 { 0.0 } else { 1.0 };
                        kg += 0.1 * (tk - kg);
                        // (v0.8.116) snapped to 0 once negligible: decaying
                        // on it turned subnormal after ~800 lines, and every
                        // chroma sample times a subnormal gain costs ~100
                        // cycles on x86 (black-and-white input: +1.3 ms a
                        // frame). Below 1e-12 the chroma it lets through is
                        // far under the luma's last bit: the output is the same.
                        if kg < 1e-12 {
                            kg = 0.0;
                        }
                    }
                }
                gains.push(gain * kg);
            }
            self.acc = gain;
            self.kill_cnt = kc;
            self.kill_g = kg;
            // (v0.8.124) a playback deck of another colour system (or field rate) than the
            // tape's: nothing it can decode — its killer holds the chroma off
            if !cfg.play_colour {
                gains.iter_mut().for_each(|g| *g = 0.0);
            }
            // Per-sample chroma gain: ACC gain from each burst window on; the
            // burst gate is the deck's playback burst (de-)emphasis, trimmed
            // so a standard burst leaves at nominal level despite the chroma
            // band-limiting (else the TV's ACC over-saturates).
            let (bg, pre, gl) = (self.burst_gate, self.burst_pre, self.burst_gl);
            let mut gv = std::mem::take(&mut self.d);
            gv.resize(n, 0.0);
            // gain runs [a, e) (consecutive, covering the block)
            let mut runs: Vec<(usize, usize, f32)> = Vec::with_capacity(ws.len() + 1);
            let mut prev = 0usize;
            for (j, &w) in ws.iter().enumerate() {
                runs.push((prev, w.max(prev), gains[j]));
                prev = w.max(prev);
            }
            runs.push((prev, n, gains[ws.len()]));
            // gates: the window before each burst (and the next line's,
            // which may start inside this block's tail), applied in order
            let mut gates: Vec<i64> = ws.iter().map(|&w| w as i64 - pre as i64).collect();
            if let Some(&l) = ws.last() {
                gates.push(l as i64 + spl as i64 - pre as i64);
            }
            if let Some(&f) = ws.first() {
                gates.insert(0, f as i64 - spl as i64 - pre as i64);
            }
            let gates: Vec<(usize, usize)> = gates
                .iter()
                .map(|&g0| (g0.clamp(0, n as i64) as usize, (g0 + gl as i64).clamp(0, n as i64) as usize))
                .collect();
            // per chunk: build the gain vector locally, then sum
            x.par_chunks_mut(CHUNK).zip(yb.par_chunks(CHUNK)).zip(cb.par_chunks(CHUNK)).zip(gv.par_chunks_mut(CHUNK)).enumerate().for_each(
                |(ci, (((xo, y), c), g))| {
                    let (c0, c1) = (ci * CHUNK, ci * CHUNK + g.len());
                    for &(a, e, v) in &runs {
                        let (a, e) = (a.max(c0), e.min(c1));
                        if a < e {
                            g[a - c0..e - c0].fill(v);
                        }
                    }
                    for &(a, e) in &gates {
                        let (a, e) = (a.max(c0), e.min(c1));
                        if a < e {
                            g[a - c0..e - c0].iter_mut().for_each(|v| *v *= bg);
                        }
                    }
                    for (((xv, &y), &cv), &g) in xo.iter_mut().zip(y).zip(c).zip(g.iter()) {
                        *xv = y + g * cv;
                    }
                },
            );
            // (v0.8.121) S-Video out: the same luma and gained chroma, not summed
            if let Some((yo, co)) = yc {
                yo.par_chunks_mut(CHUNK).zip(yb.par_chunks(CHUNK)).for_each(|(o, y)| o.copy_from_slice(y));
                co.par_chunks_mut(CHUNK).zip(cb.par_chunks(CHUNK)).zip(gv.par_chunks(CHUNK)).for_each(|((o, c), g)| {
                    for ((o, &c), &g) in o.iter_mut().zip(c).zip(g) {
                        *o = g * c;
                    }
                });
            }
            self.d = gv;
        }
        pm.lap(13, "burst/ACC/sum");
        self.segs = segs;
    }
}

/// Per-thread scratch of the tape read (see `playback`).
#[derive(Default)]
struct ReadScratch {
    tmp: Vec<f32>,
    ffr: Vec<f32>,
    runs: Vec<(usize, i64)>,
    dr: DropRun,
    gfv: Vec<f32>,
    gcv: Vec<f32>,
}

thread_local! {
    /// Per-thread scratch of the fused discriminator.
    static DISC: std::cell::RefCell<Vec<f32>> = const { std::cell::RefCell::new(Vec::new()) };
    /// Per-thread scratch of the tape read.
    static READ: std::cell::RefCell<ReadScratch> = std::cell::RefCell::new(ReadScratch::default());
}

/// (v0.8.117) The colour-under's playback noise against the FM's (×: +3 dB; v0.8.117 had
/// +6 dB, too noisy for a first-generation recording). The narrow colour-under band was too
/// clean: VHS colour noise is the colour-under's (low-frequency streaks shared by the comb's
/// line pairs), not luma noise leaking into the TV's chroma.
/// (v0.8.122) −9 dB against the FM channel's noise raised by `RF_NR_DB`: the colour's noise
/// stays where the chroma NR and the specs put it (AM ~35 dB, PM ~36 on a 75 % red field;
/// Funai WV806: 41 / 36 nominal, 35 / 33 minimum).
const CU_NOISE: f32 = 0.5;
/// (v0.8.122) The RF noise of every format raised by this (dB): the playback's noise
/// canceller and HQ line NR (DECISIONS 331) now take off what was calibrated as the finished
/// output's noise (DECISIONS 322); the canceller's limiter then sits near the noise's level
/// (Beeching), within JVC's 2–5 % of the luma, and a default VHS SP picture reads ~43 dB.
const RF_NR_DB: f64 = 7.0;

/// (v0.8.117) The RF noise's spectral tilt (`noise_tilt_into`): +8 dB from the sync-tip carrier
/// to 6 MHz (VHS, 4 fsc).
const RF_TILT: f64 = 0.7;

/// (v0.8.117) The sharpness peaking band's taps: the impulse response of the 2.5 MHz (at most
/// 0.4 fs), Q 0.8 band-pass biquad, cut where it has decayed to 1e-6 of its peak (≤ 64 taps).
fn peaking_taps(fs: f64) -> Vec<f32> {
    let mut bq = ntsc_base::dsp::Biquad::bandpass(2.5e6f64.min(0.4 * fs), 0.8, fs);
    let mut h: Vec<f32> = (0..64).map(|k| bq.tick(if k == 0 { 1.0 } else { 0.0 })).collect();
    let peak = h.iter().fold(0f32, |m, &v| m.max(v.abs()));
    let keep = h.iter().rposition(|&v| v.abs() > 1e-6 * peak).map_or(1, |k| k + 1).max(2);
    h.truncate(keep);
    h
}

thread_local! {
    /// Scratch of the sharpness FIR: a chunk's input with its history, the sums.
    static PEAK: std::cell::RefCell<(Vec<f32>, Vec<f32>)> = const { std::cell::RefCell::new((Vec::new(), Vec::new())) };
}

/// Smallest FM phase increment (cycles) for which the exact-sum shortcut
/// holds (an f32 >= 2^-17 is a multiple of 2^-40), and the bound on a
/// chunk's sum (2^13 cycles: 13 + 40 bits fit the f64 mantissa).
const EXACT_MIN: f32 = 1.0 / 131072.0;
const EXACT_SPAN: f64 = 8192.0;

/// Sum of f32 values as f64 with 8 independent accumulators (vectorises).
/// Only equal to the sequential sum when every partial sum is exact.
fn sum_f64_any_order(x: &[f32]) -> f64 {
    let mut acc = [0f64; 8];
    let mut it = x.chunks_exact(8);
    for c in &mut it {
        for k in 0..8 {
            acc[k] += c[k] as f64;
        }
    }
    let mut s = ((acc[0] + acc[1]) + (acc[2] + acc[3])) + ((acc[4] + acc[5]) + (acc[6] + acc[7]));
    for &v in it.remainder() {
        s += v as f64;
    }
    s
}

/// dst[k] += g * table[(off + k) mod len] (`off` already includes the
/// chunk's position; the table length is a power of two, so the wrapping
/// sum keeps the index exact).
/// (v0.8.117) `noise_into` with the noise's spectrum tilted up, t[k] − a·t[k−1]: the playback
/// head amplifier's noise after the RF equaliser rises with frequency. Where the tape gives no
/// carrier (a dropout) the FM demodulator follows that noise, whose centre lies above peak
/// white: dropouts go white, as on tape, not mid-grey.
fn noise_tilt_into(dst: &mut [f32], table: &[f32], off: usize, g: f32, a: f32) {
    let tl = table.len();
    debug_assert!(tl.is_power_of_two());
    let mut b = off % tl;
    let mut prev = table[(b + tl - 1) % tl];
    let mut ch = dst;
    while !ch.is_empty() {
        let l = ch.len().min(tl - b);
        let (head, rest) = ch.split_at_mut(l);
        let t = &table[b..b + l];
        if let Some((v0, vs)) = head.split_first_mut() {
            *v0 += g * (t[0] - a * prev);
            for ((v, &z), &zp) in vs.iter_mut().zip(&t[1..]).zip(t) {
                *v += g * (z - a * zp);
            }
        }
        prev = t[l - 1];
        ch = rest;
        b = 0;
    }
}

fn noise_into(dst: &mut [f32], table: &[f32], off: usize, g: f32) {
    let tl = table.len();
    debug_assert!(tl.is_power_of_two());
    let mut b = off % tl;
    let mut ch = dst;
    while !ch.is_empty() {
        let l = ch.len().min(tl - b);
        let (head, rest) = ch.split_at_mut(l);
        for (v, &z) in head.iter_mut().zip(&table[b..b + l]) {
            *v += g * z;
        }
        ch = rest;
        b = 0;
    }
}
