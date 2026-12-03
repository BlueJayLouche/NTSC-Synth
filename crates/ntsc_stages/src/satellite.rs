//! Analog satellite FM-TV link: uplink → transponder → TVRO receiver.
//!
//! C/Ku-band analog satellite TV (Intelsat, Astra, Eutelsat, US C-band…)
//! frequency-modulates ONE carrier with the whole baseband multiplex. The
//! simulation runs that carrier in COMPLEX BASEBAND (centred on the carrier)
//! at an oversampled rate `R = U · fs` (U = 2, 2.25, 2.5, 3 or 4; Auto picks
//! the smallest with R ≥ 1.15 × the narrower filter, R ≥ the IF filter's full
//! width (1.08 × its bandwidth) and R ≥ 30 MHz: 32.2 MHz for 525 lines,
//! 35.5 MHz for 625 at the default 27 MHz IF behind a 36 MHz transponder).
//!
//! ## Uplink (baseband multiplex → FM modulator)
//! * Composite video, centred on the modulator's rest frequency
//!   ((sync tip + white)/2 ↦ carrier centre), low-passed to the standard's
//!   video bandwidth (4.2 MHz 525, 5–5.5 MHz 625; always ≥ 1.2 MHz below the
//!   lowest sound subcarrier) and pre-emphasised with the **CCIR Rec. 405-1**
//!   network (525- or 625-line version):
//!   `|P(f)|² = (1 + C f²)/(1 + B f²) · 10^(−A/10)` (f in MHz),
//!   525: A = 10 dB, B = 1.306, C = 28.58 (cross-over 0.7616 MHz);
//!   625: A = 11 dB, B = 0.4083, C = 10.21 (cross-over 1.512 MHz).
//!   It is the minimum-phase lead-lag `g(1 + jf/fz)/(1 + jf/fp)` with
//!   fz = 1/√C, fp = 1/√B MHz: 0 dB at the cross-over frequency, −10/−11 dB
//!   at LF, ≈ +3 dB at HF. The video deviation parameter is, as in the
//!   recommendation, the p-p deviation for 1 V p-p **at the cross-over
//!   frequency**: LF / luminance deviates 3.2× (525) / 3.5× (625) less, the
//!   chroma ≈ 4.5× more than LF (+3.2 dB at 3.58 MHz, +2.5 dB at 4.43).
//! * FM sound subcarriers above video: mono 6.80 MHz (US C band), (v0.8.130)
//!   6.20 (US), 6.50 (Astra's main sound), 6.60 (Eutelsat I / II, Intelsat
//!   VA) or 6.65 MHz (the commonest in Europe: Intelsat V / VI, Eutelsat II,
//!   Kopernikus), or a Wegener-style stereo pair 7.02 (L) / 7.20 (R) MHz.
//!   Each is itself FM (peak deviation `sub_dev_khz` for full-scale audio)
//!   with 75 µs, 50 µs (v0.8.130) or CCITT J.17 pre-emphasis (receivers'
//!   de-emphasis switches offer the three), carrying `block.audio` /
//!   `block.audio_r`. The subcarrier phase is integrated exactly per 48 kHz
//!   audio interval (quadratic phase inside the interval: the audio linear
//!   between its samples — (v0.8.130) its sinc² droop, −1.8 dB at 12 kHz,
//!   pre-corrected by a 5-tap inverse) at the RF rate (7.2 MHz is above fs/2
//!   for 525).
//! * Energy dispersal: symmetrical triangle at the frame rate (30/25 Hz),
//!   frame-synchronous (minimum at the frame start), `disp_mhz` p-p, added
//!   to the modulator frequency (it spreads the carrier's power flux density).
//! * FM modulator: phase accumulator φ = Σ f (blocked prefix sums, f64
//!   carry), carrier e^{j2πφ} via a polynomial sin/cos (no libm).
//!
//! ## Transponder / channel
//! * The transponder's IMUX channel filter (`tp_bw`): raised-cosine edges and
//!   (v0.8.130) a self-equalised filter's group delay — flat over ±70 % of
//!   the half-band, rising as (2f/B)^8 to 20 ns × 36 MHz/B at the band edges
//!   (an assumption: no published figure found). The OMUX (wider, after the
//!   TWTA) is not modelled: flat over the carrier.
//! * Optional TWTA at saturation: Saleh AM/AM `A(r) = 2r/(1+r²)` and AM/PM
//!   `Φ = k·20log10(r)` (k in °/dB). The FM carrier is constant-envelope, but
//!   the IMUX turns frequency excursions near its edges (its amplitude skirt,
//!   its group delay) into envelope ripple, which AM/PM converts back into
//!   phase → video distortion (differential gain/phase-like): small for one
//!   FM-TV carrier inside a 36 MHz transponder (as real links), more with a
//!   narrow transponder and a high deviation. Off (0 °/dB) by default.
//! * Downlink interferer (cross-polar / adjacent transponder): another FM-TV
//!   carrier at `intf_mhz` offset and `intf_db` re our carrier, modulated by
//!   "another programme" (our own multiplex delayed ≈ ½ frame, drifting),
//!   (v0.8.130) through its own transponder (the IMUX's shape) and our IF:
//!   built in each receiver hop's spectrum, shifted by whole bins (any offset
//!   to ±20 MHz: it was clamped to ±0.45·R and unfiltered — its spectrum
//!   folded into the IF); what would cross ±R/2 is dropped (outside the IF).
//! * Receiver thermal noise: complex AWGN, `cnr27_db` the clear-sky C/N in
//!   27 MHz (the EBU / WARC-77 reference; (v0.8.130) it was `cnr_db`, the C/N
//!   in the receiver's IF filter, so a narrower filter cost truncation and
//!   gained nothing; presets migrate): the noise in the IF scales with the
//!   filter's noise bandwidth — 18 MHz has 1.8 dB more C/N than 27, 36 MHz
//!   1.2 dB less (threshold extension by narrowing the IF, paid for in
//!   truncation on saturated colours). Pre-computed table of white Gaussian
//!   noise shaped by the IF filter (at the discriminator's rate), random
//!   offset per hop.
//! * LNB phase noise: free-running DRO = Wiener phase noise, specified as
//!   L(10 kHz) in dBc/Hz. Because the receiver noise is circular and the
//!   phase wanders slowly compared with the IF bandwidth, rotating the
//!   carrier is exactly equivalent (in distribution) to adding the phase
//!   increments Δθ (white frequency noise) to the discriminator output —
//!   which is how it is applied (cheap, no extra rotation pass).
//!
//! ## Propagation / interference (all off by default; own random stream)
//! * Rain fade: a slow random process (time scale `rain_s`) between 0 and
//!   `rain_db` of carrier attenuation; scintillation: fast (0.3 s) zero-mean
//!   fluctuation of `scint_db` rms; dish sway in wind: `wind_db` at
//!   `wind_hz`. The receiver's limiter holds the carrier level, so a fade
//!   raises the noise (and receiver-side interference) relative to it: the
//!   picture walks into the FM threshold (sparklies, then streaks), the sound
//!   hisses and finally mutes — all from the existing noise / threshold model.
//!   (v0.8.130) Rain also radiates: an absorber at ≈ 275 K adds
//!   275 K·(1 − 10^(−A/10)) to the system's noise temperature (C band ≈ 75 K,
//!   Ku ≈ 150 K, by the LNB setting): a 3 dB Ku fade costs ≈ 5.8 dB of C/N.
//! * Terrestrial microwave interference (C band): a CW carrier at the
//!   receiver input, `ti_mhz` off the carrier, `ti_db` re it, through the IF
//!   filter (its gain at the tone; made at the discriminator's rate: any
//!   offset): beat patterns (herringbone) and an earlier threshold.
//! * Impulse interference (radar, ignition): Poisson bursts (~1.5 µs) of
//!   wide-band noise at `imp_rate` per second, `imp_db` re the carrier (in 27
//!   MHz, as the thermal noise): black/white dashes, clicks in the sound.
//! * LNB offset / drift: the receiver's IF filter sits `lnb_off_mhz` (plus a
//!   slow thermal wander up to `lnb_drift_mhz`, time scale 2 min) off the
//!   carrier, in whole FFT bins: the deviation runs into one skirt of the
//!   filter → sparklies / tearing of one polarity (whites or blacks), earlier
//!   threshold. (v0.8.130) The noise (and the impulses) follow the filter:
//!   rotated by its offset (they stayed centred on the carrier); the shifted
//!   filter no longer wraps round ±R/2.
//! * Audio drive: the sound subcarrier modulators are driven `aud_drive_db`
//!   hotter / softer than nominal; hot = over-deviation (distortion in the
//!   ±70 kHz channel filters, crosstalk into the other Wegener carrier).
//! * (v0.8.130) LNB band: a C-band LNB's local oscillator (5.15 GHz) sits
//!   above the signal (3.7–4.2 GHz), so the IF spectrum is inverted; a
//!   Ku-band LNB's (9.75 / 10.6 GHz) sits below. Modelled as the received
//!   signal conjugated (the carrier, the interferer, the terrestrial carrier
//!   mirrored); the receiver's polarity switch (`vid_pol`, its band setting:
//!   real receivers coupled the polarity to a C / Ku switch) negates the
//!   video. A mismatch gives a negative picture whose whites read as sync
//!   (no lock); matched, what sits on the receiver's side (the IF filter's
//!   offset) acts mirrored against the carrier. The FM sound is unaffected (a
//!   negated subcarrier is the same sound).
//!
//! ## TVRO receiver
//! * IF filter (`rx_bw`), ideal limiter + FM discriminator. The
//!   discriminator is the exact one-sample integral of (I·dQ − Q·dI)/(I²+Q²):
//!   Δφ = angle(z·z₋₁*) = atan2(I₋₁Q − Q₋₁I, I₋₁I + Q₋₁Q), evaluated with one
//!   division + an odd minimax polynomial (no libm atan2, branch-free,
//!   vectorised); valid for |Δφ| < π per sample. (v0.8.130) It works on the
//!   IF signal interpolated 2× (zero-padded IFFT; the noise, the terrestrial
//!   carrier and the impulses added at 2R), the two sub-steps summed per RF
//!   sample: at R ≈ 1.2 × the IF a phasor turning near ½ cycle a sample (the
//!   carrier at the IF's edge, plus noise) wrapped into false clicks and a
//!   click inside one sample was lost (`DISC_OS`). Being amplitude-free it IS
//!   the ideal limiter. **FM threshold emerges by itself**: when noise drives
//!   the phasor around the origin, Δφ sums to ±2π within a few samples → a
//!   short "click" pulse of area 1 cycle → after the video filter,
//!   black/white dots and streaks ("sparklies", "fish"). Above ≈ 10 dB C/N in
//!   the IF the noise is the classic triangular (parabolic PSD) FM noise,
//!   below ≈ 8 dB clicks dominate and the picture is lost at a few dB.
//! * Video low-pass + CCIR 405 de-emphasis (exact inverse network), one
//!   frequency-domain filter that also decimates R → fs.
//! * Receiver back-porch clamp: own sync slicer (4-sample average, 50 %
//!   sync level, ≥ 0.85 H hold-off), per line the back porch (after the
//!   burst) is measured against the sync tip (porch − tip ≈ sync amplitude
//!   validates the pulse; vertical broad pulses / false edges are ignored)
//!   and the offset is pulled toward it with time constant `clamp_lines`.
//!   A hard clamp removes the dispersal triangle; a weak one leaves a
//!   30/25 Hz brightness flicker (see with the TV's own clamp off:
//!   `--dec clamp=2`). Clicks in the porch make whole-line streaks.
//! * Sound: the subcarrier band is cut straight out of the same spectrum
//!   (coarse band-pass, ↓32), then per subcarrier: mixer, ↓4 channel
//!   filter (≈ ±70 kHz, rejects the other Wegener carrier), limiter +
//!   discriminator, de-emphasis, 15 kHz low-pass, DC block, cubic resampling
//!   to 48 kHz → `block.audio` / `block.audio_r` (mono → both). (v0.8.130) A
//!   chain built while running (another sound mode or emphasis, another RF
//!   rate) is held silent two frames, then faded in (it clicked).
//! * Mute: C/N estimated from the IF envelope moments
//!   (S² = 2·E|z|²² − E|z|⁴, valid for constant envelope + circular
//!   Gaussian noise); audio is muted below `mute_db` (1 dB hysteresis).
//! * (v0.8.130) A change of RF rate mid-stream (the IF or transponder filter,
//!   the oversampling) builds a new engine that carries the stream on: the
//!   input not yet modulated, the output not yet out, the clamp, the
//!   carrier's phase, the fades, the mute (four lines of 0 V before).
//!
//! ## Implementation (performance)
//! Everything at the RF rate is processed in hops of 3840·U samples with
//! overlap-save FFTs (rustfft, AVX at run time), in parallel over hops:
//! 1. TX: FFT₄₀₉₆ of two real video hops packed as re/im → the fs band
//!    placed on the RF grid (band-limited interpolation) × H_tx (LPF ·
//!    pre-emphasis · deviation) + the sound subcarriers (complex envelope
//!    generated at R/32 → FFT → placed at ±fc as a Hermitian pair) →
//!    IFFT_{U·4096} → the two instantaneous-frequency waveforms in re/im.
//! 2. + dispersal; blocked prefix sums (16 independent lanes per hop) →
//!    sequential f64 carry over the segments → phase.
//! 3. Channel: e^{j2πφ} generated straight into the FFT buffer → FFT ×
//!    (H_tp·H_rx) (+ the interferer's spectrum) → zero-padded IFFT_{2·NR}
//!    (with the TWTA the IMUX runs first in its own pass, the nonlinearity
//!    after it) + noise table + discriminator at 2R.
//! 4. RX: FFT of two real discriminator hops packed re/im → the fs band
//!    × H_v (LPF · de-emphasis) → IFFT₄₀₉₆ (= decimation), and the sound
//!    band × H_s → IFFT_{NR/32}.
//! 5. Clamp + output FIFO run in parallel with the two sound demodulators.
//! All filters have impulse responses ≤ 256·U RF samples (designed in the
//! frequency domain, windowed in time), so the overlap-save is exact.
//! Cost (2-core container, `examples/sat_bench.rs`): NTSC ≈ 15 ms a frame
//! wall time (v0.8.130: the 2× discriminator +17 %; the sound's decimating
//! FIR, the clamp's sync search and the output copy made cheaper).
//!
//! Delays: TX 128 + channel 128 + RX 64 fs samples (discriminator half
//! sample compensated in H_v), plus the hop buffering, padded to a whole
//! number of lines (5 lines 525, 4 lines 625). Audio latency: fixed 1 ms
//! (+ ≈ 2 samples, the receiver's filters).
//!
//! ## Limits
//! * The receiver's IF filter is linear-phase; no uplink noise (only the
//!   total C/N); no threshold-extension demodulator; no OMUX.
//! * The discriminator's 2 sub-steps: against a fine reference (27 MHz IF,
//!   7–10 dB) clicks of a strongly modulated carrier come out ≈ 1.3–1.9×,
//!   an unmodulated one's ≈ 0.4–0.65× (3× / 4× oversampling, `os`, is closer).
//! * The interferer beyond ±R/2 and the IMUX's group delay figure (TODO 35).
//! * The C/N estimate (mute) assumes a constant-envelope carrier; strong
//!   interference or TWTA ripple bias it slightly.
//! * The receiver's sound tuning, audio bandwidth and its own de-emphasis
//!   switch are not separate settings (TODO 35).

use super::rf::fm_preemph_48k;
use ntsc_base::dsp::{lowpass, Biquad, Rng};
use ntsc_base::stage::{wire, Block, Ctx, Param, ParamSet, Stage, AUDIO_RATE};
use ntsc_base::standard::{Scan, Standard};
use rayon::prelude::*;
use rustfft::num_complex::{Complex32, Complex64};
use rustfft::{Fft, FftPlanner};
use std::f64::consts::PI;
use std::sync::Arc;

type C = Complex32;

/// (v0.8.158) The hop loops' buffers, the thread's own, kept across frames (`hop_scratch`).
#[derive(Default)]
struct HopBufs {
    /// A hop's block / spectrum on the RF grid (nr); the FFTs' scratch.
    buf: Vec<C>,
    scr: Vec<C>,
    /// Sound-band blocks (ns): the uplink's two hops' subcarrier envelopes; the receiver's band.
    sa: Vec<C>,
    sb: Vec<C>,
    /// The receiver's F× block (F·nr) and its phase steps (F·hopr); the video band (NF).
    b2: Vec<C>,
    d2: Vec<f32>,
    vb: Vec<C>,
}

thread_local! {
    static HOP_SCR: std::cell::RefCell<HopBufs> = std::cell::RefCell::new(HopBufs::default());
}

/// (v0.8.158) The hop loops' buffers at this frame's sizes, the thread's own, kept across
/// frames: `for_each_init` allocated them (64–128 KB) per parallel split every frame. Every
/// loop writes (or zeroes) each element of a buffer before it reads it — as it must already
/// with `for_each_init`, whose buffers carry one item's contents into the next of a split — so
/// what the last use left in them does not matter; the lengths are the ones allocated before.
fn hop_scratch<R>(nr: usize, hopr: usize, ns: usize, scr_len: usize, f: impl FnOnce(&mut HopBufs) -> R) -> R {
    HOP_SCR.with(|h| {
        let mut h = h.borrow_mut();
        let z = C::new(0.0, 0.0);
        h.buf.resize(nr, z);
        h.scr.resize(scr_len, z);
        h.sa.resize(ns, z);
        h.sb.resize(ns, z);
        h.b2.resize(DISC_OS * nr, z);
        h.d2.resize(DISC_OS * hopr, 0.0);
        h.vb.resize(NF, z);
        f(&mut h)
    })
}

/// fs-domain FFT size, overlap (max filter length, fs samples) and hop.
const NF: usize = 4096;
const OV: usize = 256;
const HOP: usize = NF - OV;
/// RF rate → sound IF rate decimation (FFT bin extraction) and the second
/// (per-subcarrier) decimation.
const DA: usize = 32;
const D2: usize = 4;
/// Prefix-sum lanes per hop (segments).
const SEGS: usize = 16;
/// Noise tables (complex RF noise at the discriminator's rate, real
/// phase-noise increments).
const NOISE_LEN: usize = 1 << 18;
/// (v0.8.130) The discriminator's sub-steps per RF sample: the IF signal is
/// interpolated F× (zero-padded IFFT) and the phase steps summed. At R ≈
/// 1.2 × the IF a phasor turning near ½ cycle a sample (the carrier near the
/// IF's edge, plus noise) wrapped into false clicks, and a click turning the
/// phasor round the origin inside one sample was lost: against a 12× reference
/// (27 MHz IF, 8 dB), ±12 MHz of deviation gave 8.7× the clicks and an
/// unmodulated carrier 12 %; F = 2: 1.5× and 41 %, no false clicks from 12 dB.
pub const DISC_OS: usize = 2;
/// (v0.8.130) The IMUX's group delay at its band edges (±B/2) for a 36 MHz
/// channel (∝ 1/B: a filter of the same order), rising as (2f/B)^8: a
/// self-equalised channel filter's shape, flat over ±70 % of the half-band.
/// (No published figure found: an assumption — TODO 35.)
const IMUX_GD_36: f64 = 20e-9;
/// (v0.8.130) The sky noise rain adds: its medium's temperature (K), and the
/// receiving systems' noise temperatures without it (C band: LNB ≈ 50 K +
/// antenna ≈ 25 K; Ku: LNB ≈ 120 K + antenna ≈ 30 K).
const T_RAIN: f64 = 275.0;
const T_SYS_C: f64 = 75.0;
const T_SYS_KU: f64 = 150.0;
/// (v0.8.130) The LNB's drift: a thermal wander, time scale (s) (30 s before).
const LNB_DRIFT_S: f64 = 120.0;
/// TX filter delay (fs samples) = OV/2; channel delay (fs) = OV/2; RX video
/// filter delay (fs samples).
const D_TX: usize = OV / 2;
const D_CH: usize = OV / 2;
const D_RX: usize = 64;
/// Audio: modulator latency and total fixed latency (48 kHz samples), TX
/// history kept, demodulated history kept. ((v0.8.130) +2: the droop
/// correction's samples come 2 late — they are stored at their own place,
/// `SINC2_DELAY`, so the modulator reads 2 further back)
const TX_LAT: f64 = 4.0;
/// (v0.8.130) The droop correction's delay (samples): the modulators' stored
/// audio is labelled that much earlier.
const SINC2_DELAY: i64 = 2;
/// (v0.8.130) The modulator holds the audio linear between its samples (a
/// sinc²(f/48 kHz) roll-off: −0.45 dB at 6 kHz, −1.8 dB at 12, −3.1 at 15):
/// a 5-tap inverse ahead of it (centre, ±1, ±2), flat to −0.09 … +0.005 dB up
/// to 15 kHz, unity at DC.
const SINC2_INV: [f32; 3] = [1.286_747_5, -0.169_531_07, 0.026_157_31];
const AUD_LAT: f64 = 48.0;
const AUD_KEEP: usize = 256;
const DEM_KEEP: usize = 32768;

const OS_CHOICES: &[&str] = &["Auto", "2×", "2.25×", "2.5×", "3×", "4×"];
/// (v0.8.130: the mono 6.20 / 6.50 / 6.60 / 6.65 MHz carriers appended, so
/// saved patches keep theirs)
pub const AUDIO_MODES: &[&str] = &[
    "Mono 6.80 MHz",
    "Stereo 7.02/7.20 MHz (Wegener)",
    "Mono 6.20 MHz",
    "Mono 6.50 MHz",
    "Mono 6.60 MHz",
    "Mono 6.65 MHz",
];
/// Each sound mode's subcarriers (Hz): the first is L (or mono), the second R.
const AUDIO_SUBS: [&[f64]; 6] = [&[6.80e6], &[7.02e6, 7.20e6], &[6.20e6], &[6.50e6], &[6.60e6], &[6.65e6]];
pub const AUDIO_EMPH: &[&str] = &["75 µs", "CCITT J.17", "50 µs"];
pub const LNB_BAND: &[&str] = &["Ku band (LO below the signal)", "C band (LO above: spectrum inverted)"];
/// The receiver's video polarity, as its band switch sets it: a Ku-band LNB's
/// video comes out normal, a C-band LNB's inverted.
pub const VID_POL: &[&str] = &["Ku band (normal)", "C band (inverted)"];
/// The bandwidth the C/N setting is given in (EBU / WARC-77: C/N in 27 MHz;
/// the receiver's 27 MHz IF filter's noise bandwidth is the reference).
const CNR_REF_HZ: f64 = 27e6;
/// (v0.8.130: 26 MHz, Astra 1A's, appended)
pub const TP_BW: &[&str] = &["27 MHz", "30 MHz", "33 MHz", "36 MHz", "26 MHz (Astra)"];
const TP_BW_HZ: [f64; 5] = [27e6, 30e6, 33e6, 36e6, 26e6];
pub const RX_BW: &[&str] = &["18 MHz", "22 MHz", "27 MHz", "30 MHz", "36 MHz"];
pub const RX_BW_HZ: [f64; 5] = [18e6, 22e6, 27e6, 30e6, 36e6];

// ---------------------------------------------------------------------------
// Small kernels
// ---------------------------------------------------------------------------

/// (cos, sin)(2π x), x in cycles (|x| < 2^22, magic-number rounding), one shared range reduction: r = x − round(x),
/// sin folds r into ±¼, cos(2πr) = sin(2π(¼ − |r|)) needs no folding.
#[inline(always)]
fn sincos_cyc(x: f32) -> (f32, f32) {
    const M: f32 = 12_582_912.0; // 1.5·2^23
    let r = x - ((x + M) - M);
    let hs = 2.0 * r.clamp(-0.25, 0.25) - r;
    let hc = 0.25 - r.abs();
    (sin_poly(hc), sin_poly(hs))
}

/// sin(2π h) for |h| ≤ ¼ (degree-7 minimax, |err| < 7e-7).
#[inline(always)]
fn sin_poly(h: f32) -> f32 {
    let a = h * std::f32::consts::TAU;
    let a2 = a * a;
    a * (0.999_996_6 + a2 * (-0.166_648_24 + a2 * (0.008_306_29 - a2 * 0.000_183_63)))
}

/// Phase step between two complex samples, in cycles (−½ … ½):
/// Δφ = atan2(Im(b·a*), Re(b·a*)) / 2π, i.e. the exact one-sample integral of
/// (I·dQ − Q·dI)/(I² + Q²). Amplitude-free (ideal limiter). The atan2 is one
/// division + an odd minimax polynomial with octant folding (no libm),
/// branch-free so the discriminator loop vectorises.
#[inline(always)]
fn dphi(ar: f32, ai: f32, br: f32, bi: f32) -> f32 {
    atan2_poly(ar * bi - ai * br, ar * br + ai * bi) * (0.5 * std::f32::consts::FRAC_1_PI)
}

/// atan2 (|err| ≈ 1e-4 rad): octant folding with selects only (vectorises).
#[inline(always)]
fn atan2_poly(y: f32, x: f32) -> f32 {
    use std::f32::consts::{FRAC_PI_2, PI};
    let (ax, ay) = (x.abs(), y.abs());
    let a = ax.min(ay) / ax.max(ay).max(1e-30);
    let s = a * a;
    let r = ((-0.046_496_47 * s + 0.159_314_22) * s - 0.327_622_76) * s * a + a;
    let r = if ay > ax { FRAC_PI_2 - r } else { r };
    let r = if x < 0.0 { PI - r } else { r };
    r.copysign(y)
}

/// Fractional part (x − ⌊x⌋) without libm `floor` (no SSE4.1 on the
/// baseline target): truncating cast + fix-up.
#[inline(always)]
fn frac64(x: f64) -> f64 {
    let f = x - (x as i64) as f64;
    if f < 0.0 {
        f + 1.0
    } else {
        f
    }
}

#[inline(always)]
fn frac32(x: f32) -> f32 {
    let f = x - (x as i32) as f32;
    if f < 0.0 {
        f + 1.0
    } else {
        f
    }
}

/// Raised-cosine taper 0 → 1 for x from a to b.
#[inline]
fn taper(x: f64, a: f64, b: f64) -> f64 {
    if x <= a {
        0.0
    } else if x >= b {
        1.0
    } else {
        0.5 - 0.5 * (PI * (x - a) / (b - a)).cos()
    }
}

/// Window 1 in the middle with raised-cosine ramps of `a` (start) and `b`
/// (end) samples over [0, lw).
fn tukey(t: usize, lw: usize, a: usize, b: usize) -> f64 {
    let t = t as f64 + 0.5;
    taper(t, 0.0, a as f64) * (1.0 - taper(t, (lw - b) as f64, lw as f64))
}

/// CCIR Rec. 405-1 pre-emphasis as (fz, fp, g): P(f) = g(1 + jf/fz)/(1 + jf/fp).
fn ccir405(scan: Scan) -> (f64, f64, f64) {
    let (a, b, c): (f64, f64, f64) = match scan {
        Scan::L525 => (10.0, 1.306, 28.58),
        Scan::L625 => (11.0, 0.4083, 10.21),
    };
    (1e6 / c.sqrt(), 1e6 / b.sqrt(), 10f64.powf(-a / 20.0))
}

fn emph(f: f64, (fz, fp, g): (f64, f64, f64)) -> Complex64 {
    Complex64::new(1.0, f / fz) / Complex64::new(1.0, f / fp) * g
}

/// Impulse response (length `lw`) of a desired response `resp(f)` delayed
/// by `delay` samples at rate `rate`, designed on an `n`-point grid and
/// windowed to compact support [0, lw).
fn design_impulse(
    pl: &mut FftPlanner<f64>,
    n: usize,
    rate: f64,
    lw: usize,
    delay: f64,
    resp: impl Fn(f64) -> Complex64,
    win: impl Fn(usize) -> f64,
) -> Vec<Complex64> {
    let mut b: Vec<Complex64> = (0..n)
        .map(|k| {
            let f = if k <= n / 2 {
                k as f64
            } else {
                k as f64 - n as f64
            } * rate
                / n as f64;
            resp(f) * Complex64::from_polar(1.0, -2.0 * PI * f * delay / rate)
        })
        .collect();
    pl.plan_fft_inverse(n).process(&mut b);
    (0..lw).map(|t| b[t] * (win(t) / n as f64)).collect()
}

/// n-point spectrum of an impulse response, times `scale`.
fn spectrum(pl: &mut FftPlanner<f64>, h: &[Complex64], n: usize, scale: f64) -> Vec<Complex64> {
    let mut b = vec![Complex64::new(0.0, 0.0); n];
    b[..h.len()].copy_from_slice(h);
    pl.plan_fft_forward(n).process(&mut b);
    b.iter_mut().for_each(|v| *v *= scale);
    b
}

fn to32(v: &[Complex64]) -> Vec<C> {
    v.iter().map(|c| C::new(c.re as f32, c.im as f32)).collect()
}

// ---------------------------------------------------------------------------
// Audio subcarrier transmitter / receiver
// ---------------------------------------------------------------------------

/// One FM sound subcarrier at the uplink.
struct SubTx {
    f_sc: f64,
    pre: Biquad,
    pre_g: f32,
    /// Pre-emphasised audio (ext buffer); m[0] ↔ absolute audio index `base`.
    m: Vec<f32>,
    /// Subcarrier phase (cycles, fractional) at each audio instant.
    phf: Vec<f32>,
    ph: f64,
    base: i64,
    /// The last four pre-emphasised samples (the droop correction's taps).
    fir: [f32; 4],
}

impl SubTx {
    fn new(f_sc: f64) -> Self {
        SubTx {
            f_sc,
            pre: Biquad::default(),
            pre_g: 1.0,
            m: vec![0.0; AUD_KEEP],
            phf: vec![0.0; AUD_KEEP],
            ph: 0.0,
            base: -(AUD_KEEP as i64) - SINC2_DELAY,
            fir: [0.0; 4],
        }
    }

    /// Append one frame of audio (pre-emphasis + phase integration).
    fn push(&mut self, audio: &[f32], dev: f64) {
        let ta = 1.0 / AUDIO_RATE;
        for &x in audio {
            let yr = self.pre_g * self.pre.tick(x.clamp(-1.5, 1.5));
            // the droop correction, 2 samples late (TX_LAT)
            let h = self.fir;
            let y = SINC2_INV[2] * (h[0] + yr) + SINC2_INV[1] * (h[1] + h[3]) + SINC2_INV[0] * h[2];
            self.fir = [h[1], h[2], h[3], yr];
            let prev = *self.m.last().unwrap();
            self.ph += ta * (self.f_sc + dev * 0.5 * (prev + y) as f64);
            self.ph = frac64(self.ph);
            self.m.push(y);
            self.phf.push(self.ph as f32);
        }
    }

    /// Drop history older than AUD_KEEP samples.
    fn trim(&mut self) {
        if self.m.len() > 2 * AUD_KEEP {
            let d = self.m.len() - AUD_KEEP;
            self.m.drain(..d);
            self.phf.drain(..d);
            self.base += d as i64;
        }
    }

    /// Complex envelope of this subcarrier relative to the sound band centre
    /// at the sound-IF rate R/DA: out[n] += amp·e^{j2π(θ(m) − kc·m/NR)} with
    /// m = DA·(nsx0 + n) (global RF sample). θ is the subcarrier phase
    /// (cycles), exactly integrated: quadratic inside each audio interval.
    /// Audio position of RF sample m: e = m·ra + e0 (absolute audio samples).
    #[allow(clippy::too_many_arguments)]
    fn env(
        &self,
        out: &mut [C],
        nsx0: i64,
        ra: f64,
        e0: f64,
        dev: f64,
        amp: f32,
        kc: u64,
        nr: u64,
    ) {
        let ta = 1.0 / AUDIO_RATE;
        let (c1, c2) = (ta * self.f_sc, ta * dev);
        let le = self.m.len();
        let du = DA as f64 * ra; // audio samples per envelope sample
        let m0g = nsx0 * DA as i64;
        let eb = m0g as f64 * ra + e0 - self.base as f64; // ext position of out[0]
                                                          // fc·t phase: exact base (integer modulo) + per-sample step
        let fb = (kc as i128 * m0g as i128).rem_euclid(nr as i128) as f64 / nr as f64;
        let fstep = ((kc as u128 * DA as u128) % nr as u128) as f64 / nr as f64;
        let ffu = fstep / du; // fc phase per audio-sample unit
        let mut n = 0usize;
        while n < out.len() {
            let e = eb + n as f64 * du;
            let i = (e.max(0.0) as usize).min(le - 2);
            let ne = if i == le - 2 {
                out.len()
            } else {
                (((i + 1) as f64 - eb) / du).ceil().max(0.0) as usize
            }
            .clamp(n + 1, out.len());
            // inside the interval θ − fc·t = pa + u·pb + u²·pc, u = u0 + j·du
            let u0 = e - i as f64;
            let m0 = self.m[i] as f64;
            let dm = self.m[i + 1] as f64 - m0;
            let pa = frac64(self.phf[i] as f64 - fb - n as f64 * fstep + u0 * ffu) as f32;
            let pb = (c1 + c2 * m0 - ffu) as f32;
            let pc = (0.5 * c2 * dm) as f32;
            let (u0, duf) = (u0 as f32, du as f32);
            for (j, o) in out[n..ne].iter_mut().enumerate() {
                let u = u0 + j as f32 * duf;
                let (cc, sn) = sincos_cyc(pa + u * (pb + u * pc));
                o.re += amp * cc;
                o.im += amp * sn;
            }
            n = ne;
        }
    }
}

/// Streaming decimating FIR, complex input, real symmetric taps.
/// Output k uses inputs ending at global index D2·k.
struct DecimC {
    h: Vec<f32>,
    xr: Vec<f32>,
    xi: Vec<f32>,
    /// Global input index of xr[0].
    first: i64,
    next_k: i64,
}

impl DecimC {
    fn new(h: Vec<f32>) -> Self {
        let l = h.len();
        DecimC {
            h,
            xr: vec![0.0; l - 1],
            xi: vec![0.0; l - 1],
            first: -(l as i64 - 1),
            next_k: 0,
        }
    }
    fn run(&mut self, ir: &[f32], ii: &[f32], or: &mut Vec<f32>, oi: &mut Vec<f32>) -> i64 {
        let l = self.h.len();
        self.xr.extend_from_slice(ir);
        self.xi.extend_from_slice(ii);
        or.clear();
        oi.clear();
        let k0 = self.next_k;
        loop {
            let e = D2 as i64 * self.next_k - self.first;
            if e as usize >= self.xr.len() {
                break;
            }
            let a = e as usize + 1 - l;
            // (v0.8.130: the two dot products apart — together LLVM interleaved them through
            // shuffles, 3.5× slower; the same sums in the same order)
            or.push(dot8(&self.xr[a..a + l], &self.h));
            oi.push(dot8(&self.xi[a..a + l], &self.h));
            self.next_k += 1;
        }
        // keep the last l-1 inputs
        let drop = self.xr.len() - (l - 1);
        self.xr.drain(..drop);
        self.xi.drain(..drop);
        self.first += drop as i64;
        k0
    }
}

/// Σ x[t]·h[t] in 8 lanes (lane q: the taps t ≡ q mod 8, in order), the lanes summed, then the
/// taps past the last whole 8 (x and h of one length).
#[inline(always)]
fn dot8(x: &[f32], h: &[f32]) -> f32 {
    let l = x.len().min(h.len());
    let (x, h) = (&x[..l], &h[..l]);
    let mut s = [0f32; 8];
    for (cx, ch) in x.chunks_exact(8).zip(h.chunks_exact(8)) {
        for q in 0..8 {
            s[q] += cx[q] * ch[q];
        }
    }
    let rem = l - l % 8;
    let mut t = s.iter().sum::<f32>();
    for q in rem..l {
        t += x[q] * h[q];
    }
    t
}

/// One FM sound subcarrier in the receiver (from the sound-IF band).
struct SubRx {
    /// Offset of this subcarrier from the extracted band centre (Hz).
    off: f64,
    dec: DecimC,
    prev: (f32, f32),
    deemph: Biquad,
    de_g: f32,
    alp: [Biquad; 3],
    hp_x: f32,
    hp_y: f32,
    dem: Vec<f32>,
    /// Global output index (decimator k) of dem[0].
    dem_first: i64,
    tr: Vec<f32>,
    ti: Vec<f32>,
    or: Vec<f32>,
    oi: Vec<f32>,
}

impl SubRx {
    fn new(off: f64, rs: f64, emph_mode: usize) -> Self {
        let rd = rs / D2 as f64;
        // channel filter ≈ ±70 kHz flat, ≈ −70 dB from ±115 kHz
        let taps = ((5.6 * rs / 46e3) as usize) | 1;
        let h = lowpass(92e3, rs, taps);
        let (deemph, de_g) = audio_deemph(emph_mode, rd);
        SubRx {
            off,
            dec: DecimC::new(h),
            prev: (0.0, 0.0),
            deemph,
            de_g,
            alp: [
                Biquad::lowpass(15_000.0, 0.5176, rd),
                Biquad::lowpass(15_000.0, std::f64::consts::FRAC_1_SQRT_2, rd),
                Biquad::lowpass(15_000.0, 1.9319, rd),
            ],
            hp_x: 0.0,
            hp_y: 0.0,
            dem: Vec::new(),
            dem_first: 0,
            tr: Vec::new(),
            ti: Vec::new(),
            or: Vec::new(),
            oi: Vec::new(),
        }
    }

    /// Process sound-IF samples (global index `n0` of sr[0], rate rs).
    fn run(&mut self, sr: &[f32], si: &[f32], n0: u64, rs: f64, dev: f64) {
        // mixer: x · e^{-j2π off n/rs}, exact phasor per 1024 then recurrence
        self.tr.clear();
        self.ti.clear();
        self.tr.extend_from_slice(sr);
        self.ti.extend_from_slice(si);
        let cps = self.off / rs;
        let (ss, sc) = (-2.0 * PI * cps).sin_cos();
        let (ss, sc) = (ss as f32, sc as f32);
        self.tr
            .chunks_mut(1024)
            .zip(self.ti.chunks_mut(1024))
            .enumerate()
            .for_each(|(c, (r, i))| {
                let p0 = frac64((n0 + (c * 1024) as u64) as f64 * cps);
                let (s0, c0) = (-2.0 * PI * p0).sin_cos();
                let (mut cr, mut ci) = (c0 as f32, s0 as f32);
                for k in 0..r.len() {
                    let (a, b) = (r[k], i[k]);
                    r[k] = a * cr - b * ci;
                    i[k] = a * ci + b * cr;
                    let t = cr * sc - ci * ss;
                    ci = cr * ss + ci * sc;
                    cr = t;
                }
            });
        // the decimator's global input index must match n0
        debug_assert!(self.dec.first + self.dec.xr.len() as i64 == n0 as i64);
        let k0 = self.dec.run(&self.tr, &self.ti, &mut self.or, &mut self.oi);
        if self.dem.is_empty() {
            self.dem_first = k0;
        }
        let rd = rs / D2 as f64;
        let kf = (rd / dev) as f32;
        let hp_a = (1.0 - 2.0 * PI * 8.0 / rd) as f32;
        let (mut pr, mut pi) = self.prev;
        for (&i, &q) in self.or.iter().zip(&self.oi) {
            let mut y = dphi(pr, pi, i, q) * kf;
            pr = i;
            pi = q;
            y = self.de_g * self.deemph.tick(y);
            for b in self.alp.iter_mut() {
                y = b.tick(y);
            }
            let hy = hp_a * (self.hp_y + y - self.hp_x);
            self.hp_x = y;
            self.hp_y = hy;
            self.dem.push(hy);
        }
        self.prev = (pr, pi);
        if self.dem.len() > DEM_KEEP {
            let d = self.dem.len() - DEM_KEEP;
            self.dem.drain(..d);
            self.dem_first += d as i64;
        }
    }
}

/// The time constant of the plain emphasis modes (0: 75 µs, 2: 50 µs).
fn emph_tau(mode: usize) -> f64 {
    if mode == 2 {
        50e-6
    } else {
        75e-6
    }
}

/// Audio pre-emphasis at 48 kHz: (biquad, gain). 75 / 50 µs: unity LF, pole
/// at 18 kHz (as broadcast FM). J.17: (1 + jω/3000)/(1 + jω/(3000·√75)),
/// normalised to 0 dB at 800 Hz.
/// (48 kHz designs matched to the analog networks up to 15 kHz, as the
/// receiver's de-emphasis at R/128 is the analog inverse: `fm_preemph_48k`.)
fn audio_preemph(mode: usize) -> (Biquad, f32) {
    match mode {
        0 | 2 => (fm_preemph_48k(1.0 / (2.0 * PI * emph_tau(mode)), 18_000.0), 1.0),
        _ => {
            let (fz, fp) = (3000.0 / (2.0 * PI), 3000.0 * 75f64.sqrt() / (2.0 * PI));
            (fm_preemph_48k(fz, fp), (1.0 / j17_mag(fz, fp)) as f32)
        }
    }
}

fn j17_mag(fz: f64, fp: f64) -> f64 {
    let f = 800.0;
    ((1.0 + (f / fz).powi(2)) / (1.0 + (f / fp).powi(2))).sqrt()
}

fn audio_deemph(mode: usize, rate: f64) -> (Biquad, f32) {
    match mode {
        0 | 2 => (
            Biquad::lead_lag(18_000.0, 1.0 / (2.0 * PI * emph_tau(mode)), rate),
            1.0,
        ),
        _ => {
            let (fz, fp) = (3000.0 / (2.0 * PI), 3000.0 * 75f64.sqrt() / (2.0 * PI));
            (Biquad::lead_lag(fp, fz, rate), j17_mag(fz, fp) as f32)
        }
    }
}

// ---------------------------------------------------------------------------
// Receiver clamp (own sync slicer + keyed back-porch clamp)
// ---------------------------------------------------------------------------

struct Clamp {
    /// Current clamp correction (V), subtracted from the output.
    off: f32,
    /// Absolute index of the next input sample.
    abs: i64,
    last_edge: i64,
    /// Last 4 corrected samples of the previous block (sync slicer history).
    hist: [f32; 4],
    /// Pending measurement: sync edge (absolute index).
    edge: Option<i64>,
    tip: (f32, u32),
    por: (f32, u32),
}

impl Clamp {
    fn new() -> Self {
        Clamp {
            off: 0.0,
            abs: 0,
            last_edge: i64::MIN / 2,
            hist: [0.0; 4],
            edge: None,
            tip: (0.0, 0),
            por: (0.0, 0),
        }
    }

    /// Clamp a block in place. `w`: (tip0, tip1, porch0, porch1) sample
    /// offsets after the sync edge. Work is proportional to the edge search
    /// (≈ 15 % of each line after the 0.85 H hold-off) plus the windows.
    fn run(&mut self, x: &mut [f32], s: &Standard, k: f32, w: (i64, i64, i64, i64)) {
        let thr = 0.5 * s.v_sync;
        let sync_amp = -s.v_sync;
        let hold = (0.85 * s.spl as f64) as i64;
        let (t0, t1, p0, p1) = w;
        let n = x.len();
        let base = self.abs;
        let mut i = 0usize; // scan position
        let mut seg = 0usize; // x[..seg] already corrected
        loop {
            if let Some(e) = self.edge {
                // accumulate the windows inside [i, lim)
                let end = e + p1 - base;
                let lim = end.clamp(i as i64, n as i64) as usize;
                for (a, b, acc) in [(t0, t1, &mut self.tip), (p0, p1, &mut self.por)] {
                    let lo = (e + a - base).clamp(i as i64, lim as i64) as usize;
                    let hi = (e + b - base).clamp(lo as i64, lim as i64) as usize;
                    acc.0 += x[lo..hi].iter().sum::<f32>();
                    acc.1 += (hi - lo) as u32;
                }
                i = lim;
                if end > n as i64 {
                    break;
                }
                let end = end.max(seg as i64) as usize;
                for v in &mut x[seg..end] {
                    *v -= self.off;
                }
                seg = end;
                // raw window means; porch − tip ≈ sync amplitude validates
                let tip = self.tip.0 / self.tip.1.max(1) as f32;
                let por = self.por.0 / self.por.1.max(1) as f32;
                let a = por - tip;
                if a > 0.5 * sync_amp && a < 1.6 * sync_amp {
                    self.off += k * (por - self.off);
                }
                self.edge = None;
                self.tip = (0.0, 0);
                self.por = (0.0, 0);
                continue;
            }
            // search the next falling sync edge (4-sample average < 50 % sync)
            let st = (self.last_edge + hold - base).max(i as i64) as usize;
            if st >= n {
                break;
            }
            let (off, hist, xs) = (self.off, &self.hist, &*x);
            let corr = |j: i64| -> f32 {
                if j < 0 {
                    hist[(4 + j).max(0) as usize]
                } else if (j as usize) < seg {
                    xs[j as usize]
                } else {
                    xs[j as usize] - off
                }
            };
            // the 4-sample average, each sample corrected once (v0.8.130: it was corrected four
            // times; the same sum in the same order: c[0] the newest)
            let j0 = st as i64;
            let mut c = [corr(j0 - 1), corr(j0 - 2), corr(j0 - 3), corr(j0 - 4)];
            let mut prev = 0.25 * (c[0] + c[1] + c[2] + c[3]);
            let mut found = None;
            for j in st..n {
                c = [corr(j as i64), c[0], c[1], c[2]];
                let l = 0.25 * (c[0] + c[1] + c[2] + c[3]);
                if prev >= thr && l < thr {
                    found = Some(j);
                    break;
                }
                prev = l;
            }
            match found {
                Some(j) => {
                    self.last_edge = base + j as i64;
                    self.edge = Some(base + j as i64);
                    i = j + 1;
                }
                None => {
                    // no edge: keep scanning from the end next time
                    self.last_edge = self.last_edge.max(base + n as i64 - hold - 1);
                    break;
                }
            }
        }
        for v in &mut x[seg..] {
            *v -= self.off;
        }
        for q in 0..4 {
            let j = n as i64 - 4 + q as i64;
            self.hist[q] = if j >= 0 {
                x[j as usize]
            } else {
                self.hist[(q as i64 + n as i64).min(3) as usize]
            };
        }
        self.abs += n as i64;
    }
}

// ---------------------------------------------------------------------------
// Engine (everything that depends on the standard and the RF rate)
// ---------------------------------------------------------------------------

#[derive(Clone, Copy, PartialEq)]
struct FKey {
    dev: f32,
    pre: bool,
    tp: usize,
    rx: usize,
    amode: usize,
    aemph: usize,
    /// (v0.8.130) The receiver's video polarity set for a C-band LNB: it
    /// negates its video (a C-band LNB's comes out inverted).
    neg: bool,
}

struct Engine {
    /// Oversampling factor (2, 2.25, 2.5, 3, 4), RF rate R = U·fs.
    u: f64,
    r: f64,
    nr: usize,
    ovr: usize,
    hopr: usize,
    ns: usize,
    fwd_nf: Arc<dyn Fft<f32>>,
    inv_nf: Arc<dyn Fft<f32>>,
    fwd_nr: Arc<dyn Fft<f32>>,
    inv_nr: Arc<dyn Fft<f32>>,
    inv_ns: Arc<dyn Fft<f32>>,
    fwd_ns: Arc<dyn Fft<f32>>,
    /// (v0.8.130) The discriminator's interpolating IFFT (F·NR points).
    inv_nr2: Arc<dyn Fft<f32>>,
    scr_len: usize,
    key: Option<FKey>,
    noise_key: usize,
    kd: f64,
    v_mid: f32,
    h_tx: Vec<C>,
    h_tp: Vec<C>,
    h_rx: Vec<C>,
    h_fast: Vec<C>,
    h_v: Vec<C>,
    h_s: Vec<C>,
    /// Subcarrier interpolation filter (TX), unity gain, NS bins.
    hs_tx: Vec<C>,
    kc: usize,
    /// IF-filtered complex receiver noise at the discriminator's rate F·R
    /// (unit power).
    noise: Vec<C>,
    /// (v0.8.130) √(noise bandwidth of the IF filter / of the 27 MHz one) =
    /// √(B / 27 MHz) (the filters are one shape scaled): the noise table's
    /// scale for a C/N given in 27 MHz.
    noise_gain: f64,
    pn: Vec<f32>,
    // --- streams
    x_in: Vec<f32>,
    f_r: Vec<f32>,
    seg_tot: Vec<f32>,
    seg_base: Vec<f32>,
    ph_carry: f64,
    /// Carrier phase (cycles, frac) of the last OVR RF samples.
    ph_hist: Vec<f32>,
    t_r: Vec<f32>,
    t_i: Vec<f32>,
    /// The full (transponder → TWTA / interferer) path ran last frame, so
    /// the `t_r`/`t_i` history is current.
    full_on: bool,
    d: Vec<f32>,
    phi_cur: Vec<f32>,
    phi_prev: Vec<f32>,
    noff: Vec<u32>,
    pnoff: Vec<u32>,
    mom: Vec<(f32, f32)>,
    raw: Vec<f32>,
    snd_r: Vec<f32>,
    snd_i: Vec<f32>,
    fifo: Vec<f32>,
    hop_g: u64,
    clamp: Clamp,
    tx: Vec<SubTx>,
    /// (v0.8.130) The sound configuration the modulators were built for
    /// (mode, emphasis).
    aud_key: Option<(usize, usize)>,
    rx: Vec<SubRx>,
    /// (v0.8.130) Frames the sound stays silent (a receive chain just built:
    /// nothing comes out of it for its latency, then its start-up), then
    /// fades in.
    aud_hold: u32,
    aud_count: u64,
    cnr_db_est: f32,
    muted: bool,
    mute_gain: f32,
    rng: Rng,
    /// Propagation state: rain (slow) and scintillation (fast) random
    /// processes, dish-sway phase, LNB drift process, signal time (s).
    rain_y: f64,
    scint_y: f64,
    sway_ph: f64,
    drift_y: f64,
    /// Fade (dB) at the end of the last frame (start of this one); its rain
    /// part (the sky noise).
    fade_prev: f64,
    rain_prev: f64,
    /// Receiver filter (and combined fast filter) shifted for the LNB
    /// offset: (shift in bins, h_rx', h_fast').
    rx_shift: Option<(i64, Vec<C>, Vec<C>)>,
    /// Own random stream for propagation / interference (the receiver
    /// noise keeps its sequence whatever these knobs do).
    prop_rng: Rng,
    /// (v0.8.130) The last frame's live values (`live`), taken by `readout`.
    live: Option<Vec<f32>>,
}

impl Engine {
    fn new(s: &Standard, (un, ud): (usize, usize), salt: u64) -> Self {
        let u = un as f64 / ud as f64;
        let r = s.fs * u;
        let nr = NF * un / ud;
        let (ovr, hopr) = (OV * un / ud, HOP * un / ud);
        let ns = nr / DA;
        let mut pl = FftPlanner::<f32>::new();
        let fwd_nf = pl.plan_fft_forward(NF);
        let inv_nf = pl.plan_fft_inverse(NF);
        let fwd_nr = pl.plan_fft_forward(nr);
        let inv_nr = pl.plan_fft_inverse(nr);
        let inv_ns = pl.plan_fft_inverse(ns);
        let fwd_ns = pl.plan_fft_forward(ns);
        let inv_nr2 = pl.plan_fft_inverse(nr * DISC_OS);
        let scr_len = [&fwd_nf, &inv_nf, &fwd_nr, &inv_nr, &inv_ns, &fwd_ns, &inv_nr2]
            .iter()
            .map(|f| f.get_inplace_scratch_len())
            .max()
            .unwrap();
        // delay (fs samples) incl. hop buffering, padded to whole lines
        let d_f = D_TX + D_CH + D_RX;
        let lines = (d_f + HOP).div_ceil(s.spl);
        let prefill = lines * s.spl - d_f;
        // phase-noise increments: white unit Gaussian
        let mut rng = Rng(ntsc_base::dsp::salted(0x0DD5_A7E1_17E5_0001, salt));
        let pn = gauss_table(&mut rng, NOISE_LEN);
        Engine {
            u,
            r,
            nr,
            ovr,
            hopr,
            ns,
            fwd_nf,
            inv_nf,
            fwd_nr,
            inv_nr,
            inv_ns,
            fwd_ns,
            inv_nr2,
            scr_len,
            key: None,
            noise_key: usize::MAX,
            kd: 1.0,
            v_mid: 0.5 * (s.v_sync + s.v_white),
            h_tx: Vec::new(),
            h_tp: Vec::new(),
            h_rx: Vec::new(),
            h_fast: Vec::new(),
            h_v: Vec::new(),
            h_s: Vec::new(),
            hs_tx: Vec::new(),
            kc: 0,
            noise: Vec::new(),
            noise_gain: 1.0,
            pn,
            x_in: vec![0.0; OV],
            f_r: Vec::new(),
            seg_tot: Vec::new(),
            seg_base: Vec::new(),
            ph_carry: 0.0,
            ph_hist: vec![0.0; ovr],
            t_r: vec![0.0; ovr],
            t_i: vec![0.0; ovr],
            full_on: false,
            d: vec![0.0; ovr],
            phi_cur: Vec::new(),
            phi_prev: Vec::new(),
            noff: vec![0],
            pnoff: Vec::new(),
            mom: Vec::new(),
            raw: Vec::new(),
            snd_r: Vec::new(),
            snd_i: Vec::new(),
            fifo: vec![0.0; prefill],
            hop_g: 0,
            clamp: Clamp::new(),
            tx: Vec::new(),
            aud_key: None,
            rx: Vec::new(),
            aud_hold: 0,
            aud_count: 0,
            cnr_db_est: f32::NAN,
            muted: false,
            mute_gain: 0.0,
            rng: Rng(ntsc_base::dsp::salted(0x5A7E_11D7_E5EE_D001, salt)),
            rain_y: -2.0,
            scint_y: 0.0,
            sway_ph: 0.0,
            drift_y: 0.0,
            fade_prev: 0.0,
            rain_prev: 0.0,
            rx_shift: None,
            prop_rng: Rng(ntsc_base::dsp::salted(0x0FAD_E5EE_D5A7_0001, salt)),
            live: None,
        }
    }

    /// (Re)build the filters when parameters changed (streams are kept).
    fn update(&mut self, s: &Standard, p: &ParamSet) {
        let key = FKey {
            dev: p.get("dev_mhz"),
            pre: p.on("preemph"),
            tp: p.idx("tp_bw").min(TP_BW_HZ.len() - 1),
            rx: p.idx("rx_bw").min(RX_BW_HZ.len() - 1),
            amode: p.idx("audio_mode").min(AUDIO_SUBS.len() - 1),
            aemph: p.idx("audio_emph").min(AUDIO_EMPH.len() - 1),
            neg: p.idx("vid_pol") == 1,
        };
        if self.key == Some(key) {
            return;
        }
        self.key = Some(key);
        // h_rx / h_tp are rebuilt below: the LNB-shifted copies must be too
        // (they were cached on the shift alone)
        self.rx_shift = None;
        let (r, nr, ovr, u) = (self.r, self.nr, self.ovr, self.u);
        let subs: &[f64] = AUDIO_SUBS[key.amode];
        let vbw = video_bw(s, subs);
        self.kd = key.dev as f64 * 1e6;
        let em = ccir405(s.scan);
        let pre = key.pre;
        let kd = self.kd;
        let mut pl = FftPlanner::<f64>::new();
        // TX: U·(Kd/R)·P(f)·LPF(f), delay OVR/2, scaled 1/NR (unnormalised IFFT).
        let h = design_impulse(
            &mut pl,
            nr,
            r,
            ovr,
            ovr as f64 / 2.0,
            |f| {
                let l = 1.0 - taper(f.abs(), vbw, vbw + 1.0e6);
                let e = if pre {
                    emph(f, em)
                } else {
                    Complex64::new(1.0, 0.0)
                };
                e * (l * u * kd / r)
            },
            |t| tukey(t, ovr, ovr / 4, ovr / 4),
        );
        self.h_tx = to32(&spectrum(&mut pl, &h, nr, 1.0 / nr as f64));
        // Channel: transponder and receiver IF, each delay OVR/4, length OVR/2.
        let chan = |pl: &mut FftPlanner<f64>, bw: f64| {
            let (a, b) = (0.5 * bw * 0.92, 0.5 * bw * 1.08);
            design_impulse(
                pl,
                nr,
                r,
                ovr / 2,
                ovr as f64 / 4.0,
                |f| Complex64::new(1.0 - taper(f.abs(), a, b), 0.0),
                |t| tukey(t, ovr / 2, ovr / 8, ovr / 8),
            )
        };
        // (v0.8.130) the transponder's IMUX: the same edges, with a
        // self-equalised channel filter's group delay — flat over ±70 % of
        // the half-band, rising as (2f/B)^8 to IMUX_GD_36·36 MHz/B at the
        // band edges (the FM carrier's swing into it is converted to AM, which
        // the TWTA's AM/PM turns back into phase); the delay at the centre is
        // the filter's own (the picture keeps its place)
        let imux = |pl: &mut FftPlanner<f64>, bw: f64| {
            let (a, b) = (0.5 * bw * 0.92, 0.5 * bw * 1.08);
            let te = IMUX_GD_36 * 36e6 / bw;
            design_impulse(
                pl,
                nr,
                r,
                ovr / 2,
                ovr as f64 / 4.0,
                |f| {
                    let x = f / (0.5 * bw);
                    let ph = -2.0 * PI * te * f * x.powi(8) / 9.0;
                    Complex64::from_polar(1.0 - taper(f.abs(), a, b), ph)
                },
                |t| tukey(t, ovr / 2, ovr / 8, ovr / 8),
            )
        };
        let htp = imux(&mut pl, TP_BW_HZ[key.tp]);
        let hrx = chan(&mut pl, RX_BW_HZ[key.rx]);
        let stp = spectrum(&mut pl, &htp, nr, 1.0);
        let srx = spectrum(&mut pl, &hrx, nr, 1.0);
        let sc = 1.0 / nr as f64;
        self.h_tp = stp
            .iter()
            .map(|v| C::new((v.re * sc) as f32, (v.im * sc) as f32))
            .collect();
        self.h_rx = srx
            .iter()
            .map(|v| C::new((v.re * sc) as f32, (v.im * sc) as f32))
            .collect();
        self.h_fast = stp
            .iter()
            .zip(&srx)
            .map(|(a, b)| a * b * sc)
            .map(|v| C::new(v.re as f32, v.im as f32))
            .collect();
        // RX video: (R/Kd)·(1/P)·LPF, delay U·D_RX − ½ (discriminator half
        // sample), only the fs band is used (decimation). Negated when the
        // receiver's polarity does not match the LNB (the spectrum inverted
        // and not put right, or put "right" when it was not inverted).
        let pol = if key.neg { -1.0 } else { 1.0 };
        let h = design_impulse(
            &mut pl,
            nr,
            r,
            ovr,
            u * D_RX as f64 - 0.5,
            |f| {
                let l = 1.0 - taper(f.abs(), vbw, vbw + 0.9e6);
                let e = if pre {
                    Complex64::new(1.0, 0.0) / emph(f, em)
                } else {
                    Complex64::new(1.0, 0.0)
                };
                e * (l * r / kd * pol)
            },
            |t| tukey(t, ovr, (24.0 * u) as usize, (48.0 * u) as usize),
        );
        let hv = spectrum(&mut pl, &h, nr, 1.0 / nr as f64);
        self.h_v = (0..NF)
            .map(|k| {
                if k == NF / 2 {
                    C::new(0.0, 0.0)
                } else {
                    let kr = if k < NF / 2 { k } else { nr - NF + k };
                    C::new(hv[kr].re as f32, hv[kr].im as f32)
                }
            })
            .collect();
        // Sound IF band: centre = mean subcarrier frequency (bin aligned).
        let fc0 = subs.iter().sum::<f64>() / subs.len() as f64;
        let kc = (fc0 * nr as f64 / r).round() as usize;
        let fc = kc as f64 * r / nr as f64;
        self.kc = kc;
        let h = design_impulse(
            &mut pl,
            nr,
            r,
            ovr,
            ovr as f64 / 2.0,
            |f| Complex64::new(1.0 - taper((f - fc).abs(), 0.16e6, 0.5e6), 0.0),
            |t| tukey(t, ovr, ovr / 4, ovr / 4),
        );
        let hs = spectrum(&mut pl, &h, nr, 1.0);
        let ns = self.ns;
        let band = |sc: f64| -> Vec<C> {
            (0..ns)
                .map(|i| {
                    let kr = if i < ns / 2 { kc + i } else { kc + nr + i - ns } % nr;
                    C::new((hs[kr].re * sc) as f32, (hs[kr].im * sc) as f32)
                })
                .collect()
        };
        self.h_s = band(1.0 / nr as f64);
        self.hs_tx = band(1.0);
        // Noise table at the discriminator's rate F·R: white complex Gaussian
        // shaped by the receiver IF's response (circularly), normalised to unit
        // power (= the noise power in the IF).
        if self.noise_key != key.rx {
            self.noise_key = key.rx;
            let bw = RX_BW_HZ[key.rx];
            // (v0.8.130) C/N is given in 27 MHz: the noise in this filter is
            // its noise bandwidth's share of the 27 MHz filter's — B / 27 MHz,
            // the filters being one shape scaled (exactly 1 at 27 MHz)
            self.noise_gain = (bw / CNR_REF_HZ).sqrt();
            let rf = r * DISC_OS as f64;
            let (a, b) = (0.5 * bw * 0.92, 0.5 * bw * 1.08);
            let mut rng = Rng(0x1234_5678_9ABC_DEF1);
            let w = gauss_table(&mut rng, 2 * NOISE_LEN);
            let mut bb: Vec<Complex64> = (0..NOISE_LEN)
                .map(|k| {
                    let f = if k <= NOISE_LEN / 2 { k as f64 } else { k as f64 - NOISE_LEN as f64 } * rf / NOISE_LEN as f64;
                    Complex64::new(w[2 * k] as f64, w[2 * k + 1] as f64) * (1.0 - taper(f.abs(), a, b))
                })
                .collect();
            pl.plan_fft_inverse(NOISE_LEN).process(&mut bb);
            let pw = bb.iter().map(|c| c.norm_sqr()).sum::<f64>() / NOISE_LEN as f64;
            let g = 1.0 / pw.sqrt();
            self.noise = bb
                .iter()
                .map(|c| C::new((c.re * g) as f32, (c.im * g) as f32))
                .collect();
        }
        // Audio chains: the modulators (audio rate) rebuilt when the sound's
        // configuration changes; the receivers (at R/32) then too, and with
        // every new engine (another RF rate).
        let acfg = (key.amode, key.aemph);
        if self.aud_key != Some(acfg) {
            self.aud_key = Some(acfg);
            let aud_count = self.aud_count;
            self.tx = subs
                .iter()
                .map(|&f| {
                    let mut t = SubTx::new(f);
                    t.base = aud_count as i64 - AUD_KEEP as i64 - SINC2_DELAY;
                    let (b, g) = audio_preemph(key.aemph);
                    t.pre = b;
                    t.pre_g = g;
                    t
                })
                .collect();
            self.rx.clear();
        }
        if self.rx.is_empty() {
            let rs = r / DA as f64;
            // receiver: start at the current sound-IF sample index
            let n0 = self.hop_g * (self.hopr / DA) as u64;
            self.rx = subs
                .iter()
                .map(|&f| {
                    let mut x = SubRx::new(f - fc, rs, key.aemph);
                    let l = x.dec.h.len() as i64;
                    x.dec.first = n0 as i64 - (l - 1);
                    x.dec.next_k = (n0 as i64).div_euclid(D2 as i64) + 1;
                    x
                })
                .collect();
            // (v0.8.130) nothing comes out of a new chain for its latency, then
            // its start-up: the sound held silent two frames, then faded in (a
            // switch of the sound mode or emphasis clicked and dropped out)
            self.aud_hold = 2;
            self.mute_gain = 0.0;
        }
    }

    /// (v0.8.130) Continue the stream of `o`, the engine at the old RF rate
    /// (the IF or transponder filter, the oversampling changed): the input not
    /// yet modulated, the output not yet out, the clamp, the carrier's phase,
    /// the fades, the mute and the sound's modulators go on (a rebuild put out
    /// four lines of 0 V, reset the mute and clicked).
    fn carry_from(&mut self, o: Engine) {
        self.x_in = o.x_in;
        self.fifo = o.fifo;
        self.clamp = o.clamp;
        self.ph_carry = o.ph_carry;
        self.ph_hist.fill(o.ph_carry as f32);
        self.hop_g = o.hop_g;
        self.aud_count = o.aud_count;
        self.cnr_db_est = o.cnr_db_est;
        self.muted = o.muted;
        self.mute_gain = o.mute_gain;
        self.rain_y = o.rain_y;
        self.scint_y = o.scint_y;
        self.sway_ph = o.sway_ph;
        self.drift_y = o.drift_y;
        self.fade_prev = o.fade_prev;
        self.rain_prev = o.rain_prev;
        self.prop_rng = o.prop_rng;
        self.rng = o.rng;
        self.tx = o.tx;
        self.aud_key = o.aud_key;
    }
}

/// x[k] += g · table[(off + k) mod len] (two contiguous, vectorised runs).
fn add_wrapped(x: &mut [f32], table: &[f32], off: usize, g: f32) {
    let len = table.len();
    let a = (len - off).min(x.len());
    for (v, t) in x[..a].iter_mut().zip(&table[off..off + a]) {
        *v += g * t;
    }
    for (v, t) in x[a..].iter_mut().zip(table) {
        *v += g * t;
    }
}

fn gauss_table(rng: &mut Rng, n: usize) -> Vec<f32> {
    let mut u = || ((rng.next_u64() >> 11) as f64 + 0.5) / (1u64 << 53) as f64;
    let mut v = Vec::with_capacity(n + 1);
    while v.len() < n {
        let (r, a) = ((-2.0 * u().ln()).sqrt(), 2.0 * PI * u());
        v.push((r * a.cos()) as f32);
        v.push((r * a.sin()) as f32);
    }
    v.truncate(n);
    v
}

// ---------------------------------------------------------------------------
// The stage
// ---------------------------------------------------------------------------

pub struct Satellite {
    p: ParamSet,
    std: Standard,
    eng: Option<Engine>,
    /// Noise salt (`Stage::set_salt`).
    salt: u64,
}

impl Satellite {
    pub fn new(std: &Standard) -> Self {
        // (v0.8.130) in the face's order, grouped as its blocks (the settings
        // are saved by key: the order is free)
        let g_up = "Uplink";
        let g_sat = "Satellite";
        let g_dn = "Downlink (path, interference)";
        let g_lnb = "Dish & LNB";
        let g_rx = "Receiver";
        let v = vec![
            Param::choice("audio_mode", "Sound subcarriers", AUDIO_MODES, 1).in_group(g_up),
            Param::toggle("preemph", "CCIR 405 video pre-emphasis", true).in_group(g_up),
            Param::choice("audio_emph", "Sound pre-emphasis (and the receiver's de-emphasis)", AUDIO_EMPH, 0).in_group(g_up),
            Param::float("dev_mhz", "Video deviation (p-p for 1 V at pre-emphasis cross-over)", 4.0, 30.0, 16.0, "MHz").in_group(g_up),
            Param::float("disp_mhz", "Energy dispersal (p-p, frame-rate triangle)", 0.0, 4.0, 2.0, "MHz").in_group(g_up),
            Param::float("sub_mhz", "Subcarrier injection (main carrier deviation p-p, each)", 0.2, 4.0, 1.5, "MHz").in_group(g_up),
            Param::float("sub_dev_khz", "Subcarrier FM deviation (peak, full-scale audio)", 10.0, 150.0, 50.0, "kHz").in_group(g_up),
            Param::float("aud_drive_db", "Audio drive into the subcarriers", -12.0, 12.0, 0.0, "dB").in_group(g_up),
            Param::choice("tp_bw", "Transponder bandwidth (IMUX)", TP_BW, 3).in_group(g_sat),
            Param::float("twta_ampm", "TWTA AM/PM conversion (0 = TWTA off)", 0.0, 8.0, 0.0, "°/dB").in_group(g_sat),
            Param::float("intf_db", "Interferer (cross-pol / adjacent transponder) level re carrier (-100 = off)", -100.0, 0.0, -100.0, "dB").in_group(g_sat),
            Param::float("intf_mhz", "Interferer frequency offset", -20.0, 20.0, 14.75, "MHz").in_group(g_sat),
            // (v0.8.130: was `cnr_db`, the C/N in the receiver's IF — presets
            // migrate: `preset.rs`)
            Param::float("cnr27_db", "Carrier-to-noise ratio (clear sky, in 27 MHz)", 0.0, 40.0, 20.0, "dB").in_group(g_dn),
            // propagation / interference (all off by default)
            Param::float("rain_db", "Rain fade (deepest)", 0.0, 20.0, 0.0, "dB").in_group(g_dn),
            Param::log("rain_s", "Rain fade time scale", 1.0, 120.0, 20.0, "s").in_group(g_dn),
            Param::float("scint_db", "Scintillation (fast fading, rms)", 0.0, 6.0, 0.0, "dB").in_group(g_dn),
            Param::float("ti_db", "Terrestrial microwave interference (CW) re carrier (-100 = off)", -100.0, 0.0, -100.0, "dB").in_group(g_dn),
            Param::float("ti_mhz", "Terrestrial interference offset", -15.0, 15.0, 3.0, "MHz").in_group(g_dn),
            Param::float("imp_rate", "Impulse interference (radar / ignition) rate", 0.0, 500.0, 0.0, "/s").in_group(g_dn),
            Param::float("imp_db", "Impulse level re carrier (in 27 MHz)", -20.0, 20.0, 0.0, "dB").in_group(g_dn),
            Param::choice("lnb_band", "LNB band (C band: the LO above the signal inverts the spectrum)", LNB_BAND, 0).in_group(g_lnb),
            Param::float("wind_db", "Dish sway in wind (depth)", 0.0, 10.0, 0.0, "dB").in_group(g_lnb),
            Param::log("wind_hz", "Dish sway rate", 0.05, 4.0, 0.5, "Hz").in_group(g_lnb),
            Param::float("lnb_pn_dbc", "LNB phase noise L(10 kHz) (-100 = off)", -100.0, -40.0, -80.0, "dBc/Hz").in_group(g_lnb),
            Param::float("lnb_off_mhz", "LNB offset / receiver mistuning", -6.0, 6.0, 0.0, "MHz").in_group(g_lnb),
            Param::float("lnb_drift_mhz", "LNB drift (slow thermal wander, max)", 0.0, 4.0, 0.0, "MHz").in_group(g_lnb),
            Param::choice("rx_bw", "Receiver IF bandwidth", RX_BW, 2).in_group(g_rx),
            Param::choice("vid_pol", "Receiver video polarity (its band switch: set for the LNB's band)", VID_POL, 0).in_group(g_rx),
            Param::choice("os", "RF oversampling (Auto: R ≥ 1.15 × the narrower filter, ≥ the IF filter's width, ≥ 30 MHz)", OS_CHOICES, 0).in_group(g_rx),
            Param::log("clamp_lines", "Clamp time constant (large = weak clamp)", 0.1, 5000.0, 0.5, "lines").in_group(g_rx),
            Param::float("mute_db", "Audio mute below estimated C/N (in the IF)", 0.0, 15.0, 5.0, "dB").in_group(g_rx),
        ];
        Satellite {
            p: ParamSet::new(v),
            std: std.clone(),
            eng: None,
            salt: 0,
        }
    }

    /// Oversampling factor as a ratio (un/ud): `pick_u`.
    fn choose_u(&self) -> (usize, usize) {
        pick_u(&self.p, self.std.fs)
    }
}

/// Oversampling factor as a ratio (un/ud): Auto picks the smallest of
/// 2, 2.25, 2.5, 3, 4 with R ≥ 1.15 × the narrower filter (the carrier's
/// spectrum generated at R folds little into the band), R ≥ the IF filter's
/// full width (1.08 × its bandwidth) and R ≥ 30 MHz.
fn pick_u(p: &ParamSet, fs: f64) -> (usize, usize) {
    const US: [(usize, usize); 5] = [(2, 1), (9, 4), (5, 2), (3, 1), (4, 1)];
    match p.idx("os") {
        k @ 1..=5 => US[k - 1],
        _ => {
            let rx = RX_BW_HZ[p.idx("rx_bw").min(RX_BW_HZ.len() - 1)];
            let bw = TP_BW_HZ[p.idx("tp_bw").min(TP_BW_HZ.len() - 1)].min(rx);
            // (v0.8.130) and the IF filter whole (its noise, an interferer in
            // it): a 36 MHz IF behind a 27 MHz transponder was cut at ±R/2
            let need = (1.15 * bw).max(1.08 * rx).max(30e6);
            *US.iter().find(|&&(n, d)| fs * n as f64 / d as f64 >= need).unwrap_or(&(4, 1))
        }
    }
}

/// The video bandwidth: the standard's luma bandwidth, widened to pass the
/// chroma (NTSC-4.43), kept ≥ 1.2 MHz below the lowest subcarrier.
fn video_bw(s: &Standard, subs: &[f64]) -> f64 {
    s.luma_bw.max(s.fsc + 0.6e6).min(subs[0] - 1.2e6)
}

/// (v0.8.130) The FM threshold of the receiver's discriminator: the C/N in
/// its IF (dB) under which clicks (sparklies) take over from the smooth
/// triangular FM noise.
pub const THRESHOLD_DB: f64 = 10.0;

/// (v0.8.130) The stage's live values (`Stage::readout`), for the inspector.
pub mod live {
    /// The receiver's C/N estimate (dB, in its IF) and its sound mute (1 = muted).
    pub const CNR: usize = 0;
    pub const MUTED: usize = 1;
    pub const LEN: usize = MUTED + 1;
}

/// (v0.8.130) What the settings make of the link, for the inspector's Module tab.
pub struct Figures {
    /// Video bandwidth (Hz).
    pub video_bw: f64,
    /// The carrier's Carson bandwidth (Hz): deviation p-p (the video's at
    /// the cross-over + the dispersal) + 2 × the video band.
    pub carson: f64,
    /// Transponder and receiver IF filters (Hz).
    pub tp_bw: f64,
    pub rx_bw: f64,
    /// The clear-sky C/N in the receiver's IF (dB).
    pub cnr_if: f64,
    /// The C/N in the IF at the deepest fade the settings allow (rain at its
    /// deepest with its sky noise, the sway's full depth, scintillation at
    /// 2σ), dB; None with no fade set.
    pub cnr_fade: Option<f64>,
    /// The sound subcarriers (Hz), their emphasis; the deviation the
    /// modulators put out (Hz, `sub_dev_khz` × the drive).
    pub subs: &'static [f64],
    pub emph: &'static str,
    pub sub_dev_tx: f64,
    /// A C-band LNB; the receiver's polarity set for it.
    pub cband: bool,
    pub rx_cband: bool,
    /// The simulation's RF rate (Hz).
    pub rf_rate: f64,
}

pub fn figures(p: &ParamSet, s: &Standard) -> Figures {
    let subs = AUDIO_SUBS[p.idx("audio_mode").min(AUDIO_SUBS.len() - 1)];
    let vbw = video_bw(s, subs);
    let rx_bw = RX_BW_HZ[p.idx("rx_bw").min(RX_BW_HZ.len() - 1)];
    let (un, ud) = pick_u(p, s.fs);
    let cband = p.idx("lnb_band") == 1;
    // (the filters are one shape scaled: their noise bandwidths go as their widths)
    let cnr_if = p.get("cnr27_db") as f64 + 10.0 * (CNR_REF_HZ / rx_bw).log10();
    let rain = p.get("rain_db") as f64;
    let deep = rain + p.get("wind_db") as f64 + 2.0 * p.get("scint_db") as f64;
    let t_sys = if cband { T_SYS_C } else { T_SYS_KU };
    let sky = 10.0 * (1.0 + T_RAIN * (1.0 - 10f64.powf(-rain / 10.0)) / t_sys).log10();
    Figures {
        video_bw: vbw,
        carson: (p.get("dev_mhz") + p.get("disp_mhz")) as f64 * 1e6 + 2.0 * vbw,
        tp_bw: TP_BW_HZ[p.idx("tp_bw").min(TP_BW_HZ.len() - 1)],
        rx_bw,
        cnr_if,
        cnr_fade: (deep > 0.0).then(|| cnr_if - deep - sky),
        subs,
        emph: ["75 µs", "J.17", "50 µs"][p.idx("audio_emph").min(AUDIO_EMPH.len() - 1)],
        sub_dev_tx: p.get("sub_dev_khz") as f64 * 1e3 * 10f64.powf(p.get("aud_drive_db") as f64 / 20.0),
        cband,
        rx_cband: p.idx("vid_pol") == 1,
        rf_rate: s.fs * un as f64 / ud as f64,
    }
}

impl Stage for Satellite {
    fn inputs(&self) -> &'static [&'static str] {
        &[wire::VIDEO, wire::AUDIO]
    }
    fn params(&self) -> &ParamSet {
        &self.p
    }
    fn params_mut(&mut self) -> &mut ParamSet {
        &mut self.p
    }
    fn reset(&mut self, std: &Standard) {
        self.std = std.clone();
        self.eng = None;
    }

    fn set_salt(&mut self, salt: u64) {
        self.salt = salt;
        self.eng = None;
    }

    fn readout(&mut self) -> Option<Vec<f32>> {
        self.eng.as_mut().and_then(|e| e.live.take())
    }

    fn process(&mut self, ctx: &Ctx, b: &mut Block) {
        if ctx.std.system != self.std.system || ctx.std.setup != self.std.setup {
            self.std = ctx.std.clone();
            self.eng = None;
        }
        let u = self.choose_u();
        if self
            .eng
            .as_ref()
            .is_none_or(|e| e.u != u.0 as f64 / u.1 as f64)
        {
            let mut e = Engine::new(&self.std, u, self.salt);
            // (v0.8.130) another RF rate mid-stream: the stream goes on
            if let Some(o) = self.eng.take() {
                e.carry_from(o);
            }
            self.eng = Some(e);
        }
        let eng = self.eng.as_mut().unwrap();
        eng.update(&self.std, &self.p);
        eng.run(&self.std, &self.p, ctx, b);
    }
}

/// e^{±j2π·k·m/nr} (exact modular phase).
fn bin_rot(k: usize, m: u64, nr: usize, sign: f64) -> C {
    let ph = ((k as u128 * m as u128) % nr as u128) as f64 / nr as f64;
    let (sn, cs) = (sign * 2.0 * PI * ph).sin_cos();
    C::new(cs as f32, sn as f32)
}

impl Engine {
    fn run(&mut self, s: &Standard, p: &ParamSet, ctx: &Ctx, b: &mut Block) {
        let n = b.video.len();
        let fs = s.fs;
        let (u, r, nr, ovr, hopr, ns) = (self.u, self.r, self.nr, self.ovr, self.hopr, self.ns);
        let v_mid = self.v_mid;
        let stereo = self.tx.len() == 2;
        let scr_len = self.scr_len;
        let zero = C::new(0.0, 0.0);
        // A non-finite input sample (bad upstream patch) passes the clamps
        // and would latch into the modulators' phase accumulators and
        // pre-emphasis (and through NaN clicks the receiver's filters)
        // until reset: they read it as 0. The modulator inputs are also
        // limited to ±64 V (far beyond any signal), so the FFTs and phase
        // sums cannot overflow either. (v0.8.130: the video as it enters the
        // modulator's input buffer, in the same pass — section 1.)
        let fin = |v: f32| if v.is_finite() { v.clamp(-64.0, 64.0) } else { 0.0 };
        for x in [&mut b.audio, &mut b.audio_r] {
            for v in x.iter_mut() {
                *v = fin(*v);
            }
        }

        // ---------------------------------------------------------------
        // 0. Audio → subcarrier modulators (pre-emphasis, phase integration)
        // ---------------------------------------------------------------
        let sub_dev = p.get("sub_dev_khz") as f64 * 1e3;
        // audio drive: the subcarrier modulators get louder (over-deviation
        // when hot); the receivers still expect the nominal deviation
        let sub_dev_tx = sub_dev * 10f64.powf(p.get("aud_drive_db") as f64 / 20.0);
        {
            let (l, rr) = (
                &b.audio,
                if b.audio_r.len() == b.audio.len() {
                    &b.audio_r
                } else {
                    &b.audio
                },
            );
            if stereo {
                self.tx[0].push(l, sub_dev_tx);
                self.tx[1].push(rr, sub_dev_tx);
            } else {
                let mono: Vec<f32> = l
                    .iter()
                    .zip(rr.iter())
                    .map(|(a, c)| 0.5 * (a + c))
                    .collect();
                self.tx[0].push(&mono, sub_dev_tx);
            }
        }

        // ---------------------------------------------------------------
        // 1. Input, hop count (hop h covers fs samples [g·HOP, (g+1)·HOP))
        // ---------------------------------------------------------------
        self.x_in.extend(b.video.iter().map(|&v| fin(v) - v_mid));
        let hn = (self.x_in.len() - OV) / HOP;
        let mt = hn * hopr;
        let g0 = self.hop_g;
        let gr0 = g0 * hopr as u64; // first RF sample of this frame (global)
        let sl = hopr / SEGS;
        let sh = hopr / DA; // sound-IF samples per hop
        self.f_r.resize(mt, 0.0);
        self.seg_tot.resize(hn * SEGS, 0.0);

        // ---------------------------------------------------------------
        // 2. TX: video LPF + pre-emphasis + upsampling and the sound
        //    subcarriers, all in one IFFT per hop pair; then dispersal and
        //    local prefix sums (instantaneous frequency → phase).
        // ---------------------------------------------------------------
        let nframe = s.samples_per_frame() as f64;
        let disp_amp = (p.get("disp_mhz") as f64 * 0.5e6 / r) as f32;
        let sub_amp = (p.get("sub_mhz") as f64 * 0.5e6 / r) as f32;
        // RF sample m ↔ content fs index m/U − D_TX; its audio position:
        let ra = AUDIO_RATE / r;
        let e0 = -(D_TX as f64) / fs * AUDIO_RATE - TX_LAT;
        let kc = self.kc;
        {
            let (x_in, h_tx, hs_tx, tx) = (&self.x_in, &self.h_tx, &self.hs_tx, &self.tx);
            let (fwd, inv, fwd_ns) = (&self.fwd_nf, &self.inv_nr, &self.fwd_ns);
            self.f_r
                .par_chunks_mut(2 * hopr)
                .zip(self.seg_tot.par_chunks_mut(2 * SEGS))
                .enumerate()
                .for_each(|(pi, (out, st))| {
                    // ((v0.8.158) the thread's kept buffers: `hop_scratch`)
                    hop_scratch(nr, hopr, ns, scr_len, |HopBufs { buf, scr, sa: ba, sb: bb, .. }| {
                        let h0 = 2 * pi;
                        let two = out.len() > hopr;
                        let xa = &x_in[h0 * HOP..h0 * HOP + NF];
                        if two {
                            let xb = &x_in[(h0 + 1) * HOP..(h0 + 1) * HOP + NF];
                            for k in 0..NF {
                                buf[k] = C::new(xa[k], xb[k]);
                            }
                        } else {
                            for k in 0..NF {
                                buf[k] = C::new(xa[k], 0.0);
                            }
                        }
                        fwd.process_with_scratch(&mut buf[..NF], scr);
                        // fs band → RF grid (band-limited interpolation) × H_tx
                        for k in NF / 2 + 1..NF {
                            let kr = nr - NF + k;
                            buf[kr] = buf[k] * h_tx[kr];
                        }
                        buf[NF / 2..nr - NF / 2 + 1].fill(zero);
                        for k in 0..NF / 2 {
                            buf[k] *= h_tx[k];
                        }
                        // sound subcarriers: complex envelope at R/DA → FFT →
                        // placed at ±fc (real signal: Hermitian pair).
                        if sub_amp > 0.0 && !tx.is_empty() {
                            for (q, bq) in [&mut *ba, &mut *bb].into_iter().enumerate() {
                                bq.fill(zero);
                                if q == 1 && !two {
                                    continue;
                                }
                                let gs = gr0 + ((h0 + q) * hopr) as u64; // hop start (global RF)
                                let start = gs as i64 - ovr as i64; // block start (global RF)
                                for t in tx.iter() {
                                    t.env(
                                        bq,
                                        start / DA as i64,
                                        ra,
                                        e0,
                                        sub_dev_tx,
                                        sub_amp,
                                        kc as u64,
                                        nr as u64,
                                    );
                                }
                                fwd_ns.process_with_scratch(bq, scr);
                                let rot = bin_rot(kc, start.rem_euclid(nr as i64) as u64, nr, 1.0)
                                    * (0.5 / ns as f32);
                                for (v, hh) in bq.iter_mut().zip(hs_tx) {
                                    *v = *v * *hh * rot;
                                }
                            }
                            let j = C::new(0.0, 1.0);
                            for i in 0..ns {
                                let kp = if i < ns / 2 { kc + i } else { kc + nr + i - ns } % nr;
                                let km = nr - kp;
                                buf[kp] += ba[i] + j * bb[i];
                                buf[km] += ba[i].conj() + j * bb[i].conj();
                            }
                        }
                        inv.process_with_scratch(buf, scr);
                        // per hop (re = first, im = second): + energy dispersal
                        // (frame-rate triangle), local prefix sums in SEGS
                        // interleaved lanes (independent chains), fused.
                        let inc = (1.0 / (u * nframe)) as f32;
                        for (q, (o, stq)) in
                            out.chunks_mut(hopr).zip(st.chunks_mut(SEGS)).enumerate()
                        {
                            let g = gr0 + ((h0 + q) * hopr) as u64;
                            let pos = frac64((g as f64 / u - D_TX as f64) / nframe) as f32;
                            let z = &buf[ovr..ovr + hopr];
                            // dispersal per lane: linear inside a segment
                            // unless the triangle apex / frame wrap falls in it
                            let tri = |ph: f32| {
                                let ph = if ph >= 1.0 { ph - 1.0 } else { ph };
                                disp_amp * (1.0 - 4.0 * (ph - 0.5).abs())
                            };
                            let mut dv = [0f32; SEGS];
                            let mut ds = [0f32; SEGS];
                            let mut lin = true;
                            for sg in 0..SEGS {
                                let pa = pos + (sg * sl) as f32 * inc;
                                let pb = pa + sl as f32 * inc;
                                if (pa < 0.5) != (pb < 0.5) || (pa < 1.0) != (pb < 1.0) {
                                    lin = false;
                                }
                                dv[sg] = tri(pa);
                                ds[sg] = (tri(pa + inc) - tri(pa))
                                    .clamp(-4.0 * disp_amp * inc, 4.0 * disp_amp * inc);
                            }
                            if q == 0 {
                                for (v, c) in o.iter_mut().zip(z) {
                                    *v = c.re;
                                }
                            } else {
                                for (v, c) in o.iter_mut().zip(z) {
                                    *v = c.im;
                                }
                            }
                            if !lin {
                                for (idx, v) in o.iter_mut().enumerate() {
                                    *v += tri(pos + idx as f32 * inc);
                                }
                                ds = [0.0; SEGS];
                                dv = [0.0; SEGS];
                            }
                            let mut acc = [0f32; SEGS];
                            assert_eq!(o.len(), SEGS * sl);
                            let op = o.as_mut_ptr();
                            for i in 0..sl {
                                for sg in 0..SEGS {
                                    // SAFETY: sg·sl + i < SEGS·sl = o.len() (asserted above)
                                    unsafe {
                                        let pv = op.add(sg * sl + i);
                                        acc[sg] += *pv + dv[sg];
                                        dv[sg] += ds[sg];
                                        *pv = acc[sg];
                                    }
                                }
                            }
                            stq.copy_from_slice(&acc);
                        }
                    })
                });
        }
        self.x_in.drain(..hn * HOP);
        for t in self.tx.iter_mut() {
            t.trim();
        }

        // ---------------------------------------------------------------
        // 3. Phase carry (f64, per segment): φ = seg_base + local prefix
        // ---------------------------------------------------------------
        self.seg_base.clear();
        let mut c = self.ph_carry;
        for &t in &self.seg_tot {
            self.seg_base.push(c as f32);
            c = frac64(c + t as f64);
        }
        // (a NaN / out-of-range carry would stay out of [0, 1) for good
        // through frac64: reset it so a bad value never sticks)
        self.ph_carry = if c.abs() <= 1.0 { c } else { 0.0 };
        let intf_db = p.get("intf_db");
        let intf = intf_db > -99.5;
        let ampm = p.get("twta_ampm");
        // (v0.8.130: only the TWTA needs the transponder's own pass — the
        // interferer is added in the receiver's spectrum now)
        let full = ampm > 0.0;
        // (v0.8.130) a C-band LNB's LO is above the signal: everything it
        // converts comes out mirrored (the IF spectrum conjugated)
        let cband = p.idx("lnb_band") == 1;
        if intf {
            std::mem::swap(&mut self.phi_prev, &mut self.phi_cur);
            self.phi_cur.resize(mt, 0.0);
            let (f_r, sb) = (&self.f_r, &self.seg_base);
            self.phi_cur
                .par_chunks_mut(sl)
                .enumerate()
                .for_each(|(q, o)| {
                    let f = &f_r[q * sl..(q + 1) * sl];
                    for k in 0..sl {
                        let x = sb[q] + f[k];
                        o[k] = frac32(x);
                    }
                });
        } else {
            self.phi_prev.clear();
            self.phi_cur.clear();
        }

        // ---------------------------------------------------------------
        // 4. Channel. Carrier e^{j2πφ} is generated straight into the FFT
        //    buffer of each hop (incl. its overlap, from `ph_hist` before
        //    the frame start).
        // ---------------------------------------------------------------
        let cnr = p.get("cnr27_db") as f64;
        // (the C/N in 27 MHz → the noise in this IF filter)
        let sigma = (10f64.powf(-cnr / 20.0) * self.noise_gain) as f32;
        // --- propagation: carrier fade (dB) at the end of this frame. Rain:
        // slow random process (time scale rain_s) squashed into 0…rain_db;
        // scintillation: fast (0.3 s) zero-mean fluctuation; dish sway: a
        // sinusoid at wind_hz. The receiver's limiter keeps the carrier
        // level, so a fade raises the noise / interference relative to it.
        let dt_f = n as f64 / fs;
        {
            let ts = (p.get("rain_s") as f64).max(0.1);
            let a = (-dt_f / ts).exp();
            self.rain_y = a * self.rain_y + (1.0 - a * a).sqrt() * 1.5 * self.prop_rng.gauss() as f64;
            let a2 = (-dt_f / 0.3f64).exp();
            self.scint_y = a2 * self.scint_y + (1.0 - a2 * a2).sqrt() * self.prop_rng.gauss() as f64;
            self.sway_ph = (self.sway_ph + dt_f * p.get("wind_hz") as f64).fract();
            let a3 = (-dt_f / LNB_DRIFT_S).exp();
            self.drift_y = a3 * self.drift_y + (1.0 - a3 * a3).sqrt() * self.prop_rng.gauss() as f64;
        }
        let rain_end = p.get("rain_db") as f64 * 0.5 * (1.0 + (self.rain_y - 1.0).tanh());
        let fade_end = rain_end
            + p.get("scint_db") as f64 * self.scint_y
            + p.get("wind_db") as f64 * 0.5 * (1.0 - (2.0 * PI * self.sway_ph).cos());
        let fade_end = fade_end.max(-3.0);
        let (fade_start, rain_start) = (self.fade_prev, self.rain_prev);
        self.fade_prev = fade_end;
        self.rain_prev = rain_end;
        // per hop: the carrier's fade (its scale for the noise and the
        // receiver-side interference) and the thermal noise's — (v0.8.130)
        // rain also radiates: an absorber at ≈ 275 K adds T·(1 − 10^(−A/10))
        // to the system's noise temperature (C band ≈ 75 K, Ku ≈ 150 K: the
        // C/N falls by more than the fade)
        let t_sys = if cband { T_SYS_C } else { T_SYS_KU };
        let hop_fade: Vec<(f32, f32)> = (0..hn)
            .map(|h| {
                let w = (h as f64 + 0.5) / hn.max(1) as f64;
                let g = 10f64.powf((fade_start + (fade_end - fade_start) * w) / 20.0);
                let rn = rain_start + (rain_end - rain_start) * w;
                let sky = (1.0 + T_RAIN * (1.0 - 10f64.powf(-rn / 10.0)) / t_sys).sqrt();
                (g as f32, (g * sky) as f32)
            })
            .collect();
        // --- LNB offset / drift: the receiver's IF filter sits off the
        // carrier (whole FFT bins), the carrier runs into its skirt on one
        // side: sparklies / streaks of one polarity, earlier threshold
        let lnb = p.get("lnb_off_mhz") as f64 + p.get("lnb_drift_mhz") as f64 * self.drift_y.tanh();
        let shift = (lnb * 1e6 / r * nr as f64).round() as i64;
        let mi = nr as i64;
        // (a signed bin index, the bin `ks − d` came from, inside the band or none: a shifted
        // filter or spectrum does not wrap around ±R/2)
        let signed = |i: usize| if i < nr / 2 { i as i64 } else { i as i64 - mi };
        let src_of = |i: usize, d: i64| -> Option<usize> {
            let s = signed(i) - d;
            (s >= -(mi / 2) && s < mi / 2).then(|| s.rem_euclid(mi) as usize)
        };
        if shift == 0 {
            self.rx_shift = None;
        } else if self.rx_shift.as_ref().is_none_or(|x| x.0 != shift) {
            let hr: Vec<C> = (0..nr).map(|i| src_of(i, shift).map_or(zero, |s| self.h_rx[s])).collect();
            let sc = nr as f32; // h_tp, h_rx each carry 1/nr; the product once
            let hf: Vec<C> = self.h_tp.iter().zip(&hr).map(|(a, b)| a * b * sc).collect();
            self.rx_shift = Some((shift, hr, hf));
        }
        let rx_bw = RX_BW_HZ[self.key.map_or(2, |k| k.rx)];
        // --- terrestrial interference: a CW carrier at the receiver input,
        // through the receiver IF filter (a tone: its gain there), made at the
        // discriminator's rate (any offset in the IF); mirrored by a C-band LNB
        let ti_db = p.get("ti_db");
        let ti_cw = if ti_db > -99.5 {
            let fo = p.get("ti_mhz") as f64 * 1e6 * if cband { -1.0 } else { 1.0 };
            let (a, b) = (0.5 * rx_bw * 0.92, 0.5 * rx_bw * 1.08);
            let gain = 1.0 - taper((fo - shift as f64 * r / nr as f64).abs(), a, b);
            Some((fo / (r * DISC_OS as f64), (gain * 10f64.powf(ti_db as f64 / 20.0)) as f32))
        } else {
            None
        };
        // --- impulse interference (radar / ignition): short bursts of
        // wide-band noise at the receiver input, Poisson in time, the level
        // re the carrier in 27 MHz (as the thermal noise's)
        let imp_rate = p.get("imp_rate") as f64;
        let imp_amp = 10f32.powf(p.get("imp_db") / 20.0) * self.noise_gain as f32;
        let imp_len = (1.5e-6 * r * DISC_OS as f64).ceil() as usize; // ~1.5 µs bursts
        let mut imps: Vec<Vec<(usize, usize)>> = vec![Vec::new(); hn]; // (pos in hop, noise offset)
        if imp_rate > 0.0 {
            let lam = imp_rate * hopr as f64 / r;
            for v in imps.iter_mut() {
                let mut acc = self.prop_rng.uniform() as f64;
                while acc < lam {
                    v.push((
                        (self.prop_rng.next_u64() % (DISC_OS * hopr) as u64) as usize,
                        (self.prop_rng.next_u64() % NOISE_LEN as u64) as usize,
                    ));
                    acc += self.prop_rng.uniform() as f64 + 1e-9;
                }
            }
        }
        let pn_db = p.get("lnb_pn_dbc") as f64;
        let pn_sigma = if pn_db > -99.5 {
            // Wiener phase: S_φ(f) = c/(2πf)², L(10 kHz) = S_φ → per-sample
            // increment variance c/R (rad²) → cycles.
            let c = 10f64.powf(pn_db / 10.0) * (2.0 * PI * 1e4).powi(2);
            ((c / r).sqrt() / (2.0 * PI)) as f32
        } else {
            0.0
        };
        // --- the interferer (`intf_db`): its spectrum through its own
        // transponder (the IMUX's shape) and our IF, shifted `sb` bins (what
        // would cross ±R/2 dropped); its phase our programme's, `dl` late
        let intf_set = intf.then(|| {
            let fo = p.get("intf_mhz") as f64 * 1e6 * if cband { -1.0 } else { 1.0 };
            let sb = (fo / r * nr as f64).round() as i64;
            let g_i = 10f32.powf(intf_db / 20.0) * nr as f32;
            let hrx = self.rx_shift.as_ref().map_or(&self.h_rx, |x| &x.1);
            let hi: Vec<C> = (0..nr).map(|i| src_of(i, sb).map_or(zero, |s| self.h_tp[s] * hrx[i] * g_i)).collect();
            // programme delay: ≈ ½ frame + drift (unsynchronised)
            let dl = (u * (n / 2 + 7 * s.spl + 13) as f64) as usize + (u * ((ctx.frame as usize * 3) % s.spl) as f64) as usize;
            (sb, hi, dl)
        });
        let last = *self.noff.last().unwrap();
        self.noff.clear();
        self.noff.push(last);
        self.pnoff.clear();
        for _ in 0..hn {
            self.noff
                .push((self.rng.next_u64() % NOISE_LEN as u64) as u32);
            self.pnoff
                .push((self.rng.next_u64() % NOISE_LEN as u64) as u32);
        }
        let (f_r, seg_base, ph_hist) = (&self.f_r, &self.seg_base, &self.ph_hist);
        // buf[k] = e^{j2πφ(start + k)} (sgn −1: conjugated), start = frame-relative RF index
        // (may be < 0)
        let fill_phase = |buf: &mut [C], start: i64, sgn: f32| {
            let mut k = 0usize;
            let mut m = start;
            while k < buf.len() {
                if m < 0 {
                    let take = ((-m) as usize).min(buf.len() - k);
                    let hs = ovr - (-m) as usize;
                    for j in 0..take {
                        let (cc, sn) = sincos_cyc(ph_hist[hs + j]);
                        buf[k + j] = C::new(cc, sgn * sn);
                    }
                    k += take;
                    m += take as i64;
                } else {
                    let mu = m as usize;
                    let sg = mu / sl;
                    let take = ((sg + 1) * sl - mu).min(buf.len() - k);
                    let base = seg_base[sg];
                    let f = &f_r[mu..mu + take];
                    for (o, &x) in buf[k..k + take].iter_mut().zip(f) {
                        let (cc, sn) = sincos_cyc(base + x);
                        *o = C::new(cc, sgn * sn);
                    }
                    k += take;
                    m += take as i64;
                }
            }
        };
        if full && !self.full_on {
            // the path was off: its history is stale (from whenever it last
            // ran, possibly minutes ago): restart it at rest
            self.t_r[..ovr].fill(0.0);
            self.t_i[..ovr].fill(0.0);
        }
        self.full_on = full;
        if full {
            // transponder: IMUX → TWTA (the LNB, after the satellite, mirrors
            // a C-band signal later: not here)
            self.t_r.resize(ovr + mt, 0.0);
            self.t_i.resize(ovr + mt, 0.0);
            let kpm = (ampm as f64 * PI / 180.0 * 20.0 / std::f64::consts::LN_10) as f32;
            let (h_tp, fwd, inv) = (&self.h_tp, &self.fwd_nr, &self.inv_nr);
            let fill = &fill_phase;
            self.t_r[ovr..]
                .par_chunks_mut(hopr)
                .zip(self.t_i[ovr..].par_chunks_mut(hopr))
                .enumerate()
                .for_each(|(h, (tr, ti))| {
                    // ((v0.8.158) the thread's kept buffers: `hop_scratch`)
                    hop_scratch(nr, hopr, ns, scr_len, |HopBufs { buf, scr, .. }| {
                        fill(buf, (h * hopr) as i64 - ovr as i64, 1.0);
                        fwd.process_with_scratch(buf, scr);
                        for (v, hh) in buf.iter_mut().zip(h_tp) {
                            *v *= *hh;
                        }
                        inv.process_with_scratch(buf, scr);
                        let z = &buf[ovr..];
                        // TWTA at saturation: Saleh AM/AM + AM/PM
                        for k in 0..hopr {
                            let (x, y) = (z[k].re, z[k].im);
                            let r2 = x * x + y * y;
                            let g = 2.0 / (1.0 + r2); // A(r)/r
                            let lnr = (r2 - 1.0) / (r2 + 1.0); // ≈ ln r near r = 1
                            let (cp, sp) = sincos_cyc(kpm * lnr * (0.5 * std::f32::consts::FRAC_1_PI));
                            tr[k] = g * (x * cp - y * sp);
                            ti[k] = g * (x * sp + y * cp);
                        }
                    })
                });
        }
        // receiver: (the transponder·) IF filter (+ the interferer) in the
        // spectrum → (v0.8.130) interpolated F× (zero-padded IFFT: the
        // discriminator's sub-steps) + noise, the terrestrial carrier,
        // impulses at F·R → limiter / discriminator, F sub-steps summed per
        // RF sample (a phasor turning more than ½ cycle a sample near the IF's
        // edge, or round the origin in a click, is resolved)
        self.d.resize(ovr + mt, 0.0);
        self.mom.resize(hn, (0.0, 0.0));
        {
            let (tr, ti) = (&self.t_r, &self.t_i);
            let hf = match (&self.rx_shift, full) {
                (Some(x), true) => &x.1,
                (Some(x), false) => &x.2,
                (None, true) => &self.h_rx,
                (None, false) => &self.h_fast,
            };
            let (hop_fade, imps, ti_cw, intf_set) = (&hop_fade, &imps, ti_cw, &intf_set);
            let (fwd, inv2) = (&self.fwd_nr, &self.inv_nr2);
            let (nz, pn) = (&self.noise, &self.pn);
            let (noff, pnoff) = (&self.noff, &self.pnoff);
            let (phc, php) = (&self.phi_cur, &self.phi_prev);
            let fill = &fill_phase;
            let sgn = if cband { -1.0f32 } else { 1.0 };
            let nf = DISC_OS * nr;
            let n2 = DISC_OS * hopr;
            // the noise's rotation with the IF filter (LNB offset): cycles per F·R sample
            let rot_inc = shift as f64 / nf as f64;
            self.d[ovr..]
                .par_chunks_mut(hopr)
                .zip(self.mom.par_iter_mut())
                .enumerate()
                .for_each(|(h, (dd, mom))| {
                    // ((v0.8.158) the thread's kept buffers: `hop_scratch`)
                    hop_scratch(nr, hopr, ns, scr_len, |HopBufs { buf, b2, d2, scr, .. }| {
                        let a = h * hopr;
                        if full {
                            for k in 0..nr {
                                buf[k] = C::new(tr[a + k], sgn * ti[a + k]);
                            }
                        } else {
                            fill(buf, a as i64 - ovr as i64, sgn);
                        }
                        fwd.process_with_scratch(buf, scr);
                        for (v, hh) in buf.iter_mut().zip(hf) {
                            *v *= *hh;
                        }
                        if let Some((sb, hi, dl)) = intf_set {
                            // its phasors over this hop's buffer (b2's head as room)
                            let ib = &mut b2[..nr];
                            let m0 = a as i64 - ovr as i64 - *dl as i64;
                            for (k, o) in ib.iter_mut().enumerate() {
                                let mi = m0 + k as i64;
                                let ph = if mi >= 0 {
                                    phc[mi as usize]
                                } else {
                                    let q = php.len() as i64 + mi;
                                    if q >= 0 {
                                        php[q as usize]
                                    } else {
                                        0.0
                                    }
                                };
                                let (cc, sn) = sincos_cyc(ph);
                                *o = C::new(cc, sgn * sn);
                            }
                            fwd.process_with_scratch(ib, scr);
                            // shifted sb bins: continuous across hops with the
                            // block start's phase e^{j2π·sb·start/NR}
                            let start = (gr0 + a as u64) as i64 - ovr as i64;
                            let rot = bin_rot(sb.rem_euclid(nr as i64) as usize, start.rem_euclid(nr as i64) as u64, nr, 1.0);
                            for (k, v) in buf.iter_mut().enumerate() {
                                let s = (k as i64 - sb).rem_euclid(nr as i64) as usize;
                                *v += ib[s] * hi[k] * rot;
                            }
                        }
                        // zero-padded to F·NR (the Nyquist bin, under the IF's
                        // skirt, left out)
                        b2[..nr / 2].copy_from_slice(&buf[..nr / 2]);
                        b2[nr / 2..nf - nr / 2 + 1].fill(zero);
                        b2[nf - nr / 2 + 1..].copy_from_slice(&buf[nr / 2 + 1..]);
                        inv2.process_with_scratch(b2, scr);
                        // z[0] = the previous hop's last RF sample, z[F·k] = RF sample k of
                        // this hop; receiver-side additions in place
                        let z = &mut b2[DISC_OS * (ovr - 1)..DISC_OS * (ovr - 1) + n2 + 1];
                        let (g, gn) = hop_fade[h];
                        // F·R index of z[0] (global)
                        let g0 = DISC_OS as u64 * (gr0 + a as u64 - 1);
                        // receiver-side interference first (it fades with
                        // the carrier relative to it too)
                        if let Some((fr, gt)) = ti_cw {
                            let gt = gt * g;
                            let pb = frac64(g0 as f64 * fr) as f32;
                            let inc = fr as f32;
                            for (k, v) in z.iter_mut().enumerate() {
                                let (cc, sn) = sincos_cyc(frac32(pb + k as f32 * inc));
                                *v += gt * C::new(cc, sn);
                            }
                        }
                        // the noise (and the impulses, from the same table) follows the
                        // IF filter's offset: rotated with it
                        let rot0 = if shift != 0 {
                            let m = nf as i128;
                            ((shift as i128 * g0 as i128).rem_euclid(m) as f64 / m as f64) as f32
                        } else {
                            0.0
                        };
                        let rot = |k: usize| {
                            let (cc, sn) = sincos_cyc(rot0 + (k as f64 * rot_inc) as f32);
                            C::new(cc, sn)
                        };
                        for &(pos, off) in &imps[h] {
                            let am = imp_amp * g;
                            for j in 0..imp_len {
                                let k = pos + 1 + j;
                                if k > n2 {
                                    break;
                                }
                                // raised envelope over the burst
                                let e = (std::f32::consts::PI * j as f32 / imp_len as f32).sin();
                                let w = nz[(off + j) % NOISE_LEN] * (am * e * 2.0);
                                z[k] += if shift != 0 { w * rot(k) } else { w };
                            }
                        }
                        let sig = sigma * gn;
                        let np = (noff[h] as usize + n2 - 1) % NOISE_LEN;
                        let o = noff[h + 1] as usize;
                        if shift == 0 {
                            z[0] += nz[np] * sig;
                            let na = (NOISE_LEN - o).min(n2);
                            for (v, w) in z[1..1 + na].iter_mut().zip(&nz[o..o + na]) {
                                v.re += sig * w.re;
                                v.im += sig * w.im;
                            }
                            for (v, w) in z[1 + na..].iter_mut().zip(nz.iter()) {
                                v.re += sig * w.re;
                                v.im += sig * w.im;
                            }
                        } else {
                            z[0] += nz[np] * sig * rot(0);
                            for (k, v) in z[1..].iter_mut().enumerate() {
                                *v += nz[(o + k) % NOISE_LEN] * sig * rot(k + 1);
                            }
                        }
                        // limiter + discriminator at F·R, F sub-steps a sample
                        // (+ LNB phase-noise increments)
                        let (za, zb) = (&z[..n2], &z[1..]);
                        for ((d, a), b) in d2.iter_mut().zip(za).zip(zb) {
                            *d = dphi(a.re, a.im, b.re, b.im);
                        }
                        for (o, s) in dd.iter_mut().zip(d2.chunks_exact(DISC_OS)) {
                            *o = s.iter().sum();
                        }
                        if pn_sigma > 0.0 {
                            add_wrapped(dd, pn, pnoff[h] as usize, pn_sigma);
                        }
                        // envelope moments at the RF samples (subsampled: only an estimate)
                        let (mut p2, mut p4) = (0f32, 0f32);
                        let mut cnt = 0u32;
                        for c in z[DISC_OS..].iter().step_by(7 * DISC_OS) {
                            let m2 = c.re * c.re + c.im * c.im;
                            p2 += m2;
                            p4 += m2 * m2;
                            cnt += 1;
                        }
                        let cnt = cnt.max(1) as f32;
                        *mom = (p2 / cnt, p4 / cnt);
                    })
                });
        }
        // carrier phase history for the next frame
        if mt >= ovr {
            let mut h = vec![0f32; ovr];
            for (j, o) in h.iter_mut().enumerate() {
                let idx = mt - ovr + j;
                let x = seg_base[idx / sl] + f_r[idx];
                *o = frac32(x);
            }
            self.ph_hist = h;
        }

        // ---------------------------------------------------------------
        // 5. RX: video LPF + de-emphasis + decimation, sound-IF extraction.
        // ---------------------------------------------------------------
        self.raw.resize(hn * HOP, 0.0);
        self.snd_r.resize(hn * sh, 0.0);
        self.snd_i.resize(hn * sh, 0.0);
        {
            let (d, h_v, h_s) = (&self.d, &self.h_v, &self.h_s);
            let (fwd, inv_nf, inv_ns) = (&self.fwd_nr, &self.inv_nf, &self.inv_ns);
            let o_s = ovr / DA;
            self.raw
                .par_chunks_mut(2 * HOP)
                .zip(self.snd_r.par_chunks_mut(2 * sh))
                .zip(self.snd_i.par_chunks_mut(2 * sh))
                .enumerate()
                .for_each(|(pi, ((out, sr), si))| {
                    // ((v0.8.158) the thread's kept buffers: `hop_scratch`)
                    hop_scratch(nr, hopr, ns, scr_len, |HopBufs { buf, vb, sb, scr, .. }| {
                        let h0 = 2 * pi;
                        let two = out.len() > HOP;
                        let da = &d[h0 * hopr..h0 * hopr + nr];
                        if two {
                            let db = &d[(h0 + 1) * hopr..(h0 + 1) * hopr + nr];
                            for k in 0..nr {
                                buf[k] = C::new(da[k], db[k]);
                            }
                        } else {
                            for k in 0..nr {
                                buf[k] = C::new(da[k], 0.0);
                            }
                        }
                        fwd.process_with_scratch(buf, scr);
                        // video: fs band only (decimation R → fs)
                        for k in 0..NF {
                            let kr = if k < NF / 2 { k } else { nr - NF + k };
                            vb[k] = buf[kr] * h_v[k];
                        }
                        inv_nf.process_with_scratch(vb, scr);
                        for (j, o) in out[..HOP].iter_mut().enumerate() {
                            *o = vb[OV + j].re + v_mid;
                        }
                        if two {
                            for (j, o) in out[HOP..].iter_mut().enumerate() {
                                *o = vb[OV + j].im + v_mid;
                            }
                        }
                        // sound IF band (R/DA): separate the two packed real spectra
                        for q in 0..if two { 2 } else { 1 } {
                            for i in 0..ns {
                                let kr = if i < ns / 2 { kc + i } else { kc + nr + i - ns } % nr;
                                let za = buf[kr];
                                let zm = buf[(nr - kr) % nr].conj();
                                let v = if q == 0 {
                                    (za + zm) * 0.5
                                } else {
                                    let t = (za - zm) * 0.5;
                                    C::new(t.im, -t.re)
                                };
                                sb[i] = v * h_s[i];
                            }
                            inv_ns.process_with_scratch(sb, scr);
                            // phase reference e^{-j2π kc (G_h − OVR)/NR}
                            let gh = (g0 + (h0 + q) as u64) * hopr as u64 + (nr - ovr) as u64;
                            let rot = bin_rot(kc, gh, nr, -1.0);
                            for j in 0..sh {
                                let v = sb[o_s + j] * rot;
                                sr[q * sh + j] = v.re;
                                si[q * sh + j] = v.im;
                            }
                        }
                    })
                });
        }
        // keep the last OVR samples as history; the buffers keep their length
        // (the next frame overwrites everything after the history, so no
        // truncate + zero-filling resize of megabytes per frame)
        self.d.copy_within(mt..mt + ovr, 0);
        if full {
            for v in [&mut self.t_r, &mut self.t_i] {
                v.copy_within(mt..mt + ovr, 0);
            }
        }

        // ---------------------------------------------------------------
        // 6. Clamp, fixed delay, output
        // ---------------------------------------------------------------
        let tau = p.get("clamp_lines").max(0.01);
        let kcl = 1.0 - (-1.0 / tau).exp();
        let us = |t: f64| (t * fs).round() as i64;
        let burst_end = s.burst_start + s.burst_cycles / s.fsc.max(1.0);
        let w = (
            us(1.0e-6),
            us(3.5e-6),
            us(burst_end + 0.25e-6),
            us(s.active_start - 0.35e-6),
        );
        let w = (w.0, w.1, w.2, w.3.max(w.2 + 4));
        // CNR estimate (envelope moments) → audio mute decision
        if hn > 0 {
            let (p2, p4) = self
                .mom
                .iter()
                .fold((0f64, 0f64), |a, m| (a.0 + m.0 as f64, a.1 + m.1 as f64));
            let (p2, p4) = (p2 / hn as f64, p4 / hn as f64);
            let s2 = (2.0 * p2 * p2 - p4).max(0.0).sqrt();
            let nn = (p2 - s2).max(1e-9);
            let est = (10.0 * (s2.max(1e-9) / nn).log10()) as f32;
            let est = est.clamp(-20.0, 60.0);
            self.cnr_db_est = if self.cnr_db_est.is_nan() {
                est
            } else {
                self.cnr_db_est + 0.5 * (est - self.cnr_db_est)
            };
        }
        let mdb = p.get("mute_db");
        if self.muted && self.cnr_db_est > mdb + 1.0 {
            self.muted = false;
        } else if !self.muted && self.cnr_db_est < mdb {
            self.muted = true;
        }
        let mut lv = vec![f32::NAN; live::LEN];
        lv[live::CNR] = self.cnr_db_est;
        lv[live::MUTED] = self.muted as u8 as f32;
        self.live = Some(lv);
        // video clamp + output FIFO (sequential) in parallel with the sound
        // subcarrier demodulators (7.)
        let rs = r / DA as f64;
        let n0 = g0 * sh as u64;
        {
            let (clamp, raw, fifo, video) =
                (&mut self.clamp, &mut self.raw, &mut self.fifo, &mut b.video);
            let (rxs, sr, si) = (&mut self.rx, &self.snd_r, &self.snd_i);
            rayon::join(
                || {
                    clamp.run(raw, s, kcl, w);
                    // the output: what waited in the FIFO, then this frame's first samples;
                    // the rest waits (v0.8.130: copied once — it went through the FIFO)
                    let k = fifo.len().min(n);
                    video[..k].copy_from_slice(&fifo[..k]);
                    let m = n - k;
                    video[k..].copy_from_slice(&raw[..m]);
                    fifo.drain(..k);
                    fifo.extend_from_slice(&raw[m..]);
                },
                || match &mut rxs[..] {
                    [a] => a.run(sr, si, n0, rs, sub_dev),
                    [a, c] => {
                        rayon::join(
                            || a.run(sr, si, n0, rs, sub_dev),
                            || c.run(sr, si, n0, rs, sub_dev),
                        );
                    }
                    _ => {}
                },
            );
        }

        // ---------------------------------------------------------------
        // 7. Sound output: mute ramp, 48 kHz resampling
        // ---------------------------------------------------------------
        // dem sample k ↔ newest RF input DA·D2·k; delays (RF samples):
        // channel OVR/2 + disc ½ + sound band filter OVR/2 + channel filter
        // (L−1)/2·DA + sub-discriminator ½·DA·D2. Audio sample a was sent at
        // RF sample m with a = (m/U − D_TX)/fs·48k − TX_LAT.
        let la = b.audio.len();
        let target = if self.muted || self.aud_hold > 0 { 0.0 } else { 1.0 };
        self.aud_hold = self.aud_hold.saturating_sub(1);
        let g_start = self.mute_gain;
        let g_end = target;
        self.mute_gain = g_end;
        for (ci, rx) in self.rx.iter().enumerate() {
            let l = rx.dec.h.len() as f64;
            let dly = ovr as f64 + 0.5 + DA as f64 * (l - 1.0) * 0.5 + 0.5 * (DA * D2) as f64;
            let step = (DA * D2) as f64 / r * AUDIO_RATE; // audio samples per dem sample
            let a0 = ((-dly / u - D_TX as f64) / fs) * AUDIO_RATE - TX_LAT;
            let out: &mut Vec<f32> = if ci == 0 {
                &mut b.audio
            } else {
                &mut b.audio_r
            };
            out.resize(la, 0.0);
            for (j, o) in out.iter_mut().enumerate() {
                let a = (self.aud_count + j as u64) as f64 - AUD_LAT;
                let k = (a - a0) / step - rx.dem_first as f64;
                let g = g_start + (g_end - g_start) * j as f32 / la.max(1) as f32;
                *o = if rx.dem.len() >= 4 && k >= 0.0 {
                    g * ntsc_base::dsp::cubic_at(&rx.dem, k)
                } else {
                    0.0
                };
            }
        }
        if !stereo {
            b.audio_r.clear();
            b.audio_r.extend_from_slice(&b.audio);
        }
        self.aud_count += la as u64;
        self.hop_g += hn as u64;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use ntsc_base::standard::System;

    /// A frame of composite: line syncs and a flat grey `lvl` (0 black … 1 white) over the
    /// active line, with (`chroma`) a band of saturated subcarrier over its middle third
    /// (colour bars' work for the FM: the carrier's widest swings); no vertical sync.
    fn frame(std: &Standard, lvl: f32, chroma: f32) -> Vec<f32> {
        let mut v = vec![0.0f32; std.samples_per_frame()];
        let sw = (std.hsync_w * std.fs) as usize;
        let (a, e) = ((std.active_start * std.fs) as usize, (std.active_end * std.fs) as usize);
        let amp = std.v_white - std.v_black;
        for line in v.chunks_exact_mut(std.spl) {
            line[std.lead..std.lead + sw].fill(std.v_sync);
            for (i, x) in line[std.lead + a..std.lead + e].iter_mut().enumerate() {
                let c = if (3 * i / (e - a)) == 1 { chroma * (2.0 * std::f64::consts::PI * std.fsc * (i as f64 / std.fs)).sin() as f32 } else { 0.0 };
                *x = std.v_black + amp * (lvl + c);
            }
        }
        v
    }

    /// Runs `frames` frames of `frame(lvl, chroma)` through a link set by `set` (every key
    /// must exist), the programme sound `snd(i)` = (L, R) at 48 kHz: the stage, the frames and
    /// the sound out (L, R).
    fn run_c(set: &[(&str, f32)], frames: usize, lvl: f32, chroma: f32, snd: &dyn Fn(usize) -> (f32, f32)) -> (Satellite, Vec<Vec<f32>>, Vec<f32>, Vec<f32>) {
        let std = Standard::new(System::NtscM);
        let mut st = Satellite::new(&std);
        for &(k, x) in set {
            assert!(st.p.0.iter().any(|q| q.key == k), "no setting {k}");
            st.p.set(k, x);
        }
        let n = std.samples_per_frame() as u64;
        let (mut out, mut l, mut r) = (Vec::new(), Vec::new(), Vec::new());
        for f in 0..frames as u64 {
            let ctx = Ctx { std: &std, frame: f, abs_start: f * n };
            let a0 = (f as f64 * n as f64 * AUDIO_RATE / std.fs).floor() as usize;
            let a1 = ((f + 1) as f64 * n as f64 * AUDIO_RATE / std.fs).floor() as usize;
            let (al, ar): (Vec<f32>, Vec<f32>) = (a0..a1).map(snd).unzip();
            let mut b = Block { video: frame(&std, lvl, chroma), audio: al, audio_r: ar, ..Block::new() };
            st.process(&ctx, &mut b);
            out.push(b.video);
            l.extend(b.audio);
            r.extend(b.audio_r);
        }
        (st, out, l, r)
    }

    fn run(set: &[(&str, f32)], frames: usize, lvl: f32, snd: &dyn Fn(usize) -> (f32, f32)) -> (Satellite, Vec<Vec<f32>>, Vec<f32>, Vec<f32>) {
        run_c(set, frames, lvl, 0.0, snd)
    }

    fn quiet(_: usize) -> (f32, f32) {
        (0.0, 0.0)
    }

    /// The middle of each line's active part (1 µs in from each end), every line of the frames
    /// from the third on (the link's start-up passed).
    fn active(out: &[Vec<f32>]) -> Vec<&[f32]> {
        let std = Standard::new(System::NtscM);
        let (a, e) = (((std.active_start + 1e-6) * std.fs) as usize, ((std.active_end - 1e-6) * std.fs) as usize);
        out[2..].iter().flat_map(|f| f.chunks_exact(std.spl).map(move |l| &l[std.lead + a..std.lead + e])).collect()
    }

    /// The video noise (rms about each line's own mean, V) and the clicks (samples 0.15 V off
    /// it: up, down) over the active parts of a flat field.
    fn noise(out: &[Vec<f32>]) -> (f64, usize, usize) {
        let (mut s2, mut n, mut up, mut dn) = (0.0, 0usize, 0usize, 0usize);
        for l in active(out) {
            let m = l.iter().map(|&x| x as f64).sum::<f64>() / l.len() as f64;
            for &x in l {
                let d = x as f64 - m;
                if d > 0.15 {
                    up += 1;
                } else if d < -0.15 {
                    dn += 1;
                } else {
                    s2 += d * d;
                    n += 1;
                }
            }
        }
        ((s2 / n.max(1) as f64).sqrt(), up, dn)
    }

    /// The samples of `out` 0.15 V off a noiseless run `clean` over the active parts (clicks
    /// whatever the picture).
    fn clicks_vs(out: &[Vec<f32>], clean: &[Vec<f32>]) -> usize {
        active(out).iter().zip(active(clean)).map(|(a, b)| a.iter().zip(b.iter()).filter(|(x, y)| (*x - *y).abs() > 0.15).count()).sum()
    }

    /// (v0.8.130) The C/N is given in 27 MHz: above threshold the picture's noise is the noise
    /// density's (FM), the same whatever the receiver's IF bandwidth (it was 3 dB worse at 18
    /// than at 36 MHz when the C/N was in the IF); near threshold the narrow IF clicks less
    /// (more C/N in it: threshold extension).
    #[test]
    fn cnr_is_given_in_27_mhz() {
        let (_, a, ..) = run(&[("cnr27_db", 20.0), ("rx_bw", 0.0)], 5, 0.5, &quiet);
        let (_, b, ..) = run(&[("cnr27_db", 20.0), ("rx_bw", 4.0)], 5, 0.5, &quiet);
        let (na, nb) = (noise(&a).0, noise(&b).0);
        let db = 20.0 * (na / nb).log10();
        assert!(db.abs() < 0.8, "noise 18 MHz {na:.5} V vs 36 MHz {nb:.5} V: {db:+.2} dB");
        let (s18, c, ..) = run(&[("cnr27_db", 8.0), ("rx_bw", 0.0)], 5, 0.5, &quiet);
        let (s36, d, ..) = run(&[("cnr27_db", 8.0), ("rx_bw", 4.0)], 5, 0.5, &quiet);
        let (c18, c36) = (noise(&c), noise(&d));
        let (c18, c36) = (c18.1 + c18.2, c36.1 + c36.2);
        assert!(c18 * 2 < c36, "clicks: 18 MHz {c18}, 36 MHz {c36}");
        // (the receiver's own estimate sees the C/N in its IF)
        let (e18, e36) = (s18.eng.as_ref().unwrap().cnr_db_est, s36.eng.as_ref().unwrap().cnr_db_est);
        assert!(e18 > e36 + 2.0, "C/N estimate 18 MHz {e18:.1} dB, 36 MHz {e36:.1} dB");
    }

    /// (v0.8.130) The discriminator's sub-steps: the carrier swinging to the IF's edges (25
    /// MHz/V, saturated chroma) through the default 27 MHz IF at 14 dB clicks no more than a
    /// few times over three frames (at one step an RF sample it wrapped into false clicks on
    /// every line), and its clicks at 8 dB stay within 1.6× those of 4× oversampling.
    #[test]
    fn no_false_clicks_above_threshold() {
        let set = |cnr: f32, os: f32| [("dev_mhz", 25.0), ("cnr27_db", cnr), ("os", os), ("disp_mhz", 0.0)];
        let (_, clean, ..) = run_c(&set(40.0, 0.0), 5, 0.5, 0.35, &quiet);
        let (_, hi, ..) = run_c(&set(14.0, 0.0), 5, 0.5, 0.35, &quiet);
        let c14 = clicks_vs(&hi, &clean);
        assert!(c14 <= 3, "{c14} clicks at 14 dB");
        let (_, lo, ..) = run_c(&set(8.0, 0.0), 5, 0.5, 0.35, &quiet);
        let (_, clean4, ..) = run_c(&set(40.0, 5.0), 5, 0.5, 0.35, &quiet);
        let (_, lo4, ..) = run_c(&set(8.0, 5.0), 5, 0.5, 0.35, &quiet);
        let (c8, c84) = (clicks_vs(&lo, &clean), clicks_vs(&lo4, &clean4));
        assert!(c84 > 0 && (c8 as f64) < 1.6 * c84 as f64 && (c8 as f64) > c84 as f64 / 1.6, "8 dB: {c8} clicks (Auto) vs {c84} (4×)");
    }

    /// (v0.8.130) A C-band LNB mirrors the spectrum: with the receiver set for C band the
    /// picture is the Ku band's (its level), a mismatch puts out the negative; and what sits on
    /// the receiver's side is mirrored against the carrier — with the IF filter 5 MHz off, the
    /// clicks' polarity flips.
    #[test]
    fn polarity_must_match_the_lnb() {
        let std = Standard::new(System::NtscM);
        let go = |band: f32, pol: f32| run(&[("disp_mhz", 0.0), ("clamp_lines", 5000.0), ("lnb_band", band), ("vid_pol", pol)], 4, 0.8, &quiet).1;
        let (ku, c_c, c_ku, ku_c) = (go(0.0, 0.0), go(1.0, 1.0), go(1.0, 0.0), go(0.0, 1.0));
        let mean = |o: &[Vec<f32>]| {
            let a = active(o);
            a.iter().map(|l| l.iter().map(|&x| x as f64).sum::<f64>() / l.len() as f64).sum::<f64>() / a.len() as f64
        };
        let want = (std.v_black + 0.8 * (std.v_white - std.v_black)) as f64;
        let neg = (std.v_sync + std.v_white) as f64 - want;
        for (o, what) in [(&ku, "Ku, set for Ku"), (&c_c, "C, set for C")] {
            assert!((mean(o) - want).abs() < 0.03, "{what}: {:.3} V, want {want:.3}", mean(o));
        }
        for (o, what) in [(&c_ku, "C band, set for Ku"), (&ku_c, "Ku band, set for C")] {
            assert!((mean(o) - neg).abs() < 0.03, "{what}: {:.3} V, want the negative {neg:.3}", mean(o));
        }
        let off = |band: f32| noise(&run(&[("lnb_off_mhz", 5.0), ("cnr27_db", 8.0), ("lnb_band", band), ("vid_pol", band)], 5, 0.5, &quiet).1);
        let (k, c) = (off(0.0), off(1.0));
        assert!((k.1 > 2 * k.2 && c.2 > 2 * c.1) || (k.2 > 2 * k.1 && c.1 > 2 * c.2), "click polarity (up, down): Ku {:?}, C {:?}", (k.1, k.2), (c.1, c.2));
    }

    /// Every sound mode carries the programme: mono (L + R)/2 on both sides, the Wegener pair L
    /// and R apart; a 1 kHz tone (L) and a 6 kHz one (R) at their levels within 0.25 dB — at 6
    /// kHz the emphases differ by 3 dB (75 / 50 µs) and more (J.17): each de-emphasis must be
    /// its pre-emphasis's inverse; (v0.8.130) the modulator's droop corrected (it lost 0.45 dB
    /// at 6 kHz).
    #[test]
    fn every_sound_mode_carries_the_programme() {
        let (fl, fr, a) = (1000.0, 6000.0, 0.15f32);
        let tone = |i: usize| {
            let t = i as f64 / AUDIO_RATE;
            (a * (2.0 * PI * fl * t).sin() as f32, a * (2.0 * PI * fr * t).sin() as f32)
        };
        // amplitude of the frequency f in x (whole periods, after the start-up)
        let amp = |x: &[f32], f: f64| {
            let per = AUDIO_RATE / f;
            let k = ((x.len() - 6000) as f64 / per).floor();
            let n = (k * per) as usize;
            let xs = &x[x.len() - n..];
            let (mut c, mut s) = (0.0, 0.0);
            for (i, &v) in xs.iter().enumerate() {
                let ph = 2.0 * PI * f * i as f64 / AUDIO_RATE;
                c += v as f64 * ph.cos();
                s += v as f64 * ph.sin();
            }
            2.0 * (c * c + s * s).sqrt() / n as f64
        };
        let db = |x: f64, want: f64| 20.0 * (x / want).log10();
        for (mode, emph) in [(0.0, 0.0), (1.0, 0.0), (2.0, 0.0), (3.0, 2.0), (4.0, 1.0), (5.0, 2.0), (1.0, 1.0)] {
            let (_, _, l, r) = run(&[("audio_mode", mode), ("audio_emph", emph)], 8, 0.5, &tone);
            let stereo = mode == 1.0;
            let (want_own, want_x) = if stereo { (a as f64, 0.0) } else { (0.5 * a as f64, 0.5 * a as f64) };
            for (ch, x, f_own, f_other) in [("L", &l, fl, fr), ("R", &r, fr, fl)] {
                let own = amp(x, f_own);
                assert!(db(own, want_own).abs() < 0.25, "mode {mode} emph {emph} {ch} ({f_own} Hz): {:+.2} dB", db(own, want_own));
                let other = amp(x, f_other);
                if stereo {
                    assert!(db(other, want_own) < -30.0, "mode {mode} {ch}: crosstalk {:+.1} dB", db(other, want_own));
                } else {
                    assert!(db(other, want_x).abs() < 0.25, "mode {mode} emph {emph} {ch}: the other side ({f_other} Hz) {:+.2} dB", db(other, want_x));
                }
            }
        }
    }

    /// The pre-emphasis networks themselves at 6 kHz (re 1 kHz for 75 / 50 µs, re 800 Hz for
    /// J.17): the analog networks' gains (a pair wrong the same way at both ends would pass the
    /// link test).
    #[test]
    fn emphasis_networks() {
        let gain = |mode: usize, f: f64| {
            let (mut b, g) = audio_preemph(mode);
            let (mut c, mut s) = (0.0, 0.0);
            let n = 48000;
            for i in 0..2 * n {
                let x = (2.0 * PI * f * i as f64 / AUDIO_RATE).sin() as f32;
                let y = (g * b.tick(x)) as f64;
                if i >= n {
                    let ph = 2.0 * PI * f * i as f64 / AUDIO_RATE;
                    c += y * ph.cos();
                    s += y * ph.sin();
                }
            }
            20.0 * (2.0 * (c * c + s * s).sqrt() / n as f64).log10()
        };
        let pole = |f: f64| -10.0 * (1.0 + (f / 18e3).powi(2)).log10();
        for (mode, tau) in [(0usize, 75e-6), (2, 50e-6)] {
            let want = |f: f64| 10.0 * (1.0 + (2.0 * PI * f * tau).powi(2)).log10() + pole(f);
            let got = gain(mode, 6000.0) - gain(mode, 1000.0);
            assert!((got - (want(6000.0) - want(1000.0))).abs() < 0.3, "{tau}: {got:.2} dB");
        }
        let (fz, fp) = (3000.0 / (2.0 * PI), 3000.0 * 75f64.sqrt() / (2.0 * PI));
        let j17 = |f: f64| 10.0 * ((1.0 + (f / fz).powi(2)) / (1.0 + (f / fp).powi(2))).log10();
        let got = gain(1, 6000.0) - gain(1, 800.0);
        assert!((got - (j17(6000.0) - j17(800.0))).abs() < 0.3, "J.17: {got:.2} dB");
    }

    /// The sound's latency is the fixed 1 ms (48 samples; + the receiver's filters' group
    /// delay, ~1.5 samples): a smooth pulse in comes out where the stage says, by
    /// cross-correlation (the droop correction's 2 samples labelled at their place).
    #[test]
    fn sound_latency_is_fixed() {
        let at = 6_000usize;
        let pulse = |i: usize| {
            let k = i as f64 - at as f64;
            if (0.0..16.0).contains(&k) {
                (0.4 * (1.0 - (2.0 * PI * k / 16.0).cos())) as f32
            } else {
                0.0
            }
        };
        let (_, _, l, _) = run(&[], 6, 0.5, &|i| (pulse(i), pulse(i)));
        let xc = |lag: usize| (at..at + 16).map(|i| pulse(i) as f64 * l[i + lag] as f64).sum::<f64>();
        let lag = (30..80).max_by(|&a, &b| xc(a).total_cmp(&xc(b))).unwrap();
        assert!(lag as f64 - AUD_LAT >= 0.0 && lag as f64 - AUD_LAT <= 3.0, "the pulse {lag} samples late");
    }

    /// (v0.8.130) A change of the sound mode mid-stream, or of the IF filter (another RF
    /// rate: a new engine), neither clicks nor drops the picture: the sound held silent while
    /// the new chain starts, the picture continued.
    #[test]
    fn switching_neither_clicks_nor_drops() {
        let std = Standard::new(System::NtscM);
        let mut st = Satellite::new(&std);
        let n = std.samples_per_frame() as u64;
        let (mut peak, mut sync_lost) = (0f32, 0usize);
        for f in 0..12u64 {
            match f {
                4 => st.p.set("audio_mode", 3.0),
                7 => st.p.set("rx_bw", 4.0),
                9 => st.p.set("audio_emph", 2.0),
                _ => {}
            }
            let ctx = Ctx { std: &std, frame: f, abs_start: f * n };
            let a0 = (f as f64 * n as f64 * AUDIO_RATE / std.fs).floor() as usize;
            let a1 = ((f + 1) as f64 * n as f64 * AUDIO_RATE / std.fs).floor() as usize;
            let au: Vec<f32> = (a0..a1).map(|i| 0.2 * (2.0 * PI * 440.0 * i as f64 / AUDIO_RATE).sin() as f32).collect();
            let mut b = Block { video: frame(&std, 0.5, 0.0), audio: au.clone(), audio_r: au, ..Block::new() };
            st.process(&ctx, &mut b);
            if f >= 3 {
                peak = b.audio.iter().chain(&b.audio_r).fold(peak, |m, x| m.max(x.abs()));
                // every line keeps its sync tip (the output's syncs, at the latency's whole lines)
                for line in b.video.chunks_exact(std.spl) {
                    let tip = line.iter().fold(f32::INFINITY, |m, &x| m.min(x));
                    if tip > 0.5 * std.v_sync {
                        sync_lost += 1;
                    }
                }
            }
        }
        assert!(peak < 0.3, "the sound's peak {peak:.2} (the tone's 0.2)");
        assert!(sync_lost <= 1, "{sync_lost} lines without a sync tip");
    }

    /// Every knob at its ends together (and the oversampling's ends): the picture and the
    /// sound stay finite and bounded (by the IF: the discriminator puts out no more than the
    /// IF's edge).
    #[test]
    fn knob_extremes_stay_finite() {
        let tone = |i: usize| ((i as f32 * 0.13).sin(), (i as f32 * 0.07).sin());
        let ends: [&[(&str, f32)]; 2] = [
            &[
                ("dev_mhz", 30.0), ("disp_mhz", 4.0), ("sub_mhz", 4.0), ("sub_dev_khz", 150.0), ("aud_drive_db", 12.0),
                ("twta_ampm", 8.0), ("intf_db", 0.0), ("intf_mhz", 20.0), ("cnr27_db", 0.0), ("rain_db", 20.0),
                ("rain_s", 1.0), ("scint_db", 6.0), ("ti_db", 0.0), ("ti_mhz", 15.0), ("imp_rate", 500.0),
                ("imp_db", 20.0), ("wind_db", 10.0), ("wind_hz", 4.0), ("lnb_pn_dbc", -40.0), ("lnb_off_mhz", 6.0),
                ("lnb_drift_mhz", 4.0), ("rx_bw", 0.0), ("clamp_lines", 0.1), ("mute_db", 0.0), ("lnb_band", 1.0),
                ("os", 1.0), ("audio_mode", 0.0), ("tp_bw", 4.0),
            ],
            &[
                ("dev_mhz", 4.0), ("preemph", 0.0), ("disp_mhz", 0.0), ("sub_mhz", 0.2), ("sub_dev_khz", 10.0),
                ("aud_drive_db", -12.0), ("audio_mode", 5.0), ("audio_emph", 2.0), ("tp_bw", 0.0), ("intf_db", -1.0),
                ("intf_mhz", -20.0), ("cnr27_db", 40.0), ("ti_db", -1.0), ("ti_mhz", -15.0), ("lnb_off_mhz", -6.0),
                ("rx_bw", 4.0), ("clamp_lines", 5000.0), ("mute_db", 15.0), ("vid_pol", 1.0), ("os", 5.0),
                ("rain_s", 120.0), ("wind_hz", 0.05), ("imp_rate", 1.0), ("imp_db", -20.0), ("lnb_pn_dbc", -100.0),
            ],
        ];
        for set in ends {
            let (_, out, l, r) = run(set, 4, 0.9, &tone);
            // (an interferer near the carrier's level captures the discriminator: at 4 MHz/V
            // and no pre-emphasis the IF's edge is several volts)
            for f in &out {
                assert!(f.iter().all(|x| x.is_finite() && x.abs() < 6.0), "{set:?}: picture out of bounds");
            }
            // (the sound's: its channel filter's edge, ±115 kHz, at a 10 kHz deviation's gain;
            // the interferers' beats before the mute closes)
            assert!(l.iter().chain(&r).all(|x| x.is_finite() && x.abs() < 16.0), "{set:?}: sound out of bounds");
        }
    }
}
