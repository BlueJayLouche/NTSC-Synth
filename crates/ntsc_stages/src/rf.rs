//! RF link: transmitter → over-the-air channel → TV tuner / IF / detector.
//!
//! Everything between the two composite-video ends is simulated in COMPLEX
//! BASEBAND at the video sample rate `fs`, centred on the vision carrier
//! (fs = 14.3 / 17.75 MHz covers ±7.16 / ±8.875 MHz: vision sidebands, the
//! sound carrier and the adjacent-channel carriers all fit).
//!
//! (v0.8.136: remastered after four critics — the owner's "UI, tight condensed but with all the
//! options"; DECISIONS 356.)
//!
//! Transmitter
//! * Vision exciter: an input clamp on every line's back porch (`tx_clamp`: hum, tilt and DC
//!   off the input), a white clipper (`white_clip`), the standard's levels (`vision_levels`:
//!   negative modulation 100 % at sync, 75 % blanking, 12.5 % white — PAL-I 76 / 20 %; positive
//!   (SECAM-L) 5 % at sync, 100 % white), the power amplifier's curve (`tx_dg`: its gain falling
//!   toward the low-carrier end) and its saturation (`pa_saturate`: a soft knee, never above
//!   105 % of the rated peak; the carrier cuts off at 0).
//! * VSB transmit filter (complex FIR, FFT overlap-save) with the system's group-delay
//!   pre-correction (`precorr`: the negative of the standard receiver's IF delay — FCC
//!   73.687(a)(3) on M, BT.470 on the 625-line systems).
//! * Incidental carrier phase modulation (`icpm_deg`): the vision signal is A·e^{jφ(A)}. An
//!   intercarrier receiver hears it (the sound IF is the beat of the sound carrier with the
//!   vision carrier): the picture- and field-rate "intercarrier buzz". Nothing is added to the
//!   audio: it emerges.
//! * Sound carriers at the standard's levels (`nominal_sound_db`; the settings re them): FM with
//!   pre-emphasis, a limiter and a 15 kHz low-pass (or AM for L), from `block.audio` (48 kHz,
//!   stretched to the video clock's count, phase-continuous).
//!
//! Channel (`rf/chan.rs`): static echoes (windowed-sinc fractional delays, their levels in dB re
//! the direct path; above 0 dB a leading ghost), an aircraft passing (`chan::Flyover`: its
//! echo's delay, phase and level from the geometry: flutter), slow log-normal fading, impulse
//! (ignition) noise in clusters or from one engine, the front end's noise (the antenna level,
//! the tuner's noise figure, its delayed RF AGC: `front_end_cnr`), a co-channel station (its
//! own programme from the "Other station in" jack, else ours delayed with a drifting timing; its
//! carrier precision- or non-precision-offset), the upper adjacent vision and lower adjacent
//! sound carriers (the 7 MHz systems' UHF raster: 8 MHz away), an interfering carrier (CW, AM or
//! FM with the programme's sound), the tuner's overload (cross-modulation, the wanted's
//! compression).
//!
//! Receiver: the tuner (fine tuning, the oscillator's warm-up drift, the AFT's correction:
//! phase-continuous), the supply's ripple on the oscillator and the IF gain, the IF filter
//! (Nyquist slope, the intercarrier SAW's video-side roll-off per system, sound shelf,
//! adjacent-channel rejection, four stagger-tuned coils that can be misaligned, the standard
//! receiver's group delay), the IF's amplitude-to-phase conversion (`rx_dp`), the vision
//! detector (envelope; a PLL's synchronous detection; quasi-synchronous: one tuned reference
//! circuit) and its differential gain (`rx_dg`), the noise inverter, peak or keyed AGC, the
//! sound trap, the video amplifier's low-frequency loss, back to composite volts. Sound:
//! intercarrier (the detector's output) or quasi-split (`sound_if`; AM sound always: the IF
//! mixed with the QSS mixer's own narrow-loop carrier), band-pass → limiter → algebraic FM
//! discriminator (or AM envelope) → the multichannel decoders → 48 kHz.
//!
//! Effects such as quadrature distortion, 920 kHz chroma/sound beat (NTSC),
//! sound buzz, mistuning smear, snow, black ignition spots (negative mod) /
//! white spots (positive mod) and AGC pumping are NOT painted on: they emerge
//! from the modelled waveform processing.
//!
//! Net vision delay is exactly one line (`spl` samples): the FIR group delays
//! are padded up to one line, so H timing stays aligned with the block grid.
//!
//! Multichannel sound (`sound_system`; signal formats in `rf/stereo.rs` and
//! `rf/nicam.rs`): Mono, BTSC (MTS: pilot fH, L−R AM-DSB-SC at 2fH with
//! dbx-TV companding (its published networks), optional SAP at 5fH, dbx-companded, 10 kHz),
//! A2 / Zweiton (second FM carrier +15.5 fH carrying R — Korea's (L − R)/2 —, 54.7 kHz pilot with
//! 117.5 Hz stereo / 274.1 Hz dual ident), NICAM-728 (RRC-shaped DQPSK at 5.85 / 6.552 MHz with
//! the complete EN 300 163 frame / companding / parity / interleaving / scrambling bitstream;
//! dual mono) and EIAJ (Japan: the sub channel FM on a 2 fH subcarrier, the control carrier's
//! tone at 3.5 fH: stereo or dual). "Auto" picks what the standard's countries used: NTSC-M and
//! PAL-M → BTSC, NTSC-J → EIAJ, PAL-B/G, SECAM-B/G and NTSC-4.43 → A2, PAL-I, SECAM-L and
//! SECAM-D/K → NICAM, others mono (BTSC / A2 / EIAJ need an FM main carrier, NICAM a 7 / 8 MHz
//! channel: `sound_fits`). Carrier 1 always carries the compatible mono (L+R)/2. All extra
//! carriers are real signals in the complex RF spectrum, so their patterning in the picture
//! (trap off, mistuning) and their interaction with multipath / noise / interference emerge.
//! Receiver:
//! * the first sound decimator is centred on the whole sound region and
//!   shared by every sound carrier; each carrier then gets its own
//!   second-stage filter (A2: ±150 kHz per carrier);
//! * BTSC / A2 / EIAJ: composites built at fd = fs/32 (the discriminator rate),
//!   the 48 kHz audio interpolated band-limited (no image of L+R can reach
//!   the 2fH band); de-emphasis / dbx at 48 kHz on both ends; BTSC's pilot band-passed before
//!   its loop (the picture's line-rate buzz on it limits the separation to about 30 dB, as in
//!   sets);
//! * NICAM: transmitter baseband at fs/4 (RRC table, 1/64-sample timing),
//!   up-converted and mixed in the same pass as carrier 1; receiver matched
//!   RRC filter at fs/8, output at fs/16 (≈ 2.5 / 3 samples/symbol on
//!   525 / 625 lines) → symbol-rate DSP (Gardner
//!   timing, decision-directed carrier PLL, differential decoding, FAW + C0
//!   multiframe lock), in parallel with the carrier-1 discriminator chain.
//!   L and D/K transmitters restrict the vision bandwidth below the NICAM
//!   spectrum (5.1 MHz, BS.707).
//! The decoded stereo goes to `audio` (L) / `audio_r` (R): BTSC blends the
//! L−R to mono as its noise detector reports rising noise and drops it
//! without pilot; A2 switches on the ident; EIAJ on its control tone; NICAM mutes (cross-fades
//! to the FM/AM mono carrier) when its concealment rate exceeds ≈ 1e-3 BER,
//! returning after 0.5 s of clean reception. The IF sound shelf is widened
//! to pass the extra carriers flat (as in stereo/NICAM sets) and the sound
//! trap gets a second notch at carrier 2 / the NICAM carrier. Nothing taking the sound
//! (`Stage::set_sound_wanted`), the receiver's sound is skipped.
//! Debug: env `RF_SOUND_DEBUG=1` prints per-frame pilot / ident / blend /
//! NICAM statistics to stderr, including NICAM bit errors counted against
//! the transmitter's payload (frame counter in the AD bits) and parity
//! (concealment) errors.
//!
//! Notes / definitions
//! * C/N = peak-sync carrier power / noise power in `rf_video_bw`, from the antenna level, the
//!   thermal noise and the noise figure (`front_end_cnr`). The noise is added after the IF
//!   filter from a pre-computed table of white complex Gaussian noise circularly filtered by
//!   exactly the IF taps (identical to filtering white antenna noise, at no per-frame filter
//!   cost); its segments change in the sync tip.
//! * Default detector is synchronous (a PLL, as in most later sets: ωn 18 kHz, a frequency aid
//!   while it hunts, lock indicator): the envelope detector's quadrature distortion visibly
//!   degrades 75 % bars (≈ −3.5 dB PSNR), which is real but not a neutral default.
//! * Peak AGC rectifies the 0.5 µs-averaged detector output (fast charge, a release that slews
//!   the gain linearly in dB: `agc_rel50_ms` is the time for 50 dB); keyed AGC integrates a
//!   gated window symmetrically with its own time constant, each line's gain from the end of its
//!   key window. Positive modulation: peak-white (release ×20, at the normal rate while the back
//!   porch reads low: the black-level detector's fast mode) or keyed back-porch reference.
//! * Fine tuning > 0 moves the received spectrum UP the IF curve (carrier into
//!   the flat region, chroma/sound toward the sound shelf: colour fades);
//!   < 0 slides the carrier down the Nyquist slope (edge ringing, sound buzz). The AFT takes 95 %
//!   of it out (`aft`), toward the reference coil's frequency.
//! * The live values (`live`) feed the face and the inspector's Module tab.

mod chan;
mod nicam;
pub(crate) mod stereo;
#[cfg(test)]
mod tests_rx;

use ntsc_base::dsp::{design_from_response, lowpass, Biquad, Rng, StreamFir};
use ntsc_base::stage::{Block, Ctx, Param, ParamSet, Stage, AUDIO_RATE};
use ntsc_base::standard::{Pulse, Standard, System};
use nicam::{NicamEncoder, NicamRx, RatResampler};
use rayon::prelude::*;
use rustfft::{num_complex::Complex32, Fft, FftPlanner};
use std::collections::VecDeque;
use std::f64::consts::PI;
use std::sync::Arc;
use stereo::{A2Ident, Aud48, AudioPath, BtscRx, CompStream, Dbx, EiajRx, Interp48};

/// Parallel chunk (samples); multiple of `NCO_BLK`.
const PCH: usize = 16 * 1024;
const FFT_N: usize = 4096;
const VSB_TAPS: usize = 255;
const IF_TAPS: usize = 255;
/// Pre-filtered RF noise table length (complex samples).
const NOISE_LEN: usize = 1 << 18;
const MAX_ECHO_US: f64 = 40.0;
/// Synchronous-detector PLL update block (samples).
const PLL_B: usize = 8;
/// Peak-AGC update block (samples).
const AGC_B: usize = 8;
/// Sound decimation: fs → fs/8 → fs/32.
const D1: usize = 8;
const D2: usize = 4;
const TRAP_WARM: usize = 256;
/// Fixed audio latency of the receiver's resampler (s): (v0.8.136, critic) 50 µs (the cubic
/// interpolator needs a few demodulator samples of look-back and a frame's last audio sample can
/// lie ~8 µs past its video; 1 ms before, the sound ~1 ms behind the picture's one line).
const AUDIO_LATENCY: f64 = 50e-6;
/// Transmit-side audio history (samples) and modulator latency (samples).
const AUD_H: usize = 6;
const TX_LAT: f64 = 2.0;
/// Demodulated audio kept from the previous frame (intermediate-rate samples).
const DEM_KEEP: usize = 4096;
const NCO_BLK: usize = 512;

/// (v0.8.136: + the quasi-synchronous detector of the 1975–90 IF chips, a limited reference from
/// one tuned circuit)
const DETECTORS: &[&str] = &["Envelope (diode)", "Synchronous (PLL)", "Quasi-synchronous (tuned reference)"];
/// (v0.8.136: + EIAJ, Japan's FM-subcarrier stereo / dual sound)
const SOUND_SYSTEMS: &[&str] = &[
    "Auto (standard's own)",
    "Mono",
    "BTSC / MTS stereo (+SAP)",
    "A2 / Zweiton stereo",
    "NICAM-728 stereo",
    "EIAJ (Japan) stereo",
];
/// (v0.8.136) What a two-channel sound system carries: L / R stereo, or two programmes (A2's
/// dual-sound ident, NICAM's dual mono, EIAJ's bilingual): A from the left input, B the right.
const SND_PROG: &[&str] = &["Stereo", "Dual (two programmes: A = left, B = right)"];
/// (v0.8.136) The transmitter's group-delay pre-correction for the standard receiver's delay
/// (FCC 73.687(a)(3) on M, BT.470 on the 625-line systems); off: a low-power transmitter or a
/// modulator without it (BT.470 note 10).
const PRECORR: &[&str] = &["Standard (the system's)", "Off"];
/// (v0.8.136) Where the impulse noise comes from: random clusters (traffic), or one engine's
/// regular firing (rpm × cylinders / 120 a second).
const IMP_SRC: &[&str] = &["Random (traffic)", "One engine (regular firing)"];
/// (v0.8.136) The co-channel pair's carriers: precision offset (locked, ±1 Hz) or not (±500 Hz
/// off and wandering: BT.655).
const CO_PRECISION: &[&str] = &["Precision offset (locked)", "Non-precision (±500 Hz, wandering)"];
/// (v0.8.136) The channel raster of the 7 MHz VHF systems: Band III / I (B: 7 MHz) or UHF (G:
/// 8 MHz, the adjacent channels 8 MHz away).
const RASTER: &[&str] = &["VHF (7 MHz channels)", "UHF (8 MHz channels)"];
/// (v0.8.136) The interfering carrier's modulation (the programme's sound: crosshatch from a
/// carrier, its pattern moving with the sound).
const CW_MOD: &[&str] = &["Unmodulated (CW)", "AM (the programme sound)", "FM (the programme sound, ±75 kHz)"];
/// (v0.8.136) The sound IF: intercarrier (the picture's carrier mixes the sound down: buzz) or
/// quasi-split (a separate sound IF mixed with the regenerated vision carrier, as stereo /
/// NICAM sets did).
const SOUND_IF: &[&str] = &["Intercarrier", "Quasi-split (QSS)"];
/// (v0.8.136) "Off" at the bottom of the interferers' levels (dB re the wanted vision peak) and
/// of the echoes' (dB re the direct signal).
pub const OFF_DB: f32 = -80.0;
pub const ECHO_OFF_DB: f32 = -40.0;
/// (v0.8.136) The tuner's cross-modulation point at the top of its range: never.
pub const XMOD_NEVER: f32 = 130.0;

/// (v0.8.136, critic) The thermal noise in the standard's video bandwidth at a 75 Ω input
/// (dBµV: √(kTBR), 290 K — 1.0 dBµV in 4.2 MHz).
pub fn ktb_dbuv(s: &Standard) -> f64 {
    10.0 * (1.380_649e-23 * 290.0 * s.rf_video_bw * 75.0).log10() + 120.0
}

/// (v0.8.136, critic) The C/N the front end makes (dB, the envelope peak over the noise in the
/// video bandwidth): the antenna level over the thermal noise and the tuner's noise figure;
/// above the RF AGC's take-over the RF stage's gain falls as the level rises and the mixer's
/// noise takes over: the C/N stays at its take-over value ("delayed AGC": the RF stage at full
/// gain for the best C/N until about 1 mV, then backed off against overload).
pub fn front_end_cnr(p: &ParamSet, s: &Standard) -> f64 {
    let lvl = p.get("level_dbuv").min(p.get("rf_agc_dbuv")) as f64;
    lvl - ktb_dbuv(s) - p.get("nf_db") as f64
}

/// (v0.8.136, critic) The synchronous detector's carrier loop (TDA9800-class): ωn 18 kHz at
/// ζ 0.707 (a loop bandwidth B_L of 60 kHz, the TDA9800's acquisition figure); its VCO reaches
/// ±2 MHz (it catches ±1.5 MHz at least).
const PLL_FN: f64 = 18e3;
const PLL_VCO_HZ: f64 = 2.0e6;
/// (v0.8.136, critic) The QSS mixer's carrier loop: ωn 2 kHz (−15 dB at fH: the line-rate
/// quadrature left out, as a QSS set's flat sound SAW leaves the Nyquist slope's; the tuner's
/// ripple and drift followed). The CATV set-top's QSS reference is as narrow.
const QSS_FN: f64 = 2e3;
/// The lock indicator (the smoothed i / (|i| + |q|) of the de-rotated carrier: ≈ 1 locked, ≈ 0
/// beating) over 1/`LOCK_A` blocks (0.3 ms); while it is under `LOCK_OFF` until it passes
/// `LOCK_ON` the loop hunts: an update every block and the frequency aid on (the carrier's
/// frequency from each block's half-sums, smoothed over 1/`FD_A` blocks, steering the VCO by
/// `FD_K` of the difference a block — as the TDA9817's frequency detector). Locked, one update
/// for `LOCKED_B` blocks (as the CATV set-top's, `catv.rs`).
const LOCK_A: f32 = 0.002;
const LOCK_ON: f32 = 0.7;
const LOCK_OFF: f32 = 0.35;
const FD_A: f32 = 1.0 / 16.0;
const FD_K: f32 = 1.0 / 64.0;
const LOCKED_B: usize = 4;
/// (v0.8.136, critic) The quasi-synchronous detector's reference tank: Q 65 at the vision IF
/// (TDA2540-class: one tuned circuit, Q 50–80, behind a limiter), its half-width f_IF / 2Q.
const TANK_Q: f64 = 65.0;

/// The vision carrier's IF (Hz): M / N 45.75 MHz (Japan 58.75), B / G 38.9, D / K 38.0, I 39.5,
/// L 32.7 (France's, the IF inverted).
fn vision_if_hz(s: &Standard) -> f64 {
    match s.system {
        System::NtscJ => 58.75e6,
        System::PalI => 39.5e6,
        System::SecamL => 32.7e6,
        System::SecamDK => 38.0e6,
        _ if s.lines == 525 => 45.75e6,
        System::PalN => 45.75e6,
        _ => 38.9e6,
    }
}

/// The angle of (x + j·y) in cycles (±½), fast (|err| < 1e-5 cycles).
#[inline]
fn arg_cyc(y: f32, x: f32) -> f32 {
    use std::f32::consts::{FRAC_PI_2, PI};
    let (ax, ay) = (x.abs(), y.abs());
    let a = ax.min(ay) / ax.max(ay).max(1e-30);
    let s = a * a;
    let r = ((-0.046_496_47 * s + 0.159_314_22) * s - 0.327_622_76) * s * a + a;
    let r = if ay > ax { FRAC_PI_2 - r } else { r };
    let r = if x < 0.0 { PI - r } else { r };
    r.copysign(y) * (0.5 * std::f32::consts::FRAC_1_PI)
}
const RX_MODES: &[&str] = &[
    "Auto (stereo when identified)",
    "Force mono",
    "SAP / 2nd channel",
];
const SAP_MODES: &[&str] = &[
    "Off",
    "On: carries the left channel",
    "On: carrier only (silent)",
];
/// Composite rate divider (fd = fs / 32 = D1·D2).
const CD: usize = D1 * D2;
/// Transmit latency of the composite (BTSC/A2) path (s).
const COMP_TX_LAT: f64 = 0.6e-3;
/// NICAM: pulse-table phases, RRC span (± symbols) at the transmitter and
/// at the receiver's matched filter, baseband up-sampling factor (the
/// transmitter builds the complex baseband at fs/4, then interpolates
/// linearly and mixes to the carrier in one pass; the interpolation images
/// sit ≈ 4.4 MHz from the carrier at < −40 dB re NICAM, −60 dB re vision).
const NIC_Q: usize = 64;
const NIC_SPAN: f64 = 4.0;
const NIC_SPAN_RX: f64 = 3.0;
const NIC_UP: usize = 4;
/// NICAM 48 kHz output priming (samples) and maximum backlog.
const NIC_PRIME: usize = 144;
const NIC_MAX: usize = 336;

/// Effective sound system ((v0.8.136) + EIAJ: Japan's FM-FM multiplex — an FM subcarrier at 2 fH
/// on the main carrier, a control carrier at 3.5 fH AM-modulated with the mode's tone).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum SndSys {
    Mono,
    Btsc,
    A2,
    Nicam,
    Eiaj,
}

/// What the countries using each standard broadcast ((v0.8.136, critic): NTSC-J EIAJ (1978);
/// SECAM-D/K NICAM at 5.85 MHz (Hungary, China; A2 on D/K was a rarity); NTSC-4.43 rides a B/G
/// channel: A2).
pub fn auto_sound(sys: System) -> SndSys {
    match sys {
        System::NtscM | System::PalM => SndSys::Btsc,
        System::NtscJ => SndSys::Eiaj,
        System::PalBG | System::SecamBG | System::Ntsc443 => SndSys::A2,
        System::PalI | System::SecamL | System::SecamDK => SndSys::Nicam,
        _ => SndSys::Mono,
    }
}

/// (v0.8.136, critic) Whether a sound system exists on a standard: BTSC, A2 and EIAJ ride an FM
/// main carrier (not L's AM), NICAM needs a 7 / 8 MHz channel (none on M / N: its carrier would
/// sit outside the channel); otherwise mono.
pub fn sound_fits(sys: SndSys, s: &Standard) -> SndSys {
    match sys {
        SndSys::Btsc | SndSys::A2 | SndSys::Eiaj if !s.sound_fm => SndSys::Mono,
        SndSys::Nicam if s.channel_width < 6.9e6 => SndSys::Mono,
        x => x,
    }
}

/// Frequencies / filters of the multichannel sound for one standard.
#[derive(Clone, Copy, Debug)]
struct McPlan {
    sys: SndSys,
    /// A2 carrier 2, NICAM carrier (Hz re vision carrier).
    f2: f64,
    fnic: f64,
    alpha: f64,
    /// A2 pilot (3.5 fH) and stereo ident (fH/133, 525: fH/105) as
    /// (num, den) multiples of fH; ((v0.8.136) the dual-sound ident is fH/57 on both)
    a2_pil: (i64, i64),
    a2_id: (i64, i64),
    /// (v0.8.136, critic) Korea's A2 (525 lines) carries (L − R)/2 on carrier 2, not R.
    a2_diff: bool,
    /// First sound decimator: mixer centre, taps, cut-off.
    centre: f64,
    dec1_taps: usize,
    dec1_fc: f64,
    /// Sound region the IF passes flat (shelf).
    snd_lo: f64,
    snd_hi: f64,
}

impl McPlan {
    fn new(s: &Standard, sys: SndSys) -> Self {
        let so = s.sound_offset;
        let fh = s.fs / s.spl as f64;
        let l625 = s.spl == 1136;
        // (v0.8.136, critic) by the system's sound carrier, not its line count: on a 5.5 MHz
        // carrier (B/G, and NTSC-4.43 on a B/G channel) the BS.707 carrier 2 at 5.7421875 MHz;
        // Korea's 4.5 MHz at 14.25 fH above it; D/K's 6.5 MHz the D/K1 variant 242 kHz below
        // (6.2578 MHz); NICAM at 6.552 MHz on I, 5.85 MHz on the other 7 / 8 MHz channels
        let f2 = if (so - 5.5e6).abs() < 1e3 {
            5.742_187_5e6
        } else if (so - 6.5e6).abs() < 1e3 {
            6.257_812_5e6
        } else if l625 {
            so + 15.5 * fh
        } else {
            so + 14.25 * fh
        };
        let fnic = if s.system == System::PalI { 6.552e6 } else { 5.85e6 };
        let alpha = if s.system == System::PalI { 1.0 } else { 0.4 };
        let bwn = 0.5 * (1.0 + alpha) * nicam::SYMBOL_RATE;
        // occupied band of carrier 1: FM ± deviation + audio, AM ± audio
        let b1 = if s.sound_fm { 0.15e6 } else { 0.05e6 };
        let (mut lo, mut hi) = (so - b1, so + b1);
        let (mut slo, mut shi) = (so - 0.2e6, so + 0.2e6);
        match sys {
            SndSys::A2 => {
                lo = lo.min(f2 - 0.15e6);
                hi = hi.max(f2 + 0.15e6);
                slo = slo.min(f2 - 0.2e6);
                shi = shi.max(f2 + 0.2e6);
            }
            SndSys::Nicam => {
                lo = lo.min(fnic - bwn);
                hi = hi.max(fnic + bwn);
                slo = slo.min(fnic - bwn - 0.05e6);
                shi = shi.max(fnic + bwn + 0.05e6);
            }
            _ => {}
        }
        let (centre, dec1_taps, dec1_fc) = if matches!(sys, SndSys::A2 | SndSys::Nicam) {
            let half = 0.5 * (hi - lo);
            let fd1 = s.fs / D1 as f64;
            // Blackman transition ≈ 5.5 fs / taps must fit between the band
            // edge and the first alias (fs/8 − half).
            let room = (fd1 - 2.0 * half - 0.02e6).max(0.3e6);
            let taps = ((5.5 * s.fs / room).ceil() as usize | 1).clamp(63, 191);
            let tw = 5.5 * s.fs / taps as f64;
            (0.5 * (hi + lo), taps, half + 0.5 * tw + 0.02e6)
        } else {
            (so, 63, 0.8e6)
        };
        McPlan {
            sys,
            f2,
            fnic,
            alpha,
            a2_pil: (7, 2),
            a2_id: if l625 { (1, 133) } else { (1, 105) },
            a2_diff: !l625,
            centre,
            dec1_taps,
            dec1_fc,
            snd_lo: slo,
            snd_hi: shi,
        }
    }
}
const AGC_MODES: &[&str] = &["Peak (sync tip / peak white)", "Keyed (gated)"];

// ---------------------------------------------------------------------------
// Small kernels
// ---------------------------------------------------------------------------

/// sin(2π x), x in cycles (|x| < 2^22): magic-number rounding (no libm,
/// works in SSE2 lanes), fold to ±¼ cycle, degree-7 minimax (|err| < 7e-7).
#[inline(always)]
fn sin_cyc(x: f32) -> f32 {
    const M: f32 = 12_582_912.0; // 1.5·2^23
    let r = x - ((x + M) - M);
    // sin(π·sgn − a) fold, branch-free: h = 2·clamp(r, ±¼) − r
    let h = 2.0 * r.clamp(-0.25, 0.25) - r;
    let a = h * std::f32::consts::TAU;
    let a2 = a * a;
    a * (0.999_996_6 + a2 * (-0.166_648_24 + a2 * (0.008_306_29 - a2 * 0.000_183_63)))
}

/// (cos, sin)(2π x), vectorisable.
#[inline(always)]
fn sincos_poly(x: f32) -> (f32, f32) {
    (sin_cyc(x + 0.25), sin_cyc(x))
}

/// Transmit sound-carrier generator for one frame (phase-continuous FM/AM).
struct SoundGen {
    /// Audio-ext index of video sample 0, audio samples per video sample.
    p0: f64,
    r: f64,
    /// Phase advance per audio sample (cycles) at rest / per unit modulation.
    c1: f32,
    c2: f32,
    lvl: f32,
    depth: f32,
    fm: bool,
}

impl SoundGen {
    /// d += g · carrier, delayed by `delay` video samples.
    fn add(
        &self,
        m_ext: &[f32],
        phf: &[f32],
        delay: f64,
        g: (f32, f32),
        dr: &mut [f32],
        di: &mut [f32],
    ) {
        self.add_hook(m_ext, phf, delay, g, dr, di, |_, _, _| {});
    }

    /// As `add`, calling `hook(chunk_offset, re, im)` on every parallel
    /// chunk first, so another signal (NICAM) can be added in the same pass
    /// over the (memory-bound) RF buffer while the chunk is in cache.
    #[allow(clippy::too_many_arguments)]
    fn add_hook(
        &self,
        m_ext: &[f32],
        phf: &[f32],
        delay: f64,
        g: (f32, f32),
        dr: &mut [f32],
        di: &mut [f32],
        hook: impl Fn(usize, &mut [f32], &mut [f32]) + Sync,
    ) {
        let (p0, r, c1, c2, lvl, depth, fm) = (
            self.p0 - delay * self.r,
            self.r,
            self.c1,
            self.c2,
            self.lvl,
            self.depth,
            self.fm,
        );
        let (gr, gi) = g;
        let le = m_ext.len();
        let rf = r as f32;
        // Walk audio intervals: inside one, u (position between audio
        // samples) is linear in n, so phase = A + B·u + C·u² and the
        // inner loop vectorises (polynomial sincos, no table gathers).
        dr.par_chunks_mut(PCH)
            .zip(di.par_chunks_mut(PCH))
            .enumerate()
            .for_each(|(c, (sr, si))| {
                let o = c * PCH;
                hook(o, sr, si);
                let mut k = 0;
                while k < sr.len() {
                    let e = p0 + (o + k) as f64 * r;
                    let i = (e.max(0.0) as usize).min(le - 2);
                    // first sample index (in this chunk) of the next interval
                    let x = (i as f64 + 1.0 - p0) / r - o as f64;
                    let mut ke = x.max(0.0) as usize;
                    if (ke as f64) < x {
                        ke += 1;
                    }
                    let ke = if i == le - 2 {
                        sr.len()
                    } else {
                        ke.clamp(k + 1, sr.len())
                    };
                    let u0 = (e - i as f64) as f32;
                    let m0 = m_ext[i];
                    let dm = m_ext[i + 1] - m0;
                    let (pa, pb, pc) = (phf[i], c1 + c2 * m0, 0.5 * c2 * dm);
                    let (aa, ab) = if fm {
                        (lvl, 0.0)
                    } else {
                        (lvl * (1.0 + depth * m0), lvl * depth * dm)
                    };
                    let (rr, ii) = (&mut sr[k..ke], &mut si[k..ke]);
                    for j in 0..rr.len() {
                        let u = u0 + j as f32 * rf;
                        let ph = pa + u * (pb + u * pc);
                        let amp = (aa + ab * u).max(0.0);
                        let (cc, sn) = sincos_poly(ph);
                        rr[j] += amp * (gr * cc - gi * sn);
                        ii[j] += amp * (gr * sn + gi * cc);
                    }
                    k = ke;
                }
            });
    }
}

/// Two FM carriers whose modulation streams share the same sample grid
/// (A2: both composites at fd) added in one pass: same result as two
/// `SoundGen::add` calls, half the memory traffic and loop overhead.
#[allow(clippy::too_many_arguments)]
fn fm2_add(
    s1: &SoundGen,
    s2: &SoundGen,
    m1: &[f32],
    f1: &[f32],
    m2: &[f32],
    f2: &[f32],
    delay: f64,
    g1: (f32, f32),
    g2: (f32, f32),
    dr: &mut [f32],
    di: &mut [f32],
) {
    let (p0, r) = (s1.p0 - delay * s1.r, s1.r);
    let le = m1.len().min(m2.len());
    let rf = r as f32;
    let (a1r, a1i) = (s1.lvl * g1.0, s1.lvl * g1.1);
    let (a2r, a2i) = (s2.lvl * g2.0, s2.lvl * g2.1);
    dr.par_chunks_mut(PCH)
        .zip(di.par_chunks_mut(PCH))
        .enumerate()
        .for_each(|(c, (sr, si))| {
            let o = c * PCH;
            let mut k = 0;
            while k < sr.len() {
                let e = p0 + (o + k) as f64 * r;
                let i = (e.max(0.0) as usize).min(le - 2);
                let x = (i as f64 + 1.0 - p0) / r - o as f64;
                let mut ke = x.max(0.0) as usize;
                if (ke as f64) < x {
                    ke += 1;
                }
                let ke = if i == le - 2 {
                    sr.len()
                } else {
                    ke.clamp(k + 1, sr.len())
                };
                let u0 = (e - i as f64) as f32;
                let (pa1, pb1, pc1) = (
                    f1[i],
                    s1.c1 + s1.c2 * m1[i],
                    0.5 * s1.c2 * (m1[i + 1] - m1[i]),
                );
                let (pa2, pb2, pc2) = (
                    f2[i],
                    s2.c1 + s2.c2 * m2[i],
                    0.5 * s2.c2 * (m2[i + 1] - m2[i]),
                );
                let (rr, ii) = (&mut sr[k..ke], &mut si[k..ke]);
                for j in 0..rr.len() {
                    let u = u0 + j as f32 * rf;
                    let (c1, n1) = sincos_poly(pa1 + u * (pb1 + u * pc1));
                    let (c2, n2) = sincos_poly(pa2 + u * (pb2 + u * pc2));
                    rr[j] += a1r * c1 - a1i * n1 + a2r * c2 - a2i * n2;
                    ii[j] += a1r * n1 + a1i * c1 + a2r * n2 + a2i * c2;
                }
                k = ke;
            }
        });
}

/// Limiter + algebraic FM discriminator over a block (vectorises: each output
/// only needs its own and the previous input sample): t = tan(Δφ/2) =
/// Im(z z*₋₁) / (|z|·|z₋₁| + Re(z z*₋₁)), Δφ = 2 atan(t) by an odd minimax
/// polynomial (no atan2). Output = Δφ·k; `prev` carries the last sample.
fn fm_disc(tr: &[f32], ti: &[f32], prev: &mut (f32, f32), k: f32, out: &mut Vec<f32>) {
    let n = tr.len().min(ti.len());
    out.clear();
    out.resize(n, 0.0);
    if n == 0 {
        return;
    }
    let disc = |pr: f32, pi: f32, i: f32, q: f32| {
        let cross = pr * q - pi * i;
        let dot = pr * i + pi * q;
        let r2 = 0.5 * (i * i + q * q + pr * pr + pi * pi);
        // ((v0.8.136, critic) the whole ±π: `stereo::half_angle`)
        2.0 * stereo::half_angle(cross, r2 + dot) * k
    };
    out[0] = disc(prev.0, prev.1, tr[0], ti[0]);
    let (a, b) = (&tr[..n], &ti[..n]);
    for j in 1..n {
        out[j] = disc(a[j - 1], b[j - 1], a[j], b[j]);
    }
    *prev = (tr[n - 1], ti[n - 1]);
}

/// (v0.8.136) The IF noise table's makings: the 2^18-point plans and the white spectrum (fixed
/// seed), kept so a redesigned IF only filters it again.
struct NoiseTab {
    fwd: Arc<dyn Fft<f32>>,
    inv: Arc<dyn Fft<f32>>,
    white: Vec<Complex32>,
}

/// Fractional part of a f64 (no libm `floor` call: plain truncation).
#[inline]
fn frac64(x: f64) -> f64 {
    let f = x - (x as i64) as f64;
    if f < 0.0 {
        f + 1.0
    } else {
        f
    }
}

/// Overlap-save FFT convolution engine (complex taps). The caller owns the
/// input buffer `ext = [taps-1 history | body]`; output = body length.
/// out[i] = Σ_k h[k] ext[taps-1 + i - k]  (causal; delay (taps-1)/2 for centred taps).
struct FftConv {
    n: usize,
    taps: usize,
    hop: usize,
    spec: Vec<Complex32>,
    fwd: Arc<dyn Fft<f32>>,
    inv: Arc<dyn Fft<f32>>,
    scratch_len: usize,
}

/// (v0.8.136, critic) One FFT planner for the module's convolutions, its plans kept (each filter
/// made its own planner and planned again).
fn fft_plans(n: usize) -> (Arc<dyn Fft<f32>>, Arc<dyn Fft<f32>>) {
    static PLANNER: std::sync::Mutex<Option<FftPlanner<f32>>> = std::sync::Mutex::new(None);
    let mut g = PLANNER.lock().unwrap_or_else(|e| e.into_inner());
    let p = g.get_or_insert_with(FftPlanner::new);
    (p.plan_fft_forward(n), p.plan_fft_inverse(n))
}

impl FftConv {
    fn new(hr: &[f32], hi: &[f32], n: usize) -> Self {
        let taps = hr.len();
        assert!(taps < n / 2);
        let (fwd, inv) = fft_plans(n);
        let mut spec = vec![Complex32::new(0.0, 0.0); n];
        for k in 0..taps {
            // 1/n folds the unnormalised inverse FFT scale into the spectrum.
            spec[k] = Complex32::new(hr[k] / n as f32, hi[k] / n as f32);
        }
        fwd.process(&mut spec);
        let scratch_len = fwd
            .get_inplace_scratch_len()
            .max(inv.get_inplace_scratch_len());
        FftConv {
            n,
            taps,
            hop: n - (taps - 1),
            spec,
            fwd,
            inv,
            scratch_len,
        }
    }

    fn delay(&self) -> usize {
        (self.taps - 1) / 2
    }

    /// `er`/`ei`: ext buffers (len = taps-1 + out len). `ei = None` → real input.
    fn run(&self, er: &[f32], ei: Option<&[f32]>, or: &mut [f32], oi: &mut [f32]) {
        let m = self.taps - 1;
        let (n, hop, len) = (self.n, self.hop, er.len());
        debug_assert_eq!(len, m + or.len());
        let zero = Complex32::new(0.0, 0.0);
        or.par_chunks_mut(hop)
            .zip(oi.par_chunks_mut(hop))
            .enumerate()
            .for_each_init(
                || (vec![zero; n], vec![zero; self.scratch_len]),
                |(buf, scr), (c, (r, i))| {
                    let s = c * hop;
                    let avail = (len - s).min(n);
                    match ei {
                        Some(ei) => {
                            for k in 0..avail {
                                buf[k] = Complex32::new(er[s + k], ei[s + k]);
                            }
                        }
                        None => {
                            for k in 0..avail {
                                buf[k] = Complex32::new(er[s + k], 0.0);
                            }
                        }
                    }
                    buf[avail..].fill(zero);
                    self.fwd.process_with_scratch(buf, scr);
                    for (b, h) in buf.iter_mut().zip(&self.spec) {
                        *b *= *h;
                    }
                    self.inv.process_with_scratch(buf, scr);
                    for k in 0..r.len() {
                        r[k] = buf[m + k].re;
                        i[k] = buf[m + k].im;
                    }
                },
            );
    }
}


/// Real-input × complex-taps dot product (8 lanes, vectorises).
#[inline]
fn dot_rc(x: &[f32], hr: &[f32], hi: &[f32]) -> (f32, f32) {
    let (mut ar, mut ai) = ([0f32; 8], [0f32; 8]);
    for ((xc, rc), ic) in x
        .chunks_exact(8)
        .zip(hr.chunks_exact(8))
        .zip(hi.chunks_exact(8))
    {
        for l in 0..8 {
            ar[l] += xc[l] * rc[l];
            ai[l] += xc[l] * ic[l];
        }
    }
    (ar.iter().sum(), ai.iter().sum())
}

/// Complex-input × complex-taps dot product.
#[inline]
fn dot_cc(xr: &[f32], xi: &[f32], hr: &[f32], hi: &[f32]) -> (f32, f32) {
    let (mut ar, mut ai) = ([0f32; 8], [0f32; 8]);
    for (((a, b), rc), ic) in xr
        .chunks_exact(8)
        .zip(xi.chunks_exact(8))
        .zip(hr.chunks_exact(8))
        .zip(hi.chunks_exact(8))
    {
        for l in 0..8 {
            ar[l] += a[l] * rc[l] - b[l] * ic[l];
            ai[l] += b[l] * rc[l] + a[l] * ic[l];
        }
    }
    (ar.iter().sum(), ai.iter().sum())
}

/// Complex-input × real-taps dot product.
#[inline]
fn dot_cr(xr: &[f32], xi: &[f32], h: &[f32]) -> (f32, f32) {
    let (mut ar, mut ai) = ([0f32; 8], [0f32; 8]);
    for ((a, b), hc) in xr
        .chunks_exact(8)
        .zip(xi.chunks_exact(8))
        .zip(h.chunks_exact(8))
    {
        for l in 0..8 {
            ar[l] += a[l] * hc[l];
            ai[l] += b[l] * hc[l];
        }
    }
    (ar.iter().sum(), ai.iter().sum())
}

/// Streaming decimating FIR (complex taps, real or complex input). Only the
/// kept outputs are computed (polyphase-equivalent cost).
struct Decim {
    /// Reversed taps (oldest first), length multiple of 8.
    hr: Vec<f32>,
    hi: Vec<f32>,
    /// All imaginary taps zero (cheaper complex-input path).
    real_taps: bool,
    d: usize,
    hist_r: Vec<f32>,
    hist_i: Vec<f32>,
    /// Virtual ext index ([hist | x]) of the newest sample of the next output.
    next: usize,
}

impl Decim {
    /// `h_r/h_i`: causal taps (k = 0 newest).
    fn new(h_r: &[f32], h_i: &[f32], d: usize) -> Self {
        let l = h_r.len().div_ceil(8) * 8;
        let at = |v: &[f32], k: usize| if k < v.len() { v[k] } else { 0.0 };
        let hr = (0..l).map(|j| at(h_r, l - 1 - j)).collect();
        let hi: Vec<f32> = (0..l).map(|j| at(h_i, l - 1 - j)).collect();
        let real_taps = hi.iter().all(|&v| v == 0.0);
        Decim {
            hr,
            hi,
            real_taps,
            d,
            hist_r: vec![0.0; l - 1],
            hist_i: vec![0.0; l - 1],
            next: l - 1,
        }
    }

    fn reset(&mut self) {
        self.hist_r.fill(0.0);
        self.hist_i.fill(0.0);
        self.next = self.hr.len() - 1;
    }

    /// Feed a block; outputs replace the contents of `or`/`oi`. Returns the
    /// index (in this input block) of the newest sample of the first output.
    fn run(
        &mut self,
        xr: &[f32],
        xi: Option<&[f32]>,
        or: &mut Vec<f32>,
        oi: &mut Vec<f32>,
    ) -> usize {
        let l = self.hr.len();
        let m = l - 1;
        let n = xr.len();
        let total = m + n;
        let first = self.next;
        let count = if first < total {
            (total - 1 - first) / self.d + 1
        } else {
            0
        };
        or.clear();
        or.resize(count, 0.0);
        oi.clear();
        oi.resize(count, 0.0);
        let (hr, hi, d, hist_r, hist_i) = (&self.hr, &self.hi, self.d, &self.hist_r, &self.hist_i);
        let rt = self.real_taps;
        let dot = |xr: &[f32], xi: &[f32]| {
            if rt {
                dot_cr(xr, xi, hr)
            } else {
                dot_cc(xr, xi, hr, hi)
            }
        };
        const OC: usize = 512;
        or.par_chunks_mut(OC)
            .zip(oi.par_chunks_mut(OC))
            .enumerate()
            .for_each(|(c, (ro, io))| {
                // ((v0.8.136, critic) the straddling window's buffers only where one straddles:
                // the first chunk's first outputs; two allocations every chunk before)
                let mut win: Option<(Vec<f32>, Vec<f32>)> = None;
                for q in 0..ro.len() {
                    let e = first + (c * OC + q) * d;
                    let ws = e + 1 - l;
                    let (s, t) = if ws >= m {
                        let a = ws - m;
                        match xi {
                            Some(xi) => dot(&xr[a..a + l], &xi[a..a + l]),
                            None => dot_rc(&xr[a..a + l], hr, hi),
                        }
                    } else {
                        // window straddles the previous block
                        let (wr, wi) = win.get_or_insert_with(|| (vec![0f32; l], vec![0f32; l]));
                        for j in 0..l {
                            let idx = ws + j;
                            if idx < m {
                                wr[j] = hist_r[idx];
                                wi[j] = hist_i[idx];
                            } else {
                                wr[j] = xr[idx - m];
                                wi[j] = xi.map_or(0.0, |x| x[idx - m]);
                            }
                        }
                        dot(wr, wi)
                    };
                    ro[q] = s;
                    io[q] = t;
                }
            });
        // history = last m samples of [hist | x]
        if n >= m {
            self.hist_r.copy_from_slice(&xr[n - m..]);
            match xi {
                Some(xi) => self.hist_i.copy_from_slice(&xi[n - m..]),
                None => self.hist_i.fill(0.0),
            }
        } else {
            self.hist_r.drain(..n);
            self.hist_r.extend_from_slice(xr);
            self.hist_i.drain(..n);
            match xi {
                Some(xi) => self.hist_i.extend_from_slice(xi),
                None => self.hist_i.extend(std::iter::repeat_n(0.0, n)),
            }
        }
        self.next = first + count * self.d - n;
        first - m
    }
}

/// Carrier PLL state of the synchronous detector: the NCO's phase at the next block's centre
/// (cycles, [0, 1)) and its frequency (cycles a block), the slow average of the carrier's level
/// (the phase detector's normalisation), the last phase error; (v0.8.136, critic) the lock
/// indicator, whether it hunts (the frequency aid on) and the aid's smoothed difference.
#[derive(Clone, Copy)]
struct Pll {
    theta: f32,
    omega: f32,
    mag: f32,
    pe: f32,
    lock: f32,
    hunt: bool,
    fd: f32,
}

impl Default for Pll {
    fn default() -> Self {
        Pll { theta: 0.0, omega: 0.0, mag: 1.0, pe: 0.0, lock: 0.0, hunt: true, fd: 0.0 }
    }
}

/// (v0.8.136, critic) The reference tank on one chunk (`o`: its first sample, `len` samples): the
/// IF limited (z/|z|: the picture's AM off, its phase kept), then y[k] = a·y[k−1] + (1 − p)·x[k]
/// with a = p·e^{j·rot} — one tuned circuit on the vision carrier (the coil's detuning in its
/// rotation), as the TDA2540's limiter and reference LC network; run in from rest over `warm`
/// samples before the chunk (the first chunk from the last frame's state `y0`: the result does
/// not depend on the chunking beyond 1e-8). Limited again, it is the reference: Re(z·y*)/|y|
/// into `re` and Im into `im` (when given). Returns the state at the chunk's end and the chunk's
/// Σ y[k]·y*[k−1] (the AFT discriminator's: its angle is the carrier's frequency).
#[allow(clippy::too_many_arguments)]
fn tank_chunk(
    o: usize,
    len: usize,
    zr: &[f32],
    zi: &[f32],
    a: (f32, f32),
    g: f32,
    warm: usize,
    y0: Option<(f32, f32)>,
    mut re: Option<&mut [f32]>,
    mut im: Option<&mut [f32]>,
) -> ((f32, f32), (f64, f64)) {
    let (ar, ai) = a;
    let (mut yr, mut yi) = match y0 {
        Some(y) => y,
        None => {
            let mut y = (0.0f32, 0.0f32);
            for k in o.saturating_sub(warm)..o {
                let l = g / (zr[k] * zr[k] + zi[k] * zi[k]).sqrt().max(1e-12);
                y = (ar * y.0 - ai * y.1 + l * zr[k], ar * y.1 + ai * y.0 + l * zi[k]);
            }
            y
        }
    };
    let (mut sr, mut si) = (0.0f64, 0.0f64);
    let (mut lr, mut li) = (0.0f32, 0.0f32);
    for k in 0..len {
        let (x, y) = (zr[o + k], zi[o + k]);
        let (pr, pi) = (yr, yi);
        let l = g / (x * x + y * y).sqrt().max(1e-12);
        yr = ar * pr - ai * pi + l * x;
        yi = ar * pi + ai * pr + l * y;
        // the discriminator's product (a partial sum every 256 samples into f64)
        lr += yr * pr + yi * pi;
        li += yi * pr - yr * pi;
        if k & 255 == 255 {
            sr += lr as f64;
            si += li as f64;
            (lr, li) = (0.0, 0.0);
        }
        if re.is_some() || im.is_some() {
            let inv = 1.0 / (yr * yr + yi * yi).sqrt().max(1e-12);
            if let Some(d) = re.as_deref_mut() {
                d[k] = (x * yr + y * yi) * inv;
            }
            if let Some(q) = im.as_deref_mut() {
                q[k] = (y * yr - x * yi) * inv;
            }
        }
    }
    ((yr, yi), (sr + lr as f64, si + li as f64))
}

/// (v0.8.136, critic) The AFT discriminator of a set without a tank or a locked loop: the
/// carrier's frequency (Hz) from the IF's 4-sample sums (the colour subcarrier nulled, ±fs/8
/// unambiguous), Σ h1·h0* over the frame in parallel chunks (summed in order: the same on any
/// number of threads).
fn carrier_lag4(zr: &[f32], zi: &[f32], fs: f64) -> f64 {
    let parts: Vec<(f64, f64)> = zr
        .par_chunks(PCH)
        .zip(zi.par_chunks(PCH))
        .map(|(r, i)| {
            let (mut sr, mut si) = (0.0f64, 0.0f64);
            for (a, b) in r.chunks_exact(8).zip(i.chunks_exact(8)) {
                let (h0r, h0i) = (a[0] + a[1] + a[2] + a[3], b[0] + b[1] + b[2] + b[3]);
                let (h1r, h1i) = (a[4] + a[5] + a[6] + a[7], b[4] + b[5] + b[6] + b[7]);
                sr += (h1r * h0r + h1i * h0i) as f64;
                si += (h1i * h0r - h1r * h0i) as f64;
            }
            (sr, si)
        })
        .collect();
    let (sr, si) = parts.iter().fold((0.0, 0.0), |a, p| (a.0 + p.0, a.1 + p.1));
    si.atan2(sr) / (2.0 * PI) * fs / 4.0
}

/// Synchronous detector pass 3 on one chunk (block offset `o`): de-rotate z
/// with the per-PLL-block reference (`refs`: PLL phase at the block centre
/// and frequency per block, centre-to-first-sample offset `half`): phasor
/// at the block's first sample, then a per-sample step. In-phase → `d`;
/// with `Q` also the quadrature → `q` (z·conj(ref) = d + j·q).
#[inline(always)]
fn sync_derotate<const Q: bool>(
    o: usize,
    d: &mut [f32],
    q: &mut [f32],
    zr: &[f32],
    zi: &[f32],
    refs: (&[f32], &[f32], f32),
) {
    let (th, om, half) = refs;
    for (j, blk) in d.chunks_mut(PLL_B).enumerate() {
        let b = o / PLL_B + j;
        let (mut rr, mut ri) = sincos_poly(th[b] - om[b] * half);
        let (cw, sw) = sincos_poly(om[b] * (1.0 / PLL_B as f32));
        let base = o + j * PLL_B;
        for (k, v) in blk.iter_mut().enumerate() {
            *v = zr[base + k] * rr + zi[base + k] * ri;
            if Q {
                q[j * PLL_B + k] = zi[base + k] * rr - zr[base + k] * ri;
            }
            let t = rr * cw - ri * sw;
            ri = rr * sw + ri * cw;
            rr = t;
        }
    }
}

/// (v0.8.136) The detector's curve `f` on the way into `vid`, through the sound trap(s) when
/// `tr` gives them (their run-in samples before each `PCH` chunk, carrier 1's trap, carrier 2's
/// / the NICAM carrier's): parallel chunks, each trap run in over its `TRAP_WARM` samples.
fn trap_pass<F: Fn(f32) -> f32 + Sync>(f: F, det: &[f32], vid: &mut [f32], tr: Option<(&[f32], Biquad, Option<Biquad>)>) {
    let Some((warm, proto, proto2)) = tr else {
        vid.par_chunks_mut(PCH).zip(det.par_chunks(PCH)).for_each(|(y, x)| {
            for (o, &v) in y.iter_mut().zip(x) {
                *o = f(v);
            }
        });
        return;
    };
    vid.par_chunks_mut(PCH).zip(det.par_chunks(PCH)).zip(warm.par_chunks(TRAP_WARM)).for_each(|((y, x), wm)| {
        let mut bq = proto;
        bq.clear();
        match proto2 {
            None => {
                for &v in wm {
                    bq.tick(f(v));
                }
                for (o, &v) in y.iter_mut().zip(x) {
                    *o = bq.tick(f(v));
                }
            }
            Some(p2) => {
                // cascade: carrier-1 trap + carrier-2 / NICAM trap
                let mut b2 = p2;
                b2.clear();
                for &v in wm {
                    b2.tick(bq.tick(f(v)));
                }
                for (o, &v) in y.iter_mut().zip(x) {
                    *o = b2.tick(bq.tick(f(v)));
                }
            }
        }
    });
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

/// FM sound pre-emphasis at 48 kHz (lead-lag: zero `fz`, pole `fp`, unity
/// DC) whose magnitude follows the analog network up to 15 kHz. The
/// receivers de-emphasise with the analog-exact inverse at a far higher
/// rate (fs/32, satellite R/128); a plain bilinear design at 48 kHz (pole
/// near Nyquist, compressed by the frequency warping) would leave +1.7 dB at
/// 15 kHz for 75 µs + 18 kHz. The zero (≤ 3.2 kHz) barely warps and is
/// kept; the pole is placed so the response is exact at 15 kHz: net error
/// within ±0.05 dB from 0 to 15 kHz (75 µs, 50 µs, J.17).
/// (v0.8.136, critic) The FM pre-emphasis network's pole: far above the audio band (a real
/// 75 / 50 µs network rises to well beyond 15 kHz; the receiver's RC de-emphasis has no zero to
/// cancel an 18 kHz one), 50 kHz.
pub(crate) const FP_PRE: f64 = 50_000.0;

/// (v0.8.136) The exact inverse of `fm_preemph_48k` (the 48 kHz receivers' de-emphasis: the
/// analog RC up to 15 kHz, net within 0.4 dB of flat with the 50 kHz pole).
pub(crate) fn fm_deemph_48k(fz: f64, fp: f64) -> Biquad {
    let fs = AUDIO_RATE;
    let fe = 15_000.0;
    let w = fs / PI * (PI * fe / fs).tan();
    let t2 = (1.0 + (fe / fz).powi(2)) / (1.0 + (fe / fp).powi(2));
    let pole = w / ((1.0 + (w / fz).powi(2)) / t2 - 1.0).sqrt();
    Biquad::lead_lag(pole, fz, fs)
}

pub(crate) fn fm_preemph_48k(fz: f64, fp: f64) -> Biquad {
    let fs = AUDIO_RATE;
    let fe = 15_000.0;
    // bilinear transform: digital f ↔ analog W = (fs/π)·tan(πf/fs)
    let w = fs / PI * (PI * fe / fs).tan();
    let t2 = (1.0 + (fe / fz).powi(2)) / (1.0 + (fe / fp).powi(2));
    let pole = w / ((1.0 + (w / fz).powi(2)) / t2 - 1.0).sqrt();
    Biquad::lead_lag(fz, pole, fs)
}

/// Transmitter VSB filter (re vision carrier): full upper sideband to
/// `hi` (normally rf_video_bw), vestige to -vsb_lower, smooth 0.5 / 0.3 MHz
/// skirts.
fn vsb_response(s: &Standard, f: f64, hi: f64) -> f64 {
    let lo = s.vsb_lower;
    taper(f, -lo - 0.5e6, -lo) * (1.0 - taper(f, hi, hi + 0.3e6))
}

/// Receiver IF response (re vision carrier, after tuning): Nyquist slope
/// (50 % at carrier), flat video, intercarrier sound shelf ≈ -20 dB from
/// `snd_lo` to `snd_hi` (mono: sound carrier ± 0.2 MHz; stereo / NICAM sets
/// pass all their sound carriers flat), −50 dB floor elsewhere (finite
/// adjacent-channel rejection). Gain 2 in the flat region so the detected
/// video has unity gain.
fn if_response(s: &Standard, f: f64, snd_lo: f64, snd_hi: f64) -> f64 {
    let n = s.vsb_lower.min(0.75e6);
    let shelf = 0.1;
    let t1 = snd_lo;
    let t2 = snd_hi;
    let t3 = t2 + 0.35e6;
    let h = if f < -n {
        0.0
    } else if f < n {
        0.5 + 0.5 * f / n
    } else if f < t1 {
        // (v0.8.136, critic) the video side's roll-off as real intercarrier SAW filters have
        // it, interpolated in dB from the flat region down to the sound shelf (-20 dB at
        // `snd_lo`): the colour subcarrier sits on the slope (EPCOS M1967M: -1 dB at 3.58 MHz,
        // -3 at 3.83, -7.4 at 4.08; G1975M -2.8 dB at 4.43 MHz; K6264K -2.2 dB): mistuned, the
        // colour fades gradually ("tune for best colour") instead of falling off a cliff
        let pts = if_rolloff(s);
        let mut db = 0.0;
        if f > pts[0].0 {
            db = -20.0;
            let mut prev = pts[0];
            for &p in pts[1..].iter().chain(std::iter::once(&(t1, -20.0))) {
                let p = if p.0 <= prev.0 { (prev.0 + 1.0, p.1) } else { p };
                if f <= p.0 {
                    db = prev.1 + (p.1 - prev.1) * (f - prev.0) / (p.0 - prev.0);
                    break;
                }
                prev = p;
            }
        }
        10f64.powf(db.max(-20.0) / 20.0)
    } else if f < t2 {
        shelf
    } else {
        shelf * (1.0 - taper(f, t2, t3))
    };
    2.0 * h.max(0.003)
}

/// (v0.8.136, critic) The IF's video-side roll-off (MHz from the vision carrier, dB re the flat
/// region), per system, after the intercarrier SAW filters' sheets: M / N (EPCOS M1967M), B / G
/// (G1975M), D / K and L (K6264K), I (interpolated between them); the sound shelf (-20 dB) at the
/// sound region's start follows.
fn if_rolloff(s: &Standard) -> [(f64, f64); 4] {
    let so = s.sound_offset;
    if so < 5.0e6 {
        [(3.0e6, 0.0), (3.58e6, -1.0), (3.83e6, -3.0), (4.08e6, -7.4)]
    } else if so < 5.8e6 {
        [(3.6e6, 0.0), (4.43e6, -2.8), (4.9e6, -7.0), (5.15e6, -12.0)]
    } else if so < 6.2e6 {
        [(3.9e6, 0.0), (4.43e6, -2.4), (5.2e6, -7.0), (5.6e6, -12.0)]
    } else {
        [(3.9e6, 0.0), (4.43e6, -2.2), (5.6e6, -7.0), (6.0e6, -12.0)]
    }
}

/// (v0.8.136, critic) The group delay a standard receiver's IF has on the video side (s, at `f`
/// Hz from the vision carrier), which the transmitter pre-corrects: M (FCC 73.687(a)(3): 0 to
/// 3.0 MHz, then linear to +170 ns at 3.58 MHz), B / G (BT.470 Fig. 3 curve B, the negative of
/// its pre-correction: -5 / -53 / -90 / -75 / 0 / +170 / +400 ns at 0.25 / 1 / 2 / 3 / 3.75 /
/// 4.43 / 4.8 MHz); the other systems' curves are national (none here).
fn rx_delay_pts(s: &Standard) -> &'static [(f64, f64)] {
    const M: [(f64, f64); 4] = [(0.0, 0.0), (3.0e6, 0.0), (3.58e6, 170e-9), (4.18e6, 346e-9)];
    const BG: [(f64, f64); 8] = [(0.0, 0.0), (0.25e6, -5e-9), (1.0e6, -53e-9), (2.0e6, -90e-9), (3.0e6, -75e-9), (3.75e6, 0.0), (4.43e6, 170e-9), (4.8e6, 400e-9)];
    match s.system {
        System::NtscM | System::NtscJ | System::PalM | System::PalN => &M,
        System::PalBG | System::SecamBG | System::Ntsc443 => &BG,
        _ => &[],
    }
}

/// The phase (rad) of a group delay τ(|f|) piecewise linear through `pts` (held past the last),
/// integrated from the carrier: φ(f) = −2π ∫₀^|f| τ, odd in f (both sidebands delayed alike).
fn gd_phase(pts: &[(f64, f64)], f: f64) -> f64 {
    if pts.is_empty() {
        return 0.0;
    }
    let a = f.abs();
    let mut acc = 0.0;
    for w in pts.windows(2) {
        let ((f0, t0), (f1, t1)) = (w[0], w[1]);
        if a <= f0 {
            break;
        }
        let e = a.min(f1);
        let te = t0 + (t1 - t0) * (e - f0) / (f1 - f0);
        acc += 0.5 * (t0 + te) * (e - f0);
    }
    let last = pts[pts.len() - 1];
    if a > last.0 {
        acc += last.1 * (a - last.0);
    }
    -2.0 * PI * acc * f.signum()
}

// ---------------------------------------------------------------------------
// Multichannel sound: transmitter and receiver state
// ---------------------------------------------------------------------------

/// Root-raised-cosine impulse response, t in symbols, unit energy.
fn rrc(t: f64, a: f64) -> f64 {
    if t.abs() < 1e-9 {
        return 1.0 - a + 4.0 * a / PI;
    }
    if (4.0 * a * t).abs() > 0.0 && ((4.0 * a * t).abs() - 1.0).abs() < 1e-9 {
        let x = PI / (4.0 * a);
        return a / 2f64.sqrt() * ((1.0 + 2.0 / PI) * x.sin() + (1.0 - 2.0 / PI) * x.cos());
    }
    let n = (PI * t * (1.0 - a)).sin() + 4.0 * a * t * (PI * t * (1.0 + a)).cos();
    n / (PI * t * (1.0 - (4.0 * a * t).powi(2)))
}

/// Transmit side of the multichannel sound.
struct McTx {
    ip: Interp48,
    /// 48 kHz processed signals: [0] carrier-1 audio (BTSC: S, A2: M),
    /// [1] BTSC D (compressed) / A2: R, [2] BTSC SAP audio.
    aud: Aud48,
    /// (v0.8.136) The inputs' 15 kHz band limit (SAP 10 kHz); the steep low-pass after the
    /// limiter / compander (`fir`).
    fir_in: [StreamFir; 3],
    fir: [StreamFir; 3],
    pre: [Biquad; 3],
    dbx: Dbx,
    /// (v0.8.136) SAP's own dbx-TV encoder (OET-60: the SAP is companded as the L − R).
    dbx_sap: Dbx,
    comp1: CompStream,
    comp2: CompStream,
    sap_dphi: f64,
    tmp: [Vec<f32>; 3],
    /// Composite value scratch.
    cv: [Vec<f32>; 3],
    // --- NICAM
    rs: [RatResampler; 2],
    j17: [Biquad; 2],
    fifo: VecDeque<(i16, i16)>,
    enc: NicamEncoder,
    /// Quadrant symbols; `k0` = absolute index of `syms[0]`.
    syms: VecDeque<u8>,
    k0: u64,
    /// RRC pulse table at fs/4 [NIC_Q][jt], its half span (fs/4 samples),
    /// half span at fs (for scheduling), samples per symbol (fs), carrier
    /// cycles per sample (fs).
    tab: Vec<f32>,
    jt: usize,
    half4: usize,
    half: usize,
    p: f64,
    cps: f64,
    /// Carrier table e^{j2π·cps·k}, k < NCO_BLK.
    car_r: Vec<f32>,
    car_i: Vec<f32>,
    t32: [Vec<f32>; 2],
    keep_debug: bool,
    /// (v0.8.136) Dual mono: programme B's 64 samples for the next (odd) frame.
    dual_b: [i16; 64],
}

impl McTx {
    fn new(s: &Standard, plan: &McPlan, debug: bool) -> Self {
        let fs = s.fs;
        let p = fs / nicam::SYMBOL_RATE;
        let p4 = p / NIC_UP as f64;
        let half4 = (NIC_SPAN * p4).ceil() as usize;
        let half = half4 * NIC_UP;
        let jt = 2 * half4 + 1;
        let mut tab = Vec::new();
        let cps = plan.fnic / fs;
        if plan.sys == SndSys::Nicam {
            tab.reserve(NIC_Q * jt);
            for q in 0..NIC_Q {
                let fq = q as f64 / NIC_Q as f64;
                for j in 0..jt {
                    let o = j as f64 - half4 as f64;
                    tab.push(rrc((o - fq) / p4, plan.alpha) as f32);
                }
            }
        }
        let fz = 1.0 / (2.0 * PI * s.sound_preemph);
        // ((v0.8.136, critic) the mono path's 48 kHz design matched to the analog network up to
        // 15 kHz, its pole far above the band (`FP_PRE`))
        let pre = fm_preemph_48k(fz, FP_PRE);
        // ((v0.8.136, critic) after the pre-emphasis and the limiter: flat to 14 kHz, -60 dB at
        // fH (OET-60's mask): a 127-tap Kaiser low-pass; SAP's 10 kHz)
        let lp = || StreamFir::new(ntsc_base::dsp::lowpass_kaiser(14_850.0, AUDIO_RATE, 127, 5.65));
        let lp_sap = StreamFir::new(ntsc_base::dsp::lowpass_kaiser(10_000.0, AUDIO_RATE, 127, 5.65));
        let mut fifo = VecDeque::new();
        fifo.extend(std::iter::repeat_n((0i16, 0i16), 64));
        McTx {
            ip: Interp48::new(),
            aud: Aud48::new(),
            fir_in: [
                StreamFir::new(lowpass(15_000.0, AUDIO_RATE, 95)),
                StreamFir::new(lowpass(15_000.0, AUDIO_RATE, 95)),
                StreamFir::new(lowpass(10_000.0, AUDIO_RATE, 95)),
            ],
            fir: [lp(), lp(), lp_sap],
            pre: [pre, pre, pre],
            dbx: Dbx::encoder(AUDIO_RATE),
            dbx_sap: Dbx::encoder(AUDIO_RATE),
            comp1: CompStream::new(),
            comp2: CompStream::new(),
            sap_dphi: 0.0,
            tmp: [Vec::new(), Vec::new(), Vec::new()],
            cv: [Vec::new(), Vec::new(), Vec::new()],
            rs: [
                RatResampler::new(2, 3, 15_200.0, 96_000.0, 127),
                RatResampler::new(2, 3, 15_200.0, 96_000.0, 127),
            ],
            j17: [Biquad::lead_lag(477.0, 4135.0, 32_000.0); 2],
            fifo,
            enc: NicamEncoder::new(),
            syms: VecDeque::new(),
            k0: 0,
            tab,
            jt,
            half4,
            half,
            p,
            cps,
            car_r: (0..NCO_BLK)
                .map(|k| (2.0 * PI * cps * k as f64).cos() as f32)
                .collect(),
            car_i: (0..NCO_BLK)
                .map(|k| (2.0 * PI * cps * k as f64).sin() as f32)
                .collect(),
            t32: [Vec::new(), Vec::new()],
            keep_debug: debug,
            dual_b: [0; 64],
        }
    }
}

/// J.17 pre-emphasis scaling (keeps ±1 programme at 1 kHz inside 14 bits).
const J17_GAIN: f32 = 0.375;
/// BTSC stereo blend: L−R noise estimate (dB re full deviation) for mono / full stereo.
/// (Calibrated: the quadrature noise detector reads ≈ 68 dB at CNR 60 dB
/// (≈ 69 dB floor: intercarrier buzz), ≈ 56 dB at 40 dB, ≈ 46 dB at 30 dB;
/// full stereo above CNR ≈ 39 dB, mono below ≈ 29 dB.)
const BLEND_LO_DB: f32 = 45.0;
const BLEND_HI_DB: f32 = 55.0;
/// NICAM mute threshold (concealed samples per 1 ms frame, smoothed; 0.5 ≈
/// bit-error ratio 1e-3), release threshold and the time the error rate must
/// stay below it before NICAM is used again.
const NIC_MUTE: f32 = 0.5;
const NIC_UNMUTE: f32 = 0.1;
const NIC_HOLD_S: f32 = 0.5;

/// Receive side of the multichannel sound.
struct McRx {
    btsc: BtscRx,
    a2m: AudioPath,
    a2r: AudioPath,
    ident: A2Ident,
    dec2b: Decim,
    decn: Decim,
    ur: Vec<f32>,
    ui: Vec<f32>,
    t3r: Vec<f32>,
    t3i: Vec<f32>,
    t4r: Vec<f32>,
    t4i: Vec<f32>,
    disc2: (f32, f32),
    dem_b: Vec<f32>,
    dem_c: Vec<f32>,
    deem: [Biquad; 3],
    dbx: Dbx,
    blend: f32,
    sgain: f32,
    nic: NicamRx,
    nic_deem: [Biquad; 2],
    nic_rs: [RatResampler; 2],
    nic48: VecDeque<(f32, f32)>,
    nic_play: bool,
    nic_ok: bool,
    nic_fade: f32,
    nic_good_s: f32,
    tmp48: [Vec<f32>; 3],
    t48: [Vec<f32>; 2],
    snr_db: f32,
    /// NICAM output DC blocker states (x, y) per channel.
    nic_hp: [(f32, f32); 2],
    /// Raw discriminator output of A2 carrier 2 (scratch).
    raw2: Vec<f32>,
    /// (v0.8.136) EIAJ's receiver; SAP's own dbx-TV decoder and its 10 kHz low-pass; the
    /// NICAM samples' scratch.
    eiaj: EiajRx,
    dbx_sap: Dbx,
    sap_lp: [Biquad; 2],
    nic_tmp: Vec<f32>,
}

impl McRx {
    fn new(s: &Standard, plan: &McPlan) -> Self {
        let fs = s.fs;
        let fd = fs / CD as f64;
        let fh = fs / s.spl as f64;
        let fz = 1.0 / (2.0 * PI * s.sound_preemph);
        let de = fm_deemph_48k(fz, FP_PRE);
        // A2: per-carrier sound IF ±150 kHz (rejects the other carrier).
        let h2 = lowpass(150e3, fs / D1 as f64, 63);
        // NICAM matched filter (RRC) at fs/8, decimate by 2 → fs/16.
        let p8 = fs / D1 as f64 / nicam::SYMBOL_RATE;
        let hl = (NIC_SPAN_RX * p8).ceil() as usize;
        let hn: Vec<f32> = (0..2 * hl + 1)
            .map(|k| (rrc((k as f64 - hl as f64) / p8, plan.alpha) / p8) as f32)
            .collect();
        McRx {
            btsc: BtscRx::new(fd, fh),
            a2m: AudioPath::new(fd, None),
            a2r: AudioPath::new(fd, None),
            ident: A2Ident::new(fd),
            dec2b: Decim::new(&h2, &vec![0.0; h2.len()], D2),
            decn: Decim::new(&hn, &vec![0.0; hn.len()], 2),
            ur: Vec::new(),
            ui: Vec::new(),
            t3r: Vec::new(),
            t3i: Vec::new(),
            t4r: Vec::new(),
            t4i: Vec::new(),
            disc2: (0.0, 0.0),
            dem_b: Vec::new(),
            dem_c: Vec::new(),
            deem: [de, de, de],
            dbx: Dbx::decoder(AUDIO_RATE),
            blend: 0.0,
            sgain: 0.0,
            nic: NicamRx::new(fs / (2 * D1) as f64),
            nic_deem: [Biquad::lead_lag(4135.0, 477.0, 32_000.0); 2],
            nic_rs: [
                RatResampler::new(3, 2, 15_200.0, 96_000.0, 127),
                RatResampler::new(3, 2, 15_200.0, 96_000.0, 127),
            ],
            nic48: VecDeque::new(),
            nic_play: false,
            nic_ok: false,
            nic_fade: 0.0,
            nic_good_s: 0.0,
            tmp48: [Vec::new(), Vec::new(), Vec::new()],
            t48: [Vec::new(), Vec::new()],
            snr_db: 0.0,
            nic_hp: [(0.0, 0.0); 2],
            raw2: Vec::new(),
            eiaj: EiajRx::new(fd),
            dbx_sap: Dbx::decoder(AUDIO_RATE),
            sap_lp: [Biquad::lowpass(10_000.0, 0.541_196, AUDIO_RATE), Biquad::lowpass(10_000.0, 1.306_563, AUDIO_RATE)],
            nic_tmp: Vec::new(),
        }
    }
}

/// dst = src · e^{−j2π·cps·(n0 + k·step)} (exact phasor per 1024 outputs,
/// rotator recurrence in between).
fn rotate_into(
    sr: &[f32],
    si: &[f32],
    dr: &mut Vec<f32>,
    di: &mut Vec<f32>,
    cps: f64,
    n0: u64,
    step: usize,
) {
    dr.resize(sr.len(), 0.0);
    di.resize(sr.len(), 0.0);
    let (ss, sc) = (-2.0 * PI * frac64(step as f64 * cps)).sin_cos();
    let (ss, sc) = (ss as f32, sc as f32);
    dr.par_chunks_mut(1024)
        .zip(di.par_chunks_mut(1024))
        .enumerate()
        .for_each(|(c, (r, i))| {
            let o = c * 1024;
            let p0 = frac64((n0 + (o * step) as u64) as f64 * cps);
            let (s0, c0) = (-2.0 * PI * p0).sin_cos();
            let (mut cr, mut ci) = (c0 as f32, s0 as f32);
            for k in 0..r.len() {
                let (a, bb) = (sr[o + k], si[o + k]);
                r[k] = a * cr - bb * ci;
                i[k] = a * ci + bb * cr;
                let t = cr * sc - ci * ss;
                ci = cr * ss + ci * sc;
                cr = t;
            }
        });
}

/// NICAM transmitter signal, step 1: complex baseband at fs/4 on the
/// block's grid (sample i ↔ block sample 4i): every symbol scatters its RRC
/// pulse (table quantised to 1/64 sample) times its unit QPSK amplitude —
/// real taps, 2 FMAs per tap. Step 2 (`nic_upconvert`, per chunk, fused
/// with the FM/AM carrier generation): linear interpolation to fs and
/// mixing to the NICAM carrier.
fn nic_baseband(tx: &McTx, bb: &mut (Vec<f32>, Vec<f32>), v0: u64, delay: f64, n: usize) {
    let (br, bi) = (&mut bb.0, &mut bb.1);
    br.clear();
    bi.clear();
    if tx.syms.is_empty() {
        return;
    }
    let up = NIC_UP;
    let nb = n / up + 2;
    br.resize(nb, 0.0);
    bi.resize(nb, 0.0);
    let (p4, half4, jt) = (tx.p / up as f64, tx.half4 as i64, tx.jt);
    // symbol k centre, in fs/4 samples of this block
    let base = (tx.half as f64 + 8.0 + delay) / up as f64 - v0 as f64 / up as f64;
    let k0 = tx.k0 as i64;
    let kmax = k0 + tx.syms.len() as i64 - 1;
    const SQ: f32 = std::f32::consts::FRAC_1_SQRT_2;
    const PTS: [(f32, f32); 4] = [(SQ, SQ), (-SQ, SQ), (-SQ, -SQ), (SQ, -SQ)];
    const BCH: usize = 4096;
    br.par_chunks_mut(BCH)
        .zip(bi.par_chunks_mut(BCH))
        .enumerate()
        .for_each(|(c, (r, i))| {
            let o0 = (c * BCH) as i64;
            let o1 = o0 + r.len() as i64;
            let k_lo = ((((o0 - half4 - 2) as f64 - base) / p4).ceil() as i64).max(k0);
            let k_hi = ((((o1 + half4 + 2) as f64 - base) / p4).floor() as i64).min(kmax);
            for k in k_lo..=k_hi {
                let ck = k as f64 * p4 + base;
                let fl = ck.floor();
                let mut q = ((ck - fl) * NIC_Q as f64).round() as usize;
                let mut ik = fl as i64;
                if q == NIC_Q {
                    q = 0;
                    ik += 1;
                }
                let (ar, ai) = PTS[tx.syms[(k - k0) as usize] as usize];
                let st = ik - half4;
                let j0 = (o0 - st).max(0);
                let j1 = (o1 - st).min(jt as i64);
                if j0 >= j1 {
                    continue;
                }
                let (j0, j1) = (j0 as usize, j1 as usize);
                let t = &tx.tab[q * jt + j0..q * jt + j1];
                let off = (st + j0 as i64 - o0) as usize;
                let len = j1 - j0;
                let (rr, ii) = (&mut r[off..off + len], &mut i[off..off + len]);
                for x in 0..len {
                    rr[x] += ar * t[x];
                    ii[x] += ai * t[x];
                }
            }
        });
}

/// Up-convert the fs/4 NICAM baseband for one chunk (block offset `off`,
/// multiple of 4) and add it: per 512 samples an exact carrier phasor
/// (f64) times a pre-computed e^{jωk} table; linear interpolation weights
/// repeat every 4 samples (the fs/4 grid is block aligned).
#[allow(clippy::too_many_arguments)]
fn nic_upconvert(
    tx: &McTx,
    bb: &(Vec<f32>, Vec<f32>),
    v0: u64,
    off: usize,
    g: (f32, f32),
    r: &mut [f32],
    im: &mut [f32],
) {
    let (br, bi) = (&bb.0, &bb.1);
    if br.is_empty() {
        return;
    }
    let up = NIC_UP;
    let (tr, ti) = (&tx.car_r, &tx.car_i);
    for (blk, (rb, ib)) in r
        .chunks_mut(NCO_BLK)
        .zip(im.chunks_mut(NCO_BLK))
        .enumerate()
    {
        let o = off + blk * NCO_BLK;
        let ph = frac64((v0 + o as u64) as f64 * tx.cps);
        let (s0, c0) = (2.0 * PI * ph).sin_cos();
        let (pr, pi) = (
            g.0 * c0 as f32 - g.1 * s0 as f32,
            g.0 * s0 as f32 + g.1 * c0 as f32,
        );
        let i0 = o / up;
        let l = rb.len();
        // expand the fs/4 baseband to fs (linear)
        let (mut xr, mut xi) = ([0f32; NCO_BLK], [0f32; NCO_BLK]);
        for t in 0..l.div_ceil(up) {
            let (b0r, b0i, b1r, b1i) = (br[i0 + t], bi[i0 + t], br[i0 + t + 1], bi[i0 + t + 1]);
            let (dr_, di_) = (0.25 * (b1r - b0r), 0.25 * (b1i - b0i));
            let k0 = t * up;
            for j in 0..up.min(NCO_BLK - k0) {
                xr[k0 + j] = b0r + j as f32 * dr_;
                xi[k0 + j] = b0i + j as f32 * di_;
            }
        }
        // mix (vectorised)
        let (xr, xi, tr, ti) = (&xr[..l], &xi[..l], &tr[..l], &ti[..l]);
        for k in 0..l {
            let er = pr * tr[k] - pi * ti[k];
            let ei = pr * ti[k] + pi * tr[k];
            rb[k] += xr[k] * er - xi[k] * ei;
            ib[k] += xr[k] * ei + xi[k] * er;
        }
    }
}

// ---------------------------------------------------------------------------
// The stage
// ---------------------------------------------------------------------------

/// Parameter groups of the receiver's ageing / alignment controls.
const G_ALIGN: &str = "Receiver: IF alignment";
const G_VAMP: &str = "Receiver: video amplifier";
const G_PSU: &str = "Receiver: power supply";
/// (v0.8.136: Auto, the standard's — 60 Hz with 525 lines, 50 Hz with 625)
const PS_MAINS: &[&str] = &["Auto (the standard's)", "60 Hz", "50 Hz"];
const PS_RECT: &[&str] = &["Full-wave (ripple at 2× mains)", "Half-wave (ripple at mains)"];

/// The IF strip's four tuned stages (stagger tuning): their centres as a
/// fraction of the sound carrier's offset from the vision carrier (NTSC:
/// 0.2, 1.6, 2.9, 3.8 MHz — on the video side of the carrier, the way this
/// model's frequency axis runs; the real IF is inverted) and their −3 dB
/// width (fraction of the same). Illustrative values of a four-stage strip:
/// the response a set was aligned to is the model's nominal IF curve
/// (`if_response`), and only the coils' detuning from there is modelled.
/// ((v0.8.136, critic) a maximally flat stagger-tuned quadruple (Valley & Wallman): the outer
/// stages narrow (0.383 B), the inner wide (0.924 B))
const IF_COILS: [(f64, f64); 4] = [(0.04, 0.37), (0.30, 0.90), (0.68, 0.90), (0.94, 0.37)];

/// What detuning the IF coils by `det` (Hz each) does to the response at
/// `f` (Hz from the vision carrier): the product, over the coils, of a
/// single-tuned stage moved to its new centre over the same stage at its
/// aligned centre — (1 + j·x₀) / (1 + j·x₁), x = 2(f − centre) / width. Far
/// from a coil it is 1; around it the gain rises on the side it moved to and
/// falls on the other, with the phase twisting through it (group-delay
/// error: ringing). Aligned (all 0): exactly 1.
/// (v0.8.164) For the help page's figure: the transmitter's VSB filter and the receiver's IF
/// curve at `f` Hz from the vision carrier (magnitudes; the IF's flat region 1), the IF coils'
/// alignment from the settings included, for a set with one sound carrier (its ±0.2 MHz on the
/// shelf): what `design_if` builds its filters from. The stage does not use it.
pub fn link_curves(p: &ParamSet, s: &Standard, f: f64) -> (f64, f64) {
    let vsb = vsb_response(s, f, s.rf_video_bw);
    let al = ["if_c1", "if_c2", "if_c3", "if_c4"].map(|k| p.get(k) as f64 * 1e6);
    let (ar, ai) = if_align(s, f, &al);
    let so = s.sound_offset;
    (vsb, 0.5 * if_response(s, f, so - 0.2e6, so + 0.2e6) * ar.hypot(ai))
}

fn if_align(s: &Standard, f: f64, det: &[f64; 4]) -> (f64, f64) {
    let (mut re, mut im) = (1.0f64, 0.0f64);
    for (k, &(c, w)) in IF_COILS.iter().enumerate() {
        if det[k] == 0.0 {
            continue;
        }
        let (c, w) = (c * s.sound_offset, w * s.sound_offset);
        let x0 = 2.0 * (f - c) / w;
        let x1 = 2.0 * (f - c - det[k]) / w;
        // (1 + j x0) / (1 + j x1)
        let d = 1.0 + x1 * x1;
        let (rr, ri) = ((1.0 + x0 * x1) / d, (x0 - x1) / d);
        (re, im) = (re * rr - im * ri, re * ri + im * rr);
    }
    (re, im)
}

/// The video amplifier after the detector with dried-out coupling
/// capacitors: it loses the low frequencies. Modelled as the signal minus
/// `loss` × its low-pass (time constant τ) about blanking level: a large
/// bright area sags darker along the line, and after it the level dips
/// below its true value and creeps back over τ — the dark (or after dark
/// areas, light) trail to its right that old sets called streaking. Only
/// the picture part of each line: the sync separator is fed before this
/// stage, and the stage's DC restorer resets it during blanking. `drift`:
/// the parts wander as the set warms (a slow random walk of τ and loss,
/// ±30 %).
struct VideoAmp {
    /// The low-pass state (volts; blanking = 0 V).
    lp: f32,
    walk: (f64, f64),
    /// Its own random source (the link's drives the noise: drawing from it
    /// would change the noise).
    rng: Rng,
}

impl Default for VideoAmp {
    fn default() -> Self {
        VideoAmp { lp: 0.0, walk: (0.0, 0.0), rng: Rng(0x7A11_C0DE_5EED_0001) }
    }
}

/// Mains ripple on the receiver's power supply (a tired filter capacitor):
/// at 2× (full-wave) or 1× (half-wave) the mains frequency, with the
/// harmonics of a rectifier's sawtooth. It modulates
/// * the tuner's local oscillator: the picture swings along the IF curve
///   (brightness, smear and colour breathing at the ripple rate);
/// * the IF gain (a little: the AGC takes most of it out) and the video
///   stage: hum bars — darker / lighter bands that crawl slowly up the
///   picture (NTSC: 60 Hz mains against a 59.94 Hz field);
/// * the sound output stage: hum and buzz in the sound.
/// Time is the stream's own sample count (the mains is free-running).
/// The ripple waveform at time `t` s, frequency `f`: a rectifier's
/// sawtooth (fundamental + 2nd + 3rd harmonics), peak ≈ 1.
fn ripple_wave(t: f64, f: f64) -> f64 {
    let w = 2.0 * PI * f * t;
    (w.sin() + 0.35 * (2.0 * w).sin() + 0.15 * (3.0 * w).sin()) / 1.25
}

/// The integral of `ripple_wave` over time (s): the oscillator's phase
/// (in cycles) per Hz of deviation.
fn ripple_int(t: f64, f: f64) -> f64 {
    let w = 2.0 * PI * f * t;
    (-(w.cos()) - 0.35 / 2.0 * (2.0 * w).cos() - 0.15 / 3.0 * (3.0 * w).cos()) / (1.25 * 2.0 * PI * f)
}

/// (v0.8.136, critic) The main sound carrier's level per BT.470 Table 3 (dB re the vision peak):
/// B/G (and the B/G channels NTSC-4.43 uses) 20:1 to 10:1, taken -13 dB; M, N, D/K, L and I 10:1
/// (I with NICAM, BS.707), -10 dB (FCC: 10–22 %).
pub fn nominal_sound_db(s: &Standard) -> f64 {
    match s.system {
        System::PalBG | System::SecamBG | System::Ntsc443 => -13.0,
        _ => -10.0,
    }
}

/// (v0.8.136, critic) A2 carrier 2's level (-20 dB, BS.707) or NICAM's: about 100:1 (-20 dB) on
/// B/G / I, 500:1 (-27 dB) on D/K and L (BS.707-5 §4, EN 300 163).
pub fn nominal_sub_db(s: &Standard, sys: SndSys) -> f64 {
    match (sys, s.system) {
        (SndSys::Nicam, System::SecamDK | System::SecamL) => -27.0,
        _ => -20.0,
    }
}

/// (v0.8.136, critic) The transmitter's power amplifier: linear to 97 % of its rated peak, then a
/// soft knee to at most 105 % (a deeper-than-standard sync tip, or a positive-modulation super
/// white, comes out compressed — never above); the carrier cuts off at 0.
#[inline]
fn pa_saturate(a: f32) -> f32 {
    const K: f32 = 0.97;
    const W: f32 = 0.08;
    if a > K {
        K + W * ((a - K) / W).tanh()
    } else {
        a.max(0.0)
    }
}

/// (v0.8.136, critic) The vision carrier at the sync tip and at reference white (fractions of the
/// peak), per BT.470 / FCC 73.682: negative modulation sync 100 %, white 12.5 % (System I: 20 %,
/// blanking 76 %); positive (L) a residual carrier of 5 % at the sync tip ("5 ± 2 %", BT.470
/// note 8), white 100 %.
fn vision_levels(s: &Standard) -> (f32, f32) {
    if s.positive_mod {
        (0.05, 1.0)
    } else if s.system == System::PalI {
        (1.0, 0.20)
    } else {
        (1.0, 0.125)
    }
}

/// Full ripple (setting 1): the oscillator's deviation (Hz), the IF gain's
/// modulation depth (small: a set's AGC takes most supply hum out of the IF,
/// and a few % already breaks the sync in bands), the video
/// stage's gain modulation depth (the visible hum bars), the sound hum's
/// level (full scale = 1).
const RIPPLE_DEV_HZ: f64 = 20e3;
const RIPPLE_GAIN: f64 = 0.015;
const RIPPLE_VID: f32 = 0.10;
const RIPPLE_HUM: f32 = 0.06;

pub struct RfLink {
    p: ParamSet,
    std: Standard,
    built: bool,
    n: usize,
    rng: Rng,
    /// Envelope = a_off + a_gain · volts.
    a_off: f32,
    a_gain: f32,
    vsb: Option<FftConv>,
    ifc: Option<FftConv>,
    /// Combined VSB·IF filter (fast path when the channel is clean).
    comb: Option<FftConv>,
    /// IF gain at the sound carrier (complex, delay-compensated).
    g_snd: (f32, f32),
    /// VSB input: [VSB_TAPS-1 history | envelope].
    vsb_ext: Vec<f32>,
    /// Quadrature part of the vision signal (ICPM), same layout; unused
    /// (None into the filters) while ICPM is 0.
    vsb_ext_i: Vec<f32>,
    icpm_on: bool,
    /// History length of the RF signal buffers (≥ max echo, ≥ IF_TAPS-1).
    hlen: usize,
    /// Transmitted RF (vision + sound), current and previous frame: [hlen | N].
    s_r: Vec<f32>,
    s_i: Vec<f32>,
    sp_r: Vec<f32>,
    sp_i: Vec<f32>,
    /// IF input when channel effects are active: [IF_TAPS-1 | N].
    if_r: Vec<f32>,
    if_i: Vec<f32>,
    /// Channel effects were active last frame (s/sp/if histories current).
    chan_on: bool,
    /// Upper adjacent channel: source low-pass (keeps what the shift by the
    /// channel width leaves below fs/2), its input [VSB_TAPS-1 | N], output.
    adj_flt: Option<FftConv>,
    adj_ext_r: Vec<f32>,
    adj_ext_i: Vec<f32>,
    adj_r: Vec<f32>,
    adj_i: Vec<f32>,
    /// IF output (complex baseband).
    z_r: Vec<f32>,
    z_i: Vec<f32>,
    det: Vec<f32>,
    /// Quadrature output of the synchronous detector (SECAM-L: with `det`
    /// the quasi-split sound IF, see `process`).
    det_q: Vec<f32>,
    /// Vision after the sound trap / AGC (volts), peak-AGC block means.
    vid: Vec<f32>,
    agc_means: Vec<f32>,
    /// IF-shaped complex RF noise (unit white variance before the IF filter).
    noise_r: Vec<f32>,
    noise_i: Vec<f32>,
    /// IF taps the noise table was made with.
    noise_taps: (Vec<f32>, Vec<f32>),
    /// (v0.8.136) The noise table's white spectrum and FFT plans (made once).
    noise_tab: Option<Box<NoiseTab>>,
    offsets: Vec<usize>,
    // --- transmitter audio
    preemph: Biquad,
    aud_hist: [f32; AUD_H],
    aud_phi: f64,
    m_ext: Vec<f32>,
    phi_ext: Vec<f64>,
    phf: Vec<f32>,
    vid_count: u64,
    aud_count: u64,
    // --- channel
    imp_wait: f64,
    // --- receiver
    pll: Pll,
    agc_level: f32,
    gains: Vec<f32>,
    keyed_lines: Vec<bool>,
    trap: Biquad,
    trap_hist: Vec<f32>,
    warm: Vec<f32>,
    out_hist: Vec<f32>,
    /// PLL per-block work arrays (block sums; (v0.8.136) the frequency aid's half-sum
    /// products; reference phase, frequency).
    pb_r: Vec<f32>,
    pb_i: Vec<f32>,
    pb_ar: Vec<f32>,
    pb_ai: Vec<f32>,
    pb_th: Vec<f32>,
    pb_om: Vec<f32>,
    /// (v0.8.136, critic) The reference tank's state (the quasi-sync detector); the QSS mixer's
    /// loop and its output's in-phase part (its quadrature in `det_q`).
    tank_y: (f32, f32),
    pll_q: Pll,
    qs_r: Vec<f32>,
    /// (v0.8.136, critic) The keyed AGC's gain carried into the next frame (each line's gain from
    /// its key window's end), the lines' back-porch levels (the positive-modulation AGC's
    /// speed-up), the noise inverter's verdicts.
    keyed_g: f32,
    porch: Vec<f32>,
    inv_m: Vec<f32>,
    /// (v0.8.136) The live values for the face (`live`), taken by `readout`.
    live: Option<Vec<f32>>,
    /// The AFT discriminator's last reading (Hz, re its zero) and how many impulses the noise
    /// inverter caught this frame.
    aft_est: f64,
    inv_count: u32,
    /// Vision delay up to the detector (samples).
    d_vis: usize,
    dec1: Decim,
    dec2: Decim,
    t1r: Vec<f32>,
    t1i: Vec<f32>,
    t2r: Vec<f32>,
    t2i: Vec<f32>,
    deemph: Biquad,
    alp: [Biquad; 3],
    hp_x: f32,
    hp_y: f32,
    disc_prev: (f32, f32),
    am_avg: f32,
    dem: Vec<f32>,
    dem_count: u64,
    // --- multichannel sound
    snd_sys: SndSys,
    plan: McPlan,
    mtx: Option<Box<McTx>>,
    mrx: Option<Box<McRx>>,
    /// IF gains (fast path) at A2 carrier 2 and at the NICAM carrier.
    g2: (f32, f32),
    g_nic: (f32, f32),
    trap2: Option<Biquad>,
    mono_mix: Vec<f32>,
    debug: bool,
    /// The IF coils' detuning the IF filter was designed with (Hz).
    if_key: [f64; 4],
    /// (v0.8.136) The pre-correction setting the filters were designed with.
    pre_key: bool,
    vamp: VideoAmp,
    /// NICAM transmitter baseband scratch (re, im) at fs/4.
    nic_bb: std::cell::Cell<(Vec<f32>, Vec<f32>)>,
    /// Raw discriminator output of carrier 1 (scratch).
    raw1: Vec<f32>,
    /// (v0.8.136) The input clamp's level (V, the last keyed line's porch) and each line's
    /// offset this frame.
    clamp_lvl: f32,
    clamp_off: Vec<f32>,
    /// (v0.8.136) The mono sound transmitter's 15 kHz low-pass after its limiter (4th-order
    /// Butterworth).
    tx_lp: [Biquad; 2],
    /// (v0.8.136, critic) Something takes the sound (`Stage::set_sound_wanted`): else the
    /// receiver's sound is skipped (the programme's passes).
    snd_wanted: bool,
    snd_skipped: bool,
    // --- (v0.8.136) the channel's and the tuner's state
    /// The AFT's correction (Hz), the tuner's oscillator phase.
    aft_hz: f64,
    tune_acc: chan::PhaseAcc,
    /// The static echoes' FIR (their parameters, its length, the FFT engine).
    echo_conv: Option<(Vec<u64>, usize, FftConv)>,
    /// Slow fading and its per-line gains; the channel's own random source.
    fading: chan::Fading,
    fade_g: Vec<f32>,
    rng_ch: Rng,
    /// The other stations: their timing against ours (samples), the co-channel carrier's
    /// wander and its static error (Hz, non-precision), their oscillators.
    co_pos: f64,
    co_wander: f64,
    co_err: f64,
    co_acc: chan::PhaseAcc,
    adj_acc: chan::PhaseAcc,
    /// The programme-modulated carriers (the lower adjacent sound, its A2 carrier 2, the
    /// interfering carrier): their oscillators and FM phases.
    prog_acc: [chan::PhaseAcc; 3],
    prog_fm: [f64; 2],
    prog_tmp: Vec<f64>,
    /// The other station's programme (the "Other station in" jack): modulator history, its RF
    /// this frame and last, its sound carrier.
    oth_ext: Vec<f32>,
    oth_r: Vec<f32>,
    oth_i: Vec<f32>,
    oth_prev_r: Vec<f32>,
    oth_prev_i: Vec<f32>,
    oth_snd: chan::PhaseAcc,
    oth_fm: f64,
    /// Impulse noise and this block's impulses; the IF's peak tap magnitude.
    imps: chan::Impulses,
    imp_ev: Vec<(usize, f32, f32)>,
    if_hmax: f32,
}

impl RfLink {
    pub fn new(std: &Standard) -> Self {
        // (v0.8.136, the remaster: owner, "UI, tight condensed but with all the options"; four
        // critics) the settings along the link — the transmitter, the channel, the receiver.
        // Levels in dB (an echo's, a station's: re the wanted vision peak; a sound carrier's re
        // the standard's own level); "off" at the bottom of a range. Older patches migrate
        // (`preset::migrate_rf`).
        let g_tx = "Transmitter";
        let g_ch = "Channel";
        let g_if = "Interference";
        let g_rx = "Receiver";
        let co_off = if std.lines == 525 { 10_010.0 } else { 10_416.67 };
        let mut v = vec![
            Param::choice("sound_system", "Sound system (stereo / NICAM)", SOUND_SYSTEMS, 0).in_group(g_tx),
            Param::choice("snd_prog", "Sound programme (A2 / NICAM / EIAJ)", SND_PROG, 0).in_group(g_tx),
            Param::choice("sap", "BTSC SAP subcarrier (5 fH)", SAP_MODES, 0).in_group(g_tx),
            Param::float("snd_rel_db", "Sound carrier level (re the standard's: B/G -13 dB, others -10 dB re vision peak)", -15.0, 10.0, 0.0, "dB").in_group(g_tx),
            Param::float("sub_rel_db", "A2 carrier 2 / NICAM level (re the standard's: -20 dB; NICAM on D/K and L -27 dB)", -15.0, 10.0, 0.0, "dB").in_group(g_tx),
            Param::float("am_pct", "AM sound depth (SECAM-L, at full-scale audio)", 0.0, 100.0, 80.0, "%").in_group(g_tx),
            Param::float("icpm_deg", "Vision ICPM (carrier phase at white re blanking)", -20.0, 20.0, 3.0, "°").in_group(g_tx),
            // (the transmitter's differential phase is its ICPM here: the chroma, a single
            // sideband after the VSB filter, turns with the carrier's phase at its level)
            Param::float("tx_dg", "Transmitter differential gain (chroma at white re blanking: the amplifier's curve)", 0.0, 30.0, 0.0, "%").in_group(g_tx),
            Param::float("white_clip", "White clipper (re reference white; 140 = off)", 100.0, 140.0, 110.0, "%").in_group(g_tx),
            Param::toggle("tx_clamp", "Input clamp (back porch: hum, tilt and DC off the input)", true).in_group(g_tx),
            Param::choice("precorr", "Group-delay pre-correction", PRECORR, 0).in_group(g_tx),
        ];
        const ECHOES: [(&str, &str, &str, &str, &str, &str, f32); 3] = [
            ("echo1_us", "Echo 1 delay", "echo1_db", "Echo 1 level (re direct; -40 = off; above 0: a leading ghost)", "echo1_deg", "Echo 1 carrier phase", 2.0),
            ("echo2_us", "Echo 2 delay", "echo2_db", "Echo 2 level (re direct; -40 = off; above 0: a leading ghost)", "echo2_deg", "Echo 2 carrier phase", 6.0),
            ("echo3_us", "Echo 3 delay", "echo3_db", "Echo 3 level (re direct; -40 = off; above 0: a leading ghost)", "echo3_deg", "Echo 3 carrier phase", 15.0),
        ];
        for (ku, lu, kd, ld, kp, lp, us) in ECHOES {
            v.push(Param::float(ku, lu, 0.05, MAX_ECHO_US as f32, us, "µs").in_group(g_ch));
            v.push(Param::float(kd, ld, ECHO_OFF_DB, 6.0, ECHO_OFF_DB, "dB").in_group(g_ch));
            v.push(Param::float(kp, lp, -180.0, 180.0, 0.0, "°").in_group(g_ch));
        }
        v.extend([
            Param::float("flutter_db", "Aircraft echo level at its crossing (-40 = off)", ECHO_OFF_DB, 0.0, ECHO_OFF_DB, "dB").in_group(g_ch),
            Param::float("flutter_us", "Aircraft echo delay at its crossing", 0.1, MAX_ECHO_US as f32, 12.0, "µs").in_group(g_ch),
            Param::float("flutter_speed", "Aircraft speed", 50.0, 300.0, 120.0, "m/s").in_group(g_ch),
            Param::log("flutter_every", "An aircraft every", 10.0, 600.0, 90.0, "s").in_group(g_ch),
            Param::log("rf_mhz", "Channel frequency (vision carrier)", 40.0, 900.0, 200.0, "MHz").in_group(g_ch),
            // (v0.8.136, critic) the front end as a set's: the antenna's level and the tuner's
            // noise figure make the C/N (`front_end_cnr`), its delayed RF AGC holds the mixer's
            // level above the take-over (the C/N stops rising there, the overload with it)
            Param::float("level_dbuv", "Antenna level (vision carrier at sync peak, 75 Ω)", 0.0, 110.0, 70.0, "dBµV").in_group(g_ch),
            Param::float("nf_db", "Tuner noise figure", 3.0, 15.0, 8.0, "dB").in_group(g_ch),
            Param::float("rf_agc_dbuv", "Tuner RF AGC take-over (antenna level)", 50.0, 90.0, 70.0, "dBµV").in_group(g_ch),
            Param::float("fade_db", "Slow fading (log-normal, rms)", 0.0, 20.0, 0.0, "dB").in_group(g_ch),
            Param::log("fade_s", "Fading time (correlation)", 1.0, 120.0, 15.0, "s").in_group(g_ch),
            Param::float("impulse_rate", "Impulse (ignition) noise rate (clusters a second; one engine: its firings)", 0.0, 3000.0, 0.0, "/s").in_group(g_ch),
            Param::float("impulse_amp", "Impulse level (× the sync-tip carrier, at the IF output)", 0.0, 10.0, 2.0, "×").in_group(g_ch),
            Param::choice("impulse_src", "Impulse noise from", IMP_SRC, 0).in_group(g_ch),
            Param::float("cochannel_db", "Co-channel station level (re wanted vision peak; -80 = off)", OFF_DB, 10.0, OFF_DB, "dB").in_group(g_if),
            Param::float("cochannel_offset_hz", "Co-channel carrier offset", -50000.0, 50000.0, co_off, "Hz").in_group(g_if),
            Param::choice("co_precision", "Co-channel carriers", CO_PRECISION, 1).in_group(g_if),
            Param::float("co_sync_ppm", "Co-channel station's timing offset (its picture drifts)", 0.0, 6.0, 1.0, "ppm").in_group(g_if),
            Param::float("adj_upper_db", "Upper adjacent vision carrier (re wanted; -80 = off)", OFF_DB, 40.0, OFF_DB, "dB").in_group(g_if),
            Param::float("adj_lower_db", "Lower adjacent sound carrier (re wanted vision; -80 = off)", OFF_DB, 40.0, OFF_DB, "dB").in_group(g_if),
            Param::choice("raster", "Channel raster (7 MHz systems)", RASTER, 0).in_group(g_if),
            Param::float("cw_db", "Interfering carrier level (re wanted vision; -80 = off)", OFF_DB, 10.0, OFF_DB, "dB").in_group(g_if),
            Param::float("cw_mhz", "Interfering carrier offset (re the vision carrier)", -3.0, 8.0, 2.0, "MHz").in_group(g_if),
            Param::choice("cw_mod", "Interfering carrier modulation", CW_MOD, 0).in_group(g_if),
            Param::float("xmod_dbuv", "Tuner overload: unwanted level for 1 % cross-modulation (antenna, at the RF AGC's take-over; 130 = never)", 80.0, XMOD_NEVER, 100.0, "dBµV").in_group(g_if),
            Param::float("fine_tune_khz", "Fine tuning (+ = signal moves up the IF curve)", -1500.0, 1500.0, 0.0, "kHz").in_group(g_rx),
            Param::toggle("aft", "AFT (automatic fine tuning: pulls the tuning onto the carrier)", true).in_group(g_rx),
            Param::float("lo_drift_khz", "Tuner warm-up drift (reached over ~5 minutes)", -750.0, 750.0, 0.0, "kHz").in_group(g_rx),
            Param::choice("detector", "Vision detector", DETECTORS, 1).in_group(g_rx),
            Param::toggle("noise_inv", "Noise inverter (impulses past sync to blanking; L: white spots to grey)", true).in_group(g_rx),
            Param::choice("agc_mode", "AGC", AGC_MODES, 0).in_group(g_rx),
            Param::log("agc_attack_ms", "AGC attack (peak)", 0.005, 10.0, 0.02, "ms").in_group(g_rx),
            Param::log("agc_rel50_ms", "AGC release (peak: the time for 50 dB)", 10.0, 3000.0, 50.0, "ms").in_group(g_rx),
            Param::log("agc_keyed_ms", "AGC time constant (keyed)", 0.1, 30.0, 1.0, "ms").in_group(g_rx),
            Param::choice("sound_if", "Sound IF", SOUND_IF, 0).in_group(g_rx),
            Param::toggle("sound_trap", "Sound trap", true).in_group(g_rx),
            Param::choice("sound_rx", "Sound decoder mode", RX_MODES, 0).in_group(g_rx),
            Param::float("rx_dg", "Detector differential gain (chroma at white re blanking)", 0.0, 20.0, 0.0, "%").in_group(g_rx),
            Param::float("rx_dp", "IF / detector differential phase (chroma at white re blanking)", -20.0, 20.0, 0.0, "°").in_group(g_rx),
            // the IF strip's tuned coils (stagger-tuned stages), each off its
            // factory alignment by this much: see `if_align`
            Param::float("if_c1", "IF coil 1 (at the vision carrier)", -1.5, 1.5, 0.0, "MHz").in_group(G_ALIGN),
            Param::float("if_c2", "IF coil 2 (low video)", -1.5, 1.5, 0.0, "MHz").in_group(G_ALIGN),
            Param::float("if_c3", "IF coil 3 (high video / chroma)", -1.5, 1.5, 0.0, "MHz").in_group(G_ALIGN),
            Param::float("if_c4", "IF coil 4 (sound side)", -1.5, 1.5, 0.0, "MHz").in_group(G_ALIGN),
            // (v0.8.136, critic) the reference coil: the quasi-synchronous detector's tank and the
            // AFT's zero (TDA2540: one LC network for both; a PLL set's VCO coil, whose loop-filter
            // voltage is the AFT's): off, the AFT tunes the carrier onto it, off its place
            Param::float("ref_coil_khz", "Reference coil (the AFT's zero; the quasi-sync detector's tank)", -500.0, 500.0, 0.0, "kHz").in_group(G_ALIGN),
            // the video amplifier after the detector: dried-out coupling
            // capacitors (see `VideoAmp`)
            Param::float("va_loss", "Low-frequency loss (streaking)", 0.0, 1.0, 0.0, "").in_group(G_VAMP),
            Param::log("va_tau_us", "Coupling time constant", 2.0, 5000.0, 60.0, "µs").in_group(G_VAMP),
            Param::float("va_drift", "Ageing drift (warm-up wander)", 0.0, 1.0, 0.0, "").in_group(G_VAMP),
            // mains ripple on the receiver's supply (see `ripple_wave`)
            Param::float("ps_ripple", "Power-supply ripple", 0.0, 1.0, 0.0, "").in_group(G_PSU),
            Param::choice("mains", "Mains frequency", PS_MAINS, 0).in_group(G_PSU),
            Param::choice("ps_rect", "Rectifier", PS_RECT, 0).in_group(G_PSU),
        ]);
        let mut s = RfLink {
            p: ParamSet::new(v),
            std: std.clone(),
            built: false,
            n: 0,
            rng: Rng(0x5DEE_CE66_D1CE_4E5B),
            a_off: 0.0,
            a_gain: 0.0,
            vsb: None,
            ifc: None,
            comb: None,
            g_snd: (0.0, 0.0),
            vsb_ext: Vec::new(),
            vsb_ext_i: Vec::new(),
            icpm_on: false,
            hlen: 0,
            s_r: Vec::new(),
            s_i: Vec::new(),
            sp_r: Vec::new(),
            sp_i: Vec::new(),
            if_r: Vec::new(),
            if_i: Vec::new(),
            chan_on: false,
            adj_flt: None,
            adj_ext_r: Vec::new(),
            adj_ext_i: Vec::new(),
            adj_r: Vec::new(),
            adj_i: Vec::new(),
            z_r: Vec::new(),
            z_i: Vec::new(),
            det: Vec::new(),
            det_q: Vec::new(),
            vid: Vec::new(),
            agc_means: Vec::new(),
            noise_r: Vec::new(),
            noise_i: Vec::new(),
            noise_taps: (Vec::new(), Vec::new()),
            noise_tab: None,
            offsets: Vec::new(),
            preemph: Biquad::default(),
            aud_hist: [0.0; AUD_H],
            aud_phi: 0.0,
            m_ext: Vec::new(),
            phi_ext: Vec::new(),
            phf: Vec::new(),
            vid_count: 0,
            aud_count: 0,
            imp_wait: 0.0,
            pll: Pll::default(),
            agc_level: 1.0,
            gains: Vec::new(),
            keyed_lines: Vec::new(),
            trap: Biquad::default(),
            trap_hist: Vec::new(),
            warm: Vec::new(),
            out_hist: Vec::new(),
            pb_r: Vec::new(),
            pb_i: Vec::new(),
            pb_ar: Vec::new(),
            pb_ai: Vec::new(),
            pb_th: Vec::new(),
            pb_om: Vec::new(),
            tank_y: (0.0, 0.0),
            pll_q: Pll::default(),
            qs_r: Vec::new(),
            keyed_g: 1.0,
            porch: Vec::new(),
            inv_m: Vec::new(),
            live: None,
            aft_est: 0.0,
            inv_count: 0,
            d_vis: 0,
            dec1: Decim::new(&[1.0], &[0.0], 1),
            dec2: Decim::new(&[1.0], &[0.0], 1),
            t1r: Vec::new(),
            t1i: Vec::new(),
            t2r: Vec::new(),
            t2i: Vec::new(),
            deemph: Biquad::default(),
            alp: [Biquad::default(); 3],
            hp_x: 0.0,
            hp_y: 0.0,
            disc_prev: (0.0, 0.0),
            am_avg: 0.0,
            dem: Vec::new(),
            dem_count: 0,
            snd_sys: SndSys::Mono,
            plan: McPlan::new(std, SndSys::Mono),
            mtx: None,
            mrx: None,
            g2: (0.0, 0.0),
            g_nic: (0.0, 0.0),
            trap2: None,
            mono_mix: Vec::new(),
            debug: std::env::var("RF_SOUND_DEBUG").is_ok(),
            if_key: [0.0; 4],
            pre_key: true,
            vamp: VideoAmp::default(),
            nic_bb: std::cell::Cell::new((Vec::new(), Vec::new())),
            raw1: Vec::new(),
            clamp_lvl: 0.0,
            clamp_off: Vec::new(),
            tx_lp: [Biquad::lowpass(15e3, 0.541_196, AUDIO_RATE), Biquad::lowpass(15e3, 1.306_563, AUDIO_RATE)],
            snd_wanted: true,
            snd_skipped: false,
            aft_hz: 0.0,
            tune_acc: chan::PhaseAcc::default(),
            echo_conv: None,
            fading: chan::Fading::default(),
            fade_g: Vec::new(),
            rng_ch: Rng(0x2C0F_FEE5_0DD5_EED5),
            co_pos: 0.0,
            co_wander: 0.0,
            co_err: 0.0,
            co_acc: chan::PhaseAcc::default(),
            adj_acc: chan::PhaseAcc::default(),
            prog_acc: [chan::PhaseAcc::default(); 3],
            prog_fm: [0.0; 2],
            prog_tmp: Vec::new(),
            oth_ext: Vec::new(),
            oth_r: Vec::new(),
            oth_i: Vec::new(),
            oth_prev_r: Vec::new(),
            oth_prev_i: Vec::new(),
            oth_snd: chan::PhaseAcc::default(),
            oth_fm: 0.0,
            imps: chan::Impulses::default(),
            imp_ev: Vec::new(),
            if_hmax: 1.0,
        };
        s.reset(std);
        s
    }

    /// (v0.8.136) The main sound carrier's amplitude re the vision peak: the standard's level
    /// (`nominal_sound_db`) × the setting.
    fn snd_level(&self) -> f64 {
        10f64.powf((nominal_sound_db(&self.std) + self.p.get("snd_rel_db") as f64) / 20.0)
    }
    /// (v0.8.136) A2 carrier 2's / the NICAM carrier's amplitude re the vision peak, the same way
    /// (`nominal_sub_db`).
    fn sub_level(&self) -> f64 {
        10f64.powf((nominal_sub_db(&self.std, self.snd_sys) + self.p.get("sub_rel_db") as f64) / 20.0)
    }

    /// Effective sound system for the current parameters / standard.
    fn want_sound(&self, s: &Standard) -> SndSys {
        sound_in_effect(&self.p, s.system)
    }

    /// Multichannel transmitter for one frame: 48 kHz processing, then the
    /// composite(s) at fd (BTSC / A2) or the NICAM frames → symbols.
    fn mc_tx(&mut self, tx: &mut McTx, b: &Block, v0: u64, n: usize) {
        let s = &self.std;
        let fs = s.fs;
        let spl = s.spl;
        let fd = fs / CD as f64;
        let la = b.audio.len();
        let l = &b.audio[..];
        let r = if b.audio_r.len() == la {
            &b.audio_r[..]
        } else {
            l
        };
        match self.snd_sys {
            SndSys::Btsc | SndSys::A2 | SndSys::Eiaj => {
                let btsc = self.snd_sys == SndSys::Btsc;
                let eiaj = self.snd_sys == SndSys::Eiaj;
                let sap = self.p.idx("sap");
                // (v0.8.136) two programmes (A2's dual ident, EIAJ's bilingual mode): A = left,
                // B = right, each on its own channel; Korea's A2 sends (L − R)/2 on carrier 2
                let dual = !btsc && self.p.idx("snd_prog") == 1;
                let diff2 = (eiaj || self.plan.a2_diff) && !dual;
                tx.aud.trim();
                for t in tx.tmp.iter_mut() {
                    t.clear();
                }
                if dual {
                    tx.tmp[0].extend(l.iter().map(|&a| a.clamp(-1.5, 1.5)));
                } else {
                    tx.tmp[0].extend(l.iter().zip(r).map(|(&a, &b)| 0.5 * (a + b).clamp(-3.0, 3.0)));
                }
                if btsc || diff2 {
                    tx.tmp[1].extend(l.iter().zip(r).map(|(&a, &b)| 0.5 * (a - b).clamp(-3.0, 3.0)));
                } else {
                    tx.tmp[1].extend(r.iter().map(|&a| a.clamp(-1.5, 1.5)));
                }
                if btsc && sap == 1 {
                    tx.tmp[2].extend(l.iter().map(|&a| a.clamp(-1.5, 1.5)));
                } else {
                    tx.tmp[2].resize(la, 0.0);
                }
                // (v0.8.136, critic) the inputs band-limited (15 kHz; SAP 10 kHz), then each
                // channel: the main / A2 / EIAJ channels pre-emphasised and held to 100 %
                // deviation, the BTSC L − R and the SAP dbx-companded (their clip inside the
                // encoder), then the steep low-pass after the clipper (OET-60's mask: -60 dB at
                // fH — no clipping products in the pilot / L − R band)
                for k in 0..3 {
                    tx.fir_in[k].process(&mut tx.tmp[k]);
                }
                for v in tx.tmp[0].iter_mut() {
                    *v = tx.pre[0].tick(*v).clamp(-1.0, 1.0);
                }
                if btsc {
                    for v in tx.tmp[1].iter_mut() {
                        // deviation limit ±1 inside the encoder (its
                        // detectors must see the transmitted, clipped value)
                        *v = tx.dbx.encode(*v, 1.0);
                    }
                    for v in tx.tmp[2].iter_mut() {
                        *v = tx.dbx_sap.encode(*v, 1.0);
                    }
                } else {
                    for v in tx.tmp[1].iter_mut() {
                        *v = tx.pre[1].tick(*v).clamp(-1.0, 1.0);
                    }
                }
                for k in 0..3 {
                    tx.fir[k].process(&mut tx.tmp[k]);
                }
                for k in 0..3 {
                    tx.aud.ch[k].extend_from_slice(&tx.tmp[k]);
                }
                tx.comp1.trim();
                tx.comp2.trim();
                let c_end = ((v0 + n as u64) / CD as u64) as i64 + 3;
                let (so, dev) = (s.sound_offset, s.sound_dev);
                let (f2, (pn, pd)) = (self.plan.f2, self.plan.a2_pil);
                let (inn, idd) = if dual { (1, 57) } else { self.plan.a2_id };
                // EIAJ: the subcarrier's injection (±20 kHz stereo, ±15 kHz dual of the main
                // carrier's 25 kHz) and the control carrier's tone (982.5 Hz stereo, 922.5 Hz
                // dual) at 3.5 fH, ±2 kHz
                let (inj, tone) = if dual { (0.6f32, 922.5) } else { (0.8f32, 982.5) };
                let tone_c = tone / fd;
                // Composite values in parallel (interpolation + fH-locked
                // tones), then the sequential parts (SAP / EIAJ FM integration, the
                // carrier phase integration in `push`).
                let c_start = tx.comp1.next();
                let cnt = (c_end - c_start).max(0) as usize;
                let mut cv = std::mem::take(&mut tx.cv);
                for v in cv.iter_mut() {
                    v.clear();
                    v.resize(cnt, 0.0);
                }
                {
                    let (aud, ip) = (&tx.aud, &tx.ip);
                    let [v0s, v1s, v2s] = &mut cv;
                    v0s.par_chunks_mut(512)
                        .zip(v1s.par_chunks_mut(512))
                        .zip(v2s.par_chunks_mut(512))
                        .enumerate()
                        .for_each(|(ch, ((o0, o1), o2))| {
                            for j in 0..o0.len() {
                                let c = c_start + (ch * 512 + j) as i64;
                                let pos = (c as f64 * CD as f64 / fs - COMP_TX_LAT) * AUDIO_RATE;
                                let (a0, a1) = aud.at2(ip, pos);
                                if btsc {
                                    // (L+R)/2 + pilot cos θ + 2·dbx(L−R)/2·cos 2θ
                                    let th = stereo::lock_phase(c, spl, 1, 1);
                                    let (cp, sp) = sincos_poly(th);
                                    o0[j] = a0 + 0.2 * cp + 2.0 * a1 * (cp * cp - sp * sp);
                                    if sap != 0 {
                                        o1[j] = if sap == 1 { aud.at(ip, 2, pos) } else { 0.0 };
                                        o2[j] = stereo::lock_phase(c, spl, 5, 1);
                                    }
                                } else if eiaj {
                                    // main + the control carrier at 3.5 fH, 60 % AM with the
                                    // mode's tone; the 2 fH subcarrier is FM'd below
                                    let (cc, _) = sincos_poly(stereo::lock_phase(c, spl, 7, 2));
                                    let tn = sin_cyc(frac64(c as f64 * tone_c) as f32);
                                    o0[j] = a0 + 0.08 * (1.0 + 0.6 * tn) * cc;
                                    o1[j] = a1;
                                    o2[j] = stereo::lock_phase(c, spl, 2, 1);
                                } else {
                                    o0[j] = a0;
                                    // carrier 2 + ident pilot 3.5 fH, ±2.5 kHz, 50 % AM at fH/133
                                    // (525: fH/105; dual sound: fH/57)
                                    let (cp, _) = sincos_poly(stereo::lock_phase(c, spl, pn, pd));
                                    let (ci, _) = sincos_poly(stereo::lock_phase(c, spl, inn, idd));
                                    o1[j] = a1 + 0.05 * (1.0 + 0.5 * ci) * cp;
                                }
                            }
                        });
                }
                for j in 0..cnt {
                    if btsc {
                        let mut m = cv[0][j];
                        if sap != 0 {
                            // SAP: FM subcarrier at 5 fH, ±10 kHz, 15 kHz injection
                            tx.sap_dphi = frac64(tx.sap_dphi + 10e3 / fd * cv[1][j] as f64);
                            m += 0.6 * sin_cyc(cv[2][j] + tx.sap_dphi as f32);
                        }
                        tx.comp1.push(m, so, dev, fd);
                    } else if eiaj {
                        // the subcarrier at 2 fH, FM ±10 kHz by the second channel
                        tx.sap_dphi = frac64(tx.sap_dphi + 10e3 / fd * cv[1][j] as f64);
                        let m = cv[0][j] + inj * sin_cyc(cv[2][j] + tx.sap_dphi as f32);
                        tx.comp1.push(m, so, dev, fd);
                    } else {
                        tx.comp1.push(cv[0][j], so, dev, fd);
                        tx.comp2.push(cv[1][j], f2, dev, fd);
                    }
                }
                tx.cv = cv;
                tx.comp1.finish();
                if !btsc && !eiaj {
                    tx.comp2.finish();
                }
            }
            SndSys::Nicam => {
                // 48 → 32 kHz, J.17, 14-bit quantisation.
                for ch in 0..2 {
                    tx.t32[ch].clear();
                    let src = if ch == 0 { l } else { r };
                    tx.rs[ch].push(src, &mut tx.t32[ch]);
                }
                let n32 = tx.t32[0].len().min(tx.t32[1].len());
                for j in 0..n32 {
                    let mut q = [0i16; 2];
                    for ch in 0..2 {
                        let x = tx.j17[ch].tick(tx.t32[ch][j]) * J17_GAIN;
                        q[ch] = (x * 8192.0).round().clamp(-8192.0, 8191.0) as i16;
                    }
                    tx.fifo.push_back((q[0], q[1]));
                }
                // Frames → symbols far enough ahead for this block (+ filter delay).
                let off = tx.half as f64 + 8.0;
                let need = (v0 + n as u64) as f64 + tx.half as f64 + 1024.0;
                let (mut a, mut bb) = ([0i16; 32], [0i16; 32]);
                // (v0.8.136) dual mono: each pair of frames carries 2 ms of both programmes — the
                // even frame of the multiframe 64 samples of A (left), the odd one 64 of B
                let dual = self.p.idx("snd_prog") == 1;
                tx.enc.dual = dual;
                while (tx.k0 + tx.syms.len() as u64) as f64 * tx.p + off - (tx.half as f64) < need {
                    if dual && tx.enc.frame % 2 == 1 {
                        a.copy_from_slice(&tx.dual_b[..32]);
                        bb.copy_from_slice(&tx.dual_b[32..]);
                    } else if dual {
                        for j in 0..64 {
                            let (x, y) = tx.fifo.pop_front().unwrap_or((0, 0));
                            if j < 32 {
                                a[j] = x;
                            } else {
                                bb[j - 32] = x;
                            }
                            tx.dual_b[j] = y;
                        }
                    } else {
                        for j in 0..32 {
                            let (x, y) = tx.fifo.pop_front().unwrap_or((0, 0));
                            a[j] = x;
                            bb[j] = y;
                        }
                    }
                    let keep = tx.keep_debug;
                    tx.enc.encode(&a, &bb, &mut tx.syms, keep);
                }
                while !tx.syms.is_empty()
                    && tx.k0 as f64 * tx.p + off + tx.half as f64 + 1024.0 < v0 as f64
                {
                    tx.syms.pop_front();
                    tx.k0 += 1;
                }
            }
            SndSys::Mono => {}
        }
    }

    /// Add the BTSC / A2 carriers to an RF / IF buffer (block-aligned),
    /// delayed by `delay` video samples, with complex gains (carrier 1,
    /// carrier 2).
    fn mc_add(
        &self,
        v0: u64,
        delay: f64,
        g: ((f32, f32), (f32, f32)),
        dr: &mut [f32],
        di: &mut [f32],
    ) {
        let s = &self.std;
        let fd = s.fs / CD as f64;
        let tx = self.mtx.as_ref().expect("mc tx");
        let lvl1 = self.snd_level() as f32;
        let lvl2 = self.sub_level() as f32;
        let gen = |cs: &CompStream, fc: f64, lvl: f32| SoundGen {
            p0: v0 as f64 / CD as f64 - cs.c0 as f64,
            r: 1.0 / CD as f64,
            c1: (fc / fd) as f32,
            c2: (s.sound_dev / fd) as f32,
            lvl,
            depth: 0.0,
            fm: true,
        };
        match self.snd_sys {
            SndSys::Btsc | SndSys::A2 | SndSys::Eiaj => {
                let s1 = gen(&tx.comp1, s.sound_offset, lvl1);
                if self.snd_sys == SndSys::A2 && tx.comp2.c0 == tx.comp1.c0 {
                    let s2 = gen(&tx.comp2, self.plan.f2, lvl2);
                    let (c1, c2) = (&tx.comp1, &tx.comp2);
                    fm2_add(
                        &s1, &s2, &c1.m, &c1.phf, &c2.m, &c2.phf, delay, g.0, g.1, dr, di,
                    );
                } else {
                    s1.add(&tx.comp1.m, &tx.comp1.phf, delay, g.0, dr, di);
                }
            }
            // NICAM is added together with carrier 1 (`add_carrier1`).
            SndSys::Nicam | SndSys::Mono => {}
        }
    }

    /// Carrier 1 on the 48 kHz modulation path (mono / NICAM modes), plus the
    /// NICAM signal fused into the same pass over the buffer.
    #[allow(clippy::too_many_arguments)]
    fn add_carrier1(
        &self,
        snd: &SoundGen,
        v0: u64,
        delay: f64,
        g: (f32, f32),
        gn: (f32, f32),
        dr: &mut [f32],
        di: &mut [f32],
    ) {
        match (self.snd_sys, self.mtx.as_ref()) {
            (SndSys::Nicam, Some(tx)) => {
                let lvl2 = self.sub_level() as f32;
                let gn = (lvl2 * gn.0, lvl2 * gn.1);
                let mut bb = self.nic_bb.take();
                nic_baseband(tx, &mut bb, v0, delay, dr.len());
                let bbr = &bb;
                snd.add_hook(&self.m_ext, &self.phf, delay, g, dr, di, |off, r, i| {
                    nic_upconvert(tx, bbr, v0, off, gn, r, i)
                });
                self.nic_bb.set(bb);
            }
            _ => snd.add(&self.m_ext, &self.phf, delay, g, dr, di),
        }
    }

    /// 48 kHz receiver back end: matrix / expander / blend / ident / NICAM
    /// fallback → `audio` (L) and `audio_r` (R). `b.audio` holds carrier 1
    /// (BTSC: S, A2: M, both before de-emphasis; NICAM: the finished FM/AM
    /// mono).
    fn mc_post(&mut self, m: &mut McRx, b: &mut Block, la: usize, secs: f32) {
        let mode = self.p.idx("sound_rx");
        match self.snd_sys {
            SndSys::Btsc => {
                let nz = m.btsc.noise.max(1e-14);
                m.snr_db = -10.0 * nz.log10();
                let (blo, bhi) = (BLEND_LO_DB, BLEND_HI_DB);
                let tgt = if m.btsc.stereo && mode == 0 {
                    ((m.snr_db - blo) / (bhi - blo)).clamp(0.0, 1.0)
                } else {
                    0.0
                };
                let b0 = m.blend;
                let tau = if tgt < b0 { 0.1 } else { 0.5 };
                let b1 = b0 + (tgt - b0) * (1.0 - (-secs / tau).exp());
                for j in 0..la {
                    let bl = b0 + (b1 - b0) * (j + 1) as f32 / la as f32;
                    let sum = m.deem[0].tick(b.audio[j]);
                    let d = m.dbx.decode(m.tmp48[1][j]);
                    // ((v0.8.136, critic) SAP is dbx-companded and 10 kHz wide, as the L − R)
                    let sap = if mode == 2 { m.dbx_sap.decode(m.tmp48[2][j]) } else { 0.0 };
                    let sap = m.sap_lp[0].tick(sap);
                    let sap = m.sap_lp[1].tick(sap);
                    if mode == 2 {
                        b.audio[j] = sap;
                        b.audio_r[j] = sap;
                    } else {
                        b.audio[j] = sum + bl * d;
                        b.audio_r[j] = sum - bl * d;
                    }
                }
                m.blend = b1;
            }
            SndSys::A2 => {
                m.ident.decide(secs);
                let tgt = if m.ident.stereo && mode == 0 {
                    1.0
                } else {
                    0.0
                };
                let g0 = m.sgain;
                let g1 = g0 + (tgt - g0) * (1.0 - (-secs / 0.05).exp());
                let diff = self.plan.a2_diff;
                // (v0.8.136) dual sound (the 274.1 Hz ident): programme A (carrier 1) on both
                // sides, B (carrier 2) with the decoder on "SAP / 2nd"
                let dual = m.ident.dual;
                for j in 0..la {
                    let g = g0 + (g1 - g0) * (j + 1) as f32 / la as f32;
                    let mm = m.deem[0].tick(b.audio[j]);
                    let rr = m.deem[1].tick(m.tmp48[1][j]);
                    if mode == 2 && (dual || !diff) {
                        b.audio[j] = rr;
                        b.audio_r[j] = rr;
                    } else if dual {
                        b.audio[j] = mm;
                        b.audio_r[j] = mm;
                    } else if diff {
                        // Korea: carrier 2 = (L − R)/2: L = M + S, R = M − S
                        b.audio[j] = mm + g * rr;
                        b.audio_r[j] = mm - g * rr;
                    } else {
                        // L = 2M − R, R = R when identified (g = 1)
                        b.audio[j] = mm + g * (mm - rr);
                        b.audio_r[j] = mm - g * (mm - rr);
                    }
                }
                m.sgain = g1;
            }
            SndSys::Eiaj => {
                // (v0.8.136) the control carrier's tone: stereo (L = M + S, R = M − S), dual
                // (A both sides; B with the decoder on "SAP / 2nd"), none (mono)
                let em = m.eiaj.mode;
                let tgt = if em == 1 && mode == 0 { 1.0 } else { 0.0 };
                let g0 = m.sgain;
                let g1 = g0 + (tgt - g0) * (1.0 - (-secs / 0.05).exp());
                for j in 0..la {
                    let g = g0 + (g1 - g0) * (j + 1) as f32 / la as f32;
                    let mm = m.deem[0].tick(b.audio[j]);
                    let ss = m.deem[1].tick(m.tmp48[1][j]);
                    if em == 2 && mode == 2 {
                        b.audio[j] = ss;
                        b.audio_r[j] = ss;
                    } else {
                        b.audio[j] = mm + g * ss;
                        b.audio_r[j] = mm - g * ss;
                    }
                }
                m.sgain = g1;
            }
            SndSys::Nicam => {
                // 32 kHz decoded samples → J.17 de-emphasis → 48 kHz FIFO.
                let n32 = m.nic.out_l.len().min(m.nic.out_r.len());
                for ch in 0..2 {
                    m.t48[ch].clear();
                    let src = if ch == 0 { &m.nic.out_l } else { &m.nic.out_r };
                    // ((v0.8.136, critic) into the receiver's scratch: a new Vec a frame before)
                    let tmp = &mut m.nic_tmp;
                    tmp.clear();
                    for &x in &src[..n32] {
                        tmp.push(m.nic_deem[ch].tick(x) * (1.0 / J17_GAIN));
                    }
                    m.nic_rs[ch].push(tmp, &mut m.t48[ch]);
                }
                m.nic.clear_output();
                let locked = m.nic.locked();
                if !locked {
                    m.nic48.clear();
                    m.nic_play = false;
                } else {
                    let k = m.t48[0].len().min(m.t48[1].len());
                    m.nic48.extend(
                        m.t48[0][..k]
                            .iter()
                            .zip(&m.t48[1][..k])
                            .map(|(&a, &b)| (a, b)),
                    );
                }
                if !m.nic_play && m.nic48.len() >= la + NIC_PRIME {
                    m.nic_play = true;
                }
                if m.nic48.len() > la + NIC_MAX {
                    let k = m.nic48.len() - la - NIC_PRIME;
                    m.nic48.drain(..k);
                }
                // mute / fallback decision (hysteresis on the concealment rate)
                let er = m.nic.err_rate;
                let good = locked && m.nic_play && er < NIC_UNMUTE;
                m.nic_good_s = if good { m.nic_good_s + secs } else { 0.0 };
                m.nic_ok = locked
                    && m.nic_play
                    && if m.nic_ok {
                        er < NIC_MUTE
                    } else {
                        m.nic_good_s >= NIC_HOLD_S
                    };
                if mode == 1 {
                    m.nic_ok = false;
                }
                let underrun = m.nic_play && m.nic48.len() < la;
                if underrun {
                    m.nic_play = false;
                    m.nic_ok = false;
                }
                let step = 1.0 / (0.005 * AUDIO_RATE as f32);
                let tgt = if m.nic_ok { 1.0 } else { 0.0 };
                // DC blocker (coupling capacitor, 8 Hz): the truncating
                // range coding leaves a fraction-of-an-LSB offset.
                let hpa = (1.0 - 2.0 * PI * 8.0 / AUDIO_RATE) as f32;
                for j in 0..la {
                    let (mut nl, mut nr) = if m.nic_play {
                        m.nic48.pop_front().unwrap_or((0.0, 0.0))
                    } else {
                        (0.0, 0.0)
                    };
                    for (v, h) in [&mut nl, &mut nr].into_iter().zip(m.nic_hp.iter_mut()) {
                        let y = hpa * (h.1 + *v - h.0);
                        h.0 = *v;
                        h.1 = y;
                        *v = y;
                    }
                    m.nic_fade = if tgt > m.nic_fade {
                        (m.nic_fade + step).min(1.0)
                    } else if tgt < m.nic_fade {
                        (m.nic_fade - step).max(0.0)
                    } else {
                        tgt
                    };
                    let g = m.nic_fade;
                    let mono = b.audio[j];
                    // (v0.8.136) dual mono: M1 on both sides, M2 with the decoder on "SAP / 2nd"
                    let (nl, nr) = if m.nic.dual { if mode == 2 { (nr, nr) } else { (nl, nl) } } else { (nl, nr) };
                    b.audio[j] = g * nl + (1.0 - g) * mono;
                    b.audio_r[j] = g * nr + (1.0 - g) * mono;
                }
            }
            SndSys::Mono => b.audio_r.copy_from_slice(&b.audio),
        }
        if self.debug {
            match self.snd_sys {
                SndSys::Btsc => eprintln!(
                    "rfsnd BTSC pilot {:.3} stereo {} noise-snr {:.1} dB blend {:.2}",
                    m.btsc.lvl, m.btsc.stereo, m.snr_db, m.blend
                ),
                SndSys::A2 => eprintln!(
                    "rfsnd A2 pilot {:.4} ident-ratio {:.3} / dual {:.3} stereo {} dual {} gain {:.2}",
                    m.ident.level, m.ident.ratio, m.ident.ratio_dual, m.ident.stereo, m.ident.dual, m.sgain
                ),
                SndSys::Eiaj => eprintln!("rfsnd EIAJ mode {} tones {:.3} / {:.3} gain {:.2}", m.eiaj.mode, m.eiaj.ratio[0], m.eiaj.ratio[1], m.sgain),
                SndSys::Nicam => {
                    let st = m.nic.stats;
                    eprintln!(
                        "rfsnd NICAM lock {} frames {} bit-errors {}/{} parity {} faw-miss {} unmatched {} err/frame {:.2} evm {:.4} ok {} fifo {}",
                        m.nic.locked(),
                        st.frames,
                        st.bit_errors,
                        st.bits_checked,
                        st.parity_errors,
                        st.faw_misses,
                        st.unmatched,
                        m.nic.err_rate,
                        m.nic.evm,
                        m.nic_ok,
                        m.nic48.len()
                    )
                }
                SndSys::Mono => {}
            }
        }
    }

    /// Step 9 of `process`: the sound receiver (intercarrier FM from the
    /// detector output `det`, or the AM / NICAM quasi-split channel), its
    /// 48 kHz output into `b.audio` / `b.audio_r`. Independent of the
    /// vision back end (trap, AGC), which runs alongside it.
    fn sound_rx(&mut self, s: &Standard, det: &[f32], qss: bool, b: &mut Block, v0: u64, la: usize) {
        let (fs, spl, n) = (s.fs, s.spl, det.len());
        let fd = fs / (D1 * D2) as f64;
        // (v0.8.136, critic) intercarrier (FM: the detector's output, the vision carrier's own
        // phase in the beat) or quasi-split (AM sound always: the IF mixed with the QSS mixer's
        // own regenerated carrier, `QSS_FN`)
        let first = if !qss {
            self.dec1.run(det, None, &mut self.t1r, &mut self.t1i)
        } else {
            self.dec1.run(&self.qs_r, Some(&self.det_q), &mut self.t1r, &mut self.t1i)
        };
        // Remaining mixer rotation e^{-jω n} at each kept output
        // (ω = decimator centre).
        let cps = self.plan.centre / fs;
        let nb = v0 + first as u64;
        // Exact phasor per 1024-output chunk, then a rotator recurrence.
        let (ss, sc) = (-2.0 * PI * frac64(D1 as f64 * cps)).sin_cos();
        let (ss, sc) = (ss as f32, sc as f32);
        self.t1r
            .par_chunks_mut(1024)
            .zip(self.t1i.par_chunks_mut(1024))
            .enumerate()
            .for_each(|(c, (r, i))| {
                let p0 = frac64((nb + (c * 1024 * D1) as u64) as f64 * cps);
                let (s0, c0) = (-2.0 * PI * p0).sin_cos();
                let (mut cr, mut ci) = (c0 as f32, s0 as f32);
                for k in 0..r.len() {
                    let (a, bb) = (r[k], i[k]);
                    r[k] = a * cr - bb * ci;
                    i[k] = a * ci + bb * cr;
                    let t = cr * sc - ci * ss;
                    ci = cr * ss + ci * sc;
                    cr = t;
                }
            });
        let mut mrx = self.mrx.take();
        // Second stage per sound carrier (each from the shared first stage).
        let off1 = s.sound_offset - self.plan.centre;
        if off1 != 0.0 {
            let m: &mut McRx = mrx.as_mut().expect("mc rx");
            rotate_into(
                &self.t1r,
                &self.t1i,
                &mut m.ur,
                &mut m.ui,
                off1 / fs,
                nb,
                D1,
            );
            self.dec2
                .run(&m.ur, Some(&m.ui), &mut self.t2r, &mut self.t2i);
        } else {
            self.dec2
                .run(&self.t1r, Some(&self.t1i), &mut self.t2r, &mut self.t2i);
        }
        if let Some(m) = mrx.as_mut() {
            let m: &mut McRx = m;
            match self.snd_sys {
                SndSys::A2 => {
                    let off = (self.plan.f2 - self.plan.centre) / fs;
                    rotate_into(&self.t1r, &self.t1i, &mut m.ur, &mut m.ui, off, nb, D1);
                    m.dec2b.run(&m.ur, Some(&m.ui), &mut m.t3r, &mut m.t3i);
                }
                SndSys::Nicam => {
                    let off = (self.plan.fnic - self.plan.centre) / fs;
                    rotate_into(&self.t1r, &self.t1i, &mut m.ur, &mut m.ui, off, nb, D1);
                    m.decn.run(&m.ur, Some(&m.ui), &mut m.t4r, &mut m.t4i);
                    // (symbol-rate decoding runs below, in parallel with
                    // the FM/AM mono carrier's discriminator chain)
                }
                _ => {}
            }
        }
        // keep a short history for the 48 kHz resampler
        if self.dem.len() > DEM_KEEP {
            let k = self.dem.len() - DEM_KEEP;
            self.dem.drain(..k);
            if let Some(m) = mrx.as_mut() {
                let kb = k.min(m.dem_b.len());
                m.dem_b.drain(..kb);
                let kc = k.min(m.dem_c.len());
                m.dem_c.drain(..kc);
            }
        }
        let hp_a = (1.0 - 2.0 * PI * 8.0 / fd) as f32;
        let stereo_fm = matches!(self.snd_sys, SndSys::Btsc | SndSys::A2 | SndSys::Eiaj);
        // NICAM symbol-rate receiver (independent of the carrier-1 chain,
        // runs in parallel with it).
        let nic_log = if self.debug {
            self.mtx.as_ref().map(|t| &t.enc.sent)
        } else {
            None
        };
        let is_nic = self.snd_sys == SndSys::Nicam;
        let nic_job = |m: Option<&mut Box<McRx>>| {
            if let Some(m) = m.filter(|_| is_nic) {
                let m: &mut McRx = m;
                m.nic.feed(&m.t4r, &m.t4i, nic_log);
            }
        };
        if s.sound_fm {
            // Limiter + algebraic FM discriminator (vectorised, see
            // `fm_disc`), then the per-carrier audio chains.
            let k = (fd / (2.0 * PI * s.sound_dev)) as f32;
            let mut raw = std::mem::take(&mut self.raw1);
            fm_disc(&self.t2r, &self.t2i, &mut self.disc_prev, k, &mut raw);
            match self.snd_sys {
                SndSys::Btsc => {
                    let m: &mut McRx = mrx.as_mut().expect("mc rx");
                    let want_sap = self.p.idx("sound_rx") == 2;
                    m.btsc
                        .process(&raw, want_sap, &mut self.dem, &mut m.dem_b, &mut m.dem_c);
                }
                SndSys::Eiaj => {
                    let m: &mut McRx = mrx.as_mut().expect("mc rx");
                    let secs = n as f32 / fs as f32;
                    m.eiaj.process(&raw, self.dem_count as i64, spl, secs, &mut self.dem, &mut m.dem_b);
                    m.dem_c.resize(m.dem_b.len(), 0.0);
                }
                SndSys::A2 => {
                    // Composite (no de-emphasis here: done at 48 kHz on
                    // the decoded channels, mirroring the transmitter).
                    let m: &mut McRx = mrx.as_mut().expect("mc rx");
                    let mut raw2 = std::mem::take(&mut m.raw2);
                    fm_disc(&m.t3r, &m.t3i, &mut m.disc2, k, &mut raw2);
                    raw2.resize(raw.len(), 0.0);
                    let (dem, a2m) = (&mut self.dem, &mut m.a2m);
                    let (a2r, dem_b, dem_c, ident) =
                        (&mut m.a2r, &mut m.dem_b, &mut m.dem_c, &mut m.ident);
                    let (c0, plan) = (self.dem_count as i64, self.plan);
                    let raw_r = &raw;
                    let raw2_r = &raw2;
                    rayon::join(
                        || {
                            for &y in raw_r.iter() {
                                dem.push(a2m.tick(y));
                            }
                        },
                        || {
                            let ((pn, pd), (inn, idd)) = (plan.a2_pil, plan.a2_id);
                            for (idx, &y2) in raw2_r.iter().enumerate() {
                                dem_b.push(a2r.tick(y2));
                                dem_c.push(0.0);
                                let c = c0 + idx as i64;
                                let slow = c & 7 == 0;
                                let (idp, idd2) = if slow {
                                    (stereo::lock_phase(c, spl, inn, idd), stereo::lock_phase(c, spl, 1, 57))
                                } else {
                                    (0.0, 0.0)
                                };
                                ident.tick(y2, stereo::lock_phase(c, spl, pn, pd), idp, idd2, slow);
                            }
                        },
                    );
                    m.raw2 = raw2;
                }
                _ => {
                    // Mono / NICAM: de-emphasis, 15 kHz low-pass, DC block
                    // (coupling capacitor) at fd; NICAM decodes meanwhile.
                    let (deemph, alp, dem) = (&mut self.deemph, &mut self.alp, &mut self.dem);
                    let (hx, hy) = (&mut self.hp_x, &mut self.hp_y);
                    let raw_r = &raw;
                    let mm = mrx.as_mut();
                    rayon::join(
                        || nic_job(mm),
                        || {
                            for &y0 in raw_r.iter() {
                                let mut y = deemph.tick(y0);
                                for bq in alp.iter_mut() {
                                    y = bq.tick(y);
                                }
                                let h = hp_a * (*hy + y - *hx);
                                *hx = y;
                                *hy = h;
                                dem.push(h);
                            }
                        },
                    );
                }
            }
            self.raw1 = raw;
        } else {
            // AM envelope, normalised by the slowly averaged carrier.
            // The receiver does not know the transmitter's depth: it is
            // aligned for the nominal 80 % (lower depth = lower volume).
            let depth = 0.8f32;
            let ka = (1.0 - (-1.0 / (0.05 * fd)).exp()) as f32;
            // start from the nominal carrier level (the first samples
            // are still filter start-up: ≈ 0)
            let lvl0 =
                self.snd_level() as f32 * self.g_snd.0.hypot(self.g_snd.1);
            let (t2r, t2i, dem, alp) = (&self.t2r, &self.t2i, &mut self.dem, &mut self.alp);
            let (am_avg, hx, hy) = (&mut self.am_avg, &mut self.hp_x, &mut self.hp_y);
            let mm = mrx.as_mut();
            rayon::join(
                || nic_job(mm),
                || {
                    for (&i, &q) in t2r.iter().zip(t2i) {
                        let e = (i * i + q * q).sqrt();
                        if *am_avg <= 0.0 {
                            *am_avg = lvl0.max(1e-6);
                        }
                        *am_avg += ka * (e - *am_avg);
                        let mut y = (e / am_avg.max(1e-9) - 1.0) / depth;
                        for bq in alp.iter_mut() {
                            y = bq.tick(y);
                        }
                        let h = hp_a * (*hy + y - *hx);
                        *hx = y;
                        *hy = h;
                        dem.push(h);
                    }
                },
            );
        }
        self.dem_count += self.t2r.len() as u64;
        // Resample to 48 kHz: demod sample i ↔ newest input fs-sample 32·i.
        let dem_t0 = self.dem_count as f64 - self.dem.len() as f64;
        let a0 = self.aud_count as f64;
        let step = fs / (D1 * D2) as f64;
        if self.dem.len() >= 4 {
            for (j, o) in b.audio.iter_mut().enumerate() {
                let t = (a0 + j as f64) / AUDIO_RATE - AUDIO_LATENCY;
                let p = t * step - dem_t0;
                *o = ntsc_base::dsp::cubic_at(&self.dem, p);
            }
            if stereo_fm {
                let m: &mut McRx = mrx.as_mut().expect("mc rx");
                let nsrc = if self.snd_sys == SndSys::Btsc { 2 } else { 1 };
                for (k, src) in [&m.dem_b, &m.dem_c].into_iter().enumerate().take(nsrc) {
                    let o = &mut m.tmp48[k + 1];
                    o.clear();
                    for j in 0..la {
                        let t = (a0 + j as f64) / AUDIO_RATE - AUDIO_LATENCY;
                        let p = t * step - dem_t0;
                        o.push(ntsc_base::dsp::cubic_at(src, p));
                    }
                }
            }
        } else {
            b.audio.fill(0.0);
            if let Some(m) = mrx.as_mut() {
                for k in 1..3 {
                    m.tmp48[k].clear();
                    m.tmp48[k].resize(la, 0.0);
                }
            }
        }
        // Decoded stereo → audio / audio_r.
        b.audio_r.resize(la, 0.0);
        match mrx.as_mut() {
            Some(m) => self.mc_post(m, b, la, n as f32 / fs as f32),
            None => b.audio_r.copy_from_slice(&b.audio),
        }
        self.mrx = mrx;
    }

    /// Build filters / tables / buffers for the current standard and block size.
    fn build(&mut self, n: usize) {
        let s = self.std.clone();
        let fs = s.fs;
        self.n = n;
        let span = s.v_white - s.v_sync;
        let (a_sync, a_white) = vision_levels(&s);
        self.a_gain = (a_white - a_sync) / span;
        self.a_off = a_sync - self.a_gain * s.v_sync;
        // --- complex FIRs (linear phase, designed in the frequency domain)
        let plan = McPlan::new(&s, self.snd_sys);
        self.plan = plan;
        let vbw = self.vision_bw();
        self.design_if(vbw);
        // History for the longer (combined VSB·IF, 2·d_vis+1 taps) filter; the
        // VSB-only path reads the last VSB_TAPS-1 samples of it.
        // ((v0.8.136) + DPRE: the clean path's combined filter carries the channel path's
        // direct-path delay too, so the two time alike)
        self.vsb_ext = vec![0.0; 2 * (VSB_TAPS - 1) + chan::DPRE + n];
        self.vsb_ext_i = vec![0.0; 2 * (VSB_TAPS - 1) + chan::DPRE + n];
        // (the echoes' sinc kernels reach 16 samples past their delay, the direct path DPRE)
        self.hlen = ((MAX_ECHO_US * 1e-6 * fs).ceil() as usize + 2 + chan::DPRE + chan::SINC_N).max(IF_TAPS - 1);
        self.co_pos = 0.37 * n as f64;
        self.co_err = 500.0 * (2.0 * self.rng_ch.uniform() as f64 - 1.0);
        self.s_r = vec![0.0; self.hlen + n];
        self.s_i = vec![0.0; self.hlen + n];
        self.sp_r = vec![0.0; self.hlen + n];
        self.sp_i = vec![0.0; self.hlen + n];
        self.if_r = vec![0.0; IF_TAPS - 1 + n];
        self.if_i = vec![0.0; IF_TAPS - 1 + n];
        // Upper adjacent channel = our own RF shifted up by the channel
        // width: whatever lies above fs/2 − width (its sound carrier(s),
        // upper video sidebands) would wrap to −fs/2 … and alias into the
        // band (NTSC: its sound at 10.5 MHz → −3.8 MHz). Those components
        // sit far out on the IF's floor in reality; the source is low-passed
        // so they are dropped instead (vision carrier and vestige kept).
        {
            let edge = 0.5 * fs - s.channel_width - 0.05e6;
            let lo = (edge - 0.4e6).max(0.15e6);
            let (ar, ai) = design_from_response(
                |f| (taper(f, -0.5 * fs + 0.1e6, -0.5 * fs + 0.5e6) * (1.0 - taper(f, lo, edge)), 0.0),
                fs,
                VSB_TAPS,
            );
            self.adj_flt = Some(FftConv::new(&ar, &ai, FFT_N));
        }
        self.z_r = vec![0.0; n];
        self.z_i = vec![0.0; n];
        self.det = vec![0.0; n];
        self.gains = Vec::with_capacity(n / AGC_B + 1);
        self.out_hist = vec![0.0; s.spl - self.d_vis];
        self.trap_hist = vec![0.0; TRAP_WARM];
        self.warm = Vec::new();

        // --- sound: pre/de-emphasis, decimators, audio filters
        let fz = 1.0 / (2.0 * PI * s.sound_preemph);
        let fp = FP_PRE;
        // (48 kHz design matched to the analog network: see fm_preemph_48k)
        self.preemph = fm_preemph_48k(fz, fp);
        let fd = fs / (D1 * D2) as f64;
        self.deemph = Biquad::lead_lag(fp, fz, fd);
        self.alp = [
            Biquad::lowpass(15_000.0, 0.5176, fd),
            Biquad::lowpass(15_000.0, std::f64::consts::FRAC_1_SQRT_2, fd),
            Biquad::lowpass(15_000.0, 1.9319, fd),
        ];
        // Stage 1: mixer folded into complex taps: h_c[k] = h[k] e^{+jωk}.
        // Mono/BTSC: centred on the sound carrier; A2/NICAM: on the whole
        // sound region (every sound carrier is then taken from its output).
        let h1 = lowpass(plan.dec1_fc, fs, plan.dec1_taps);
        let w = 2.0 * PI * plan.centre / fs;
        let h1r: Vec<f32> = h1
            .iter()
            .enumerate()
            .map(|(k, &v)| (v as f64 * (w * k as f64).cos()) as f32)
            .collect();
        let h1i: Vec<f32> = h1
            .iter()
            .enumerate()
            .map(|(k, &v)| (v as f64 * (w * k as f64).sin()) as f32)
            .collect();
        self.dec1 = Decim::new(&h1r, &h1i, D1);
        // Stage 2: sound IF selectivity (≈ ±125/155 kHz pass band; BTSC:
        // wider and flatter for the 95 kHz composite; A2: ±150 kHz per
        // carrier so the other carrier, 242 kHz away, is rejected).
        let h2 = match self.snd_sys {
            SndSys::Btsc => lowpass(0.47 * fd, fs / D1 as f64, 95),
            SndSys::A2 => lowpass(150e3, fs / D1 as f64, 63),
            _ => lowpass(0.45 * fd, fs / D1 as f64, 63),
        };
        self.dec2 = Decim::new(&h2, &vec![0.0; h2.len()], D2);
        // Sound trap after the detector (ceramic trap ≈ 0.5 MHz wide); stereo
        // / NICAM sets add a second trap for carrier 2 / the NICAM carrier.
        self.trap = Biquad::notch(s.sound_offset, s.sound_offset / 0.5e6, fs);
        self.trap2 = match self.snd_sys {
            SndSys::A2 => Some(Biquad::notch(plan.f2, plan.f2 / 0.5e6, fs)),
            SndSys::Nicam => Some(Biquad::notch(plan.fnic, plan.fnic / 0.6e6, fs)),
            _ => None,
        };
        if self.snd_sys == SndSys::Mono {
            self.mtx = None;
            self.mrx = None;
        } else {
            self.mtx = Some(Box::new(McTx::new(&s, &plan, self.debug)));
            self.mrx = Some(Box::new(McRx::new(&s, &plan)));
        }
        self.keyed_lines = s
            .line_table(0)
            .iter()
            .map(|li| li.first == Pulse::HSync)
            .collect();
        self.built = true;
        self.clear_state();
    }

    /// The IF filter (with the coils' alignment, `if_align`), the clean
    /// path's combined VSB·IF filter, the sound carriers' IF gains and the
    /// IF-shaped noise table. Called by `build`, and alone when an IF coil
    /// is turned (no state is reset: the picture follows the knob).
    fn design_if(&mut self, vbw: f64) {
        let s = self.std.clone();
        let fs = s.fs;
        // (v0.8.136, critic) the transmitter's group-delay pre-correction (`precorr`): the
        // negative of the standard receiver's IF delay, which the receiver has
        let gd = rx_delay_pts(&s);
        let pre = self.p.idx("precorr") == 0;
        let (vr, vi) = design_from_response(
            |f| {
                let m = vsb_response(&s, f, vbw);
                let ph = if pre { -gd_phase(gd, f) } else { 0.0 };
                (m * ph.cos(), m * ph.sin())
            },
            fs,
            VSB_TAPS,
        );
        let (slo, shi) = (self.plan.snd_lo, self.plan.snd_hi);
        // the IF curve, with the coils' misalignment and the receiver's group delay
        let al = self.align();
        self.if_key = al;
        self.pre_key = pre;
        let ifr = |f: f64| {
            let h = if_response(&s, f, slo, shi);
            let (ar, ai) = if_align(&s, f, &al);
            let (sp, cp) = gd_phase(gd, f).sin_cos();
            // (ar + j ai)·e^{jφ}
            let (ar, ai) = (ar * cp - ai * sp, ar * sp + ai * cp);
            (h * ar, h * ai)
        };
        let (ir, ii) = design_from_response(ifr, fs, IF_TAPS);
        let vsb = FftConv::new(&vr, &vi, FFT_N);
        let ifc = FftConv::new(&ir, &ii, FFT_N);
        self.d_vis = vsb.delay() + ifc.delay() + chan::DPRE;
        // (the IF's peak tap: an impulse's peak at its output, `impulse_amp`'s reference)
        self.if_hmax = ir.iter().zip(&ii).map(|(a, b)| a.hypot(*b)).fold(0.0, f32::max);
        // Clean channel: TX VSB → IF is LTI, so one combined filter (same
        // total delay) replaces the two FFT passes. The sound carrier lies on
        // the flat IF sound shelf and is added after it with the shelf gain.
        // ((v0.8.136, critic) exactly the two filters convolved: the clean path no longer
        // differs from the channel path — +0.4 dB at 4.1 MHz and 12 dB more vision under the
        // sound carrier before)
        // (and DPRE samples later: the channel path's direct-path delay)
        let ct = VSB_TAPS + IF_TAPS - 1 + chan::DPRE;
        let (mut cr, mut ci) = (vec![0.0f32; ct], vec![0.0f32; ct]);
        for (a, (&xr, &xi)) in vr.iter().zip(&vi).enumerate() {
            for (b, (&yr, &yi)) in ir.iter().zip(&ii).enumerate() {
                cr[chan::DPRE + a + b] += xr * yr - xi * yi;
                ci[chan::DPRE + a + b] += xr * yi + xi * yr;
            }
        }
        let g_at = |f: f64| {
            let w = -2.0 * PI * f / fs;
            let (mut gr, mut gi) = (0.0f64, 0.0f64);
            for k in 0..IF_TAPS {
                let a = w * (k as f64 - ifc.delay() as f64);
                gr += ir[k] as f64 * a.cos() - ii[k] as f64 * a.sin();
                gi += ir[k] as f64 * a.sin() + ii[k] as f64 * a.cos();
            }
            (gr as f32, gi as f32)
        };
        self.g_snd = g_at(s.sound_offset);
        self.g2 = g_at(self.plan.f2);
        self.g_nic = g_at(self.plan.fnic);
        self.comb = Some(FftConv::new(&cr, &ci, FFT_N));
        assert!(self.d_vis + 64 < s.spl);
        self.vsb = Some(vsb);
        self.ifc = Some(ifc);
        // --- IF-shaped RF noise table: white complex Gaussian (unit variance
        // per sample) circularly filtered by exactly the IF taps. (Fixed
        // seed: the table depends on the taps only, so it is rebuilt only
        // when they change, not on every sound-system / block-size rebuild.)
        if self.noise_taps.0 != ir || self.noise_taps.1 != ii {
            self.noise_taps = (ir.clone(), ii.clone());
            // ((v0.8.136, critic) the white spectrum (fixed seed) and the plans made once: a
            // turned coil costs one FFT of the taps, a product and one inverse — no longer two
            // planners, 2^18 Box–Muller draws and their allocations every frame it moves)
            let nl = NOISE_LEN;
            let nt = self.noise_tab.get_or_insert_with(|| {
                let mut planner = FftPlanner::<f32>::new();
                let fwd = planner.plan_fft_forward(nl);
                let inv = planner.plan_fft_inverse(nl);
                let mut rng = Rng(0x1234_5678_9ABC_DEF1);
                let mut u = || ((rng.next_u64() >> 11) as f64 + 0.5) / (1u64 << 53) as f64;
                let sd = (nl as f64 / 2.0).sqrt();
                let white: Vec<Complex32> = (0..nl)
                    .map(|_| {
                        // Box–Muller
                        let (r, a) = ((-2.0 * u().ln()).sqrt() * sd, 2.0 * PI * u());
                        Complex32::new((r * a.cos()) as f32, (r * a.sin()) as f32)
                    })
                    .collect();
                Box::new(NoiseTab { fwd, inv, white })
            });
            let mut h = vec![Complex32::new(0.0, 0.0); nl];
            for k in 0..IF_TAPS {
                h[k] = Complex32::new(ir[k], ii[k]);
            }
            nt.fwd.process(&mut h);
            for (b, w) in h.iter_mut().zip(&nt.white) {
                *b *= *w;
            }
            nt.inv.process(&mut h);
            let sc = 1.0 / nl as f32;
            self.noise_r = h.iter().map(|c| c.re * sc).collect();
            self.noise_i = h.iter().map(|c| c.im * sc).collect();
        }

    }

    /// The transmitted vision bandwidth: with NICAM at 5.85 MHz in a 6 MHz
    /// video system (L, D/K) the transmitter restricts it so the video
    /// sidebands stay below the NICAM spectrum (otherwise bit errors).
    fn vision_bw(&self) -> f64 {
        vision_bw_for(&self.std, &self.plan)
    }

    /// (v0.8.136, critic) A carrier loop on the IF (`z`), its natural frequency `fn_hz` (ζ 0.707),
    /// its state `pll`: the per-block NCO phase (at each block's centre) and frequency into
    /// `pb_th` / `pb_om` (their de-rotation is `sync_derotate`'s); returns the frame's starting
    /// frequency ω0.
    ///  pass 1 (parallel): each block's sum of z turned back by ω0 about the block's centre (the
    ///          carrier near 0 Hz in it: no sinc loss of its block sum however far the VCO
    ///          runs), and the product of its two half-sums (the frequency aid's: the phase step
    ///          over 4 samples, ±fs/8 unambiguous; 4-sample sums null the colour subcarrier);
    ///  pass 2 (sequential): the phase detector on each block against the NCO's phase at its
    ///          centre, the type-2 loop driven by this block's error; the lock indicator, and
    ///          while hunting the frequency aid; locked, an update every LOCKED_B blocks; the NCO
    ///          clamped to the VCO's ±2 MHz.
    /// ((v0.8.136, critic) the error of the block before it drove the loop: pull-in ended at
    /// ±0.28 MHz and an outage could strand the NCO half a cycle a block away for good; the
    /// partial last block of a 525-line frame advanced the NCO a whole block)
    fn pll_run(&mut self, pll_io: &mut Pll, fn_hz: f64) -> f32 {
        let n = self.z_r.len();
        let fs = self.std.fs;
        let fb = fs / PLL_B as f64;
        let wn = 2.0 * PI * fn_hz / fb;
        let tp = 1.0 / (2.0 * PI);
        let (kp, ki) = ((2.0 * 0.707 * wn * tp) as f32, (wn * wn * tp) as f32);
        let nb = n.div_ceil(PLL_B);
        for v in [&mut self.pb_r, &mut self.pb_i, &mut self.pb_ar, &mut self.pb_ai, &mut self.pb_th, &mut self.pb_om] {
            v.resize(nb, 0.0);
        }
        let w0 = pll_io.omega;
        let c0 = 0.5 * (PLL_B - 1) as f32;
        let mut rot = [(0.0f32, 0.0f32); PLL_B];
        for (k, r) in rot.iter_mut().enumerate() {
            *r = sincos_poly(-w0 * (k as f32 - c0) / PLL_B as f32);
        }
        const BPC: usize = PCH / PLL_B;
        {
            let (zr, zi) = (&self.z_r, &self.z_i);
            self.pb_r
                .par_chunks_mut(BPC)
                .zip(self.pb_i.par_chunks_mut(BPC))
                .zip(self.pb_ar.par_chunks_mut(BPC).zip(self.pb_ai.par_chunks_mut(BPC)))
                .enumerate()
                .for_each(|(c, ((br, bi), (ar, ai)))| {
                    let o = c * PCH;
                    let zr = &zr[o..(o + PCH).min(n)];
                    let zi = &zi[o..(o + PCH).min(n)];
                    for (j, (x, y)) in zr.chunks(PLL_B).zip(zi.chunks(PLL_B)).enumerate() {
                        let mut h = [0.0f32; 4];
                        for k in 0..x.len() {
                            let (cr, ci) = rot[k];
                            let u = if k < PLL_B / 2 { 0 } else { 2 };
                            h[u] += x[k] * cr - y[k] * ci;
                            h[u + 1] += x[k] * ci + y[k] * cr;
                        }
                        br[j] = h[0] + h[2];
                        bi[j] = h[1] + h[3];
                        ar[j] = h[2] * h[0] + h[3] * h[1];
                        ai[j] = h[3] * h[0] - h[2] * h[1];
                    }
                });
        }
        let mut pll = *pll_io;
        let om_max = (PLL_VCO_HZ * PLL_B as f64 / fs) as f32;
        let inv_b = 1.0 / PLL_B as f32;
        let frac = |t: f32| {
            let f = t - (t as i32) as f32;
            if f < 0.0 {
                f + 1.0
            } else {
                f
            }
        };
        let blen = |b: usize| (n - b * PLL_B).min(PLL_B) as f32;
        let mut bk = 0;
        while bk < nb {
            if pll.hunt {
                // hunting: an update a block, the frequency aid on
                let bl = blen(bk);
                let (c, sn) = sincos_poly(pll.theta);
                let (sr, si) = (self.pb_r[bk], self.pb_i[bk]);
                let i = sr * c + si * sn;
                let q = si * c - sr * sn;
                self.pb_th[bk] = pll.theta;
                self.pb_om[bk] = pll.omega;
                let pe = (q / (pll.mag.max(1e-3) * bl)).clamp(-1.0, 1.0);
                pll.mag += 0.002 * ((i.abs() + q.abs()) / bl - pll.mag);
                pll.lock += LOCK_A * (i / (i.abs() + q.abs()).max(1e-20) - pll.lock);
                // (the aid: the carrier's frequency from the half-sums, against the NCO's)
                let f = 2.0 * arg_cyc(self.pb_ai[bk], self.pb_ar[bk]) + w0;
                pll.fd += FD_A * ((f - pll.omega) - pll.fd);
                pll.theta = frac(pll.theta + pll.omega * bl * inv_b + kp * pe);
                pll.omega = (pll.omega + ki * pe + FD_K * pll.fd).clamp(-om_max, om_max);
                pll.pe = pe;
                pll.hunt = pll.lock < LOCK_ON;
                bk += 1;
                continue;
            }
            // locked: one update for LOCKED_B blocks (the NCO free over them, each block
            // de-rotated by its own phase)
            let m = LOCKED_B.min(nb - bk);
            let (mut cr, mut ci) = sincos_poly(pll.theta);
            let (cw, sw) = sincos_poly(pll.omega);
            let (mut i, mut q, mut bl) = (0.0f32, 0.0f32, 0.0f32);
            for k in 0..m {
                let b = bk + k;
                self.pb_th[b] = frac(pll.theta + k as f32 * pll.omega);
                self.pb_om[b] = pll.omega;
                let (sr, si) = (self.pb_r[b], self.pb_i[b]);
                i += sr * cr + si * ci;
                q += si * cr - sr * ci;
                bl += blen(b);
                let x = cr * cw - ci * sw;
                ci = cr * sw + ci * cw;
                cr = x;
            }
            let mf = bl * inv_b;
            let pe = (q / (pll.mag.max(1e-3) * bl)).clamp(-1.0, 1.0);
            pll.mag += 0.002 * mf * ((i.abs() + q.abs()) / bl - pll.mag);
            pll.lock += LOCK_A * mf * (i / (i.abs() + q.abs()).max(1e-20) - pll.lock);
            pll.theta = frac(pll.theta + mf * pll.omega + kp * mf * pe);
            pll.omega = (pll.omega + ki * mf * pe).clamp(-om_max, om_max);
            pll.pe = pe;
            if pll.lock < LOCK_OFF {
                pll.hunt = true;
                pll.fd = 0.0;
            }
            bk += m;
        }
        // (a non-finite IF sample must not latch the loop: start over)
        let ok = [pll.theta, pll.omega, pll.mag, pll.pe, pll.lock, pll.fd].iter().all(|v| v.is_finite());
        *pll_io = if ok { pll } else { Pll::default() };
        w0
    }

    /// (v0.8.136) The gain the AGC holds the IF at as this block starts: its units are the
    /// detector's levels normalised (sync tip 1 for negative modulation, peak white 1 for
    /// positive) — the reference of the receiver's own non-linearities (the IF's DP, the
    /// detector's DG, the noise inverter's threshold).
    fn agc_gain(&self) -> f32 {
        let tgt = if self.p.idx("agc_mode") == 1 && self.std.positive_mod { self.a_off } else { 1.0 };
        tgt / self.agc_level.max(1e-3)
    }

    /// The IF coils' detuning (Hz) from the settings.
    fn align(&self) -> [f64; 4] {
        ["if_c1", "if_c2", "if_c3", "if_c4"].map(|k| self.p.get(k) as f64 * 1e6)
    }

    fn clear_state(&mut self) {
        for v in [
            &mut self.vsb_ext,
            &mut self.s_r,
            &mut self.s_i,
            &mut self.sp_r,
            &mut self.sp_i,
            &mut self.if_r,
            &mut self.if_i,
        ] {
            v.fill(0.0);
        }
        self.chan_on = false;
        self.out_hist.fill(0.0);
        self.trap_hist.fill(0.0);
        self.preemph.clear();
        self.deemph.clear();
        for b in self.alp.iter_mut() {
            b.clear();
        }
        self.aud_hist = [0.0; AUD_H];
        self.aud_phi = 0.0;
        self.vid_count = 0;
        self.aud_count = 0;
        self.imp_wait = 0.0;
        self.pll = Pll::default();
        self.agc_level = 1.0;
        self.dec1.reset();
        self.dec2.reset();
        self.hp_x = 0.0;
        self.hp_y = 0.0;
        self.disc_prev = (0.0, 0.0);
        self.am_avg = 0.0;
        self.dem.clear();
        self.dem_count = 0;
        // (v0.8.136) the remaster's state: a rebuild starts the link afresh (the PLL hunts from
        // rest, the tuner from its cold start, the AFT from nothing)
        self.clamp_lvl = 0.0;
        for b in self.tx_lp.iter_mut() {
            b.clear();
        }
        self.snd_skipped = false;
        self.aft_hz = 0.0;
        self.aft_est = 0.0;
        self.tune_acc = chan::PhaseAcc::default();
        self.echo_conv = None;
        self.fading = chan::Fading::default();
        self.co_wander = 0.0;
        self.co_acc = chan::PhaseAcc::default();
        self.adj_acc = chan::PhaseAcc::default();
        self.prog_acc = [chan::PhaseAcc::default(); 3];
        self.prog_fm = [0.0; 2];
        self.oth_ext.clear();
        for v in [&mut self.oth_r, &mut self.oth_i, &mut self.oth_prev_r, &mut self.oth_prev_i] {
            v.clear();
        }
        self.oth_snd = chan::PhaseAcc::default();
        self.oth_fm = 0.0;
        self.imps.reset();
        self.tank_y = (0.0, 0.0);
        self.pll_q = Pll::default();
        self.keyed_g = 1.0;
        self.vamp.lp = 0.0;
        self.live = None;
        self.inv_count = 0;
    }
}

impl RfLink {
    /// (v0.8.136, critic) The other station's RF from the "Other station in" jack's picture: our
    /// modulator's levels and amplifier, our VSB filter, its own sound carrier (FM with the
    /// programme's sound — the jack brings no sound — at the standard's level); last frame's
    /// kept for the delayed reads.
    fn other_rf(&mut self, x: &[f32], n: usize) {
        let mv = VSB_TAPS - 1;
        std::mem::swap(&mut self.oth_r, &mut self.oth_prev_r);
        std::mem::swap(&mut self.oth_i, &mut self.oth_prev_i);
        if self.oth_ext.len() != mv + n {
            self.oth_ext = vec![0.0; mv + n];
        }
        let (ao, ag) = (self.a_off, self.a_gain);
        for (o, &v) in self.oth_ext[mv..].iter_mut().zip(x) {
            *o = pa_saturate(ao + ag * if v.is_finite() { v } else { 0.0 });
        }
        self.oth_r.resize(n, 0.0);
        self.oth_i.resize(n, 0.0);
        self.vsb.as_ref().unwrap().run(&self.oth_ext, None, &mut self.oth_r, &mut self.oth_i);
        self.oth_ext.copy_within(n..n + mv, 0);
        let s = self.std.clone();
        let (mut r, mut i) = (std::mem::take(&mut self.oth_r), std::mem::take(&mut self.oth_i));
        let lvl = self.snd_level() as f32;
        let (mut acc, mut fm) = (self.oth_snd, self.oth_fm);
        self.programme_carrier(s.sound_offset, lvl, if s.sound_fm { s.sound_dev } else { 0.0 }, !s.sound_fm, None, &mut acc, None, &mut fm, n, &mut r, &mut i);
        self.oth_snd = acc;
        self.oth_fm = fm;
        self.oth_r = r;
        self.oth_i = i;
        if self.oth_prev_r.len() != n {
            self.oth_prev_r = self.oth_r.clone();
            self.oth_prev_i = self.oth_i.clone();
        }
    }

    /// (v0.8.136) Another station into `er` / `ei`: its RF (the other programme's, or ours as a
    /// stand-in) `d` samples late (the last `d` from the previous frame), × `g`, shifted by `off`
    /// Hz (phase-continuous); `co`: on our channel, else the upper adjacent (its source low-passed
    /// first so the shift cannot alias).
    #[allow(clippy::too_many_arguments)]
    fn mix_other(&mut self, d: usize, g: f32, off: f64, co: bool, use_other: bool, n: usize, er: &mut [f32], ei: &mut [f32]) {
        let fs = self.std.fs;
        let hl = self.hlen;
        let (pr, pi, cr, ci): (&[f32], &[f32], &[f32], &[f32]) = if use_other {
            (&self.oth_prev_r, &self.oth_prev_i, &self.oth_r, &self.oth_i)
        } else {
            (&self.sp_r[hl..hl + n], &self.sp_i[hl..hl + n], &self.s_r[hl..hl + n], &self.s_i[hl..hl + n])
        };
        if co {
            let acc = self.co_acc;
            chan::mix_add_pc(&acc, 0, off, fs, &pr[n - d..], &pi[n - d..], g, &mut er[..d], &mut ei[..d]);
            chan::mix_add_pc(&acc, d, off, fs, &cr[..n - d], &ci[..n - d], g, &mut er[d..], &mut ei[d..]);
            self.co_acc.advance(n, off, fs);
        } else {
            let m = VSB_TAPS - 1;
            let dd = d.min(n - m - 1);
            self.adj_ext_r.clear();
            self.adj_ext_r.extend_from_slice(&pr[n - dd - m..]);
            self.adj_ext_r.extend_from_slice(&cr[..n - dd]);
            self.adj_ext_i.clear();
            self.adj_ext_i.extend_from_slice(&pi[n - dd - m..]);
            self.adj_ext_i.extend_from_slice(&ci[..n - dd]);
            self.adj_r.resize(n, 0.0);
            self.adj_i.resize(n, 0.0);
            self.adj_flt.as_ref().unwrap().run(&self.adj_ext_r, Some(&self.adj_ext_i), &mut self.adj_r, &mut self.adj_i);
            let acc = self.adj_acc;
            let (ar, ai) = (&self.adj_r, &self.adj_i);
            er.par_chunks_mut(PCH).zip(ei.par_chunks_mut(PCH)).enumerate().for_each(|(c, (r, i))| {
                let o = c * PCH;
                chan::mix_add_pc(&acc, o, off, fs, &ar[o..o + r.len()], &ai[o..o + r.len()], g, r, i);
            });
            self.adj_acc.advance(n, off, fs);
        }
    }

    /// (v0.8.136, critic) A carrier modulated by the programme's sound ((L + R)/2 of this
    /// frame): FM of `dev` Hz, or AM 50 % (`am`), at `fc` Hz from the vision carrier, × `g`,
    /// added to `er` / `ei`; a second one at `f2` (A2's carrier 2, 7 dB under) with the same
    /// sound. Oscillators and FM phases carried across frames.
    #[allow(clippy::too_many_arguments)]
    fn programme_carrier(&mut self, fc: f64, g: f32, dev: f64, am: bool, f2: Option<f64>, acc: &mut chan::PhaseAcc, acc2: Option<&mut chan::PhaseAcc>, fm: &mut f64, n: usize, er: &mut [f32], ei: &mut [f32]) {
        let fs = self.std.fs;
        let la = self.mono_mix.len();
        let mut ph = *fm;
        self.prog_tmp.clear();
        self.prog_tmp.push(ph);
        for &m in &self.mono_mix {
            ph += dev * m.clamp(-1.0, 1.0) as f64 / AUDIO_RATE;
            self.prog_tmp.push(ph);
        }
        *fm = ph.rem_euclid(1.0);
        let base = self.prog_tmp[0];
        let (tmp, mm) = (&self.prog_tmp, &self.mono_mix);
        let (v0, a0) = (self.vid_count, self.aud_count as f64);
        let (a1, a2) = (*acc, acc2.as_ref().map(|a| **a));
        let g2 = g * 0.447;
        er.par_chunks_mut(PCH).zip(ei.par_chunks_mut(PCH)).enumerate().for_each(|(c, (r, i))| {
            for k in 0..r.len() {
                let kk = c * PCH + k;
                let jp = (((v0 + kk as u64) as f64 / fs) * AUDIO_RATE - a0).clamp(0.0, (la.max(1) - 1) as f64);
                let j = jp as usize;
                let f = jp - j as f64;
                let fmp = if la > 0 { tmp[j] + (tmp[j + 1] - tmp[j]) * f - base } else { 0.0 };
                let a = if am && la > 0 { g * (1.0 + 0.5 * mm[j].clamp(-1.0, 1.0)) } else { g };
                let (cs, sn) = sincos_poly(frac64(a1.at(kk, fc, fs) + fmp) as f32);
                r[k] += a * cs;
                i[k] += a * sn;
                if let (Some(f2), Some(b)) = (f2, a2) {
                    let (cs, sn) = sincos_poly(frac64(b.at(kk, f2, fs) + fmp) as f32);
                    r[k] += g2 * cs;
                    i[k] += g2 * sn;
                }
            }
        });
        acc.advance(n, fc, fs);
        if let (Some(f2), Some(b)) = (f2, acc2) {
            b.advance(n, f2, fs);
        }
    }

    /// The lower adjacent sound carrier (slot 0, with its carrier 2 on A2) or the interfering
    /// carrier (slot 1), modulated with the programme's sound.
    #[allow(clippy::too_many_arguments)]
    fn add_programme_carrier(&mut self, fc: f64, g: f32, dev: f64, am: bool, f2: Option<f64>, _v0: u64, n: usize, er: &mut [f32], ei: &mut [f32], slot: usize) {
        let mut fm = self.prog_fm[slot];
        let [mut a0, mut a1, mut a2] = self.prog_acc;
        if slot == 0 {
            self.programme_carrier(fc, g, dev, am, f2, &mut a0, Some(&mut a1), &mut fm, n, er, ei);
        } else {
            self.programme_carrier(fc, g, dev, am, None, &mut a2, None, &mut fm, n, er, ei);
        }
        self.prog_acc = [a0, a1, a2];
        self.prog_fm[slot] = fm;
    }
}

impl Stage for RfLink {
    /// The programme, and (v0.8.136, critic) the other station's picture: the co-channel
    /// station's own programme when patched (the "Other station in" jack), else ours delayed.
    fn inputs(&self) -> &'static [&'static str] {
        &[ntsc_base::stage::wire::VIDEO, ntsc_base::stage::wire::B_VIDEO]
    }
    fn params(&self) -> &ParamSet {
        &self.p
    }
    fn params_mut(&mut self) -> &mut ParamSet {
        &mut self.p
    }
    fn reset(&mut self, std: &Standard) {
        self.std = std.clone();
        self.built = false;
    }
    fn set_sound_wanted(&mut self, wanted: bool) {
        self.snd_wanted = wanted;
    }
    fn readout(&mut self) -> Option<Vec<f32>> {
        self.live.take()
    }
    fn set_salt(&mut self, salt: u64) {
        // (`rng` draws the per-line noise-table offsets and the impulse
        // noise; the noise table itself has a fixed seed; `rng_ch` the
        // channel's random parts) — (v0.8.136) only they are re-seeded, the
        // non-precision co-channel carrier's error drawn again: the link runs
        // on (it was rebuilt from scratch before)
        self.rng = Rng(ntsc_base::dsp::salted(0x5DEE_CE66_D1CE_4E5B, salt));
        self.vamp.rng = Rng(ntsc_base::dsp::salted(0x7A11_C0DE_5EED_0001, salt));
        self.rng_ch = Rng(ntsc_base::dsp::salted(0x2C0F_FEE5_0DD5_EED5, salt));
        self.co_err = 500.0 * (2.0 * self.rng_ch.uniform() as f64 - 1.0);
    }

    fn process(&mut self, ctx: &Ctx, b: &mut Block) {
        let n = b.video.len();
        // A non-finite input sample (bad upstream patch) passes the clamps
        // and would latch into the recursive state (PLLs, IIRs, AGC, phase
        // accumulators) until reset: the modulators read it as 0. Audio is
        // also limited to ±64 (far beyond full scale) so no filter in front
        // of a clamp (NICAM resampler) can overflow to ±inf.
        for v in b.video.iter_mut() {
            if !v.is_finite() {
                *v = 0.0;
            }
        }
        for v in b.audio.iter_mut().chain(b.audio_r.iter_mut()) {
            *v = if v.is_finite() { v.clamp(-64.0, 64.0) } else { 0.0 };
        }
        if ctx.std.system != self.std.system {
            self.std = ctx.std.clone();
            self.built = false;
        }
        let want = self.want_sound(ctx.std);
        if want != self.snd_sys {
            self.snd_sys = want;
            self.built = false;
        }
        if !self.built || n != self.n {
            self.build(n);
        }
        // an IF coil turned (or the pre-correction switched): the IF redesigned (no reset)
        if self.align() != self.if_key || (self.p.idx("precorr") == 0) != self.pre_key {
            let vbw = self.vision_bw();
            self.design_if(vbw);
        }
        // (v0.8.136, critic) the transmitter reads its audio on the video's clock: a block without
        // audio, or one whose count strays from the video's (a test helper's 1602 a frame for
        // 1601.6), is taken as silence / stretched to the count the video asks for — the BTSC /
        // A2 composite indexed past its buffer before (a panic after ~150 frames)
        {
            let fs0 = ctx.std.fs;
            let want = (((self.vid_count + n as u64) as f64 * AUDIO_RATE / fs0).round() as i64 - self.aud_count as i64).max(0) as usize;
            let la0 = b.audio.len();
            if la0.abs_diff(want) > 2 || b.audio_r.len() > la0 {
                let stretch = |x: &[f32]| -> Vec<f32> {
                    if x.is_empty() {
                        return vec![0.0; want];
                    }
                    (0..want)
                        .map(|j| {
                            let p = j as f64 * (x.len() - 1).max(1) as f64 / (want - 1).max(1) as f64;
                            let i = (p as usize).min(x.len() - 1);
                            let f = (p - i as f64) as f32;
                            let b2 = x[(i + 1).min(x.len() - 1)];
                            x[i] + f * (b2 - x[i])
                        })
                        .collect()
                };
                b.audio = stretch(&b.audio);
                if !b.audio_r.is_empty() {
                    b.audio_r = stretch(&b.audio_r);
                }
            }
        }
        let s = self.std.clone();
        let fs = s.fs;
        let spl = s.spl;
        let v0 = self.vid_count;
        let hl = self.hlen;
        // supply ripple: its level and frequency
        let ripple = self.p.get("ps_ripple") as f64;
        // (v0.8.136) "Auto": the standard's own mains (525 lines: 60 Hz, 625: 50 Hz)
        let mains = match self.p.idx("mains") {
            0 => if s.lines == 525 { 60.0 } else { 50.0 },
            1 => 60.0,
            _ => 50.0,
        };
        let f_rip = mains * if self.p.idx("ps_rect") == 0 { 2.0 } else { 1.0 };

        // ------------------------------------------------------------------
        // 1. Vision modulator (the exciter): envelope A(t) (real).
        // ------------------------------------------------------------------
        // (v0.8.136, critic) As a real exciter: the input clamp (`tx_clamp`: every normal line's
        // back porch, after the burst, to blanking — hum, tilt and DC off the input; held through
        // the vertical interval, averaged over two lines), the white clipper (`white_clip`: no
        // deeper than that much of reference white), the standard's levels (`vision_levels`),
        // the power amplifier's curve (`tx_dg`: its gain falling toward the low-carrier end, the
        // chroma's differential gain and the luminance's non-linearity with it) and its
        // saturation (a soft knee from 97 % of the rated peak to at most 105 %: sync deeper than
        // the standard's comes out compressed, never above), the carrier cut off at 0.
        let (a_off, a_gain) = (self.a_off, self.a_gain);
        let mv = VSB_TAPS - 1;
        // vsb_ext = [2·mv samples of history | this frame]; the combined
        // filter (2·mv taps of memory) reads all of it, the VSB-only filter
        // the last mv history samples, so both have the same delay d_vis.
        let hv = 2 * mv + chan::DPRE;
        let clamp_on = self.p.on("tx_clamp");
        let lines = n / spl;
        self.clamp_off.clear();
        if clamp_on {
            let t0 = s.burst_start + s.burst_cycles / s.fsc + 0.2e-6;
            let t1 = s.active_start - 0.3e-6;
            let (k0, k1) = (s.lead + (t0 * fs) as usize, (s.lead + (t1 * fs) as usize).max(s.lead + (t0 * fs) as usize + 4));
            for l in 0..lines {
                if self.keyed_lines.get(l).copied().unwrap_or(false) && l * spl + k1 <= n {
                    let w = &b.video[l * spl + k0..l * spl + k1];
                    let m = w.iter().sum::<f32>() / w.len() as f32;
                    self.clamp_lvl = 0.5 * (self.clamp_lvl + m);
                }
                self.clamp_off.push(self.clamp_lvl);
            }
        } else {
            self.clamp_lvl = 0.0;
        }
        let wc = self.p.get("white_clip");
        let clip_v = if wc < 139.9 { wc * 0.01 * s.v_white } else { f32::MAX };
        let dg = self.p.get("tx_dg") * 0.01;
        let a_white = a_off + a_gain * s.v_white;
        let span_w = a_white - a_off;
        let co = &self.clamp_off;
        self.vsb_ext[hv..]
            .par_chunks_mut(spl)
            .zip(b.video.par_chunks(spl))
            .enumerate()
            .for_each(|(l, (e, v))| {
                let off = co.get(l).copied().unwrap_or(0.0);
                for (o, &x) in e.iter_mut().zip(v) {
                    let a = a_off + a_gain * (x - off).min(clip_v);
                    let a = if dg > 0.0 {
                        let u = ((a - a_off) / span_w).max(0.0);
                        a - span_w * dg * 0.5 * u * u
                    } else {
                        a
                    };
                    *o = pa_saturate(a);
                }
            });
        // ICPM: phase linear in the envelope, 0 at blanking, the set amount
        // at white (sync goes the other way): A -> A·(cos φ, sin φ). (|φ| <
        // 0.6 rad: series to φ^6 / φ^7, error < 1e-6.)
        let icpm = self.p.get("icpm_deg") as f64 * PI / 180.0;
        let icpm_on = icpm != 0.0;
        if icpm_on && !self.icpm_on {
            self.vsb_ext_i[..hv].fill(0.0); // (history from when it was off)
        }
        self.icpm_on = icpm_on;
        if icpm_on {
            let a_white = a_off + a_gain * s.v_white;
            let k = (icpm / (a_white - a_off) as f64) as f32;
            self.vsb_ext[hv..]
                .par_chunks_mut(PCH)
                .zip(self.vsb_ext_i[hv..].par_chunks_mut(PCH))
                .for_each(|(er, ei)| {
                    for (r, i) in er.iter_mut().zip(ei.iter_mut()) {
                        let a = *r;
                        let p = (k * (a - a_off)).clamp(-0.6, 0.6);
                        let p2 = p * p;
                        let c = 1.0 - p2 * (0.5 - p2 * (1.0 / 24.0 - p2 * (1.0 / 720.0)));
                        let sn = p * (1.0 - p2 * (1.0 / 6.0 - p2 * (1.0 / 120.0 - p2 * (1.0 / 5040.0))));
                        *r = a * c;
                        *i = a * sn;
                    }
                });
        }

        // ------------------------------------------------------------------
        // 3. Sound carrier (FM with pre-emphasis, or AM for SECAM-L).
        // ------------------------------------------------------------------
        let la = b.audio.len();
        // Carrier 1 always carries the compatible mono (L+R)/2 ((v0.8.136) NICAM dual mono:
        // programme A, the left).
        self.mono_mix.clear();
        if b.audio_r.len() == la && !(self.snd_sys == SndSys::Nicam && self.p.idx("snd_prog") == 1) {
            self.mono_mix
                .extend(b.audio.iter().zip(&b.audio_r).map(|(&l, &r)| 0.5 * (l + r)));
        } else {
            self.mono_mix.extend_from_slice(&b.audio);
        }
        let snd = {
            let fm = s.sound_fm;
            let lvl = self.snd_level();
            let depth = self.p.get("am_pct") as f64 * 0.01;
            let so = s.sound_offset;
            let dev = if fm { s.sound_dev } else { 0.0 };
            self.m_ext.clear();
            self.m_ext.extend_from_slice(&self.aud_hist);
            // (v0.8.136, critic) the broadcast chain's limiter: after the pre-emphasis the
            // programme is held to 100 % (±25 / ±50 kHz: FCC 73.1570, a full-scale 15 kHz tone
            // would swing ±137 kHz pre-emphasised), then low-passed at 15 kHz (no clipping
            // products into the video band)
            for &x in self.mono_mix.iter() {
                let x = x.clamp(-1.5, 1.5);
                let y = if fm { self.preemph.tick(x) } else { x }.clamp(-1.0, 1.0);
                let y = self.tx_lp[0].tick(y);
                let y = self.tx_lp[1].tick(y);
                self.m_ext.push(y);
            }
            let le = self.m_ext.len();
            // Phase (cycles) at each audio instant: exact integral of the
            // linearly interpolated instantaneous frequency.
            let ta = 1.0 / AUDIO_RATE;
            self.phi_ext.clear();
            let mut ph = self.aud_phi;
            self.phi_ext.push(ph);
            for k in 0..le - 1 {
                ph += ta * (so + dev * 0.5 * (self.m_ext[k] + self.m_ext[k + 1]) as f64);
                self.phi_ext.push(ph);
            }
            // ext index of video sample 0 (TX_LAT-sample modulator latency)
            let r = AUDIO_RATE / fs;
            let p0 = v0 as f64 * r - self.aud_count as f64 + (AUD_H as f64 - TX_LAT);
            // Per audio sample: phase reduced mod 1 (f32); within an audio
            // interval the phase advance is < so/48 kHz ≈ 140 cycles, so the
            // per-sample arithmetic can be f32.
            self.phf.clear();
            self.phf
                .extend(self.phi_ext.iter().map(|&p| frac64(p) as f32));
            let (c1, c2) = ((ta * so) as f32, (ta * dev) as f32);
            let (lvl, depth) = (lvl as f32, depth as f32);
            SoundGen {
                p0,
                r,
                c1,
                c2,
                lvl,
                depth,
                fm,
            }
        };
        let tail = self.m_ext.len() - AUD_H;
        self.aud_hist.copy_from_slice(&self.m_ext[tail..]);
        self.aud_phi = frac64(self.phi_ext[tail]);
        // Multichannel transmitter: composites (BTSC / A2) or NICAM symbols.
        let comp = matches!(self.snd_sys, SndSys::Btsc | SndSys::A2 | SndSys::Eiaj);
        if self.snd_sys != SndSys::Mono {
            let mut tx = self.mtx.take().expect("mc tx");
            self.mc_tx(&mut tx, b, v0, n);
            self.mtx = Some(tx);
        }

        // ------------------------------------------------------------------
        // 4./5. Channel + tuner → IF input; 6. IF filter → z.
        // ------------------------------------------------------------------
        let us = |v: f32| v as f64 * 1e-6 * fs;
        let db_on = |k: &str, off: f32| {
            let v = self.p.get(k);
            (v > off + 0.05).then(|| 10f32.powf(v / 20.0))
        };
        // (v0.8.136) echo levels in dB re the direct signal (up to +6 dB: a reflection stronger
        // than the direct path, which then shows as a leading ghost)
        let mut echoes: Vec<(f64, f32, f32)> = Vec::new();
        for (ku, kl, kd) in [("echo1_us", "echo1_db", "echo1_deg"), ("echo2_us", "echo2_db", "echo2_deg"), ("echo3_us", "echo3_db", "echo3_deg")] {
            if let Some(a) = db_on(kl, ECHO_OFF_DB) {
                let ph = self.p.get(kd) as f64 * PI / 180.0;
                echoes.push((us(self.p.get(ku)), a * ph.cos() as f32, a * ph.sin() as f32));
            }
        }
        let fly = db_on("flutter_db", ECHO_OFF_DB).map(|g| (g, chan::Flyover::new(self.p.get("flutter_us") as f64 * 1e-6, self.p.get("flutter_speed") as f64, self.p.get("flutter_every") as f64, self.p.get("rf_mhz") as f64 * 1e6)));
        let fade_db = self.p.get("fade_db") as f64;
        let co_g = db_on("cochannel_db", OFF_DB);
        let au_g = db_on("adj_upper_db", OFF_DB);
        let al_g = db_on("adj_lower_db", OFF_DB);
        let cw_g = db_on("cw_db", OFF_DB);
        // (v0.8.136, critic) the overload point at the antenna: the wanted at the mixer is the
        // antenna level, held at the RF AGC's take-over above it (the unwanted backed off with
        // it), so the unwanted level for 1 % re the wanted is the point less that
        let xmod = self.p.get("xmod_dbuv");
        let xmod_rel = xmod - self.p.get("level_dbuv").min(self.p.get("rf_agc_dbuv"));
        let xmod_a = (xmod < XMOD_NEVER - 0.05 && (co_g.is_some() || au_g.is_some() || al_g.is_some() || cw_g.is_some())).then(|| 14.14 * 10f32.powf(xmod_rel / 20.0));
        let imp_rate = self.p.get("impulse_rate") as f64;
        let imp_amp = self.p.get("impulse_amp");
        // (v0.8.136, critic) the 7 MHz systems' UHF raster: the adjacent channels 8 MHz away
        let ch_w = if self.p.idx("raster") == 1 && (s.channel_width - 7.0e6).abs() < 1e3 { 8.0e6 } else { s.channel_width };
        // the tuner: the fine tuning, the oscillator's warm-up drift (reached over ~5 minutes,
        // τ 100 s from the module's start) and the AFT's correction (`aft_hz`, from last frame's
        // carrier estimate), phase-continuous
        let t_now = v0 as f64 / fs;
        let lo_drift = self.p.get("lo_drift_khz") as f64 * 1e3 * (1.0 - (-t_now / 100.0).exp());
        if !self.p.on("aft") {
            self.aft_hz = 0.0;
        }
        let tune = self.p.get("fine_tune_khz") as f64 * 1e3 + lo_drift - self.aft_hz;
        let coils = self.if_key != [0.0; 4];
        let rx_dp = self.p.get("rx_dp");
        let extras = !echoes.is_empty()
            || fly.is_some()
            || fade_db > 0.0
            || co_g.is_some()
            || au_g.is_some()
            || al_g.is_some()
            || cw_g.is_some()
            || (imp_rate > 0.0 && imp_amp > 0.0)
            || tune.abs() > 0.01
            || ripple > 0.0
            || coils
            || rx_dp != 0.0;
        // The channel path keeps its RF / IF histories only while it runs:
        // turned on again, they would be minutes old (echoes, co-channel and
        // adjacent read up to a frame back); restart them at rest instead.
        if extras && !self.chan_on {
            for v in [
                &mut self.s_r,
                &mut self.s_i,
                &mut self.sp_r,
                &mut self.sp_i,
                &mut self.if_r,
                &mut self.if_i,
            ] {
                v.fill(0.0);
            }
            self.imps.reset();
        }
        self.chan_on = extras;
        // ------------------------------------------------------------------
        // 2. VSB transmit filter (or combined VSB·IF on a clean channel).
        // ------------------------------------------------------------------
        let dv = self.d_vis as f64;
        if !extras {
            let vi = if icpm_on { Some(&self.vsb_ext_i[..]) } else { None };
            self.comb.as_ref().unwrap().run(&self.vsb_ext, vi, &mut self.z_r, &mut self.z_i);
            self.vsb_ext.copy_within(n..n + hv, 0);
            self.vsb_ext_i.copy_within(n..n + hv, 0);
            let g = self.g_snd;
            if !comp {
                let (mut zr, mut zi) =
                    (std::mem::take(&mut self.z_r), std::mem::take(&mut self.z_i));
                self.add_carrier1(&snd, v0, dv, g, self.g_nic, &mut zr, &mut zi);
                self.z_r = zr;
                self.z_i = zi;
            }
            if self.snd_sys != SndSys::Mono {
                let (mut zr, mut zi) =
                    (std::mem::take(&mut self.z_r), std::mem::take(&mut self.z_i));
                self.mc_add(v0, dv, (g, self.g2), &mut zr, &mut zi);
                self.z_r = zr;
                self.z_i = zi;
            }
        } else {
            std::mem::swap(&mut self.s_r, &mut self.sp_r);
            std::mem::swap(&mut self.s_i, &mut self.sp_i);
            self.s_r[..hl].copy_from_slice(&self.sp_r[n..n + hl]);
            self.s_i[..hl].copy_from_slice(&self.sp_i[n..n + hl]);
            let vi = if icpm_on { Some(&self.vsb_ext_i[mv + chan::DPRE..]) } else { None };
            self.vsb.as_ref().unwrap().run(&self.vsb_ext[mv + chan::DPRE..], vi, &mut self.s_r[hl..], &mut self.s_i[hl..]);
            self.vsb_ext.copy_within(n..n + hv, 0);
            self.vsb_ext_i.copy_within(n..n + hv, 0);
            // 3. sound carrier, delayed like the vision VSB filter so both
            //    paths have identical vision/sound timing.
            let mvsb = self.vsb.as_ref().unwrap().delay() as f64;
            if !comp {
                let (mut sr, mut si) =
                    (std::mem::take(&mut self.s_r), std::mem::take(&mut self.s_i));
                self.add_carrier1(
                    &snd,
                    v0,
                    mvsb,
                    (1.0, 0.0),
                    (1.0, 0.0),
                    &mut sr[hl..],
                    &mut si[hl..],
                );
                self.s_r = sr;
                self.s_i = si;
            }
            if self.snd_sys != SndSys::Mono {
                let (mut sr, mut si) =
                    (std::mem::take(&mut self.s_r), std::mem::take(&mut self.s_i));
                let one = (1.0, 0.0);
                self.mc_add(v0, mvsb, (one, one), &mut sr[hl..], &mut si[hl..]);
                self.s_r = sr;
                self.s_i = si;
            }
        }

        let li = IF_TAPS - 1;
        if extras {
            let dp = chan::DPRE;
            let mut ifr = std::mem::take(&mut self.if_r);
            let mut ifi = std::mem::take(&mut self.if_i);
            // (a) the direct path (DPRE samples late: the echoes' sinc kernels reach ahead of
            // it) and the static echoes: one FIR (the direct tap and each echo's 16-tap
            // windowed sinc at its delay, `chan::frac_taps`), by FFT when there are echoes
            if echoes.is_empty() {
                ifr[li..].copy_from_slice(&self.s_r[hl - dp..hl - dp + n]);
                ifi[li..].copy_from_slice(&self.s_i[hl - dp..hl - dp + n]);
            } else {
                let key: Vec<u64> = echoes.iter().flat_map(|e| [e.0.to_bits(), e.1.to_bits() as u64, e.2.to_bits() as u64]).collect();
                if self.echo_conv.as_ref().is_none_or(|(k, _, _)| *k != key) {
                    let dmax = echoes.iter().map(|e| e.0.floor() as usize).max().unwrap_or(0);
                    let len = dp + dmax + 9;
                    let (mut hr, mut hi) = (vec![0.0f32; len], vec![0.0f32; len]);
                    hr[dp] = 1.0;
                    for &(d, gr, gi) in &echoes {
                        let d0 = d.floor() as usize;
                        let w = chan::frac_taps(d - d0 as f64);
                        for (i, &wv) in w.iter().enumerate() {
                            let j = dp + d0 + 8 - i;
                            hr[j] += gr * wv;
                            hi[j] += gi * wv;
                        }
                    }
                    self.echo_conv = Some((key, len, FftConv::new(&hr, &hi, FFT_N)));
                }
                let (_, len, ec) = self.echo_conv.as_ref().unwrap();
                let h0 = hl + 1 - len;
                ec.run(&self.s_r[h0..], Some(&self.s_i[h0..]), &mut ifr[li..], &mut ifi[li..]);
            }
            let (er, ei) = (&mut ifr[li..], &mut ifi[li..]);
            // (b) the aircraft: its echo from the flyover's geometry (`chan::Flyover`), its
            // delay, phase and level per line, the delay's fraction by the windowed sinc
            if let Some((g0, fl)) = &fly {
                let (sr, si) = (&self.s_r, &self.s_i);
                er.par_chunks_mut(spl).zip(ei.par_chunks_mut(spl)).enumerate().for_each(|(l, (lr, lim))| {
                    let t = (v0 + (l * spl) as u64) as f64 / fs;
                    let (tau, ph, lv) = fl.at(t);
                    let d = (tau * fs).min((hl - dp - 16) as f64);
                    let d0 = d.floor() as usize;
                    let w = chan::frac_taps(d - d0 as f64);
                    let a = *g0 as f64 * lv;
                    let (gr, gi) = ((a * ph.cos()) as f32, (a * ph.sin()) as f32);
                    // source sample of output k: hl + l·spl + k − dp − d0 + i − 8
                    let o = hl + l * spl - dp - d0 - 8;
                    for k in 0..lr.len() {
                        let (mut xr, mut xi) = (0.0f32, 0.0f32);
                        for (i, &wv) in w.iter().enumerate() {
                            xr += wv * sr[o + k + i];
                            xi += wv * si[o + k + i];
                        }
                        lr[k] += gr * xr - gi * xi;
                        lim[k] += gr * xi + gi * xr;
                    }
                });
            }
            // (c) slow fading of the received signal (log-normal, a gain a line)
            if fade_db > 0.0 {
                let mut fg = std::mem::take(&mut self.fade_g);
                self.fading.lines(&mut self.rng_ch, fade_db, self.p.get("fade_s") as f64, spl as f64 / fs, n.div_ceil(spl), &mut fg);
                er.par_chunks_mut(spl).zip(ei.par_chunks_mut(spl)).zip(fg.par_iter()).for_each(|((lr, lim), &g)| {
                    lr.iter_mut().for_each(|v| *v *= g);
                    lim.iter_mut().for_each(|v| *v *= g);
                });
                self.fade_g = fg;
            }
            // (e) the co-channel station: another programme on the same channel — the "Other
            // station in" jack's picture when patched (its own modulator and VSB filter), else
            // our own RF as a stand-in — its timing off ours (`co_sync_ppm`: its picture drifts;
            // started a third of a frame away so its blanking bar sits in the picture, not on
            // our vertical interval), its carrier offset (precision: exact; non-precision: up
            // to ±500 Hz off and wandering, BT.655)
            let other = b.wire(ntsc_base::stage::wire::B_VIDEO).filter(|x| x.len() == n).map(|x| x.to_vec());
            if co_g.is_some() || au_g.is_some() {
                self.co_pos += self.p.get("co_sync_ppm") as f64 * 1e-6 * n as f64;
                self.co_pos = self.co_pos.rem_euclid(n as f64);
                if let Some(x) = other.as_ref() {
                    self.other_rf(x, n);
                }
            }
            let co_d = ((self.co_pos as usize) % (n - 2)) + 1;
            if let Some(g) = co_g {
                let off = self.p.get("cochannel_offset_hz") as f64;
                let off = if self.p.idx("co_precision") == 1 {
                    self.co_wander = 0.998 * self.co_wander + 8.0 * self.rng_ch.gauss() as f64;
                    off + self.co_err + self.co_wander
                } else {
                    off
                };
                self.mix_other(co_d, g, off, true, other.is_some(), n, er, ei);
            }
            // (f) the upper adjacent channel's vision carrier (the same other programme, or ours
            // delayed), low-passed so the shift cannot alias (see `build`), at +channel width
            if let Some(g) = au_g {
                let d = ((self.co_pos as usize + n / 3) % (n - 2)) + 1;
                self.mix_other(d, g, ch_w, false, other.is_some(), n, er, ei);
            }
            // lower adjacent sound carrier (FM with the programme's sound, AM for L; on A2 its
            // carrier 2 too, 7 dB under)
            if let Some(g) = al_g {
                let fc = -(ch_w - s.sound_offset);
                let f2 = (self.snd_sys == SndSys::A2).then(|| fc + (self.plan.f2 - s.sound_offset));
                self.add_programme_carrier(fc, g, s.sound_dev, !s.sound_fm, f2, v0, n, er, ei, 0);
            }
            // (g) an interfering carrier (CW, or AM / FM with the programme's sound): crosshatch
            if let Some(g) = cw_g {
                let f = self.p.get("cw_mhz") as f64 * 1e6;
                let m = self.p.idx("cw_mod");
                self.add_programme_carrier(f, g, if m == 2 { 75e3 } else { 0.0 }, m == 1, None, v0, n, er, ei, 1);
            }
            // (h) tuner overload: the strong unwanted signals' cross-modulation and the wanted
            // carrier's own compression, y = x·(1 − |x|²/A²) (1 % cross-modulation at the set
            // level re the wanted, Philips FI1216-type tuners; held below its turning point)
            if let Some(a) = xmod_a {
                let ia2 = 1.0 / (a * a);
                er.par_chunks_mut(PCH).zip(ei.par_chunks_mut(PCH)).for_each(|(r, i)| {
                    for (x, y) in r.iter_mut().zip(i.iter_mut()) {
                        let m2 = (*x * *x + *y * *y) * ia2;
                        let g = 1.0 - m2.min(1.0 / 3.0);
                        *x *= g;
                        *y *= g;
                    }
                });
            }
            // (d) impulse noise: clusters of single-sample impulses (`chan::Impulses`), each the
            // set multiple of the sync tip at the IF's output (amplitude / the IF's peak tap)
            if imp_rate > 0.0 && imp_amp > 0.0 {
                let mut ev = std::mem::take(&mut self.imp_ev);
                ev.clear();
                let amp = imp_amp / self.if_hmax.max(1e-3);
                self.imps.block(&mut self.rng, n, fs, imp_rate, self.p.idx("impulse_src") == 1, amp, &mut ev);
                for &(k, re, im) in &ev {
                    er[k] += re;
                    ei[k] += im;
                }
                self.imp_ev = ev;
            } else {
                self.imps.reset();
            }
            // 5. tuner: the tuning offset = a frequency shift of everything received, phase-
            //    continuous across frames (`chan::PhaseAcc`)
            if tune.abs() > 0.01 {
                let acc = self.tune_acc;
                er.par_chunks_mut(PCH).zip(ei.par_chunks_mut(PCH)).enumerate().for_each(|(c, (r, i))| chan::rotate_pc(&acc, c * PCH, tune, fs, r, i));
            }
            self.tune_acc.advance(n, tune, fs);
            // supply ripple on the local oscillator: the received signal's frequency swings at
            // the ripple rate (phase = deviation × the ripple's integral, from the stream time;
            // (v0.8.136, critic) evaluated every 64 samples, between them linearly: 11 sin / cos
            // a sample before)
            if ripple > 0.0 {
                let dev = ripple * RIPPLE_DEV_HZ;
                let ph_at = |k: u64| dev * ripple_int((v0 + k) as f64 / fs, f_rip);
                er.par_chunks_mut(PCH).zip(ei.par_chunks_mut(PCH)).enumerate().for_each(|(c, (r, i))| {
                    for (b, (rb, ib)) in r.chunks_mut(64).zip(i.chunks_mut(64)).enumerate() {
                        let k0 = (c * PCH + b * 64) as u64;
                        let (p0, p1) = (ph_at(k0), ph_at(k0 + 64));
                        let step = ((p1 - p0) / 64.0) as f32;
                        let base = p0.rem_euclid(1.0) as f32;
                        for (k, (x, y)) in rb.iter_mut().zip(ib.iter_mut()).enumerate() {
                            let (cs, sn) = sincos_poly(base + step * k as f32);
                            let (a, bb) = (*x, *y);
                            *x = a * cs - bb * sn;
                            *y = a * sn + bb * cs;
                        }
                    }
                });
            }
            self.ifc.as_ref().unwrap().run(&ifr, Some(&ifi), &mut self.z_r, &mut self.z_i);
            ifr.copy_within(n..n + li, 0);
            ifi.copy_within(n..n + li, 0);
            self.if_r = ifr;
            self.if_i = ifi;
            // (v0.8.136, critic) the IF strip's amplitude-to-phase conversion (`rx_dp`): the
            // carrier's phase turning with its level, the chroma (a single sideband) with it —
            // the receiver's differential phase (0 at blanking, the set degrees at white)
            if rx_dp != 0.0 {
                // (the level as the AGC holds it: the IF's gain at the carrier is 1)
                let (a_b, a_w) = (a_off, a_off + a_gain * s.v_white);
                let k = (rx_dp as f64 * PI / 180.0) as f32 / (a_w - a_b);
                let g = self.agc_gain();
                self.z_r.par_chunks_mut(PCH).zip(self.z_i.par_chunks_mut(PCH)).for_each(|(r, i)| {
                    for (x, y) in r.iter_mut().zip(i.iter_mut()) {
                        let m = (*x * *x + *y * *y).sqrt() * g;
                        let p = (k * (m - a_b)).clamp(-0.6, 0.6) * (0.5 / PI as f32);
                        let (cs, sn) = sincos_poly(p);
                        let (a, bb) = (*x, *y);
                        *x = a * cs - bb * sn;
                        *y = a * sn + bb * cs;
                    }
                });
            }
        } else {
            self.tune_acc.advance(n, tune, fs);
            self.imps.reset();
        }
        // (c) receiver/antenna noise: IF-shaped table, random offset per line.
        // ((v0.8.136, critic) the front end's: the antenna level, the noise figure, the RF AGC)
        let cnr = front_end_cnr(&self.p, &s);
        if cnr < 99.0 {
            let sigma = (10f64.powf(-cnr / 10.0) * fs / s.rf_video_bw).sqrt() as f32;
            // (v0.8.136, critic) the table's segments change in the sync tip, not in the
            // picture: they start at the IF sample that leaves as the middle of a sync pulse
            // (output column spl − d_vis held a faint vertical line in the snow before)
            let zs = (s.lead + (0.5 * s.hsync_w * fs) as usize + self.d_vis) % spl;
            let nl = (n - zs).div_ceil(spl) + 1;
            self.offsets.clear();
            for _ in 0..nl {
                self.offsets
                    .push((self.rng.next_u64() % NOISE_LEN as u64) as usize);
            }
            let (nr, ni) = (&self.noise_r, &self.noise_i);
            let add = |r: &mut [f32], i: &mut [f32], off: usize| {
                let a = r.len().min(NOISE_LEN - off);
                for k in 0..a {
                    r[k] += sigma * nr[off + k];
                    i[k] += sigma * ni[off + k];
                }
                for k in a..r.len() {
                    r[k] += sigma * nr[k - a];
                    i[k] += sigma * ni[k - a];
                }
            };
            let (zr0, zr1) = self.z_r.split_at_mut(zs);
            let (zi0, zi1) = self.z_i.split_at_mut(zs);
            add(zr0, zi0, self.offsets[0]);
            zr1.par_chunks_mut(spl).zip(zi1.par_chunks_mut(spl)).zip(self.offsets[1..].par_iter()).for_each(|((r, i), &off)| add(r, i, off));
        }

        // supply ripple on the IF gain: hum bars (the AGC takes some out, as
        // in a real set, when it is fast) ((v0.8.136) a value every 64 samples, linear between)
        if ripple > 0.0 {
            let depth = ripple * RIPPLE_GAIN;
            let g_at = |k: u64| (1.0 + depth * ripple_wave((v0 + k) as f64 / fs, f_rip)) as f32;
            self.z_r.par_chunks_mut(PCH).zip(self.z_i.par_chunks_mut(PCH)).enumerate().for_each(|(c, (r, i))| {
                for (b, (rb, ib)) in r.chunks_mut(64).zip(i.chunks_mut(64)).enumerate() {
                    let k0 = (c * PCH + b * 64) as u64;
                    let (g0, g1) = (g_at(k0), g_at(k0 + 64));
                    let st = (g1 - g0) / 64.0;
                    for (k, (x, y)) in rb.iter_mut().zip(ib.iter_mut()).enumerate() {
                        let g = g0 + st * k as f32;
                        *x *= g;
                        *y *= g;
                    }
                }
            });
        }

        // ------------------------------------------------------------------
        // 7. Vision detector.
        // ------------------------------------------------------------------
        // (v0.8.136, critic) Three detectors (`detector`): the diode's envelope; a PLL's
        // synchronous detection (TDA9800-class: `pll_run`, ωn 18 kHz); the quasi-synchronous
        // detector, its reference the limited IF through one tuned circuit, limited (TDA2540-class).
        // Quasi-split sound (`sound_if`; AM sound always): the IF mixed with the vision carrier
        // regenerated by a narrow loop of its own (ωn 2 kHz, `QSS_FN`: a QSS mixer takes its carrier
        // from the flat sound SAW, without the Nyquist slope's quadrature — the line-rate whine —
        // which the narrow loop leaves out; it follows the tuner's ripple and drift) into qs_r +
        // j·det_q. The AFT's discriminator reads the carrier's frequency, re the reference coil's
        // (`ref_coil_khz`): a locked PLL's VCO (the TDA9817's AFC from its loop filter), a
        // hunting one's frequency aid, the tank's; a plain set's from the IF's 4-sample sums.
        let det_kind = self.p.idx("detector");
        let qss = !s.sound_fm || self.p.idx("sound_if") == 1;
        let aft_on = self.p.on("aft");
        let ref_hz = self.p.get("ref_coil_khz") as f64 * 1e3;
        let mut est: Option<f64> = None;
        if det_kind == 0 {
            // Diode envelope detector: |z|.
            self.det
                .par_chunks_mut(PCH)
                .zip(self.z_r.par_chunks(PCH))
                .zip(self.z_i.par_chunks(PCH))
                .for_each(|((d, r), i)| {
                    for k in 0..d.len() {
                        d[k] = (r[k] * r[k] + i[k] * i[k]).sqrt();
                    }
                });
        }
        if det_kind == 2 {
            // The reference tank: Q 65 at the vision IF (half-width f_IF / 2Q: ±0.35 MHz at 45.75
            // MHz), the coil's detuning its rotation; each chunk run in from rest over the time
            // its state takes to fall to e^-20 (the first from last frame's state).
            let hw = vision_if_hz(&s) / (2.0 * TANK_Q);
            let pk = (-2.0 * PI * hw / fs).exp();
            let (rs, rc) = (2.0 * PI * ref_hz / fs).sin_cos();
            let a = ((pk * rc) as f32, (pk * rs) as f32);
            let g = (1.0 - pk) as f32;
            let warm = (20.0 / (2.0 * PI * hw / fs)).ceil() as usize;
            let y0 = self.tank_y;
            let (zr, zi) = (&self.z_r[..], &self.z_i[..]);
            let ends: Vec<((f32, f32), (f64, f64))> = self
                .det
                .par_chunks_mut(PCH)
                .enumerate()
                .map(|(c, d)| tank_chunk(c * PCH, d.len(), zr, zi, a, g, warm, (c == 0).then_some(y0), Some(d), None))
                .collect();
            let y1 = ends.last().map(|e| e.0).unwrap_or(y0);
            self.tank_y = if y1.0.is_finite() && y1.1.is_finite() { y1 } else { (0.0, 0.0) };
            let (sr, si) = ends.iter().fold((0.0f64, 0.0f64), |acc, e| (acc.0 + e.1 .0, acc.1 + e.1 .1));
            if sr != 0.0 || si != 0.0 {
                est = Some(si.atan2(sr) / (2.0 * PI) * fs);
            }
        }
        let fb = fs / PLL_B as f64;
        let half = 0.5 * (PLL_B - 1) as f32 / PLL_B as f32;
        if det_kind == 1 {
            let mut pll = self.pll;
            let w0 = self.pll_run(&mut pll, PLL_FN);
            self.pll = pll;
            if aft_on {
                est = Some(if !pll.hunt {
                    pll.omega as f64 * fb
                } else {
                    let (sr, si) = self.pb_ar.iter().zip(&self.pb_ai).fold((0.0f64, 0.0f64), |a, (&r, &i)| (a.0 + r as f64, a.1 + i as f64));
                    (2.0 * si.atan2(sr) / (2.0 * PI) + w0 as f64) * fb
                });
            }
            let refs = (&self.pb_th[..], &self.pb_om[..], half);
            let (zr, zi) = (&self.z_r[..], &self.z_i[..]);
            self.det.par_chunks_mut(PCH).enumerate().for_each(|(c, d)| sync_derotate::<false>(c * PCH, d, &mut [], zr, zi, refs));
        }
        if qss {
            // the QSS mixer's own carrier (its loop's per-block reference into the same buffers)
            let mut pq = self.pll_q;
            self.pll_run(&mut pq, QSS_FN);
            self.pll_q = pq;
            self.qs_r.resize(n, 0.0);
            self.det_q.resize(n, 0.0);
            let refs = (&self.pb_th[..], &self.pb_om[..], half);
            let (zr, zi) = (&self.z_r[..], &self.z_i[..]);
            self.qs_r
                .par_chunks_mut(PCH)
                .zip(self.det_q.par_chunks_mut(PCH))
                .enumerate()
                .for_each(|(c, (d, q))| sync_derotate::<true>(c * PCH, d, q, zr, zi, refs));
        }
        if est.is_none() && aft_on {
            est = Some(carrier_lag4(&self.z_r, &self.z_i, fs));
        }
        // the AFT: its discriminator's reading re the reference coil; its loop takes 95 % of the
        // offset out (loop gain 20) with a 0.3 s time constant, within its ±1.2 MHz pull-in
        // (US4439787: "about 1.2 MHz"); this frame's reading tunes the next
        if let Some(e) = est.filter(|e| e.is_finite()) {
            self.aft_est = e - ref_hz;
            if aft_on && self.aft_est.abs() < 1.2e6 {
                let tgt = 20.0 / 21.0 * (self.aft_est + self.aft_hz);
                let al = 1.0 - (-(n as f64 / fs) / 0.3).exp();
                self.aft_hz += al * (tgt - self.aft_hz);
            }
        }

        // ------------------------------------------------------------------
        // 9. Sound (`sound_rx`) and 10. the detector's curve, the sound trap, the noise
        //    inverter, the AGC, back to volts: both only read the detector output, so they run
        //    concurrently (the trap writes into `vid`).
        // ------------------------------------------------------------------
        let det = std::mem::take(&mut self.det);
        let mut vid = std::mem::take(&mut self.vid);
        vid.resize(n, 0.0);
        let mut trap_hist = std::mem::take(&mut self.trap_hist);
        let mut warm = std::mem::take(&mut self.warm);
        let mut gains = std::mem::take(&mut self.gains);
        let mut means = std::mem::take(&mut self.agc_means);
        let mut porch = std::mem::take(&mut self.porch);
        let mut inv_m = std::mem::take(&mut self.inv_m);
        let keyed_lines = std::mem::take(&mut self.keyed_lines);
        let mut agc_level = self.agc_level;
        let mut keyed_g = self.keyed_g;
        let mut inv_count = 0u32;
        let (trap_on, proto, proto2) = (self.p.on("sound_trap"), self.trap, self.trap2);
        let keyed = self.p.idx("agc_mode") == 1;
        let att = (self.p.get("agc_attack_ms") as f64 * 1e-3).max(1e-7);
        // (v0.8.136, critic) the release slews the gain linearly in dB (constant currents on a
        // dB-linear gain control, TDA9800: 50 dB in 50 ms): the knob is the time for 50 dB; the
        // keyed AGC its own time constant (it took √(attack · release) before)
        let rel = (self.p.get("agc_rel50_ms") as f64 * 1e-3).max(1e-5) / (2.5 * std::f64::consts::LN_10);
        let tau_k = (self.p.get("agc_keyed_ms") as f64 * 1e-3).max(1e-5);
        let g_prev = self.agc_gain();
        // the detector's differential gain (`rx_dg`): its incremental gain falling toward white,
        // y = x + c·(x − x_b)² about blanking in the AGC's units (c = −DG / 2(x_w − x_b)); on
        // the way into the trap, so the chroma and the sound carrier still meet in it (the
        // 0.92 MHz beat a real detector makes, TDA9800: 56–62 dB down)
        let (x_b, x_w) = (a_off, a_off + a_gain * s.v_white);
        let dg_c = -(self.p.get("rx_dg") * 0.01) / (2.0 * (x_w - x_b));
        // the noise inverter (`noise_inv`): negative modulation, the detected carrier past 143 %
        // of the sync tip's → blanking (TDA2540: threshold 1.8 V, insertion 3.8 V against the
        // sync tip's 3.07 V and zero carrier's 6.0 V); positive, past 110 % of peak white → mid
        // grey (TDA2541's white-spot inverter); kept out of the AGC with it. A comparator on the
        // detector's video, its insertion held a sample (70 ns) either side of the crossing: the
        // impulse's flanks go with it
        let inv = self.p.on("noise_inv").then(|| if s.positive_mod { (1.10 * x_w, 0.5 * (x_w + x_b)) } else { (1.43, x_b) });
        let d_vis = self.d_vis;
        let inv_g = 1.0 / a_gain;
        let sref = &s;
        let snd_on = self.snd_wanted;
        if snd_on && self.snd_skipped {
            // taken again after a pause: the sound receiver restarts at this block (its time
            // base at the block's start: within one 32-sample step, 2 µs)
            self.snd_skipped = false;
            self.dec1.reset();
            self.dec2.reset();
            self.dem.clear();
            self.dem_count = v0.div_ceil(CD as u64);
            self.hp_x = 0.0;
            self.hp_y = 0.0;
            self.disc_prev = (0.0, 0.0);
            self.am_avg = 0.0;
            if self.mrx.is_some() {
                self.mrx = Some(Box::new(McRx::new(&s, &self.plan)));
            }
        }
        if !snd_on {
            self.snd_skipped = true;
        }
        rayon::join(
            || {
                if snd_on {
                    self.sound_rx(sref, &det, qss, b, v0, la)
                }
            },
            || {
                let w = TRAP_WARM;
                if trap_on {
                    let nch = n.div_ceil(PCH);
                    warm.clear();
                    for c in 0..nch {
                        let st = c * PCH;
                        for j in 0..w {
                            let idx = st as isize - w as isize + j as isize;
                            warm.push(if idx >= 0 { det[idx as usize] } else { trap_hist[(w as isize + idx) as usize] });
                        }
                    }
                }
                trap_hist.copy_from_slice(&det[n - w..]);
                let tr = trap_on.then_some((&warm[..], proto, proto2));
                if dg_c != 0.0 {
                    let curve = |v: f32| {
                        let x = (v * g_prev).clamp(0.0, 2.0);
                        v + dg_c * (x - x_b) * (x - x_b) / g_prev
                    };
                    trap_pass(curve, &det, &mut vid, tr);
                } else {
                    trap_pass(|v| v, &det, &mut vid, tr);
                }

                // the noise inverter (in the detector's units: its levels / the AGC's gain): the
                // comparator's verdict a sample (1 = past the threshold, its neighbours held
                // with it), then the insertion
                if let Some((thr, ins)) = inv {
                    let (thr, ins) = (thr / g_prev, ins / g_prev);
                    inv_m.resize(n, 0.0);
                    {
                        let v: &[f32] = &vid;
                        inv_m.par_chunks_mut(PCH).enumerate().for_each(|(c, m)| {
                            let o = c * PCH;
                            for (k, mk) in m.iter_mut().enumerate() {
                                let (a, e) = ((o + k).saturating_sub(1), (o + k + 2).min(n));
                                *mk = if v[a..e].iter().any(|&x| x > thr) { 1.0 } else { 0.0 };
                            }
                        });
                    }
                    inv_count = vid
                        .par_chunks_mut(PCH)
                        .zip(inv_m.par_chunks(PCH))
                        .map(|(v, m)| {
                            let (mut c, mut was) = (0u32, false);
                            for (x, &mm) in v.iter_mut().zip(m) {
                                let hit = mm > 0.5;
                                if hit {
                                    *x = ins;
                                    c += u32::from(!was);
                                }
                                was = hit;
                            }
                            c
                        })
                        .sum();
                }

                if keyed {
                    // Gated AGC: average of the detector output in a key window each line (sync
                    // tip for negative, back porch = blanking for positive modulation);
                    // vertical-interval lines are not keyed.
                    let (w0, w1, target) = if s.positive_mod {
                        (s.hsync_w + 0.6e-6, s.active_start - 0.6e-6, a_off)
                    } else {
                        (0.8e-6, 2.0e-6, 1.0)
                    };
                    let base = s.lead + d_vis;
                    let (k0, k1) = (base + (w0 * fs) as usize, base + (w1 * fs) as usize);
                    // Positive modulation keys on the back porch, so each keyed line is also
                    // checked on the waveform (as the set's keying pulse follows the received
                    // sync): the sync tip at its start must sit well below the porch. The line
                    // table alone assumes the frame grid; after an upstream whole-line delay its
                    // keyed lines land on broad pulses (porch window at sync level → pumping).
                    let (q0, q1) = (base + (0.5e-6 * fs) as usize, base + (2.0e-6 * fs) as usize);
                    // The gated detector integrates symmetrically (a peak-style fast attack would
                    // ride up on noise): its own time constant (`agc_keyed_ms`).
                    let tl = spl as f64 / fs;
                    let kk = (1.0 - (-tl / tau_k).exp()) as f32;
                    let mut lvl = agc_level;
                    gains.clear();
                    for l in 0..n / spl {
                        if keyed_lines[l] {
                            let seg = &vid[l * spl + k0..l * spl + k1];
                            let m = seg.iter().sum::<f32>() / seg.len() as f32;
                            let ok = !s.positive_mod || {
                                let tip = &vid[l * spl + q0..l * spl + q1];
                                let t = tip.iter().sum::<f32>() / tip.len() as f32;
                                t < 0.5 * m
                            };
                            if ok {
                                lvl += kk * (m - lvl);
                                lvl = lvl.max(1e-3);
                            }
                        }
                        gains.push(target / lvl);
                    }
                    agc_level = lvl;
                    // (v0.8.136, critic) each line's gain from the end of its key window to the
                    // same point on the next line (the gain's step sat 70 % across the picture)
                    let g = &gains;
                    let gc = keyed_g;
                    let k1 = k1.min(spl);
                    vid.par_chunks_mut(spl).enumerate().for_each(|(l, x)| {
                        let ga = if l == 0 { gc } else { g[l - 1] };
                        let gb = g[l.min(g.len() - 1)];
                        for (j, v) in x.iter_mut().enumerate() {
                            let gl = if j < k1 { ga } else { gb };
                            *v = (gl * *v - a_off) * inv_g;
                        }
                    });
                    keyed_g = gains.last().copied().unwrap_or(gc);
                } else {
                    // Peak detector (diode + RC): fast charge, slow discharge. For negative
                    // modulation it holds the sync-tip level; for positive modulation the
                    // peak-white level (a release 20 times slower, white not on every line —
                    // (v0.8.136, critic) at the normal rate while the back porch reads more than
                    // 1 dB under black: the TDA9817's black-level detector's "fast mode").
                    let ka = (1.0 - (-(AGC_B as f64) / (fs * att)).exp()) as f32;
                    let kr = (-(AGC_B as f64) / (fs * rel)).exp() as f32;
                    let kr_slow = if s.positive_mod { (-(AGC_B as f64) / (fs * rel * 20.0)).exp() as f32 } else { kr };
                    porch.clear();
                    if s.positive_mod {
                        // each line's back porch (the keyed AGC's window, a sync tip before it)
                        let base = s.lead + d_vis;
                        let (k0, k1) = (base + ((s.hsync_w + 0.6e-6) * fs) as usize, base + ((s.active_start - 0.6e-6) * fs) as usize);
                        let (q0, q1) = (base + (0.5e-6 * fs) as usize, base + (2.0e-6 * fs) as usize);
                        for l in 0..n / spl {
                            let seg = &vid[l * spl + k0..l * spl + k1];
                            let m = seg.iter().sum::<f32>() / seg.len() as f32;
                            let tip = &vid[l * spl + q0..l * spl + q1];
                            let t = tip.iter().sum::<f32>() / tip.len() as f32;
                            porch.push(if keyed_lines[l] && t < 0.5 * m { m } else { f32::NAN });
                        }
                    }
                    let black = 10f32.powf(-1.0 / 20.0) * a_off;
                    let mut lvl = agc_level;
                    gains.clear();
                    // Detector input = mean over AGC_B samples (≈1 MHz video low-pass in front of
                    // the peak rectifier, so RF noise only mildly biases it; µs-long impulse
                    // bursts still charge it → pumping, unless the noise inverter took them).
                    // The means are independent: computed in parallel first.
                    let inv_b = 1.0 / AGC_B as f32;
                    means.resize(n.div_ceil(AGC_B), 0.0);
                    means.par_chunks_mut(PCH / AGC_B).zip(vid.par_chunks(PCH)).for_each(|(mo, x)| {
                        for (m, blk) in mo.iter_mut().zip(x.chunks(AGC_B)) {
                            *m = blk.iter().sum::<f32>() * inv_b;
                        }
                    });
                    let (mut l_cur, mut krr) = (usize::MAX, kr_slow);
                    for (j, &m) in means.iter().enumerate() {
                        if s.positive_mod {
                            let l = j * AGC_B / spl;
                            if l != l_cur {
                                l_cur = l;
                                let p = porch.get(l).copied().unwrap_or(f32::NAN);
                                krr = if p.is_finite() && p / lvl < black { kr } else { kr_slow };
                            }
                        }
                        lvl *= krr;
                        if m > lvl {
                            lvl += ka * (m - lvl);
                        }
                        lvl = lvl.max(1e-3);
                        gains.push(1.0 / lvl);
                    }
                    agc_level = lvl;
                    let g = &gains;
                    vid.par_chunks_mut(PCH).enumerate().for_each(|(c, x)| {
                        let gb = &g[c * PCH / AGC_B..];
                        for (j, blk) in x.chunks_mut(AGC_B).enumerate() {
                            let gl = gb[j];
                            for v in blk.iter_mut() {
                                *v = (gl * *v - a_off) * inv_g;
                            }
                        }
                    });
                }
            },
        );
        self.det = det;
        self.trap_hist = trap_hist;
        self.warm = warm;
        self.gains = gains;
        self.agc_means = means;
        self.porch = porch;
        self.inv_m = inv_m;
        self.keyed_lines = keyed_lines;
        self.agc_level = if agc_level.is_finite() { agc_level } else { 1.0 };
        self.keyed_g = if keyed_g.is_finite() { keyed_g } else { 1.0 };
        self.inv_count = inv_count;

        // supply ripple on the video stage's gain: hum bars (a gain, about blanking: the
        // decoder's per-line clamp cannot take it out, as it would an added offset that is
        // nearly constant along a line) ((v0.8.136, critic) a value every 64 samples, linear
        // between: three sines a sample before)
        if ripple > 0.0 {
            let hv = ripple * RIPPLE_VID as f64;
            let g_at = |k: u64| (1.0 + hv * ripple_wave((v0 + k) as f64 / fs, f_rip)) as f32;
            vid.par_chunks_mut(PCH).enumerate().for_each(|(c, x)| {
                for (bi, xb) in x.chunks_mut(64).enumerate() {
                    let k0 = (c * PCH + bi * 64) as u64;
                    let (g0, g1) = (g_at(k0), g_at(k0 + 64));
                    let st = (g1 - g0) / 64.0;
                    for (k, v) in xb.iter_mut().enumerate() {
                        *v *= g0 + st * k as f32;
                    }
                }
            });
        }

        // 11. Video amplifier: low-frequency loss (streaking), see `VideoAmp`.
        let loss = self.p.get("va_loss");
        if loss > 0.0 {
            let drift = self.p.get("va_drift") as f64;
            let va = &mut self.vamp;
            // the parts' wander: a slow random walk per frame (≈ tens of s)
            let (g1, g2) = (va.rng.gauss() as f64, va.rng.gauss() as f64);
            va.walk.0 = (va.walk.0 * 0.995 + 0.05 * g1).clamp(-1.0, 1.0);
            va.walk.1 = (va.walk.1 * 0.995 + 0.05 * g2).clamp(-1.0, 1.0);
            let tau = self.p.get("va_tau_us") as f64 * 1e-6 * (1.0 + 0.3 * drift * va.walk.0);
            let k = (loss as f64 * (1.0 + 0.3 * drift * va.walk.1)).clamp(0.0, 1.0) as f32;
            let a = (1.0 - (-1.0 / (tau * fs)).exp()) as f32;
            // Only the picture part of each line: the set's sync separator takes its signal
            // before this stage (sync is untouched), and the stage's DC restorer brings it back
            // to blanking every line. vid[i] is output sample i + e: its first spl − e samples
            // finish output line 0 (from column e, the state carried in), then whole output
            // lines — each independent, its blanking resets the stage — in parallel
            // ((v0.8.136, critic) one loop with a modulo a sample before), the last e begin the
            // next frame's line 0 (the state carried out).
            let e = self.out_hist.len();
            let act0 = (s.active_start * fs) as usize;
            let run = |x: &mut [f32], col0: usize, mut lp: f32| -> f32 {
                for (j, v) in x.iter_mut().enumerate() {
                    if col0 + j < act0 {
                        lp = 0.0; // (blanking is 0 V)
                        continue;
                    }
                    lp += a * (*v - lp);
                    *v -= k * lp;
                }
                lp
            };
            let head = (spl - e).min(n);
            let (hd, rest) = vid.split_at_mut(head);
            let lp0 = run(hd, e, va.lp);
            let full = rest.len() / spl * spl;
            let (mid, tail) = rest.split_at_mut(full);
            mid.par_chunks_mut(spl).for_each(|x| {
                run(x, 0, 0.0);
            });
            va.lp = if tail.is_empty() { lp0 } else { run(tail, 0, 0.0) };
        } else {
            self.vamp.lp = 0.0;
        }

        // Pad the vision delay to exactly one line.
        let e = self.out_hist.len();
        b.video[..e].copy_from_slice(&self.out_hist);
        b.video[e..].copy_from_slice(&vid[..n - e]);
        self.out_hist.copy_from_slice(&vid[n - e..]);
        self.vid = vid;

        // supply ripple in the sound output stage: hum (the ripple's own
        // sawtooth: buzz rather than a pure tone)
        if ripple > 0.0 {
            let h = ripple as f32 * RIPPLE_HUM;
            let a0 = self.aud_count;
            for (j, v) in b.audio.iter_mut().enumerate() {
                *v += h * ripple_wave((a0 + j as u64) as f64 / AUDIO_RATE, f_rip) as f32;
            }
            for (j, v) in b.audio_r.iter_mut().enumerate() {
                *v += h * ripple_wave((a0 + j as u64) as f64 / AUDIO_RATE, f_rip) as f32;
            }
        }

        self.vid_count += n as u64;
        self.aud_count += la as u64;

        // (v0.8.136) the live values for the face and the inspector's Module tab (`live`)
        let mut lv = vec![f32::NAN; live::LEN];
        lv[live::AGC_DB] = 20.0 * self.agc_gain().log10();
        lv[live::DET] = match det_kind {
            0 => 0.0,
            1 if self.pll.hunt => 2.0,
            1 => 1.0,
            _ => 3.0,
        };
        lv[live::VCO_KHZ] = (self.pll.omega as f64 * fs / PLL_B as f64 * 1e-3) as f32;
        lv[live::LOCK] = self.pll.lock;
        lv[live::AFT_KHZ] = (self.aft_hz * 1e-3) as f32;
        lv[live::EST_KHZ] = (self.aft_est * 1e-3) as f32;
        lv[live::TUNE_KHZ] = (tune * 1e-3) as f32;
        lv[live::DRIFT_KHZ] = (lo_drift * 1e-3) as f32;
        lv[live::CNR] = front_end_cnr(&self.p, &s) as f32;
        lv[live::FADE_DB] = if fade_db > 0.0 { 20.0 * self.fade_g.last().copied().unwrap_or(1.0).max(1e-6).log10() } else { 0.0 };
        lv[live::INV] = if self.p.on("noise_inv") { self.inv_count as f32 } else { f32::NAN };
        lv[live::SND_SYS] = match self.snd_sys {
            SndSys::Mono => 0.0,
            SndSys::Btsc => 1.0,
            SndSys::A2 => 2.0,
            SndSys::Nicam => 3.0,
            SndSys::Eiaj => 4.0,
        };
        lv[live::SND_ON] = if self.snd_wanted { 1.0 } else { 0.0 };
        if let Some(m) = self.mrx.as_ref().filter(|_| self.snd_wanted) {
            lv[live::SND_MODE] = match self.snd_sys {
                SndSys::Btsc => f32::from(u8::from(m.btsc.stereo)),
                SndSys::A2 if m.ident.dual => 2.0,
                SndSys::A2 => f32::from(u8::from(m.ident.stereo)),
                SndSys::Eiaj => m.eiaj.mode as f32,
                SndSys::Nicam if !m.nic_ok => 0.0,
                SndSys::Nicam if m.nic.dual => 2.0,
                _ => 1.0,
            };
            if self.snd_sys == SndSys::Nicam {
                lv[live::NIC_LOCK] = f32::from(u8::from(m.nic.locked()));
                lv[live::NIC_ERR] = m.nic.err_rate;
            }
        } else if self.snd_wanted {
            lv[live::SND_MODE] = 0.0;
        }
        self.live = Some(lv);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn std_m() -> Standard {
        Standard::new(System::NtscM)
    }

    /// A frame: H sync on every line, grey picture with a white window in
    /// the middle third of each line.
    fn window_frame(s: &Standard) -> Vec<f32> {
        let mut v = vec![0.0f32; s.samples_per_frame()];
        let sw = (s.hsync_w * s.fs) as usize;
        let (a, e) = ((s.active_start * s.fs) as usize, (s.active_end * s.fs) as usize);
        let third = (e - a) / 3;
        for line in v.chunks_exact_mut(s.spl) {
            line[s.lead..s.lead + sw].fill(s.v_sync);
            line[s.lead + a..s.lead + e].fill(0.3 * s.v_white);
            line[s.lead + a + third..s.lead + a + 2 * third].fill(0.9 * s.v_white);
        }
        v
    }

    /// Frames through an RF link set by `set`: the last frame's video and
    /// the sound.
    fn run(set: &[(&str, f32)], frames: usize) -> (Vec<f32>, Vec<f32>) {
        let s = std_m();
        let mut rf = RfLink::new(&s);
        for (k, v) in set {
            rf.params_mut().set(k, *v);
        }
        let n = s.samples_per_frame() as u64;
        let na = (AUDIO_RATE / s.frame_rate).round() as usize;
        let (mut vid, mut aud) = (Vec::new(), Vec::new());
        for f in 0..frames {
            let ctx = Ctx { std: &s, frame: f as u64, abs_start: f as u64 * n };
            let mut b = Block { video: window_frame(&s), audio: vec![0.0; na], audio_r: vec![0.0; na], ..Block::new() };
            rf.process(&ctx, &mut b);
            vid = b.video;
            aud.extend_from_slice(&b.audio);
        }
        (vid, aud)
    }

    /// The coils' correction: exactly 1 aligned; a detuned coil raises the
    /// gain where it moved to and lowers it where it was.
    #[test]
    fn if_coils_aligned_is_identity() {
        let s = std_m();
        for f in [-1e6, 0.0, 1.5e6, 3.58e6, 4.5e6] {
            assert_eq!(if_align(&s, f, &[0.0; 4]), (1.0, 0.0));
        }
        // ((v0.8.136) the stagger-tuned quad's widths: an outer coil, 0.37 of the sound
        // offset wide, 1.5 MHz off: +6.3 dB where it went, -6.3 dB where it was)
        let c = IF_COILS[0].0 * s.sound_offset;
        let d = [1.5e6, 0.0, 0.0, 0.0];
        let mag = |f: f64| {
            let (r, i) = if_align(&s, f, &d);
            (r * r + i * i).sqrt()
        };
        assert!(mag(c + 1.5e6) > 1.9 && mag(c) < 0.55, "{} {}", mag(c + 1.5e6), mag(c));
    }

    /// Video amplifier low-frequency loss: the white window sags along
    /// the line, the blanking and sync of every line stay exactly as they
    /// were (the sync separator is fed before the stage).
    #[test]
    fn video_amp_streaks_picture_not_sync() {
        let s = std_m();
        let (base, _) = run(&[], 3);
        let (lossy, _) = run(&[("va_loss", 0.6), ("va_tau_us", 40.0)], 3);
        let act0 = (s.active_start * s.fs) as usize;
        let (a, e) = ((s.active_start * s.fs) as usize, (s.active_end * s.fs) as usize);
        let third = (e - a) / 3;
        for l in [100usize, 200] {
            let o = l * s.spl;
            // (the output is the input one line later: line l of the frame)
            assert_eq!(&base[o..o + act0], &lossy[o..o + act0], "line {l}: blanking / sync changed");
            let w0 = o + s.lead + a + third + 20;
            let w1 = o + s.lead + a + 2 * third - 20;
            let sag_base = base[w0] - base[w1];
            let sag = lossy[w0] - lossy[w1];
            assert!(sag > 0.05 && sag_base.abs() < 0.02, "line {l}: sag {sag}, base {sag_base}");
        }
    }

    /// Supply ripple: a hum at 2× mains in the sound; off, none.
    #[test]
    fn ripple_hums() {
        let tone = |a: &[f32], f: f64| -> f64 {
            let (mut c, mut q) = (0.0, 0.0);
            for (i, &v) in a.iter().enumerate() {
                let w = 2.0 * PI * f * i as f64 / AUDIO_RATE;
                c += v as f64 * w.cos();
                q += v as f64 * w.sin();
            }
            2.0 * (c * c + q * q).sqrt() / a.len() as f64
        };
        let (_, quiet) = run(&[], 6);
        let (_, hum) = run(&[("ps_ripple", 1.0)], 6);
        let (h, q) = (tone(&hum[4000..], 120.0), tone(&quiet[4000..], 120.0));
        assert!(h > 0.02 && q < 0.002, "120 Hz: {h} with ripple, {q} without");
    }
}

// ---------------------------------------------------------------------------
// (v0.8.136) For the module's face (`rflink_face` in the app)
// ---------------------------------------------------------------------------

/// The sound system the link carries with these settings on this standard (`RfLink::want_sound`:
/// Auto takes the standard's own; BTSC and A2 need an FM main carrier, so with SECAM-L's AM sound
/// they fall back to mono).
pub fn sound_in_effect(p: &ParamSet, sys: System) -> SndSys {
    let want = match p.idx("sound_system") {
        0 => auto_sound(sys),
        1 => SndSys::Mono,
        2 => SndSys::Btsc,
        3 => SndSys::A2,
        4 => SndSys::Nicam,
        _ => SndSys::Eiaj,
    };
    sound_fits(want, &Standard::new(sys))
}

/// The transmitted vision bandwidth: with NICAM at 5.85 MHz in a 6 MHz video system (L, D/K) the
/// transmitter restricts it so the video sidebands stay below the NICAM spectrum (otherwise bit
/// errors).
fn vision_bw_for(s: &Standard, plan: &McPlan) -> f64 {
    match plan.sys {
        // (v0.8.136, critic) BS.707-5 / BT.470 note 8: with NICAM on the 6 MHz-video systems
        // (D/K, L) the main sideband is cut to about 5.1 MHz
        SndSys::Nicam => {
            let edge = plan.fnic - 0.5 * (1.0 + plan.alpha) * nicam::SYMBOL_RATE;
            let cap = if s.rf_video_bw > 5.6e6 { 5.1e6 } else { f64::MAX };
            s.rf_video_bw.min(edge - 0.3e6).min(cap)
        }
        // (and the video kept below an A2 carrier 2 under the main carrier: D/K1)
        SndSys::A2 if plan.f2 - 0.35e6 < s.rf_video_bw => plan.f2 - 0.35e6,
        _ => s.rf_video_bw,
    }
}

/// (v0.8.136) What the transmitter sends with these settings on this standard, for the
/// inspector's Module tab: the carrier at sync, blanking and reference white (% of its peak),
/// the vision bandwidth (Hz), the sound system on air, its main carrier (Hz from the vision
/// carrier, dB re the vision peak, FM's peak deviation or 0 for AM) and A2's carrier 2 / the
/// NICAM carrier (Hz, dB).
pub struct TxFigures {
    pub sync_pct: f64,
    pub blank_pct: f64,
    pub white_pct: f64,
    pub vision_bw: f64,
    pub snd: SndSys,
    pub snd_hz: f64,
    pub snd_db: f64,
    pub snd_dev: f64,
    pub sub: Option<(f64, f64)>,
}

pub fn tx_figures(p: &ParamSet, sys: System) -> TxFigures {
    let s = Standard::new(sys);
    let snd = sound_in_effect(p, sys);
    let plan = McPlan::new(&s, snd);
    let (a_sync, a_white) = vision_levels(&s);
    let a_gain = (a_white - a_sync) / (s.v_white - s.v_sync);
    let a_off = a_sync - a_gain * s.v_sync;
    let sub_db = nominal_sub_db(&s, snd) + p.get("sub_rel_db") as f64;
    TxFigures {
        sync_pct: 100.0 * a_sync as f64,
        blank_pct: 100.0 * a_off as f64,
        white_pct: 100.0 * a_white as f64,
        vision_bw: vision_bw_for(&s, &plan),
        snd,
        snd_hz: s.sound_offset,
        snd_db: nominal_sound_db(&s) + p.get("snd_rel_db") as f64,
        snd_dev: if s.sound_fm { s.sound_dev } else { 0.0 },
        sub: match snd {
            SndSys::A2 => Some((plan.f2, sub_db)),
            SndSys::Nicam => Some((plan.fnic, sub_db)),
            _ => None,
        },
    }
}

/// A sound system's short name.
pub fn sound_name(s: SndSys) -> &'static str {
    match s {
        SndSys::Mono => "mono",
        SndSys::Btsc => "BTSC",
        SndSys::A2 => "A2",
        SndSys::Nicam => "NICAM",
        SndSys::Eiaj => "EIAJ",
    }
}

/// (v0.8.136) The live values the link reports after each block (`Stage::readout`), for the
/// face and the inspector's Module tab (NaN: not this setting's).
pub mod live {
    /// The AGC's gain re the nominal signal's (dB; + = the signal under it).
    pub const AGC_DB: usize = 0;
    /// The vision detector: 0 envelope, 1 PLL locked, 2 PLL hunting, 3 quasi-synchronous; the
    /// PLL's VCO (kHz re the IF's vision carrier) and its lock indicator (≈ 1 locked).
    pub const DET: usize = 1;
    pub const VCO_KHZ: usize = 2;
    pub const LOCK: usize = 3;
    /// The tuning: the AFT's correction, its discriminator's last reading (re the reference
    /// coil), the carrier's place in the IF (fine tuning + drift − AFT), the oscillator's
    /// warm-up drift now (kHz).
    pub const AFT_KHZ: usize = 4;
    pub const EST_KHZ: usize = 5;
    pub const TUNE_KHZ: usize = 6;
    pub const DRIFT_KHZ: usize = 7;
    /// The front end's C/N (dB) and the fading's gain now (dB).
    pub const CNR: usize = 8;
    pub const FADE_DB: usize = 9;
    /// The impulses the noise inverter caught this block.
    pub const INV: usize = 10;
    /// The sound system on air (0 mono, 1 BTSC, 2 A2, 3 NICAM, 4 EIAJ); whether anything
    /// takes the sound (else the receiver's is skipped); what the decoder makes of it (0 mono —
    /// NICAM: the FM / AM carrier's —, 1 stereo, 2 dual); NICAM's lock and its error rate.
    pub const SND_SYS: usize = 11;
    pub const SND_ON: usize = 12;
    pub const SND_MODE: usize = 13;
    pub const NIC_LOCK: usize = 14;
    pub const NIC_ERR: usize = 15;
    pub const LEN: usize = NIC_ERR + 1;
}
