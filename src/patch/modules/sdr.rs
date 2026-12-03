//! SDR: a simulated radio band (complex baseband, ~29–71 MHz wide) with
//! up to 8 video and 8 audio transmitters and 3 receivers, shown as an SDR
//! program shows it: spectrum and waterfall of the whole band (face of the
//! module), receivers' passbands dragged across it.
//!
//! ## Band
//! One complex signal at 2, 3 or 4× the standard's video sample rate
//! ("Band width"; ×4: NTSC 57.27 MHz, PAL / SECAM 70.94 MHz of spectrum),
//! the sum of every transmitter at
//! its own frequency: they really overlap and interfere (co-channel beats,
//! adjacent channels, splatter through the front end). Band artefacts: a
//! thermal noise floor, impulse noise (ignition / lightning: broadband
//! clicks), spurs ("birdies"), the tuner's DC spike (LO leakage), I/Q
//! imbalance (mirror images of every signal), multipath (an echo of the
//! whole band), fading (slow, per transmitter), and the ADC: RF gain,
//! clipping at full scale (overload → intermodulation across the band) and
//! quantisation (bits). Levels are dBFS (full scale = an amplitude 1 carrier).
//!
//! The tuner: a frequency error (ppm of the LO frequency, the
//! band centre) plus a warm-up drift moves every station in the band (not
//! the SDR's own spurs / DC spike); LO phase noise (rms, bandwidth: an
//! AR(1) phase per 64 band samples) smears every carrier; the LNA's
//! third-order distortion (IIP3, dBFS) makes phantom stations at 2f1 − f2
//! below ADC overload (y = x / (1 + |x|²/A²)); the anti-alias filter: ideal
//! (nothing from outside the band: a transmitter set beyond the band sits
//! at its edge) or real (passband edge, roll-off in dB/MHz:
//! stations beyond the band fold in from the other edge, as complex I/Q
//! sampling wraps, attenuated by the filter at their true frequency).
//! Multipath can move: the echo's carrier Doppler-shifts (notches sweep
//! across the band) and its level flutters (an aircraft).
//!
//! ## Transmitters (an input patched = on the air)
//! * Video 1–8 (composite in): AM-VSB with negative modulation (broadcast
//!   TV: sync tip = 100 % carrier, white 12.5 %; vestigial lower sideband and
//!   upper video band of the standard), AM-VSB positive (System L style),
//!   AM-VSB inverted (System L′: the channel mirrored, sound below the
//!   vision carrier), AM-DSB negative / positive (no vestigial filter), or
//!   wideband FM (satellite / amateur TV: peak deviation for the video's full
//!   range). The AM modes differ only in the sideband filter's shape and
//!   where the carrier sits at the video rate (`TvShape`): the same cost. Optional sound: one of the audio inputs on an FM sound carrier
//!   at the standard's offset (4.5 / 5.5 / 6.0 / 6.5 MHz; FM video: a 6.5 MHz
//!   subcarrier in the video baseband).
//! * Audio 1–8 (any signal, as 48 kHz sound): WFM, NFM, AM, DSB, USB, LSB,
//!   with deviation / depth and FM pre-emphasis.
//!
//! ## Receivers
//! RX 1 → Video out, RX 2 → Audio L / R out (no programme audio rides with
//! Video out: the sound is heard only through cables from Audio L / R). Each:
//! frequency, mode, filter width (or, for TV, the asymmetric filter of an
//! ATV demodulator: opposite-band cutoff = the Nyquist slope's half width
//! around the vision carrier, in-band cutoff = the upper video edge),
//! squelch, AGC (AM / SSB / CW), de-emphasis (FM), volume.
//! * TV AM-VSB (neg. / pos.), inverted VSB (L′), AM-DSB (neg. / pos.): IF
//!   filter (Nyquist slope, its mirror, or symmetric) → envelope detector →
//!   AGC (sync-tip peak for negative, white peak for positive modulation) →
//!   composite.
//! * RX 2 can follow RX 1 at an offset ("RX 2 follows RX 1", "RX 2 offset"):
//!   a TV set's sound receiver; RX 3 can follow RX 2 (a second sound
//!   carrier). Audio L / R: one stream (RX 2, split when it decodes FM
//!   stereo) or two (L = RX 2, R = RX 3).
//! * WFM stereo: two audio inputs ("Stereo TX: L / R input") go out as one
//!   pilot-tone multiplex on the L input's transmitter; a WFM receiver
//!   finds the 19 kHz pilot (PLL) and decodes L / R (`stereo_pilot`), the
//!   38 kHz path's droop made up from the receiver's own filters.
//! * TV FM: FM discriminator with its deviation → composite.
//! * WFM, NFM (discriminator, de-emphasis), AM (envelope, AGC), DSB, USB,
//!   LSB (product detector, AGC), CW (BFO at the pitch), RAW (I → L, Q → R).
//!   An audio mode on RX 1 gives its sound (as a signal) on Video out; a TV
//!   mode on RX 2 gives the composite (as sound) on the audio outputs.
//!
//! ## Antenna jack and exciter output (radio-waves module, P2)
//! Band in (a band cable, `patch::band`: absolute power, |x|² in mW) is the
//! antenna input: aligned to this band (`band::Align`: rate / centre
//! differences, the anti-alias filter), scaled to dBFS by the antenna
//! input's full scale (`ant_fs_dbm`, −10 dBm reads 0 dBFS at RF gain 0 dB)
//! and an external gain (`ant_db`), then summed with the transmitters
//! before everything the receiver adds: the tuner error, LO phase noise,
//! multipath, impulses, the LNA, the ADC. Band out carries the
//! transmitters' clean sum (no fading, tuner error, noise, anti-alias filter
//! or front end: an exciter, 0 dBFS = `tx_fs_dbm`) or, by choice, the ADC's
//! band re-sent at that level.
//!
//! ## Signal path (per frame)
//! (The transmitters' code is in `rf_tx`, shared with the RF field module's
//! built-in modulators.)
//! Video TX: envelope → VSB filter (FFT overlap-save, video rate) + sound
//! carrier → carrier moved to −1.75 MHz → one interpolation stage to the
//! band rate (×2 / ×3 / ×4: "Band width"), run inside the band mixer chunk
//! by chunk (no full-rate buffer) → rotated to its frequency and added.
//! Audio TX: modulated at 1.536 MHz (×32 interpolated sound) → linear
//! interpolation to the band rate, rotated, added. The band mixer works in
//! 64-sample blocks (block phasor × a per-carrier table) and applies the
//! front end (and impulses) while a chunk is in cache. RX: each decimation
//! task shifts just the input window its outputs need to baseband while
//! copying it (no full-rate shifted copy), then filters: small factors
//! through phase streams and register-tiled taps, large factors (the sound
//! receivers' ↓~100) as dot products → TV: down to the video rate; sound:
//! ~384 kHz → channel filter (FFT) → detector → audio filter, ↓8 → 48 kHz.
//! The band is processed in chunks across threads; every step keeps its
//! history across frames. Buffers are kept from frame to frame (scratch
//! per thread) instead of being allocated and cleared every frame.

use super::rf_tx::{self, AOut, AudioTx, Sig, VOut, VideoTx};
use super::{desc, hash01};
use crate::patch::band::{self, Aa, Aligned, BandFrame};
use crate::patch::{band_port, port, signal_to_audio, audio_to_signal, Category, Desc, Io, Module, Port, Viz};
use crate::stage::{Param, ParamSet, AUDIO_RATE};
use crate::standard::Standard;
use rayon::prelude::*;
use rustfft::{num_complex::Complex32 as C, Fft, FftPlanner};
use std::collections::HashMap;
use std::sync::{Arc, Mutex, OnceLock};

/// Band rate = R × the video sample rate (the "Band width" choice: 2…4).
pub(crate) const R_CHOICES: [usize; 3] = [2, 3, 4];

/// Interpolation (up) / decimation (down) stages between the video rate
/// and the band rate: one low-pass stage each — half-band for ×2, third-
/// band for ×3, quarter-band for ×4. The channel occupies about ±3.1 MHz
/// around the middle at the video rate (carrier moved to −1.75 MHz), so
/// the images at the video rate ± 3.1 MHz need ~70 dB down with ~8 MHz
/// transitions: 23 / 37 / 47 Blackman taps. (Shorter filters left visible
/// copies of every TV signal 14.3 MHz away.) A single stage is run
/// deferred inside the band mixer (no full-rate buffer).
pub(crate) fn up_chain(r: usize) -> Vec<(Fir, usize)> {
    match r {
        2 => vec![(Fir::new(design_lp(23, 0.25)), 2)],
        3 => vec![(Fir::new(design_lp(37, 1.0 / 6.0)), 3)],
        _ => vec![(Fir::new(design_lp(47, 0.125)), 4)],
    }
}
fn down_chain(r: usize) -> Vec<(Fir, usize)> {
    let mut c = up_chain(r);
    c.reverse();
    c
}
/// Zoomed FFT decimation for a wanted factor `want` with at most `max_d`
/// (so nfft · D samples fit in a frame): (binomial ÷2 stages as a power of
/// two `dc`, FIR factor 2…4); None below 2.
fn zoom_plan(want: f64, max_d: usize) -> Option<(usize, usize)> {
    let want = want.min(max_d as f64);
    if want < 2.0 {
        return None;
    }
    let dfir = (want.floor() as usize).clamp(2, 4);
    let mut dc = 1usize;
    while (dc * 2 * dfir) as f64 <= want {
        dc *= 2;
    }
    Some((dc, dfir))
}

/// Final decimation FIR (÷`dfir`): low-pass at 0.9 of the output Nyquist.
fn zoom_fir(dfir: usize) -> Vec<f32> {
    crate::dsp::lowpass(0.45 / dfir as f64, 1.0, 16 * dfir + 1)
}

/// Input samples one decimated FFT needs.
fn zoom_need(nfft: usize, dc: usize, dfir: usize, taps: usize) -> usize {
    // FIR input: nfft·dfir + taps; each ÷2 stage: 2·len + 4
    let mut len = nfft * dfir + taps;
    let mut k = dc;
    while k > 1 {
        len = 2 * len + 4;
        k /= 2;
    }
    len
}

/// `need` band samples from `s`, mixed down by `nu` (cycles / sample: the
/// coverage centre to 0 Hz), decimated by `dc` (cascade of ÷2 binomial
/// [1 4 6 4 1] / 16 stages) and by `dfir` (FIR): `nfft` samples. Streams
/// the input in blocks through the whole cascade (cache-sized buffers:
/// the full-rate signal is never stored).
#[allow(clippy::too_many_arguments)]
fn zoom_decimate(band: &[C], s: usize, need: usize, nu: f64, dc: usize, dfir: usize, fir: &[f32], nfft: usize) -> Vec<C> {
    const B: usize = 4096;
    // the mixing phasor over one block (exact), times each block's start
    // phase: no serial phasor recurrence (it was the slowest part)
    let tbl: Vec<C> = (0..B)
        .map(|j| {
            let a = -2.0 * std::f64::consts::PI * (nu * j as f64).fract();
            C::new(a.cos() as f32, a.sin() as f32)
        })
        .collect();
    let mut rotb: Vec<C> = vec![C::new(0.0, 0.0); B];
    let n_st = dc.trailing_zeros() as usize;
    // per stage: the samples not yet used (≤ 5 + 1)
    let mut hist: Vec<Vec<C>> = vec![Vec::with_capacity(B + 8); n_st];
    let mut out: Vec<C> = Vec::with_capacity(need / dc.max(1) + 8);
    let mut blk: Vec<C> = Vec::with_capacity(B);
    let mut nxt: Vec<C> = Vec::with_capacity(B);
    let end = (s + need).min(band.len());
    let mut k = s;
    while k < end {
        let e = (k + B).min(end);
        // mix (exact phase at each block start × the block's phasor table)
        let ph = -2.0 * std::f64::consts::PI * (nu * k as f64).fract();
        let r0 = C::new(ph.cos() as f32, ph.sin() as f32);
        let m = e - k;
        for (r, t) in rotb[..m].iter_mut().zip(&tbl[..m]) {
            *r = *t * r0;
        }
        blk.clear();
        blk.extend(band[k..e].iter().zip(&rotb[..m]).map(|(v, r)| *v * *r));
        // ÷2 stages: each continues from its kept samples
        for h in hist.iter_mut() {
            h.extend_from_slice(&blk);
            let x = &h[..];
            let n = if x.len() >= 5 { (x.len() - 5) / 2 + 1 } else { 0 };
            nxt.clear();
            for i in 0..n {
                let j = 2 * i;
                nxt.push((x[j] + x[j + 4] + (x[j + 1] + x[j + 3]) * 4.0 + x[j + 2] * 6.0) * (1.0 / 16.0));
            }
            h.drain(..2 * n);
            std::mem::swap(&mut blk, &mut nxt);
        }
        out.extend_from_slice(&blk);
        k = e;
    }
    // FIR ÷dfir
    (0..nfft)
        .map(|i| {
            let b = i * dfir;
            let mut a = C::new(0.0, 0.0);
            if b + fir.len() <= out.len() {
                for (&h, &x) in fir.iter().zip(&out[b..b + fir.len()]) {
                    a += x * h;
                }
            } else {
                for (j, &h) in fir.iter().enumerate() {
                    a += out.get(b + j).copied().unwrap_or_default() * h;
                }
            }
            a
        })
        .collect()
}

/// Power response (per displayed bin, fft-shifted: low first) of the
/// decimation chain, to divide out (the binomial stages' droop and the
/// FIR's edge roll-off).
fn zoom_droop(nfft: usize, dc: usize, dfir: usize, fir: &[f32]) -> Vec<f32> {
    let d = (dc * dfir) as f64;
    (0..nfft)
        .map(|i| {
            // bin frequency in cycles per input sample
            let f = (i as f64 / nfft as f64 - 0.5) / d;
            let mut g = 1.0f64;
            let mut fs = f;
            let mut k = dc;
            while k > 1 {
                g *= (0.5 * (1.0 + (2.0 * std::f64::consts::PI * fs).cos())).powi(4);
                fs *= 2.0;
                k /= 2;
            }
            // FIR at the rate after the stages
            let (mut re, mut im) = (0.0f64, 0.0f64);
            for (j, &h) in fir.iter().enumerate() {
                let a = -2.0 * std::f64::consts::PI * fs * j as f64;
                re += h as f64 * a.cos();
                im += h as f64 * a.sin();
            }
            ((g * (re * re + im * im)) as f32).max(1e-6)
        })
        .collect()
}

#[cfg(test)]
fn run_up(c: &mut [(Fir, usize)], x: &[C]) -> Vec<C> {
    let mut v = x.to_vec();
    for (f, l) in c.iter_mut() {
        v = f.interp(&v, *l);
    }
    v
}
/// Interpolation by L of a real signal (the FM transmitters' video: the
/// complex chain would filter a zero imaginary part too). Per output phase
/// p: y[k·L + p] = Σ_t L·h[p + L·t] · x[k − t], history across calls.
pub(crate) struct InterpR {
    pub(crate) l: usize,
    phases: Vec<Vec<(usize, f32)>>,
    hist: Vec<f32>,
}

impl InterpR {
    pub(crate) fn new(h: &[f32], l: usize) -> Self {
        let phases: Vec<Vec<(usize, f32)>> = (0..l).map(|p| (p..h.len()).step_by(l).enumerate().filter(|&(_, i)| h[i].abs() > 1e-7).map(|(t, i)| (t, h[i] * l as f32)).collect()).collect();
        let hl = phases.iter().flatten().map(|&(t, _)| t).max().unwrap_or(0);
        InterpR { l, phases, hist: vec![0.0; hl] }
    }
    #[cfg(test)]
    fn run(&mut self, x: &[f32]) -> Vec<f32> {
        let mut out = Vec::new();
        self.run_into(x, &mut out);
        out
    }
    /// Into `out` (resized; every sample is written: a buffer kept from
    /// frame to frame needs no clearing).
    pub(crate) fn run_into(&mut self, x: &[f32], out: &mut Vec<f32>) {
        let (l, hl, n) = (self.l, self.hist.len(), x.len());
        let mut ext = Vec::with_capacity(hl + n);
        ext.extend_from_slice(&self.hist);
        ext.extend_from_slice(x);
        out.resize(n * l, 0.0);
        const K: usize = 1024;
        let (ph, e) = (&self.phases, &ext);
        out.par_chunks_mut(K * l).enumerate().for_each(|(c, o)| {
            let k0 = c * K;
            let kn = o.len() / l;
            let mut acc = [0f32; K];
            for (p, taps) in ph.iter().enumerate() {
                let a = &mut acc[..kn];
                a.fill(0.0);
                for &(t, w) in taps {
                    // x[k − t] = ext[hl + k − t]
                    let src = &e[hl + k0 - t..hl + k0 - t + kn];
                    for (y, &v) in a.iter_mut().zip(src) {
                        *y += w * v;
                    }
                }
                for (k, &v) in a.iter().enumerate() {
                    o[k * l + p] = v;
                }
            }
        });
        if hl > 0 {
            self.hist.copy_from_slice(&ext[ext.len() - hl..]);
        }
    }
}

/// Receivers' sound rate: 8 × 48 kHz (384 kHz) after the first decimation.
const RA_MUL: usize = 8;
/// Sound transmitters modulate at 48 kHz × TA_MUL (1.536 MHz): the linear
/// interpolation to the band rate then leaves its images (sinc², at
/// multiples of that rate) ~45 dB under a 200 kHz wide FM signal (at
/// 384 kHz they were only ~20 dB down: spurious copies ±384 kHz away).
pub(crate) const TA_MUL: usize = 32;
/// Chunk of band samples per task.
/// (A multiple of 12: chunks start on whole groups of every interpolation
/// factor 2, 3, 4, so a deferred interpolation writes straight into them.)
pub(crate) const CH: usize = 32760;
pub const NV: usize = 8;
pub const NA: usize = 8;

/// Receiver modes. (Saved patches store the index: new modes are appended.)
pub const RX_MODES: &[&str] = &[
    "TV AM-VSB (neg.)",
    "TV AM-VSB (pos.)",
    "TV FM",
    "WFM",
    "NFM",
    "AM",
    "DSB",
    "USB",
    "LSB",
    "CW",
    "RAW",
    "TV AM-VSB inv. (L')",
    "TV AM-DSB (neg.)",
    "TV AM-DSB (pos.)",
];
/// Video transmitter modes (index stored in patches: appended only).
pub const TX_V_MODES: &[&str] = &[
    "AM-VSB negative (broadcast)",
    "AM-VSB positive (System L)",
    "FM (wideband)",
    "AM-VSB inverted (System L', Band I)",
    "AM-DSB negative (no vestigial filter)",
    "AM-DSB positive (early TV)",
];
/// Short names of the video TX modes (the drop-downs beside the inputs).
pub const TX_V_SHORT: &[&str] = &["VSB −", "VSB +", "FM", "VSB inv. L'", "DSB −", "DSB +"];

/// How an analogue TV signal sits on its carrier (TX and RX).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum TvShape {
    /// Vestigial lower sideband, video and sound above the carrier.
    Vsb,
    /// Mirrored (System L′ in Band I): vestige above, video and sound below.
    VsbInv,
    /// Both sidebands whole (no vestigial filter), sound above.
    Dsb,
}

impl TvShape {
    /// Where the vision carrier is put at the video rate (Hz): the channel
    /// then sits around the middle of the interpolation / decimation
    /// filters' passband (±4.5 MHz flat).
    pub fn carrier_hz(self) -> f64 {
        match self {
            TvShape::Vsb => -1.75e6,
            TvShape::VsbInv => 1.75e6,
            TvShape::Dsb => 0.0,
        }
    }
}

/// A video TX mode's AM shape and polarity (negative?); None = FM.
pub fn tx_tv(mode: usize) -> Option<(TvShape, bool)> {
    match mode {
        0 => Some((TvShape::Vsb, true)),
        1 => Some((TvShape::Vsb, false)),
        3 => Some((TvShape::VsbInv, false)),
        4 => Some((TvShape::Dsb, true)),
        5 => Some((TvShape::Dsb, false)),
        _ => None,
    }
}

/// An RX mode's TV AM shape and polarity (negative?), if it is one.
pub fn rx_tv_am(mode: usize) -> Option<(TvShape, bool)> {
    match mode {
        0 => Some((TvShape::Vsb, true)),
        1 => Some((TvShape::Vsb, false)),
        11 => Some((TvShape::VsbInv, false)),
        12 => Some((TvShape::Dsb, true)),
        13 => Some((TvShape::Dsb, false)),
        _ => None,
    }
}

/// Is an RX mode a TV (video) mode?
pub fn rx_is_tv(mode: usize) -> bool {
    mode == 2 || rx_tv_am(mode).is_some()
}
pub const TX_A_MODES: &[&str] = &["WFM", "NFM", "AM", "DSB", "USB", "LSB"];
pub const EMPH: &[&str] = &["Off", "50 µs", "75 µs"];
pub const AA_MODES: &[&str] = &["Ideal (nothing from outside the band)", "Real (stations beyond the band fold in)"];
/// The AGC detector of a TV receiver for positive modulation (System L,
/// L′, positive DSB): its sync tips sit near zero carrier, so it cannot
/// measure them as a negative-modulation set does. Either the back porch
/// (blanking, a fixed carrier level on every line), sampled by a gate
/// after each sync — fast, independent of the picture (US 5272531; the
/// black-level detector of the TDA9812-type multistandard IFs) — or the
/// peak white, which needs a very long time constant (white is not on
/// every line: a dark scene slowly brightens; the test lines' white bars
/// keep it up) — fast attack, ≈ 0.5 s decay.
pub const TV_AGC: &[&str] = &["Black level (gated back porch)", "Peak white (slow)"];
const SND: &[&str] = &["None", "Audio 1", "Audio 2", "Audio 3", "Audio 4", "Audio 5", "Audio 6", "Audio 7", "Audio 8"];
const FFTS: &[&str] = &["1024", "2048", "4096", "8192"];
/// Audio L / R from one stream or two.
pub const AOUT: &[&str] = &["One stream: RX 2 (split if stereo)", "Two streams: L = RX 2, R = RX 3"];
const ST_L: &[&str] = &["Off", "Audio 1", "Audio 2", "Audio 3", "Audio 4", "Audio 5", "Audio 6", "Audio 7", "Audio 8"];
const ST_R: &[&str] = &["Audio 1", "Audio 2", "Audio 3", "Audio 4", "Audio 5", "Audio 6", "Audio 7", "Audio 8"];

/// The stereo transmitter of the parameters (`st_l`, `st_r`): (L input,
/// R input) as audio indices 0…7, when on and two different inputs.
pub fn stereo_pair(st_l: usize, st_r: usize) -> Option<(usize, usize)> {
    (st_l > 0 && st_l - 1 != st_r && st_r < NA).then(|| (st_l - 1, st_r))
}

/// Default filter width (kHz) of a receiver mode (sound modes).
pub fn rx_default_bw(mode: usize) -> f32 {
    match mode {
        3 => 150.0,
        4 => 12.5,
        5 => 10.0,
        6 => 4.6,
        7 | 8 => 2.8,
        9 => 0.2,
        10 => 200.0,
        _ => 0.0,
    }
}

/// (v0.8.159) `key(prefix, i, name)` for the knobs `process` reads every frame (each
/// transmitter's and receiver's), from a table made once (by `key` itself) — a lookup without
/// `key`'s string formatting and global lock (which the transmitters' parallel closures took
/// too); any other key from `key`. The same keys.
fn fkey(prefix: &'static str, i: usize, name: &'static str) -> &'static str {
    type Tab = HashMap<(&'static str, usize, &'static str), &'static str>;
    static T: OnceLock<Tab> = OnceLock::new();
    let t = T.get_or_init(|| {
        let mut t = Tab::new();
        let sets: [(&'static str, usize, &[&'static str]); 3] = [
            ("v", NV, &["mod", "f", "db", "snd", "snd_db", "dev"]),
            ("a", NA, &["mod", "db", "f", "emph", "dev", "depth"]),
            ("rx", 3, &["f", "mode", "bw", "tv_opp", "tv_in", "tv_dev", "sql_on", "sql", "emph", "agc_att", "agc_dec", "pitch", "vol", "tv_agc"]),
        ];
        for (pre, n, names) in sets {
            for k in 1..=n {
                for &nm in names {
                    t.insert((pre, k, nm), key(pre, k, nm));
                }
            }
        }
        t
    });
    t.get(&(prefix, i, name)).copied().unwrap_or_else(|| key(prefix, i, name))
}

/// Interned parameter keys ("v1_f", "rx2_mode"…).
pub fn key(prefix: &str, i: usize, name: &str) -> &'static str {
    static K: OnceLock<Mutex<HashMap<String, &'static str>>> = OnceLock::new();
    let s = format!("{prefix}{i}_{name}");
    let mut m = K.get_or_init(Default::default).lock().unwrap();
    if let Some(k) = m.get(&s) {
        return k;
    }
    let k: &'static str = Box::leak(s.clone().into_boxed_str());
    m.insert(s, k);
    k
}

// ---------------------------------------------------------------------------
// Channels: receiver presets, kept in the node's data (saved with the patch)

/// The settings a channel holds: everything about the three receivers —
/// frequency (re the band start), mode, filter, TV cutoffs, squelch,
/// de-emphasis, AGC, CW pitch, volume — RX 2 / RX 3 pairing and offsets,
/// and the Audio L / R choice. Not the band, the display or the
/// transmitters.
pub fn channel_keys() -> Vec<&'static str> {
    const RX: [&str; 14] = ["f", "mode", "bw", "tv_opp", "tv_in", "tv_dev", "sql_on", "sql", "emph", "agc_att", "agc_dec", "pitch", "vol", "tv_agc"];
    let mut v: Vec<&'static str> = (1..=3).flat_map(|r| RX.iter().map(move |n| key("rx", r, n))).collect();
    v.extend(["rx_pair", "rx_pair_off", "rx3_pair", "rx3_pair_off", "aout"]);
    v
}

/// One channel: a name and its receiver settings (key → value).
#[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Channel {
    #[serde(default)]
    pub name: String,
    #[serde(default)]
    pub vals: std::collections::BTreeMap<String, f32>,
}

/// The SDR's channels and the current one (node data, JSON).
#[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Channels {
    #[serde(default)]
    pub cur: usize,
    #[serde(default)]
    pub ch: Vec<Channel>,
}

impl Channels {
    pub fn parse(s: &str) -> Self {
        let mut c: Channels = serde_json::from_str(s).unwrap_or_default();
        c.cur = c.cur.min(c.ch.len().saturating_sub(1));
        c
    }
    pub fn to_json(&self) -> String {
        if self.ch.is_empty() {
            return String::new();
        }
        serde_json::to_string(self).unwrap_or_default()
    }
    /// The receiver settings now (named `name`), each within its range
    /// (as the controls show it: a value outside, e.g. from an old patch,
    /// would read as changed as soon as a control clamps it).
    pub fn capture(ps: &ParamSet, name: String) -> Channel {
        Channel { name, vals: channel_keys().into_iter().filter_map(|k| ps.0.iter().find(|p| p.key == k).map(|p| (k.to_string(), in_range(p)))).collect() }
    }
    /// Set the receivers as channel `c` says (keys it lacks stay).
    pub fn apply(c: &Channel, ps: &mut ParamSet) {
        for (k, v) in &c.vals {
            if let Some(p) = ps.0.iter_mut().find(|p| p.key == k.as_str()) {
                p.value = *v;
            }
        }
    }
    /// The receivers differ from channel `c` (unsaved changes).
    pub fn differs(c: &Channel, ps: &ParamSet) -> bool {
        c.vals.iter().any(|(k, v)| ps.0.iter().find(|p| p.key == k.as_str()).is_some_and(|p| (in_range(p) - v).abs() > 1e-6))
    }
    /// One line about a channel: RX modes and frequencies (MHz, with the
    /// band starting at `start`), pairing, audio.
    pub fn summary(c: &Channel, start: f32) -> String {
        let g = |k: &str| c.vals.get(k).copied().unwrap_or(0.0);
        let mut parts = Vec::new();
        for r in 1..=3 {
            let m = RX_MODES.get(g(key("rx", r, "mode")).round().max(0.0) as usize).copied().unwrap_or("?");
            let paired = match r {
                2 if g("rx_pair") >= 0.5 => format!("RX1{:+.3}", g("rx_pair_off")),
                3 if g("rx3_pair") >= 0.5 => format!("RX2{:+.3}", g("rx3_pair_off")),
                _ => format!("{:.3}", start + g(key("rx", r, "f"))),
            };
            parts.push(format!("RX{r} {m} {paired}"));
        }
        parts.push(if g("aout") >= 0.5 { "L/R = RX2/RX3".into() } else { "audio RX2".into() });
        parts.join(" · ")
    }
}

/// A parameter's value within its range.
fn in_range(p: &Param) -> f32 {
    use crate::stage::ParamKind;
    match &p.kind {
        ParamKind::Float { min, max, .. } => p.value.clamp(*min, *max),
        ParamKind::Int { min, max } => p.value.clamp(*min as f32, *max as f32),
        _ => p.value,
    }
}

pub(crate) fn label(s: String) -> &'static str {
    key("", 0, &s).trim_start_matches("0_")
}

pub(crate) fn group(s: &str) -> &'static str {
    label(s.to_string())
}

// ---------------------------------------------------------------------------
// DSP building blocks
// ---------------------------------------------------------------------------

/// Windowed-sinc low-pass, `n` taps (odd), cutoff `fc` (cycles / sample),
/// Blackman window, unity DC gain.
pub(crate) fn design_lp(n: usize, fc: f64) -> Vec<f32> {
    let m = (n - 1) as f64 / 2.0;
    let mut h: Vec<f64> = (0..n)
        .map(|i| {
            let x = i as f64 - m;
            let s = if x == 0.0 { 2.0 * fc } else { (2.0 * std::f64::consts::PI * fc * x).sin() / (std::f64::consts::PI * x) };
            let w = 0.42 - 0.5 * (2.0 * std::f64::consts::PI * i as f64 / (n - 1) as f64).cos() + 0.08 * (4.0 * std::f64::consts::PI * i as f64 / (n - 1) as f64).cos();
            s * w
        })
        .collect();
    let sum: f64 = h.iter().sum();
    h.iter_mut().for_each(|v| *v /= sum);
    h.into_iter().map(|v| v as f32).collect()
}

/// Complex samples viewed as interleaved f32 (re, im, re, im…).
#[inline]
fn as_f32(x: &[C]) -> &[f32] {
    // SAFETY: Complex<f32> is #[repr(C)] { re, im }
    unsafe { std::slice::from_raw_parts(x.as_ptr() as *const f32, x.len() * 2) }
}
#[inline]
fn as_f32_mut(x: &mut [C]) -> &mut [f32] {
    // SAFETY: as above
    unsafe { std::slice::from_raw_parts_mut(x.as_mut_ptr() as *mut f32, x.len() * 2) }
}

// Per-thread scratch buffers: kernels run on rayon threads every frame;
// these keep their working memory instead of allocating (and zeroing) it
// each time. Contents are left over from earlier use: every user writes
// before it reads. No kernel holding one calls into rayon (no re-entry).
thread_local! {
    static SCR_FFT: std::cell::RefCell<Vec<C>> = const { std::cell::RefCell::new(Vec::new()) };
    pub(crate) static SCR_A: std::cell::RefCell<Vec<C>> = const { std::cell::RefCell::new(Vec::new()) };
    static SCR_B: std::cell::RefCell<Vec<C>> = const { std::cell::RefCell::new(Vec::new()) };
    static SCR_F: std::cell::RefCell<Vec<f32>> = const { std::cell::RefCell::new(Vec::new()) };
}

pub(crate) fn scratch<T: Copy + Default, R>(k: &'static std::thread::LocalKey<std::cell::RefCell<Vec<T>>>, len: usize, f: impl FnOnce(&mut [T]) -> R) -> R {
    k.with(|s| {
        let mut s = s.borrow_mut();
        if s.len() < len {
            s.resize(len, T::default());
        }
        f(&mut s[..len])
    })
}

/// Per-thread FFT scratch (rustfft's `process` allocates and zeroes one
/// every call).
fn with_scratch<R>(len: usize, f: impl FnOnce(&mut [C]) -> R) -> R {
    scratch(&SCR_FFT, len, f)
}

/// Decimation factors from which `Fir::decim_with` takes dot products
/// instead of phase streams.
const DOT_D: usize = 8;

/// Σ t2·x over interleaved complex data (taps doubled: re and im lanes):
/// 64-lane accumulator over fixed-size blocks (vectorises cleanly), a
/// short tail.
#[inline]
fn dot_long(t2: &[f32], xf: &[f32]) -> C {
    let n = t2.len().min(xf.len());
    let full = n / 64 * 64;
    let mut acc = [0f32; 64];
    for (tc, xc) in t2[..full].chunks_exact(64).zip(xf[..full].chunks_exact(64)) {
        let tc: &[f32; 64] = tc.try_into().unwrap();
        let xc: &[f32; 64] = xc.try_into().unwrap();
        for i in 0..64 {
            acc[i] += tc[i] * xc[i];
        }
    }
    let (mut re, mut im) = (0f32, 0f32);
    for i in (0..64).step_by(2) {
        re += acc[i];
        im += acc[i + 1];
    }
    let mut i = full;
    while i + 1 < n {
        re += t2[i] * xf[i];
        im += t2[i + 1] * xf[i + 1];
        i += 2;
    }
    C::new(re, im)
}

/// of[k] = Σ w · src[o + k] over `taps` ((o, w): float offset, weight):
/// 64-float tiles accumulated in registers over all taps, stored once
/// (one load per tap and tile instead of a read-modify-write pass per
/// tap: about twice as fast).
fn fir_tiles(of: &mut [f32], src: &[f32], taps: &[(usize, f32)]) {
    const T: usize = 64;
    let n = of.len();
    let full = n / T * T;
    let mut base = 0;
    while base < full {
        let mut acc = [0f32; T];
        for &(o, w) in taps {
            let s: &[f32; T] = src[o + base..o + base + T].try_into().unwrap();
            for i in 0..T {
                acc[i] += w * s[i];
            }
        }
        of[base..base + T].copy_from_slice(&acc);
        base += T;
    }
    for k in full..n {
        let mut a = 0.0;
        for &(o, w) in taps {
            a += w * src[o + k];
        }
        of[k] = a;
    }
}

/// st[q·m_len + m] = buf[m·D + q] (D phase streams), D known at compile
/// time so the gather vectorises.
fn deinterleave<const D: usize>(buf: &[C], st: &mut [C], m_len: usize) {
    let buf = &buf[..m_len * D];
    for (q, s) in st.chunks_exact_mut(m_len).take(D).enumerate() {
        for (dst, row) in s.iter_mut().zip(buf.chunks_exact(D)) {
            *dst = row[q];
        }
    }
}

/// Decimator taps over phase streams `st` (D streams of `m_len`, see
/// `Fir::decim_with`) into the output block `o` (register tiles over all
/// taps, see `fir_tiles`).
fn taps_into(h: &[f32], l: usize, d: usize, m_len: usize, st: &[C], o: &mut [C]) {
    let taps: Vec<(usize, f32)> = h
        .iter()
        .enumerate()
        .filter(|(_, hv)| **hv != 0.0)
        .map(|(i, &hv)| {
            let j = l - 1 - i;
            (2 * ((j % d) * m_len + j / d), hv)
        })
        .collect();
    fir_tiles(as_f32_mut(o), as_f32(st), &taps);
}

/// x[j] ×= p · tab[j] for one block (≤ SB samples).
#[inline]
fn rot_block(x: &mut [C], p: C, tab: &[C; SB]) {
    let n = x.len().min(SB);
    let mut pt = [C::new(0.0, 0.0); SB];
    for j in 0..SB {
        pt[j] = p * tab[j];
    }
    for j in 0..n {
        x[j] *= pt[j];
    }
}

/// dst[j] = src[j] · p · tab[j] for one block (≤ SB samples).
#[inline]
fn rot_copy(dst: &mut [C], src: &[C], p: C, tab: &[C; SB]) {
    let n = dst.len().min(src.len()).min(SB);
    let mut pt = [C::new(0.0, 0.0); SB];
    for j in 0..SB {
        pt[j] = p * tab[j];
    }
    let (dst, src) = (&mut dst[..n], &src[..n]);
    for j in 0..n {
        dst[j] = src[j] * pt[j];
    }
}

/// Streaming FIR (complex data, real taps): decimation by D and
/// interpolation by L, with history kept across calls.
#[derive(Clone)]
pub(crate) struct Fir {
    pub(crate) h: Vec<f32>,
    hist: Vec<C>,
    /// Decimation: position of the next output in the history-extended input.
    next: usize,
    /// The taps reversed, each twice (re, im lanes) for `dot_long`.
    r2: Vec<f32>,
    /// Interpolation: per phase its non-zero taps (delay t, L·h[p + L·t]).
    iphases: Vec<Vec<(usize, f32)>>,
}

impl Fir {
    pub(crate) fn new(h: Vec<f32>) -> Self {
        let n = h.len();
        let r2 = h.iter().rev().flat_map(|&v| [v, v]).collect();
        Fir { h, hist: vec![C::new(0.0, 0.0); n - 1], next: n - 1, r2, iphases: Vec::new() }
    }
    /// Output every D-th sample of the filtered input.
    pub(crate) fn decim(&mut self, x: &[C], d: usize) -> Vec<C> {
        self.decim_with(x, d, None)
    }
    /// Shift the band down by `f` (cycles / input sample; `ph0` = the
    /// phase at x[0]) and decimate by D in one pass: each task shifts just
    /// the input window its outputs need (a small buffer in cache), then
    /// filters it. No full-rate shifted copy of the band is made.
    fn decim_tuned(&mut self, x: &[C], d: usize, f: f64, ph0: f64) -> Vec<C> {
        self.decim_with(x, d, Some((f, ph0)))
    }
    /// Decimation kernel. The input is `hist ++ x` (never copied whole).
    /// Per task a block of outputs: its input window is copied (shifted to
    /// baseband if tuned: block phasor × a 64-entry table, vectorises) and
    /// split into D phase streams (stream q = window samples q, q+D, …);
    /// then every tap is one contiguous multiply-add over the block's
    /// outputs (y[k] += h[i] · stream[(L−1−i) mod D][k + (L−1−i) div D]):
    /// dense, vectorised, whatever L. From D = `DOT_D` on, each output is
    /// instead one dot product over the window (no phase streams).
    fn decim_with(&mut self, x: &[C], d: usize, tune: Option<(f64, f64)>) -> Vec<C> {
        let hl = self.hist.len();
        let total = hl + x.len();
        let l = self.h.len();
        let first = self.next;
        let count = if total > first { (total - 1 - first) / d + 1 } else { 0 };
        let hist = &self.hist;
        let h = &self.h;
        let r2 = &self.r2;
        // outputs per task: input windows of ~16k samples (in L2)
        let oc = (16384 / d).clamp(32, 2048);
        let osc = tune.map(|(f, _)| Osc::new(-f));
        let mut out = vec![C::new(0.0, 0.0); count];
        out.par_chunks_mut(oc).enumerate().for_each(|(c, o)| {
            let ko = o.len();
            let p0 = first + c * oc * d;
            let w0 = p0 + 1 - l;
            let wl = (ko - 1) * d + l;
            let m_len = ko + (l - 1) / d + 1;
            // the window (ext = hist ++ x), padded to whole streams
            scratch(&SCR_A, m_len * d, |buf| {
                if let (Some((f, ph0)), Some(os), true) = (tune, osc.as_ref(), w0 >= hl && w0 - hl + wl <= x.len()) {
                    // the window lies in x: shift while copying (one pass)
                    let src = &x[w0 - hl..w0 - hl + wl];
                    let mut p = cis64(-(ph0 + f * (w0 as f64 - hl as f64)));
                    for (db, sb) in buf[..wl].chunks_mut(SB).zip(src.chunks(SB)) {
                        rot_copy(db, sb, p, &os.tab);
                        p = os.next(p);
                    }
                    buf[wl..].fill(C::new(0.0, 0.0));
                } else {
                let mut w = 0;
                if w0 < hl {
                    let src = &hist[w0..hl.min(w0 + wl)];
                    buf[..src.len()].copy_from_slice(src);
                    w = src.len();
                }
                let xs = w0.max(hl) - hl;
                let xe = (w0 + wl - hl).min(x.len());
                if xe > xs {
                    buf[w..w + xe - xs].copy_from_slice(&x[xs..xe]);
                    w += xe - xs;
                }
                buf[w..].iter_mut().for_each(|v| *v = C::new(0.0, 0.0));
                if let (Some((f, ph0)), Some(os)) = (tune, osc.as_ref()) {
                    // × e^{-j2π(ph0 + f·m)}, m = ext index − hl
                    let mut p = cis64(-(ph0 + f * (w0 as f64 - hl as f64)));
                    for blk in buf[..wl].chunks_mut(SB) {
                        rot_block(blk, p, &os.tab);
                        p = os.next(p);
                    }
                }
                }
                if d == 1 {
                    taps_into(h, l, 1, m_len, buf, o);
                } else if d >= DOT_D {
                    // large D (the sound receivers' ↓~100): each output a
                    // dot product over its window (long: vectorises well),
                    // no phase streams needed
                    let bf = as_f32(buf);
                    for (k, y) in o.iter_mut().enumerate() {
                        *y = dot_long(r2, &bf[2 * k * d..2 * (k * d + l)]);
                    }
                } else {
                    // phase streams: m_len × d → d × m_len
                    scratch(&SCR_B, m_len * d, |st| {
                        match d {
                            2 => deinterleave::<2>(buf, st, m_len),
                            3 => deinterleave::<3>(buf, st, m_len),
                            4 => deinterleave::<4>(buf, st, m_len),
                            _ => {
                                for (m, row) in buf.chunks_exact(d).enumerate() {
                                    for (q, v) in row.iter().enumerate() {
                                        st[q * m_len + m] = *v;
                                    }
                                }
                            }
                        }
                        taps_into(h, l, d, m_len, st, o);
                    });
                }
            });
        });
        // keep the last hl input samples
        let consumed = x.len();
        self.next = first + count * d - consumed;
        if x.len() >= hl {
            self.hist.clear();
            self.hist.extend_from_slice(&x[x.len() - hl..]);
        } else {
            let mut nh = self.hist[x.len()..].to_vec();
            nh.extend_from_slice(x);
            self.hist = nh;
        }
        out
    }
    /// Interpolate by L (zero-stuffing + the low-pass, gain L).
    /// Per output phase p: y_p[k] = Σ_t L·h[p + L·t] · x[k − t] over its
    /// non-zero taps, computed over a block of k in register tiles
    /// (`Interp::block`, vectorises).
    pub(crate) fn interp(&mut self, x: &[C], l: usize) -> Vec<C> {
        let mut out = Vec::new();
        self.interp_into(x, l, &mut out);
        out
    }
    /// `interp` into `out` (resized to L × the input; a buffer kept from
    /// frame to frame is not cleared again).
    fn interp_into(&mut self, x: &[C], l: usize, out: &mut Vec<C>) {
        let d = self.interp_defer(x, l);
        out.resize(x.len() * l, C::new(0.0, 0.0));
        const KC: usize = 2048;
        out.par_chunks_mut(l * KC).enumerate().for_each(|(c, o)| d.block(c * KC, o));
    }
    /// `interp_defer` for an input already in `ext[hl..]` (`hl` = the
    /// history length, `hist_len()`): the history goes in front, no copy of
    /// the input. (The caller gets `ext` back from the `Interp`.)
    pub(crate) fn interp_defer_ext(&mut self, mut ext: Vec<C>, l: usize) -> Interp {
        if self.iphases.len() != l {
            let h = &self.h;
            self.iphases = (0..l)
                .map(|p| (p..h.len()).step_by(l).enumerate().filter(|&(_, i)| h[i].abs() > 1e-7).map(|(t, i)| (t, h[i] * l as f32)).collect())
                .collect();
        }
        let hl = self.hist.len();
        ext[..hl].copy_from_slice(&self.hist);
        let keep = hl.max(1);
        self.hist = ext[ext.len() - keep..].to_vec();
        Interp { ext, hl, l, phases: self.iphases.clone() }
    }
    pub(crate) fn hist_len(&self) -> usize {
        self.hist.len()
    }
    /// Interpolation by L, deferred: takes this call's input (history kept
    /// for the next) and returns what computes any output block later
    /// (the band mixer runs it on its own chunks: no full-rate copy).
    fn interp_defer(&mut self, x: &[C], l: usize) -> Interp {
        if self.iphases.len() != l {
            let h = &self.h;
            self.iphases = (0..l)
                .map(|p| (p..h.len()).step_by(l).enumerate().filter(|&(_, i)| h[i].abs() > 1e-7).map(|(t, i)| (t, h[i] * l as f32)).collect())
                .collect();
        }
        let hl = self.hist.len();
        let mut ext = std::mem::take(&mut self.hist);
        ext.extend_from_slice(x);
        // (the taps reach back (len−1)/L input samples at most)
        let keep = hl.max(1);
        self.hist = ext[ext.len() - keep..].to_vec();
        Interp { ext, hl, l, phases: self.iphases.clone() }
    }
}

/// A deferred interpolation by L (see `Fir::interp_defer`): output sample
/// m = k·L + p of this call is Σ_t w · x[k − t] over phase p's taps.
pub(crate) struct Interp {
    /// history ++ this call's input
    pub(crate) ext: Vec<C>,
    hl: usize,
    pub(crate) l: usize,
    phases: Vec<Vec<(usize, f32)>>,
}

impl Interp {
    /// Outputs k0·L … into `o` (whole groups of L; `o.len()` / L of them):
    /// per phase its non-zero taps as register tiles (`fir_tiles`).
    pub(crate) fn block(&self, k0: usize, o: &mut [C]) {
        let (l, hl) = (self.l, self.hl);
        let kn = o.len() / l;
        let n2 = 2 * kn;
        let xf = as_f32(&self.ext);
        // every phase into its own contiguous buffer, then one interleave
        scratch(&SCR_F, n2 * l, |accs| {
            for (p, taps) in self.phases.iter().enumerate() {
                // x[k − t] for k = k0…: ext index hl + k − t (t ≤ hl)
                let tp: Vec<(usize, f32)> = taps.iter().map(|&(t, w)| (2 * (hl + k0 - t), w)).collect();
                fir_tiles(&mut accs[p * n2..(p + 1) * n2], xf, &tp);
            }
            match l {
                2 => interleave::<2>(accs, n2, o),
                3 => interleave::<3>(accs, n2, o),
                4 => interleave::<4>(accs, n2, o),
                _ => {
                    for k in 0..kn {
                        for p in 0..l {
                            o[k * l + p] = C::new(accs[p * n2 + 2 * k], accs[p * n2 + 2 * k + 1]);
                        }
                    }
                }
            }
        });
    }
}

/// o[k·L + p] = phase p's sample k (phase buffers of `n2` floats each,
/// back to back in `accs`): complex samples moved as u64 (L known at
/// compile time: the inner loop unrolls, no bounds checks).
fn interleave<const L: usize>(accs: &[f32], n2: usize, o: &mut [C]) {
    let kn = n2 / 2;
    assert!(accs.len() >= L * n2 && o.len() >= kn * L);
    // SAFETY: Complex<f32> is two f32 (8 bytes, align 4); read / written
    // as unaligned u64 through raw pointers only
    let src = accs.as_ptr();
    let dst = o.as_mut_ptr() as *mut u64;
    unsafe {
        for k in 0..kn {
            for p in 0..L {
                let v = (src.add(p * n2 + 2 * k) as *const u64).read_unaligned();
                dst.add(k * L + p).write_unaligned(v);
            }
        }
    }
}

/// FFT overlap-save filter (complex response), history across calls.
pub(crate) struct Ols {
    l: usize,
    k: usize,
    hf: Vec<C>,
    hist: Vec<C>,
    fwd: Arc<dyn Fft<f32>>,
    inv: Arc<dyn Fft<f32>>,
    /// The response it was designed for (key).
    pub(crate) key: Vec<u32>,
    /// Output buffer of `process_ref`.
    out: Vec<C>,
    /// History of `process_real_shift` (real input).
    rhist: Vec<f32>,
    /// The bins the response passes (`process_real_shift`).
    nzb: Vec<u32>,
}

impl Ols {
    /// `k` taps (odd), FFT size `l`; `resp(f)` = desired gain at f (cycles
    /// per sample, −0.5 … 0.5).
    pub(crate) fn new(l: usize, k: usize, resp: impl Fn(f64) -> C, key: Vec<u32>) -> Self {
        let mut planner = FftPlanner::<f32>::new();
        let fwd = planner.plan_fft_forward(l);
        let inv = planner.plan_fft_inverse(l);
        // frequency sampling at l points → impulse → k taps (Blackman) → FFT
        let mut d: Vec<C> = (0..l).map(|i| {
            let f = if i < l / 2 { i as f64 / l as f64 } else { i as f64 / l as f64 - 1.0 };
            resp(f)
        }).collect();
        inv.process(&mut d);
        let m = (k - 1) / 2;
        let mut h = vec![C::new(0.0, 0.0); l];
        for (j, hv) in h.iter_mut().enumerate().take(k) {
            let t = j as isize - m as isize;
            let src = d[(t.rem_euclid(l as isize)) as usize] / l as f32;
            let w = 0.42 - 0.5 * (2.0 * std::f64::consts::PI * j as f64 / (k - 1) as f64).cos() + 0.08 * (4.0 * std::f64::consts::PI * j as f64 / (k - 1) as f64).cos();
            *hv = src * w as f32;
        }
        fwd.process(&mut h);
        // (the delay of m samples is the filter's own, constant)
        Ols { l, k, hf: h, hist: vec![C::new(0.0, 0.0); k - 1], fwd, inv, key, out: Vec::new(), rhist: Vec::new(), nzb: Vec::new() }
    }
    /// Real input (`x(i)`, i < n: this call's samples), complex output
    /// shifted up by `shift` FFT bins (×e^{j2π·shift/L·i}, continuing from
    /// phase `ph0` cycles at i = 0) into `out[i]`. Two real blocks share one
    /// forward FFT (x_a + j·x_b; their spectra separated by symmetry); the
    /// shift is a rotation of the spectrum plus one phase per block. So the
    /// VSB filter, its input mapping and the move of the carrier cost one
    /// forward and two inverse FFTs per two blocks, no extra passes.
    pub(crate) fn process_real_shift(&mut self, n: usize, x: impl Fn(f32) -> f32 + Sync, xs: &[f32], shift: isize, ph0: f64, out: &mut [C]) {
        let (l, k) = (self.l, self.k);
        let step = l - (k - 1);
        let hl = k - 1;
        if self.rhist.len() != hl {
            self.rhist = vec![0.0; hl];
        }
        let rh = &self.rhist;
        // ext = rhist ++ x(xs): the history holds mapped values
        let at = |e: usize| -> f32 { if e < hl { rh[e] } else if e - hl < n { x(xs[e - hl]) } else { 0.0 } };
        if self.nzb.is_empty() {
            // bins above −100 dB of the peak
            let pk = self.hf.iter().map(|h| h.norm()).fold(0f32, f32::max);
            self.nzb = (0..l as u32).filter(|&q| self.hf[q as usize].norm() > pk * 1e-5).collect();
        }
        let nzb = &self.nzb;
        let (fwd, inv, hf) = (&self.fwd, &self.inv, &self.hf);
        let scr = fwd.get_inplace_scratch_len().max(inv.get_inplace_scratch_len());
        let sc = 1.0 / l as f32;
        let nb = n.div_ceil(step);
        let fsh = shift as f64 / l as f64; // cycles per sample
        let sh = shift.rem_euclid(l as isize) as usize;
        out[..n].par_chunks_mut(2 * step).enumerate().for_each(|(pi, o)| {
            let b0 = 2 * pi;
            scratch(&SCR_A, 3 * l, |buf| {
                let (z, rest) = buf.split_at_mut(l);
                let (ya, yb) = rest.split_at_mut(l);
                let (s0a, s0b) = (b0 * step, (b0 + 1) * step);
                let two = b0 + 1 < nb;
                if s0a >= hl && s0b + l <= hl + n {
                    // both blocks inside this call's input: straight loops
                    let (xa, xb) = (&xs[s0a - hl..s0a - hl + l], &xs[s0b - hl..s0b - hl + l]);
                    for ((v, &a), &b) in z.iter_mut().zip(xa).zip(xb) {
                        *v = C::new(x(a), x(b));
                    }
                } else {
                    for (j, v) in z.iter_mut().enumerate() {
                        *v = C::new(at(s0a + j), if two { at(s0b + j) } else { 0.0 });
                    }
                }
                with_scratch(scr, |sb| {
                    fwd.process_with_scratch(z, sb);
                    // per block: ×H, the shift, the block's phase
                    // e^{j2π(ph0 + fsh·(s0 − (k−1)))} (its first output sample
                    // is block position k − 1), the 1/L of the inverse FFT
                    let ca = cis64(ph0 + fsh * (s0a as f64 - hl as f64)) * sc;
                    let cb = cis64(ph0 + fsh * (s0b as f64 - hl as f64)) * sc;
                    // only the bins the filter passes (the VSB channel is
                    // ~40 % of them); the rest of the output spectrum is 0
                    ya.fill(C::new(0.0, 0.0));
                    yb.fill(C::new(0.0, 0.0));
                    for &q in nzb {
                        let q = q as usize;
                        let zq = z[q];
                        let zc = z[if q == 0 { 0 } else { l - q }].conj();
                        // spectra of the two real blocks
                        let xa = (zq + zc) * 0.5;
                        let xb = (zq - zc) * C::new(0.0, -0.5);
                        let mut d = q + sh;
                        if d >= l {
                            d -= l;
                        }
                        let h = hf[q];
                        ya[d] = xa * h * ca;
                        yb[d] = xb * h * cb;
                    }
                    inv.process_with_scratch(ya, sb);
                    if two {
                        inv.process_with_scratch(yb, sb);
                    }
                });
                let na = o.len().min(step);
                o[..na].copy_from_slice(&ya[k - 1..k - 1 + na]);
                if o.len() > step {
                    let nb2 = o.len() - step;
                    o[step..].copy_from_slice(&yb[k - 1..k - 1 + nb2]);
                }
            });
        });
        // the last k − 1 input samples
        let mut nh = Vec::with_capacity(hl);
        for e in n..n + hl {
            nh.push(at(e));
        }
        self.rhist = nh;
    }

    /// Filter `x`; the result lives in the filter's own buffer (kept
    /// from call to call: no new allocation every frame).
    fn process_ref(&mut self, x: &[C]) -> &[C] {
        let mut out = std::mem::take(&mut self.out);
        self.process_into(x, &mut out);
        self.out = out;
        &self.out
    }
    /// Filter `x` into `out` (resized to x.len(); a buffer kept by the
    /// caller is not cleared again). Each output block of `step` samples
    /// is one FFT block, built from the history and `x` directly.
    fn process_into(&mut self, x: &[C], out: &mut Vec<C>) {
        let (l, k) = (self.l, self.k);
        let step = l - (k - 1);
        let n = x.len();
        let hl = self.hist.len(); // = k − 1
        let hist = &self.hist;
        let (fwd, inv, hf) = (&self.fwd, &self.inv, &self.hf);
        let scr = fwd.get_inplace_scratch_len().max(inv.get_inplace_scratch_len());
        let sc = 1.0 / l as f32;
        out.resize(n, C::new(0.0, 0.0));
        out.par_chunks_mut(step).enumerate().for_each(|(b, o)| {
            let s0 = b * step; // in ext = hist ++ x
            scratch(&SCR_A, l, |buf| {
                let mut w = 0;
                if s0 < hl {
                    let src = &hist[s0..hl];
                    buf[..src.len()].copy_from_slice(src);
                    w = src.len();
                }
                let xs = s0.max(hl) - hl;
                let xe = (s0 + l - hl).min(n);
                if xe > xs {
                    buf[w..w + xe - xs].copy_from_slice(&x[xs..xe]);
                    w += xe - xs;
                }
                buf[w..].iter_mut().for_each(|v| *v = C::new(0.0, 0.0));
                with_scratch(scr, |sb| {
                    fwd.process_with_scratch(buf, sb);
                    for (v, h) in buf.iter_mut().zip(hf) {
                        *v *= *h * sc;
                    }
                    inv.process_with_scratch(buf, sb);
                });
                o.copy_from_slice(&buf[k - 1..k - 1 + o.len()]);
            });
        });
        // the last k − 1 samples of hist ++ x
        if n >= hl {
            self.hist.clear();
            self.hist.extend_from_slice(&x[n - hl..]);
        } else {
            let mut nh = self.hist[n..].to_vec();
            nh.extend_from_slice(x);
            self.hist = nh;
        }
    }
}

/// Crossfade over a block: `b[i]` becomes `a[i]` (the old filter's output)
/// fading linearly into `b[i]` (the new one's) from the first sample to the
/// last.
fn xfade(a: &[C], b: &mut [C]) {
    let n = a.len().min(b.len());
    if n == 0 {
        return;
    }
    let s = 1.0 / n as f32;
    for (i, (y, &x)) in b.iter_mut().zip(a).enumerate().take(n) {
        let u = (i + 1) as f32 * s;
        *y = x + (*y - x) * u;
    }
}

/// e^{j2π·ph} (ph in cycles, any size) in f32 without tables or
/// branches (loops over it vectorise): reduced to ±½ turn, sine and
/// cosine of the half angle (±π/2) by Taylor polynomials (to x¹³ / x¹⁴),
/// then the double-angle formulas. |error| < 1e-6.
#[inline(always)]
pub(crate) fn cis_fast(ph: f32) -> C {
    let x = ph - ph.round(); // −½ … ½ turn
    let h = x * std::f32::consts::PI; // half angle, ±π/2
    let h2 = h * h;
    let s = h * (1.0 + h2 * (-1.0 / 6.0 + h2 * (1.0 / 120.0 + h2 * (-1.0 / 5040.0 + h2 * (1.0 / 362_880.0 + h2 * (-1.0 / 39_916_800.0 + h2 * (1.0 / 6_227_020_800.0)))))));
    let c = 1.0 + h2 * (-0.5 + h2 * (1.0 / 24.0 + h2 * (-1.0 / 720.0 + h2 * (1.0 / 40_320.0 + h2 * (-1.0 / 3_628_800.0 + h2 * (1.0 / 479_001_600.0 + h2 * (-1.0 / 87_178_291_200.0)))))));
    C::new(c * c - s * s, 2.0 * s * c)
}

/// atan2(y, x) in f32 without branches or libm (loops over it
/// vectorise): atan of min/max by an odd polynomial on [0, 1] (Hastings,
/// |error| < 2e-5 rad), then the octant by selects. atan2(0, 0) = 0.
#[inline(always)]
fn atan2_fast(y: f32, x: f32) -> f32 {
    let (ax, ay) = (x.abs(), y.abs());
    let mx = ax.max(ay);
    let mn = ax.min(ay);
    let a = if mx > 0.0 { mn / mx } else { 0.0 };
    let s = a * a;
    let mut r = a * (0.999_866 + s * (-0.330_299_5 + s * (0.180_141 + s * (-0.085_133 + s * 0.020_835_1))));
    r = if ay > ax { std::f32::consts::FRAC_PI_2 - r } else { r };
    r = if x < 0.0 { std::f32::consts::PI - r } else { r };
    if y < 0.0 { -r } else { r }
}

/// Real ↓2 with an 11-tap half-band (the TV FM discriminator output, at
/// twice the video rate, to the video rate). `hist` = the last input
/// samples (10) and the phase (odd input count) from call to call; the
/// even / odd samples are split into two streams so the taps run as
/// register tiles.
fn decim2_real(x: &[f32], hist: &mut Vec<f32>) -> Vec<f32> {
    static H: OnceLock<Vec<f32>> = OnceLock::new();
    let h = H.get_or_init(|| design_lp(11, 0.25));
    let l = h.len();
    if hist.len() < l - 1 {
        *hist = vec![0.0; l - 1];
    }
    // ext = hist ++ x; outputs at ext positions p = l − 1, l + 1, …
    let mut ext = std::mem::take(hist);
    ext.extend_from_slice(x);
    let count = if ext.len() >= l { (ext.len() - l) / 2 + 1 } else { 0 };
    // streams: E[m] = ext[2m], O[m] = ext[2m + 1]
    let half = ext.len().div_ceil(2) + 1;
    let mut st = vec![0f32; 2 * half];
    for (m, pr) in ext.chunks(2).enumerate() {
        st[m] = pr[0];
        if pr.len() > 1 {
            st[half + m] = pr[1];
        }
    }
    // y[k] = Σ h[i] ext[2k + l − 1 − i]; j = l − 1 − i: ext[2k + j]
    let taps: Vec<(usize, f32)> = (0..l)
        .filter(|&i| h[i] != 0.0)
        .map(|i| {
            let j = l - 1 - i;
            ((j % 2) * half + j / 2, h[i])
        })
        .collect();
    let mut out = vec![0f32; count];
    fir_tiles(&mut out, &st, &taps);
    // keep the unconsumed tail: next output starts at ext position 2·count
    let keep_from = 2 * count;
    *hist = ext[keep_from.min(ext.len())..].to_vec();
    out
}

/// Phase accumulator for FM: `ph` (cycles, kept in 0…1) advanced by each
/// increment (|inc| < 1), the phases (f32, 0…1) appended to `out`.
#[inline]
pub(crate) fn fm_phases(ph: &mut f64, incs: impl Iterator<Item = f64>, out: &mut Vec<f32>) {
    let mut p = *ph;
    for inc in incs {
        p += inc;
        // (one correction is enough for |inc| < 1; no fmod)
        if p >= 1.0 {
            p -= 1.0;
        } else if p < 0.0 {
            p += 1.0;
        }
        out.push(p as f32);
    }
    *ph = p;
}

/// Phases (cycles, 0…1, f32) of `n` samples whose frequency steps once
/// per sound sample: `na` sound samples spread over the n (sample j uses
/// sound sample ⌊j·na/n⌋), `inc(i)` = the increment while sound sample i
/// lasts. Within a step the phase is a straight line (no serial sum:
/// vectorises). `ph` runs on from call to call.
pub(crate) fn stepped_phases(ph: &mut f64, n: usize, na: usize, inc: impl Fn(usize) -> f64, out: &mut Vec<f32>) {
    out.clear();
    if n == 0 {
        return;
    }
    let na = na.max(1);
    let ra = na as f64 / n as f64;
    // 1. the steps (sequential, one per sound sample: cheap): first sample
    // j0, the phase before it, the increment
    let mut segs: Vec<(usize, f64, f64)> = Vec::with_capacity(na + 1);
    let mut p = *ph;
    let mut j0 = 0usize;
    for i in 0..na {
        // samples j with ⌊j·ra⌋ = i
        let mut j1 = if i + 1 >= na { n } else { (((i + 1) as f64) / ra).ceil() as usize };
        while j1 > j0 && ((j1 - 1) as f64 * ra) as usize > i {
            j1 -= 1;
        }
        while j1 < n && (j1 as f64 * ra) as usize <= i {
            j1 += 1;
        }
        let d = inc(i);
        segs.push((j0, p, d));
        let v = p + d * (j1 - j0) as f64;
        p = v - v.floor();
        j0 = j1;
        if j0 >= n {
            break;
        }
    }
    *ph = p;
    // 2. the phases (the phase after each sample's increment: p + d·k for
    // the k-th (1-based) sample of its step), in parallel chunks
    out.resize(j0, 0.0);
    const T: usize = 16384;
    out.par_chunks_mut(T).enumerate().for_each(|(c, o)| {
        let a = c * T;
        // the step holding sample a
        let mut si = segs.partition_point(|sg| sg.0 <= a) - 1;
        for (jj, v) in o.iter_mut().enumerate() {
            let j = a + jj;
            while si + 1 < segs.len() && segs[si + 1].0 <= j {
                si += 1;
            }
            let (s0, p0, d) = segs[si];
            let x = p0 + d * (j - s0 + 1) as f64;
            *v = (x - x.floor()) as f32;
        }
    });
}

/// sin / cos table for oscillators (phase in cycles).
struct Lut(Vec<f32>);
impl Lut {
    fn get() -> &'static Lut {
        static L: OnceLock<Lut> = OnceLock::new();
        L.get_or_init(|| Lut((0..=4096).map(|i| (2.0 * std::f64::consts::PI * i as f64 / 4096.0).sin() as f32).collect()))
    }
    #[inline(always)]
    fn sin(&self, ph: f64) -> f32 {
        let p = (ph - ph.floor()) * 4096.0;
        let i = (p as usize).min(4095);
        let f = (p - i as f64) as f32;
        self.0[i] + (self.0[i + 1] - self.0[i]) * f
    }
    #[inline(always)]
    fn cis(&self, ph: f64) -> C {
        C::new(self.sin(ph + 0.25), self.sin(ph))
    }
}

/// e^{j2π(ph0 + f·i)} for i in 0..n, as a recurrence (renormalised).
pub(crate) fn phasors(ph0: f64, f: f64, n: usize, out: &mut Vec<C>) {
    out.clear();
    let mut p = C::new((2.0 * std::f64::consts::PI * ph0).cos() as f32, (2.0 * std::f64::consts::PI * ph0).sin() as f32);
    let st = C::new((2.0 * std::f64::consts::PI * f).cos() as f32, (2.0 * std::f64::consts::PI * f).sin() as f32);
    for i in 0..n {
        out.push(p);
        p *= st;
        if i % 512 == 511 {
            p /= p.norm();
        }
    }
}

/// Sub-block length of the band mixer.
pub(crate) const SB: usize = 64;

/// A carrier for the band mixer: e^{j2πf·j} for j < SB, and the step
/// from one sub-block to the next.
pub(crate) struct Osc {
    pub(crate) tab: [C; SB],
    /// j · tab[j]
    pub(crate) jtab: [C; SB],
    step: C,
}
impl Osc {
    pub(crate) fn new(f: f64) -> Self {
        let mut tab = [C::new(0.0, 0.0); SB];
        for (j, t) in tab.iter_mut().enumerate() {
            *t = cis64(f * j as f64);
        }
        let mut jtab = tab;
        for (j, t) in jtab.iter_mut().enumerate() {
            *t *= j as f32;
        }
        Osc { tab, jtab, step: cis64(f * SB as f64) }
    }
    /// Next block phasor, magnitude kept (renormalised against drift).
    #[inline]
    pub(crate) fn next(&self, p: C) -> C {
        let q = p * self.step;
        let n2 = q.norm_sqr();
        // first-order renormalisation towards |p|
        q * (1.5 - 0.5 * n2 / p.norm_sqr().max(1e-30))
    }
}

/// e^{j2π·ph} in f64, rounded to f32.
#[inline]
pub(crate) fn cis64(ph: f64) -> C {
    let w = 2.0 * std::f64::consts::PI * ph.rem_euclid(1.0);
    C::new(w.cos() as f32, w.sin() as f32)
}

/// Add impulse `(at, ph)` (start in band samples, phase) to the band
/// samples `o` that start at band sample `m0`: a decaying broadband burst
/// (6 τ long).
fn add_impulse(o: &mut [C], m0: usize, at: usize, ph: f64, a: f32, tau: f64) {
    let len = (tau * 6.0) as usize;
    let (s, e) = (at.max(m0), (at + len).min(m0 + o.len()));
    let lut = Lut::get();
    for m in s..e {
        let j = m - at;
        let k = (-(j as f64) / tau).exp() as f32;
        o[m - m0] += lut.cis(ph + 0.37 * j as f64) * (a * k);
    }
}

/// x[i] ×= e^{j2π(ph0 + f·i)}, in parallel blocks (block phasor × table:
/// vectorises).
#[cfg(test)]
fn rotate(x: &mut [C], ph0: f64, f: f64) {
    let os = Osc::new(f);
    x.par_chunks_mut(CH).enumerate().for_each(|(ci, o)| {
        let mut p = cis64(ph0 + f * (ci * CH) as f64);
        for blk in o.chunks_mut(SB) {
            rot_block(blk, p, &os.tab);
            p = os.next(p);
        }
    });
}

/// y += x · (p · tab), one sub-block.
#[inline]
pub(crate) fn mix_block(o: &mut [C], x: &[C], p: C, tab: &[C; SB]) {
    let n = o.len().min(x.len()).min(SB);
    let mut pt = [C::new(0.0, 0.0); SB];
    for j in 0..SB {
        pt[j] = p * tab[j];
    }
    let (o, x) = (&mut o[..n], &x[..n]);
    for j in 0..n {
        o[j] += x[j] * pt[j];
    }
}

/// y[j] += (a + b·j) · tab[j] for one block: a straight line (the sound
/// transmitters' linear interpolation) on a carrier, from the carrier
/// table and its j-weighted copy (`jtab[j]` = j · tab[j]).
#[inline]
pub(crate) fn mix_ramp(o: &mut [C], a: C, b: C, tab: &[C; SB], jtab: &[C; SB]) {
    let n = o.len().min(SB);
    let o = &mut o[..n];
    for j in 0..n {
        o[j] += a * tab[j] + b * jtab[j];
    }
}

/// 48 kHz sound with FM pre-emphasis τ (s; 0 = none): (1 + sτ) / (1 + sτ₂)
/// with the boost levelling off at 21 kHz (bilinear), unity at low
/// frequencies. `st` = (last input, last output).
pub(crate) fn preemph(a: &[f32], tau: f64, st: &mut (f32, f32)) -> Vec<f32> {
    if tau <= 0.0 {
        return a.to_vec();
    }
    let c = 2.0 * AUDIO_RATE;
    let t2 = 1.0 / (2.0 * std::f64::consts::PI * 21e3);
    let b0 = ((1.0 + c * tau) / (1.0 + c * t2)) as f32;
    let b1 = ((1.0 - c * tau) / (1.0 + c * t2)) as f32;
    let a1 = ((1.0 - c * t2) / (1.0 + c * t2)) as f32;
    a.iter()
        .map(|&x| {
            let y = b0 * x + b1 * st.0 - a1 * st.1;
            st.0 = x;
            st.1 = if y.is_finite() { y } else { 0.0 };
            st.1
        })
        .collect()
}

// ---------------------------------------------------------------------------
// Transmitters and receivers
// ---------------------------------------------------------------------------

// (the transmitters, `VideoTx` / `AudioTx`, are in `rf_tx`: shared with
// the radio-waves module's TX antennas)

struct Rx {
    ph_band: f64,
    // sound path
    dec: Option<(usize, Fir)>,
    chan: Option<Ols>,
    last: C,
    deemph: f32,
    hp: (f32, f32),
    agc: f32,
    alp: Fir,
    alp_key: u32,
    /// The FM discriminator's scale last block (NFM's full scale is half
    /// the filter width: a new width slides it over a block, no step).
    kd: f32,
    res_prev: [f32; 2],
    res_pos: f64,
    /// Squelch (`Squelch`): the gate's state.
    sq: Squelch,
    pow_db: f32,
    // TV path
    down: Vec<(Fir, usize)>,
    tv: Option<Ols>,
    peak: f32,
    /// Positive-modulation black-level AGC: the porch gate's flywheel (sync
    /// tip centre, samples into the line).
    gate: Option<f32>,
    fm_last: C,
    /// TV FM, ×4 band: ↓2 to twice the video rate.
    fm_pre: Fir,
    /// TV FM: history of the real ↓2 after the discriminator.
    fm_rhist: Vec<f32>,
    /// The 48 kHz-ish sound of the last frame (L, R).
    snd: (Vec<f32>, Vec<f32>),
    /// WFM stereo: pilot PLL (phase in cycles, frequency in cycles per
    /// sample, the I / Q products low-passed), the stereo state (pilot
    /// found), the L−R de-emphasis and the sharper audio low-pass.
    pll: (f64, f64),
    pll_iq: (f32, f32),
    /// The pilot level, averaged slowly (~5 Hz: noise alone stays well under the threshold).
    pll_lvl: f32,
    stereo: bool,
    deemph_d: f32,
    alp_st: Option<(u32, Fir, f32)>,
}

impl Rx {
    fn new(r: usize) -> Self {
        Rx {
            ph_band: 0.0,
            dec: None,
            chan: None,
            last: C::new(1.0, 0.0),
            deemph: 0.0,
            hp: (0.0, 0.0),
            agc: 0.05,
            alp: Fir::new(design_lp(63, 0.04)),
            alp_key: 0,
            res_prev: [0.0; 2],
            res_pos: 0.0,
            sq: Squelch::default(),
            pow_db: -200.0,
            down: down_chain(r),
            tv: None,
            peak: 0.1,
            gate: None,
            fm_last: C::new(1.0, 0.0),
            fm_pre: Fir::new(design_lp(23, 0.25)),
            fm_rhist: Vec::new(),
            snd: (Vec::new(), Vec::new()),
            pll: (0.0, 0.0),
            pll_iq: (0.0, 0.0),
            pll_lvl: 0.0,
            stereo: false,
            deemph_d: 0.0,
            alp_st: None,
            kd: 0.0,
        }
    }
}

// ---------------------------------------------------------------------------
// The module
// ---------------------------------------------------------------------------

pub struct Sdr {
    d: Desc,
    p: ParamSet,
    /// (v0.8.159) Per frame: each parameter key's index in `p` (see `process`).
    kix: HashMap<&'static str, usize>,
    std: Option<Standard>,
    /// Band rate / video rate.
    r: usize,
    vtx: Vec<VideoTx>,
    atx: Vec<AudioTx>,
    rx: [Rx; 3],
    a_hp: Vec<(f32, f32)>,
    band: Vec<C>,
    noise: Arc<Vec<C>>,
    multi_hist: Vec<C>,
    frame: u64,
    rows: Vec<Vec<u8>>,
    spec: Vec<u8>,
    /// The part of the band (fractions) each new row / the spectrum covers.
    covs: Vec<[f32; 2]>,
    spec_cov: [f32; 2],
    fft: Option<(usize, Arc<dyn Fft<f32>>, Vec<f32>)>,
    spurs: Vec<(f64, f64)>,
    /// The spurs summed into one periodic table (`SPUR_P` band samples; each
    /// spur's frequency on that period's grid, ~1 kHz steps): read like the
    /// noise table, one multiply-add per sample however many spurs.
    spur_tab: Arc<Vec<C>>,
    /// Fading phase (cycles): the fading rate integrated frame by frame, so
    /// turning the rate changes the speed of the swell instead of jumping
    /// it (rate × stream time leapt by Δrate × time).
    fade_t: f64,
    /// Time since the SDR started (s: the tuner's warm-up drift).
    t_on: f64,
    /// LO phase noise: the AR(1) phase (rad) and its random source.
    pn_phi: f64,
    pn_rng: crate::dsp::Rng,
    /// Noise salt (`Module::set_salt`): where the noise table is read,
    /// the impulses, the phase noise.
    salt: u64,
    /// Per-frame tables: phase-noise phasor and multipath echo gain per
    /// 64-sample block (kept: no allocation per frame).
    pn_tab: Vec<C>,
    mp_tab: Vec<C>,
    /// Band in: its alignment to this band, the aligned frame (when not
    /// taken as it is), its carrier phase (tuner error + residual offset).
    bin_align: band::Align,
    bin_buf: Vec<C>,
    ph_bin: f64,
}

/// Band in: the antenna input (a band cable), after the 16 transmitter inputs.
pub const BAND_IN: usize = NV + NA;
/// Band out: output 3.
pub const BAND_OUT: usize = 3;
/// What Band out carries (`band_out`).
pub const BAND_OUT_MODES: &[&str] = &["The transmitters (clean exciter output)", "What it receives (its ADC band, re-sent)"];

/// Inputs: Video 1–8, then Audio 1–8, then Band in. (Patches saved before
/// v0.8.30 had Video 1–3, Audio 1–6: `preset` maps their cable indices.)
const V_IN: [Port; NV + NA + 1] = [
    port("v1", "Video 1"),
    port("v2", "Video 2"),
    port("v3", "Video 3"),
    port("v4", "Video 4"),
    port("v5", "Video 5"),
    port("v6", "Video 6"),
    port("v7", "Video 7"),
    port("v8", "Video 8"),
    port("a1", "Audio 1"),
    port("a2", "Audio 2"),
    port("a3", "Audio 3"),
    port("a4", "Audio 4"),
    port("a5", "Audio 5"),
    port("a6", "Audio 6"),
    port("a7", "Audio 7"),
    port("a8", "Audio 8"),
    // (appended, v0.9: the key pairs it with Band out for bypass)
    band_port("band", "Band in"),
];

/// The input layout of patches saved before v0.8.30 (Video 1–3, Audio 1–6)
/// → today's input index.
pub fn legacy_input(i: usize) -> usize {
    if i < 3 { i } else { NV + (i - 3) }
}
const OUTS: [Port; 4] = [port("video", "Video out (RX 1)"), port("audio_l", "Audio L (RX 2)"), port("audio_r", "Audio R (RX 2 / 3)"), band_port("band", "Band out")];

impl Sdr {
    pub fn new(_std: &Standard) -> Self {
        let mut ps = vec![
            Param::float("start", "Band start", 0.0, 3000.0, 54.0, "MHz").in_group("Display"),
            Param::choice("rate", "Band width (CPU)", &["×2 video rate (28.6 MHz NTSC / 35.5 MHz PAL)", "×3 (43 / 53 MHz)", "×4 (57 / 71 MHz)"], 1).in_group("Display"),
            Param::choice("size", "Display size", &["Small", "Medium", "Large"], 1).in_group("Display"),
            Param::choice("fft", "FFT size", FFTS, 2).in_group("Display"),
            Param::int("avg", "FFT averaging", 1, 8, 2).in_group("Display"),
            Param::int("rows", "Waterfall rows per frame", 1, 4, 1).in_group("Display"),
            Param::float("db_lo", "Display min", -160.0, 0.0, -110.0, "dB").in_group("Display"),
            Param::float("db_hi", "Display max", -120.0, 20.0, -10.0, "dB").in_group("Display"),
            Param::choice("grad", "Colours", &["Classic", "Viridis", "Inferno", "Grey", "Green phosphor", "Ice"], 0).in_group("Display"),
            // a channel change retunes as a TV set does: the receivers'
            // frequencies and filters glide to the new channel's (UI side,
            // critically damped with this time constant; 0 = at once)
            Param::float("ch_glide", "Channel change glide", 0.0, 1000.0, 90.0, "ms").in_group("Display"),
            Param::log("zoom", "Zoom", 1.0, 256.0, 1.0, "×").in_group("Display"),
            Param::float("view", "View centre", 0.0, 1.0, 0.5, "").in_group("Display"),
            // zoomed in, the spectrum / waterfall are an FFT of the visible
            // span only (mixed down, decimated): finer bins, narrow signals
            // sharp; off = the whole band's FFT magnified
            Param::toggle("zoom_fft", "Zoomed FFT of the visible span", true).in_group("Display"),
            Param::float("noise", "Noise floor (whole band)", -140.0, 0.0, -55.0, "dBFS").in_group("Band"),
            Param::float("imp_rate", "Impulse noise rate", 0.0, 200.0, 0.0, "/s").in_group("Band"),
            Param::float("imp_db", "Impulse level", -60.0, 0.0, -10.0, "dBFS").in_group("Band"),
            Param::int("spurs", "Spurs (birdies)", 0, 16, 0).in_group("Band"),
            Param::float("spur_db", "Spur level", -120.0, -10.0, -70.0, "dBFS").in_group("Band"),
            Param::float("dc_db", "DC spike (LO leakage)", -140.0, -10.0, -140.0, "dBFS").in_group("Band"),
            Param::float("iq_db", "I/Q image", -140.0, -10.0, -140.0, "dB").in_group("Band"),
            Param::float("mp_us", "Multipath delay", 0.0, 20.0, 0.0, "µs").in_group("Band"),
            Param::float("mp_db", "Multipath level", -40.0, 0.0, -12.0, "dB").in_group("Band"),
            Param::float("mp_dop", "Multipath Doppler (moving echo)", -300.0, 300.0, 0.0, "Hz").in_group("Band"),
            Param::float("mp_flut", "Echo level flutter", 0.0, 1.0, 0.0, "").in_group("Band"),
            Param::log("mp_flut_hz", "Echo flutter rate", 0.1, 30.0, 2.0, "Hz").in_group("Band"),
            Param::float("fade", "Fading depth", 0.0, 30.0, 0.0, "dB").in_group("Band"),
            Param::log("fade_hz", "Fading rate", 0.01, 10.0, 0.3, "Hz").in_group("Band"),
            Param::float("rf_gain", "RF gain", -30.0, 40.0, 0.0, "dB").in_group("Band"),
            Param::int("adc_bits", "ADC bits", 4, 16, 12).in_group("Band"),
            Param::float("ppm", "Tuner frequency error", -100.0, 100.0, 0.0, "ppm").in_group("Tuner"),
            Param::float("drift", "Warm-up drift", -30.0, 30.0, 0.0, "ppm").in_group("Tuner"),
            Param::log("drift_s", "Warm-up time", 5.0, 900.0, 120.0, "s").in_group("Tuner"),
            Param::float("pn_deg", "LO phase noise (rms)", 0.0, 30.0, 0.0, "°").in_group("Tuner"),
            Param::log("pn_khz", "Phase-noise bandwidth", 0.1, 200.0, 5.0, "kHz").in_group("Tuner"),
            Param::float("ip3", "LNA IIP3 (40 = clean)", -40.0, 40.0, 40.0, "dBFS").in_group("Tuner"),
            Param::choice("aa", "Anti-alias filter", AA_MODES, 0).in_group("Tuner"),
            Param::float("aa_edge", "Anti-alias passband", 50.0, 100.0, 85.0, "%").in_group("Tuner"),
            Param::log("aa_slope", "Anti-alias roll-off", 0.5, 60.0, 6.0, "dB/MHz").in_group("Tuner"),
        ];
        // default transmitters (band start 54 MHz): VHF channels 2, 4, 5
        // (NTSC M band plan), sound transmitters in the 72–76 MHz gap
        // between channels 4 and 5 (land mobile / radio control in the real
        // band plan) — all inside the narrowest (×2) band
        // (V4–V8: channel 3, then 6 MHz steps above channel 5; outside the
        // ×2 band some of them, as a TX patched there can be dragged in)
        let vdef = [1.25f32, 13.25, 23.25, 7.25, 29.25, 35.25, 41.25, 47.25];
        for i in 1..=NV {
            let g = group(&format!("Video TX {i}"));
            ps.push(Param::float(key("v", i, "f"), label(format!("V{i} vision carrier")), 0.0, 72.0, vdef[i - 1], "MHz").in_group(g));
            ps.push(Param::choice(key("v", i, "mod"), label(format!("V{i} modulation")), TX_V_MODES, 0).in_group(g));
            ps.push(Param::float(key("v", i, "db"), label(format!("V{i} level")), -120.0, 0.0, -20.0, "dBFS").in_group(g));
            ps.push(Param::float(key("v", i, "dev"), label(format!("V{i} FM deviation")), 0.5, 12.0, 4.0, "MHz").in_group(g));
            ps.push(Param::choice(key("v", i, "snd"), label(format!("V{i} sound from")), SND, 0).in_group(g));
            ps.push(Param::float(key("v", i, "snd_db"), label(format!("V{i} sound level")), -40.0, 0.0, -10.0, "dB").in_group(g));
        }
        // (A7: in the gap too; A8: above channel 5's sound carrier)
        let adef = [18.3f32, 18.9, 19.5, 20.1, 20.7, 21.3, 21.9, 28.2];
        for j in 1..=NA {
            let g = group(&format!("Audio TX {j}"));
            ps.push(Param::float(key("a", j, "f"), label(format!("A{j} frequency")), 0.0, 72.0, adef[j - 1], "MHz").in_group(g));
            ps.push(Param::choice(key("a", j, "mod"), label(format!("A{j} modulation")), TX_A_MODES, 0).in_group(g));
            ps.push(Param::float(key("a", j, "db"), label(format!("A{j} level")), -120.0, 0.0, -30.0, "dBFS").in_group(g));
            ps.push(Param::float(key("a", j, "dev"), label(format!("A{j} FM deviation")), 0.5, 150.0, 75.0, "kHz").in_group(g));
            ps.push(Param::float(key("a", j, "depth"), label(format!("A{j} AM depth")), 0.0, 1.0, 0.8, "").in_group(g));
            ps.push(Param::choice(key("a", j, "emph"), label(format!("A{j} pre-emphasis (FM)")), EMPH, 2).in_group(g));
        }
        let rdef = [(1.25f32, 0usize, 0.0f32), (19.5, 3, 150.0), (20.1, 3, 150.0)];
        for r in 1..=3 {
            let g = group(&format!("RX {r}"));
            let (f, m, bw) = rdef[r - 1];
            ps.push(Param::float(key("rx", r, "f"), label(format!("RX {r} frequency")), 0.0, 72.0, f, "MHz").in_group(g));
            ps.push(Param::choice(key("rx", r, "mode"), label(format!("RX {r} mode")), RX_MODES, m).in_group(g));
            ps.push(Param::float(key("rx", r, "bw"), label(format!("RX {r} filter width")), 0.05, 400.0, bw, "kHz").in_group(g));
            ps.push(Param::float(key("rx", r, "tv_opp"), label(format!("RX {r} TV opposite-band cutoff")), 0.1, 3.0, 0.75, "MHz").in_group(g));
            ps.push(Param::float(key("rx", r, "tv_in"), label(format!("RX {r} TV in-band cutoff")), 1.0, 8.0, 4.2, "MHz").in_group(g));
            ps.push(Param::float(key("rx", r, "tv_dev"), label(format!("RX {r} TV FM deviation")), 0.5, 12.0, 4.0, "MHz").in_group(g));
            ps.push(Param::toggle(key("rx", r, "sql_on"), label(format!("RX {r} squelch")), false).in_group(g));
            ps.push(Param::float(key("rx", r, "sql"), label(format!("RX {r} squelch level")), -140.0, 0.0, -60.0, "dBFS").in_group(g));
            ps.push(Param::choice(key("rx", r, "emph"), label(format!("RX {r} de-emphasis (FM)")), EMPH, 2).in_group(g));
            ps.push(Param::log(key("rx", r, "agc_att"), label(format!("RX {r} AGC attack")), 0.1, 500.0, 5.0, "ms").in_group(g));
            ps.push(Param::log(key("rx", r, "agc_dec"), label(format!("RX {r} AGC decay")), 10.0, 5000.0, 300.0, "ms").in_group(g));
            ps.push(Param::float(key("rx", r, "pitch"), label(format!("RX {r} CW pitch")), 200.0, 1500.0, 700.0, "Hz").in_group(g));
            ps.push(Param::float(key("rx", r, "vol"), label(format!("RX {r} volume / gain")), 0.0, 4.0, 1.0, "×").in_group(g));
        }
        // RX 2 paired with RX 1: tuned the offset away from it (a TV's sound
        // carrier: 4.5 MHz M/N, 5.5 B/G, 6.0 I, 6.5 D/K/L; −6.5 L′)
        ps.push(Param::toggle("rx_pair", "RX 2 follows RX 1 (sound)", false).in_group("RX 2"));
        ps.push(Param::float("rx_pair_off", "RX 2 offset", -10.0, 10.0, 4.5, "MHz").in_group("RX 2"));
        // RX 3 paired with RX 2: a second sound carrier (two-carrier stereo,
        // e.g. German A2 / Zweikanalton: 242 kHz above the first)
        ps.push(Param::toggle("rx3_pair", "RX 3 follows RX 2 (2nd carrier)", false).in_group("RX 3"));
        ps.push(Param::float("rx3_pair_off", "RX 3 offset", -10.0, 10.0, 0.242, "MHz").in_group("RX 3"));
        // where Audio L / R come from: one stream (RX 2, split when it is
        // stereo) or two (RX 2 → L, RX 3 → R)
        ps.push(Param::choice("aout", "Audio L / R", AOUT, 0).in_group("Stereo"));
        // two audio inputs made one FM stereo stream (on the L input's TX)
        ps.push(Param::choice("st_l", "Stereo TX: L input", ST_L, 0).in_group("Stereo"));
        ps.push(Param::choice("st_r", "Stereo TX: R input", ST_R, 1).in_group("Stereo"));
        // (appended: the parameter order is kept for older patches)
        for r in 1..=3 {
            let g = group(&format!("RX {r}"));
            ps.push(Param::choice(key("rx", r, "tv_agc"), label(format!("RX {r} TV AGC (positive modulation)")), TV_AGC, 0).in_group(g));
        }
        // (appended, v0.9) the antenna jack (Band in) and the exciter
        // output (Band out) in absolute power: the power that reads 0 dBFS
        // at RF gain 0 dB (an SDR's ADC full scale referred to its antenna
        // input: about −10 dBm for a HackRF-class front end, whose damage
        // limit is −5 dBm), an external amplifier / attenuator in the
        // antenna lead, and what a 0 dBFS transmitter leaves Band out with
        // (the exciter's TX gain: a HackRF reaches 5–15 dBm at VHF; −10 dBm
        // by default so a direct cable from one SDR's Band out to another's
        // Band in reproduces the transmitters' dBFS)
        ps.push(Param::float("ant_fs_dbm", "Antenna input full scale (0 dBFS at RF gain 0)", -80.0, 20.0, -10.0, "dBm").in_group("Antenna"));
        ps.push(Param::float("ant_db", "Antenna input gain (external amp / attenuator)", -40.0, 40.0, 0.0, "dB").in_group("Antenna"));
        ps.push(Param::float("tx_fs_dbm", "Band out: level of a 0 dBFS transmitter", -80.0, 20.0, -10.0, "dBm").in_group("Antenna"));
        ps.push(Param::choice("band_out", "Band out carries", BAND_OUT_MODES, 0).in_group("Antenna"));
        let mut d = desc(
            "sdr",
            Category::Device,
            "SDR: a simulated radio band (29–71 MHz of spectrum, see Band width) with its spectrum and waterfall. Patch composite into Video 1–8 and sound (any signal) into Audio 1–8 to put them on the air (each input's modulation: the drop-down beside it); drag their markers along the band. RX 1 (Video out) and RX 2 (Audio L / R out) are receivers: drag their passbands (edges = filter width), pick the mode (TV AM-VSB / inverted VSB / DSB / FM, WFM, NFM, AM, DSB, USB, LSB, CW, RAW). RX 2 follows RX 1 (sound) keeps RX 2 at the offset knob's distance from RX 1, RX 3 follows RX 2 likewise; Audio L / R come from one stream (RX 2, split if stereo) or two (RX 2 -> L, RX 3 -> R); Stereo TX makes two Audio inputs one FM stereo broadcast. Wheel = zoom, right-drag = pan. Band settings add noise, impulses, spurs, DC spike, I/Q image, multipath, fading and ADC overload.",
            &V_IN,
            &OUTS,
            Some(0),
        );
        d.frame_only = true;
        d.modulatable = true;
        let p = ParamSet::new(ps);
        Sdr {
            d,
            p,
            kix: HashMap::new(),
            std: None,
            r: 3,
            vtx: (0..NV).map(|_| VideoTx::new(3)).collect(),
            atx: (0..NA).map(|_| AudioTx::new()).collect(),
            rx: [Rx::new(3), Rx::new(3), Rx::new(3)],
            a_hp: vec![(0.0, 0.0); NA],
            band: Vec::new(),
            noise: Arc::new(Vec::new()),
            multi_hist: Vec::new(),
            frame: 0,
            rows: Vec::new(),
            spec: Vec::new(),
            covs: Vec::new(),
            spec_cov: [0.0, 1.0],
            fft: None,
            spurs: Vec::new(),
            spur_tab: Arc::new(Vec::new()),
            fade_t: 0.0,
            t_on: 0.0,
            pn_phi: 0.0,
            pn_rng: crate::dsp::Rng(0x9E_77A5_0001),
            salt: 0,
            pn_tab: Vec::new(),
            mp_tab: Vec::new(),
            bin_align: band::Align::default(),
            bin_buf: Vec::new(),
            ph_bin: 0.0,
        }
    }
}

impl Sdr {
    /// The band of the last frame (the ADC's samples), for tests.
    #[cfg(test)]
    pub fn band_samples(&self) -> &[C] {
        &self.band
    }
}

/// Dev timing (SDRPROF=1): time since the last lap, appended.
/// Also feeds the performance log's sections (48…55) while it records.
fn tlap(t: &mut (std::time::Instant, String), name: &'static str) {
    const NAMES: [&str; 8] = ["inputs", "vtx", "atx", "band", "artefacts", "waterfall", "rx", "out"];
    const LOG: [&str; 8] = ["sdr inputs", "sdr video transmitters", "sdr sound transmitters", "sdr band mix", "sdr artefacts", "sdr waterfall", "sdr receivers", "sdr outputs"];
    let log = crate::prof::ON.load(std::sync::atomic::Ordering::Relaxed);
    if !prof_on() && !log {
        return;
    }
    let now = std::time::Instant::now();
    if log {
        if let Some(k) = NAMES.iter().position(|n| *n == name) {
            crate::prof::add(48 + k, LOG[k], (now - t.0).as_nanos() as u64);
        }
    }
    if prof_on() {
        t.1 += &format!(" {name} {:.1}", (now - t.0).as_secs_f64() * 1e3);
    }
    t.0 = now;
}

/// Period (band samples) of the spur table.
const SPUR_P: usize = 1 << 16;

/// Dev timing (`SDRPROF=1`): stage times per frame on stderr.
fn prof_on() -> bool {
    static P: OnceLock<bool> = OnceLock::new();
    *P.get_or_init(|| std::env::var_os("SDRPROF").is_some())
}

/// Mean |z|² (16 independent lanes: vectorises, unlike one running sum).
fn mean_pow(z: &[C]) -> f32 {
    let zf = as_f32(z);
    let full = zf.len() / 16 * 16;
    let mut acc = [0f32; 16];
    for c in zf[..full].chunks_exact(16) {
        let c: &[f32; 16] = c.try_into().unwrap();
        for i in 0..16 {
            acc[i] += c[i] * c[i];
        }
    }
    let tail: f32 = zf[full..].iter().map(|v| v * v).sum();
    (acc.iter().sum::<f32>() + tail) / z.len().max(1) as f32
}

/// `signal_to_audio` for the SDR's sound inputs: the same box average to
/// 48 kHz and 10 Hz DC block, summed in f32 lanes (vectorises; the shared
/// version sums each box in f64 in order, ~5× slower). Non-finite samples
/// count as 0.
pub(crate) fn sig_to_audio_fast(x: &[f32], na: usize, hp: &mut (f32, f32)) -> Vec<f32> {
    if na == 0 || x.is_empty() {
        return vec![0.0; na];
    }
    let step = x.len() as f64 / na as f64;
    let a = (-2.0 * std::f32::consts::PI * 10.0 / AUDIO_RATE as f32).exp();
    let (mut xp, mut yp) = *hp;
    // the segment means (independent: in parallel), then the high-pass
    // (serial, cheap: one step per sound sample)
    let means: Vec<f32> = (0..na)
        .into_par_iter()
        .with_min_len(64)
        .map(|i| {
            let j0 = ((i as f64 * step) as usize).min(x.len() - 1);
            let j1 = (((i + 1) as f64 * step) as usize).clamp(j0 + 1, x.len());
            let seg = &x[j0..j1];
            let mut lanes = [0f32; 8];
            let full = seg.len() / 8 * 8;
            for c in seg[..full].chunks_exact(8) {
                for k in 0..8 {
                    lanes[k] += if c[k].is_finite() { c[k] } else { 0.0 };
                }
            }
            let tail: f32 = seg[full..].iter().map(|v| if v.is_finite() { *v } else { 0.0 }).sum();
            (lanes.iter().sum::<f32>() + tail) / seg.len() as f32
        })
        .collect();
    let out = means
        .iter()
        .map(|&m| {
            let y = a * (yp + m - xp);
            xp = m;
            yp = y;
            y.clamp(-1.0, 1.0)
        })
        .collect();
    *hp = (xp, yp);
    out
}

/// dB → amplitude.
#[inline]
pub(crate) fn amp(db: f32) -> f32 {
    10f32.powf(db / 20.0)
}

impl Module for Sdr {
    fn desc(&self) -> &Desc {
        &self.d
    }
    fn params(&self) -> &ParamSet {
        &self.p
    }
    fn params_mut(&mut self) -> &mut ParamSet {
        &mut self.p
    }
    fn set_salt(&mut self, salt: u64) {
        self.salt = salt;
        self.pn_rng = crate::dsp::Rng(crate::dsp::salted(0x9E_77A5_0001, salt));
    }
    fn reset(&mut self, std: &Standard) {
        self.std = Some(std.clone());
        self.r = R_CHOICES[self.p.idx("rate").min(2)];
        let r = self.r;
        self.vtx = (0..NV).map(|_| VideoTx::new(r)).collect();
        self.atx = (0..NA).map(|_| AudioTx::new()).collect();
        self.rx = [Rx::new(r), Rx::new(r), Rx::new(r)];
        self.multi_hist.clear();
        self.t_on = 0.0;
        self.pn_phi = 0.0;
        self.bin_align.reset();
        self.ph_bin = 0.0;
        if self.noise.is_empty() {
            // one table for every SDR (built once: ~50 ms)
            static NOISE: OnceLock<Arc<Vec<C>>> = OnceLock::new();
            self.noise = NOISE
                .get_or_init(|| {
                    let mut rng = crate::dsp::Rng(0x5D_2BAD_5EED);
                    let s = std::f32::consts::FRAC_1_SQRT_2;
                    Arc::new((0..1 << 18).map(|_| C::new(rng.gauss() * s, rng.gauss() * s)).collect())
                })
                .clone();
        }
    }
    fn take_viz(&mut self) -> Option<Viz> {
        if self.rows.is_empty() {
            return None;
        }
        let std = self.std.as_ref()?;
        let fs = std.fs * self.r as f64;
        Some(Viz::Sdr {
            rows: std::mem::take(&mut self.rows),
            rate: (self.p.get("rows").max(1.0) as f64 * std.frame_rate) as f32,
            span_mhz: (fs / 1e6) as f32,
            start_mhz: self.p.get("start"),
            db: [self.p.get("db_lo"), self.p.get("db_hi")],
            grad: self.p.idx("grad") as u8,
            spec: self.spec.clone(),
            covs: std::mem::take(&mut self.covs),
            spec_cov: self.spec_cov,
            rx_db: [self.rx[0].pow_db, self.rx[1].pow_db, self.rx[2].pow_db],
            rx_st: self.rx.iter().enumerate().map(|(k, r)| (r.stereo as u8) << k).sum(),
        })
    }
    fn process(&mut self, io: &mut Io) {
        let Some(std) = self.std.clone() else { return };
        // band width changed: everything starts over at the new rate
        if R_CHOICES[self.p.idx("rate").min(2)] != self.r {
            self.reset(&std);
        }
        let r_band = self.r;
        let n = io.n;
        let nb = n * r_band;
        let fsv = std.fs;
        let fs = fsv * r_band as f64;
        let span = fs; // complex: the whole rate is spectrum
        let na = io.audio.0.len();
        // knobs once per frame (their jacks too)
        let pv: Vec<f32> = (0..self.p.0.len()).map(|i| io.pv(&self.p, i).at(0)).collect();
        // (v0.8.159) each key's parameter index from a map made from the parameter list this
        // frame (the first parameter of each key: the one the scan found), instead of a scan
        // of every parameter with string compares per read — the same values (`pv`)
        self.kix.clear();
        for (i, p) in self.p.0.iter().enumerate() {
            self.kix.entry(p.key).or_insert(i);
        }
        let kix = &self.kix;
        let g = |k: &str| -> f32 { kix.get(k).map(|&i| pv[i]).unwrap_or(0.0) };
        let gi = |k: &str| -> usize { g(k).round().max(0.0) as usize };
        // band offset (MHz in the band) → cycles per band sample, centre = 0
        let fband = |mhz: f32| -> f64 { ((mhz as f64 * 1e6).clamp(0.0, span) - span * 0.5) / fs };
        // the tuner's frequency error: every station moves by −(error) ×
        // the LO frequency (the band centre); warm-up drift approaches its
        // value exponentially
        self.t_on += n as f64 / fsv;
        let f_lo = (g("start") as f64 * 1e6 + span * 0.5).max(1.0);
        let drift_ppm = g("drift") as f64 * (1.0 - (-self.t_on / (g("drift_s") as f64).max(0.1)).exp());
        let lo_shift = -(g("ppm") as f64 + drift_ppm) * 1e-6 * f_lo / fs;
        // anti-alias filter: ideal (a transmitter beyond the band sits at its
        // edge) or real (it folds in, attenuated at its true frequency)
        let aa_real = gi("aa") == 1;
        let (aa_edge, aa_slope) = (g("aa_edge") as f64 * 0.01 * span * 0.5, g("aa_slope") as f64);
        // (cycles / band sample, amplitude factor) of a transmitter at `mhz`
        let ftx = |mhz: f32| -> (f64, f32) {
            if aa_real {
                let hz = mhz as f64 * 1e6 - span * 0.5;
                let over = (hz.abs() - aa_edge).max(0.0);
                let att = amp(-(aa_slope * over * 1e-6).min(140.0) as f32);
                (hz / fs + lo_shift, att)
            } else {
                (fband(mhz) + lo_shift, 1.0)
            }
        };

        let mut tprof = (std::time::Instant::now(), String::new());
        // ---- inputs
        let vin: Vec<Option<&[f32]>> = (0..NV).map(|i| io.input(i)).collect();
        let ins_a: Vec<Option<&[f32]>> = (0..NA).map(|j| io.input(NV + j)).collect();
        let ain: Vec<Option<Vec<f32>>> = self.a_hp.par_iter_mut().zip(ins_a.par_iter()).map(|(hp, x)| x.map(|x| sig_to_audio_fast(x, na, hp))).collect();

        // ---- fading gains (a slow irregular swell per transmitter)
        let fade_db = g("fade");
        let fade_hz = g("fade_hz") as f64;
        self.fade_t = (self.fade_t + fade_hz / std.frame_rate) % 1.0e6;
        let fade_of = |k: usize, t: f64| -> f32 {
            if fade_db <= 0.0 {
                return 1.0;
            }
            // two incommensurate sines per transmitter: an irregular swell
            let ph = hash01(k as u64 * 977) as f64;
            let s = 0.5 + 0.25 * (2.0 * std::f64::consts::PI * (t + ph)).sin() + 0.25 * (2.0 * std::f64::consts::PI * (1.618 * t + 2.0 * ph)).sin();
            amp(-fade_db * s as f32)
        };

        tlap(&mut tprof, "inputs");
        // ---- video transmitters → band-rate signals (carrier at fv)
        let vouts: Vec<Option<VOut>> = self
            .vtx
            .par_iter_mut()
            .enumerate()
            .map(|(i, tx)| {
                let v: &[f32] = vin[i]?;
                let k = i + 1;
                let modu = gi(fkey("v", k, "mod"));
                // (performance log: each transmitter's own time, 56…63)
                struct TxTime(std::time::Instant, usize);
                impl Drop for TxTime {
                    fn drop(&mut self) {
                        const N: [&str; 8] = ["sdr video tx 1", "sdr video tx 2", "sdr video tx 3", "sdr video tx 4", "sdr video tx 5", "sdr video tx 6", "sdr video tx 7", "sdr video tx 8"];
                        crate::prof::add(56 + self.1.min(7), N[self.1.min(7)], self.0.elapsed().as_nanos() as u64);
                    }
                }
                let _tt = TxTime(std::time::Instant::now(), i);
                let (fc, aa_att) = ftx(g(fkey("v", k, "f")));
                // (Band out: the transmitter's own frequency and level)
                let fcc = fband(g(fkey("v", k, "f")));
                let lc = amp(g(fkey("v", k, "db")));
                let level = lc * aa_att;
                let fade0 = tx.fade;
                let fade1 = fade_of(k, self.fade_t);
                tx.fade = fade1;
                let snd_src = gi(fkey("v", k, "snd"));
                let snd = if snd_src > 0 { ain.get(snd_src - 1).and_then(|a| a.as_ref()) } else { None };
                let snd_a = amp(g(fkey("v", k, "snd_db")));
                let set = rf_tx::VSet { modu, fc, fcc, level, lc, fade0, fade1, dev_mhz: g(fkey("v", k, "dev")), snd_a };
                Some(rf_tx::prepare_video(tx, v, snd, &set, &std, r_band, n))
            })
            .collect();

        tlap(&mut tprof, "vtx");
        // ---- sound transmitters: modulated at 1.536 MHz
        // stereo: two inputs as one stream on the L input's transmitter (the
        // R input's own transmitter is then off the air)
        let stp = stereo_pair(gi("st_l"), gi("st_r")).filter(|&(l, r)| ain[l].is_some() && ain[r].is_some());
        let aouts: Vec<Option<AOut>> = self
            .atx
            .par_iter_mut()
            .enumerate()
            .map(|(j, tx)| {
                if stp.is_some_and(|(_, r)| r == j) {
                    return None;
                }
                let a = ain[j].as_ref()?;
                let ar = stp.filter(|&(l, _)| l == j).and_then(|(_, r)| ain[r].as_ref());
                let k = j + 1;
                let modu = gi(fkey("a", k, "mod"));
                let level = amp(g(fkey("a", k, "db"))) * ftx(g(fkey("a", k, "f"))).1;
                let fade0 = tx.fade;
                let fade1 = fade_of(10 + k, self.fade_t);
                tx.fade = fade1;
                let tau = [0.0, 50e-6, 75e-6][gi(fkey("a", k, "emph")).min(2)];
                let set = rf_tx::ASet {
                    modu,
                    f: ftx(g(fkey("a", k, "f"))).0,
                    fcl: fband(g(fkey("a", k, "f"))),
                    level,
                    ac: amp(g(fkey("a", k, "db"))),
                    fade0,
                    fade1,
                    tau,
                    dev_khz: g(fkey("a", k, "dev")),
                    depth: g(fkey("a", k, "depth")),
                };
                Some(rf_tx::prepare_audio(tx, a, ar, &set, nb))
            })
            .collect();

        tlap(&mut tprof, "atx");
        // ---- Band in (the antenna jack): the cable's band brought into
        // this one (`band::Align`), in dBFS (`ant_fs_dbm` reads 0 dBFS),
        // mixed in below with the tuner's error (and the residual sub-bin
        // offset of a shifted band) like every station
        let c_band = band::centre_of(g("start") as f64, fsv, r_band);
        let aa_band = if aa_real { Aa::Real { edge_hz: aa_edge, slope_db_mhz: aa_slope } } else { Aa::Ideal };
        let mut bin_buf = std::mem::take(&mut self.bin_buf);
        let bin_src = io.band(BAND_IN);
        let bin_al = match bin_src {
            Some(b) => self.bin_align.run(b, n, std.spl, fsv, r_band, c_band, aa_band, &mut bin_buf),
            None => {
                self.bin_align.reset();
                Aligned::None
            }
        };
        let (bin_data, bin_res): (Option<&[C]>, f64) = match bin_al {
            Aligned::Direct { res_hz } => (bin_src.map(|b| &b.data[..]), res_hz),
            Aligned::Buffer { res_hz } => (Some(&bin_buf[..]), res_hz),
            Aligned::None => (None, 0.0),
        };
        let bin_k = amp(g("ant_db") - g("ant_fs_dbm"));
        let bin_f = bin_res / fs + lo_shift;
        let bin_osc = Osc::new(bin_f);
        let bin_rot = bin_f != 0.0;
        let bin_ph0 = self.ph_bin;
        self.ph_bin = if bin_data.is_some() { (bin_ph0 + bin_f * nb as f64).rem_euclid(1.0) } else { 0.0 };
        // ---- Band out: the frame to fill (patched only), at the exciter's
        // level; the clean transmitters are summed in the mixer below
        let tx_k = amp(g("tx_fs_dbm"));
        let bo_mode = gi("band_out").min(BAND_OUT_MODES.len() - 1);
        let mut bo: Option<&mut BandFrame> = io.band_out.get_mut(BAND_OUT).and_then(|b| b.take());
        if let Some(b) = bo.as_deref_mut() {
            b.centre_hz = c_band;
            b.fs = fs;
            b.r = r_band as u8;
        }
        let mut bo_clean: Option<&mut Vec<C>> = bo.as_deref_mut().filter(|_| bo_mode == 0).map(|b| {
            b.data.resize(nb, C::new(0.0, 0.0));
            &mut b.data
        });
        // ---- the band: every transmitter at its frequency, + artefacts
        let noise_a = amp(g("noise"));
        let noise = self.noise.clone();
        let frame = self.frame;
        if self.spurs.len() != gi("spurs") || (self.spur_tab.is_empty() && gi("spurs") > 0) {
            self.spurs = (0..gi("spurs")).map(|k| (hash01(k as u64 * 7919 + 3) as f64 - 0.5, hash01(k as u64 * 104_729 + 11) as f64)).collect();
            let sp = &self.spurs;
            self.spur_tab = Arc::new(
                (0..SPUR_P)
                    .into_par_iter()
                    .map(|j| {
                        sp.iter().fold(C::new(0.0, 0.0), |a, &(sf, sph)| {
                            let fq = (sf * SPUR_P as f64).round();
                            // (whole cycles per period: the table loops seamlessly)
                            a + cis64(sph + fq * j as f64 / SPUR_P as f64)
                        })
                    })
                    .collect(),
            );
        }
        let spur_tab = self.spur_tab.clone();
        let spur_a = amp(g("spur_db"));
        let dc = amp(g("dc_db"));
        self.band.resize(nb, C::new(0.0, 0.0));
        // multipath (echo delay in band samples; 0 = off)
        let d_mp = (g("mp_us") as f64 * 1e-6 * fs).round() as usize;
        let mp_on = d_mp > 0;
        // impulse noise: short broadband bursts (start, phase) this frame
        let imp_rate = g("imp_rate") as f64;
        let imp_a = amp(g("imp_db"));
        let imp_tau = 0.2e-6 * fs;
        let imps: Vec<(usize, f64)> = if imp_rate > 0.0 {
            let mean = imp_rate / std.frame_rate;
            let sl = self.salt;
            let count = (mean + (hash01((frame * 31 + 7) ^ sl) as f64 - 0.5) * 2.0 * mean.sqrt()).round().max(0.0) as usize;
            (0..count)
                .map(|k| ((hash01((frame * 1009 + k as u64 * 13) ^ sl) as f64 * nb as f64) as usize, hash01((frame * 7 + k as u64 * 101) ^ sl) as f64))
                .collect()
        } else {
            Vec::new()
        };
        // front end: RF gain, I/Q imbalance (image), DC spike, ADC clip + bits
        let gain = amp(g("rf_gain"));
        let iq = amp(g("iq_db"));
        let iq_on = g("iq_db") > -139.0;
        let bits = g("adc_bits").clamp(4.0, 16.0);
        let q = 2f32.powf(bits - 1.0);
        let inv_q = 1.0 / q; // (a power of two: exact)
        let iqs = if iq_on { iq } else { 0.0 };
        // LNA third-order distortion: y = x / (1 + |x|²/A²) (A = the input
        // third-order intercept as an amplitude: two tones of amplitude a
        // make 2f1 − f2 products of a³/A²); 40 dBFS = off
        let ip3_on = g("ip3") < 39.9;
        let ip3_c = 1.0 / (amp(g("ip3")) * amp(g("ip3")));
        // v + iq·conj(v), DC on I, clip, quantise (ties to even: one
        // vector instruction)
        let fe_tail = move |v: C| -> C {
            let re = (v.re * (1.0 + iqs) + dc).clamp(-1.0, 1.0);
            let im = (v.im * (1.0 - iqs)).clamp(-1.0, 1.0);
            C::new((re * q).round_ties_even() * inv_q, (im * q).round_ties_even() * inv_q)
        };
        // (two front ends, without and with the LNA's distortion: the choice
        // is made outside the sample loops, which then vectorise)
        let fe0 = move |y: C| -> C { fe_tail(y * gain) };
        let fe1 = move |y: C| -> C {
            let v = y * gain;
            fe_tail(v * (1.0 / (1.0 + ip3_c * v.norm_sqr())))
        };
        // the front end over a run: out[j] = fe(x[j] · pr) (pr = None: no
        // phase noise)
        let fe_run = |o: &mut [C], x: Option<&[C]>, pr: Option<C>| {
            macro_rules! run {
                ($fe:expr) => {
                    match (x, pr) {
                        (Some(x), Some(p)) => o.iter_mut().zip(x).for_each(|(y, v)| *y = $fe(*v * p)),
                        (Some(x), None) => o.iter_mut().zip(x).for_each(|(y, v)| *y = $fe(*v)),
                        (None, Some(p)) => o.iter_mut().for_each(|y| *y = $fe(*y * p)),
                        (None, None) => o.iter_mut().for_each(|y| *y = $fe(*y)),
                    }
                };
            }
            if ip3_on {
                run!(fe1)
            } else {
                run!(fe0)
            }
        };
        let nbf = nb as f32;
        let fnb_u = frame * nb as u64;
        // LO phase noise: one phase per 64-sample block, AR(1) (first-order
        // low-pass noise of the given bandwidth and rms), as phasors
        let pn_deg = g("pn_deg") as f64;
        let pn_on = pn_deg > 0.0;
        let nblk = nb.div_ceil(SB) + 1;
        let mut pn_tab = std::mem::take(&mut self.pn_tab);
        if pn_on {
            let rho = (-2.0 * std::f64::consts::PI * g("pn_khz") as f64 * 1e3 * SB as f64 / fs).exp();
            let sig = pn_deg.to_radians() * (1.0 - rho * rho).sqrt();
            pn_tab.clear();
            for _ in 0..nblk {
                self.pn_phi = rho * self.pn_phi + sig * self.pn_rng.gauss() as f64;
                pn_tab.push(C::new(self.pn_phi.cos() as f32, self.pn_phi.sin() as f32));
            }
        }
        let pn_tab_r = &pn_tab;
        // Band out's clean sum: when every transmitter's received carrier is
        // its clean one (no fading, ideal anti-alias filter, no tuner error:
        // the same frequency, phase and level) the received sum is it — the
        // band after the transmitters less the noise (exact to ~1e-7 of the
        // band's level; nothing of the receive path changes); otherwise the
        // transmitters are mixed a second time with their clean carriers
        // (only while Band out is patched)
        let same_v = |v: &VOut| {
            v.a0 == v.ac
                && v.a1 == v.ac
                && match &v.u {
                    Sig::Fm { starts, starts_c, fc, fcc, .. } => fc == fcc && starts == starts_c,
                    Sig::Up(_) => v.f == v.fcl && v.ph == v.phc,
                }
        };
        let same_a = |a: &AOut| a.a0 == a.ac && a.a1 == a.ac && a.f == a.fcl && a.ph == a.phc;
        let fast = bo_clean.is_some() && vouts.iter().flatten().all(same_v) && aouts.iter().flatten().all(same_a);
        let clean = bo_clean.is_some() && !fast;
        // per-carrier oscillator tables (built once per frame)
        let mixer = rf_tx::Mixer::new(&vouts, &aouts, clean, nb);
        let n_up = mixer.n_up(rf_tx::Sel::All);
        let salt = self.salt;
        // one chunk of the band (`o2`: Band out's clean sum for it)
        let mix_chunk = |ci: usize, o: &mut [C], mut o2: Option<&mut [C]>| {
            let m0 = ci * CH;
            let len = o.len();
            // the deferred interpolations of this chunk, side by side
            scratch(&SCR_A, n_up.max(1) * len, |vb| {
                let mut cm = mixer.chunk(ci, len, vb, rf_tx::Sel::All);
                let mut bpp = cis64(bin_ph0 + bin_f * m0 as f64);
                // thermal noise: the table at a random place per chunk and frame
                let nl = noise.len();
                let noff = (hash01(frame << 20 ^ ci as u64 ^ salt) * nl as f32) as usize % nl;
                // one pass: per block of SB samples everything is summed in
                // `acc` (registers / L1), then the front end, one store
                for (bi, ob) in o.chunks_mut(SB).enumerate() {
                    let m = m0 + bi * SB;
                    let bl = ob.len();
                    let mut acc = [C::new(0.0, 0.0); SB];
                    let acc = &mut acc[..bl];
                    let mut acc2 = [C::new(0.0, 0.0); SB];
                    let acc2 = &mut acc2[..bl];
                    let ns = (noff + bi * SB) % nl;
                    if ns + bl <= nl {
                        for (y, z) in acc.iter_mut().zip(&noise[ns..ns + bl]) {
                            *y = *z * noise_a;
                        }
                    } else {
                        for (j, y) in acc.iter_mut().enumerate() {
                            *y = noise[(ns + j) % nl] * noise_a;
                        }
                    }
                    let tfrac = (m + SB / 2) as f32 / nbf;
                    // the transmitters (video: u · carrier, block phasor ×
                    // table, fade ramp; sound: a straight line between the
                    // exact values at the block ends on the carrier)
                    cm.block(acc, acc2, m, bi, bl, tfrac);
                    if fast {
                        // (the transmitters as received = clean: less the noise)
                        if ns + bl <= nl {
                            for ((y, x), z) in acc2.iter_mut().zip(acc.iter()).zip(&noise[ns..ns + bl]) {
                                *y = *x - *z * noise_a;
                            }
                        } else {
                            for (j, (y, x)) in acc2.iter_mut().zip(acc.iter()).enumerate() {
                                *y = *x - noise[(ns + j) % nl] * noise_a;
                            }
                        }
                    }
                    // Band out: the clean sum, at the exciter's level
                    if let Some(o2) = o2.as_mut() {
                        for (y, v) in o2[bi * SB..bi * SB + bl].iter_mut().zip(acc2.iter()) {
                            *y = *v * tx_k;
                        }
                    }
                    // Band in: the antenna's band, with the tuner error
                    if let Some(bd) = bin_data {
                        let x = &bd[m..m + bl];
                        if bin_rot {
                            mix_block(acc, x, bpp * bin_k, &bin_osc.tab);
                            bpp = bin_osc.next(bpp);
                        } else {
                            for (y, v) in acc.iter_mut().zip(x) {
                                *y += *v * bin_k;
                            }
                        }
                    }
                    // spurs: fixed carriers (their sum, from the periodic
                    // table at this band sample's place in it)
                    if !spur_tab.is_empty() {
                        let s0 = ((fnb_u + m as u64) % SPUR_P as u64) as usize;
                        if s0 + bl <= SPUR_P {
                            for (y, t) in acc.iter_mut().zip(&spur_tab[s0..s0 + bl]) {
                                *y += *t * spur_a;
                            }
                        } else {
                            for (j, y) in acc.iter_mut().enumerate() {
                                *y += spur_tab[(s0 + j) % SPUR_P] * spur_a;
                            }
                        }
                    }
                    if mp_on {
                        ob.copy_from_slice(acc);
                    } else {
                        // impulses, the LO's phase noise (on everything that
                        // came in) and the front end before the one store
                        for &(iat, iph) in &imps {
                            add_impulse(acc, m, iat, iph, imp_a, imp_tau);
                        }
                        fe_run(ob, Some(acc), pn_on.then(|| pn_tab_r[m / SB]));
                    }
                }
            });
        };
        match bo_clean.as_deref_mut() {
            Some(d) => self.band.par_chunks_mut(CH).zip(d.par_chunks_mut(CH)).enumerate().for_each(|(ci, (o, o2))| mix_chunk(ci, o, Some(o2))),
            None => self.band.par_chunks_mut(CH).enumerate().for_each(|(ci, o)| mix_chunk(ci, o, None)),
        }
        tlap(&mut tprof, "band");
        // the transmitters' frame buffers go back for the next frame
        drop(mixer);
        rf_tx::recycle(&mut self.vtx, vouts);
        if mp_on {
            // multipath: an echo of the whole band, then impulses and the
            // front end, in a pass of their own after the mixer (the echo
            // reads back d samples). In place, one pass per chunk: each chunk
            // keeps the d raw samples before it — the previous chunk's tail,
            // or the last frame's — then runs backwards, so the samples it
            // reads d back are still raw; impulses and the front end follow
            // in the same pass.
            let a = amp(g("mp_db"));
            // a moving reflector: the echo's carrier Doppler-shifted (its
            // notches sweep across the band) and its level fluttering — one
            // complex gain per 64-sample block, in stream time
            let (dop, flut, flut_hz) = (g("mp_dop") as f64, g("mp_flut") as f64, g("mp_flut_hz") as f64);
            let mp_move = dop != 0.0 || flut > 0.0;
            let mut mp_tab = std::mem::take(&mut self.mp_tab);
            if mp_move {
                mp_tab.clear();
                let tw = std::f64::consts::TAU;
                for b in 0..nblk {
                    let t = (fnb_u + (b * SB) as u64) as f64 / fs;
                    let lv = a as f64 * (1.0 + flut * (tw * flut_hz * t).sin()).max(0.0);
                    let ph = (dop * t).rem_euclid(1.0) * tw;
                    mp_tab.push(C::new((lv * ph.cos()) as f32, (lv * ph.sin()) as f32));
                }
            }
            let mp_tab_r = &mp_tab;
            let mut hist = std::mem::take(&mut self.multi_hist);
            hist.resize(d_mp, C::new(0.0, 0.0));
            let band = &self.band;
            let nch = nb.div_ceil(CH);
            let tails: Vec<Vec<C>> = (0..nch)
                .map(|c| {
                    let m0 = c * CH;
                    (0..d_mp).map(|j| {
                        // raw sample m0 − d + j (from the last frame before 0)
                        let g = m0 as isize - d_mp as isize + j as isize;
                        if g >= 0 { band[g as usize] } else { hist[(d_mp as isize + g) as usize] }
                    }).collect()
                })
                .collect();
            let new_hist: Vec<C> = band[nb.saturating_sub(d_mp)..].to_vec();
            self.band.par_chunks_mut(CH).enumerate().for_each(|(c, o)| {
                let len = o.len();
                let m0 = c * CH;
                if mp_move {
                    // backwards, one constant gain per 64-sample block of
                    // the band (global block grid)
                    let mut e = len;
                    while e > 0 {
                        let s0 = ((m0 + e - 1) / SB * SB).max(m0) - m0;
                        let gk = mp_tab_r[(m0 + s0) / SB];
                        for k in (s0..e).rev() {
                            let prev = if k >= d_mp { o[k - d_mp] } else { tails[c][k] };
                            o[k] += prev * gk;
                        }
                        e = s0;
                    }
                } else {
                    for k in (0..len).rev() {
                        let prev = if k >= d_mp { o[k - d_mp] } else { tails[c][k] };
                        o[k] += prev * a;
                    }
                }

                for &(at, ph) in &imps {
                    add_impulse(o, m0, at, ph, imp_a, imp_tau);
                }
                // the LO's phase noise (after the echo: it is in the
                // receiver) and the front end, one pass
                if pn_on {
                    // per 64-sample block of the band: one phasor
                    let mut a0 = 0;
                    while a0 < len {
                        let e = ((m0 + a0) / SB * SB + SB - m0).min(len);
                        let pr = pn_tab_r[(m0 + a0) / SB];
                        fe_run(&mut o[a0..e], None, Some(pr));
                        a0 = e;
                    }
                } else {
                    fe_run(o, None, None);
                }
            });
            self.multi_hist = if new_hist.len() == d_mp { new_hist } else { let mut h = hist[new_hist.len()..].to_vec(); h.extend_from_slice(&new_hist); h };
            self.mp_tab = mp_tab;
        } else {
            self.multi_hist.clear();
        }
        self.pn_tab = pn_tab;
        self.bin_buf = bin_buf;
        // Band out, second choice: the ADC's band (everything received and
        // added), re-sent at the exciter's level
        if let Some(b) = bo.filter(|_| bo_mode == 1) {
            b.data.resize(nb, C::new(0.0, 0.0));
            b.data.par_chunks_mut(CH).zip(self.band.par_chunks(CH)).for_each(|(o, x)| {
                for (y, v) in o.iter_mut().zip(x) {
                    *y = *v * tx_k;
                }
            });
        }
        tlap(&mut tprof, "artefacts");
        // ---- waterfall rows
        let nfft = 1024usize << gi("fft").min(3);
        if self.fft.as_ref().is_none_or(|f| f.0 != nfft) {
            let plan = FftPlanner::<f32>::new().plan_fft_forward(nfft);
            // Nuttall window
            let w: Vec<f32> = (0..nfft)
                .map(|i| {
                    let x = 2.0 * std::f64::consts::PI * i as f64 / (nfft - 1) as f64;
                    (0.355768 - 0.487396 * x.cos() + 0.144232 * (2.0 * x).cos() - 0.012604 * (3.0 * x).cos()) as f32
                })
                .collect();
            self.fft = Some((nfft, plan, w));
        }
        let (_, plan, win) = self.fft.as_ref().unwrap();
        let wsum: f32 = win.iter().sum();
        let nrows = gi("rows").clamp(1, 4);
        let avg = gi("avg").clamp(1, 8);
        let (lo, hi) = (g("db_lo"), g("db_hi").max(g("db_lo") + 1.0));
        let band = &self.band;
        // zoomed FFT: the visible span mixed down and decimated by D
        // (≈ zoom / 1.25, so the view sits inside the clean middle of the
        // decimated band), as long as nfft · D samples fit in the frame
        let zoom = g("zoom").clamp(1.0, 256.0) as f64;
        let zd = if gi("zoom_fft") == 1 && zoom >= 2.0 { zoom_plan(zoom / 1.25, nb / nfft.max(1)) } else { None };
        let (cov, rows): ([f32; 2], Vec<Vec<u8>>) = match zd {
            Some((dc, dfir)) => {
                let d = (dc * dfir) as f64;
                let half = 0.5 / zoom;
                let c = (g("view") as f64).clamp(half, 1.0 - half);
                // (the coverage, inside the band: its centre may move off
                // the view's at the band's ends)
                let c = c.clamp(0.5 / d, 1.0 - 0.5 / d);
                let cov = [(c - 0.5 / d) as f32, (c + 0.5 / d) as f32];
                let fir = zoom_fir(dfir);
                let droop = zoom_droop(nfft, dc, dfir, &fir);
                let need = zoom_need(nfft, dc, dfir, fir.len());
                // every (row, average) FFT in parallel (each decimates up
                // to ~10⁶ samples), then summed per row
                let pw: Vec<Vec<f32>> = (0..nrows * avg)
                    .into_par_iter()
                    .map(|ra| {
                        let s = (ra * nb) / (nrows * avg);
                        let s = s.min(nb.saturating_sub(need));
                        let mut buf = zoom_decimate(band, s, need, c - 0.5, dc, dfir, &fir, nfft);
                        for (v, w) in buf.iter_mut().zip(win.iter()) {
                            *v *= *w;
                        }
                        with_scratch(plan.get_inplace_scratch_len(), |sb| plan.process_with_scratch(&mut buf, sb));
                        buf.iter().map(|v| v.norm_sqr()).collect()
                    })
                    .collect();
                let rows = (0..nrows)
                    .map(|r| {
                        let mut acc = vec![0f32; nfft];
                        for a in 0..avg {
                            for (o, v) in acc.iter_mut().zip(&pw[r * avg + a]) {
                                *o += v;
                            }
                        }
                        (0..nfft)
                            .map(|i| {
                                let k = (i + nfft / 2) % nfft;
                                let db = 10.0 * (acc[k] / avg as f32 / (wsum * wsum) / droop[i]).max(1e-30).log10();
                                (((db - lo) / (hi - lo)).clamp(0.0, 1.0) * 255.0) as u8
                            })
                            .collect::<Vec<u8>>()
                    })
                    .collect();
                (cov, rows)
            }
            None => (
                [0.0, 1.0],
                (0..nrows)
            .into_par_iter()
            .map(|r| {
                let mut acc = vec![0f32; nfft];
                for a in 0..avg {
                    let s = ((r * avg + a) * nb) / (nrows * avg);
                    let s = s.min(nb.saturating_sub(nfft));
                    let mut buf: Vec<C> = (0..nfft).map(|i| band.get(s + i).copied().unwrap_or_default() * win[i]).collect();
                    with_scratch(plan.get_inplace_scratch_len(), |sb| plan.process_with_scratch(&mut buf, sb));
                    for (o, v) in acc.iter_mut().zip(&buf) {
                        *o += v.norm_sqr();
                    }
                }
                // fft-shift: low frequencies (band start) on the left
                (0..nfft)
                    .map(|i| {
                        let k = (i + nfft / 2) % nfft;
                        let db = 10.0 * (acc[k] / avg as f32 / (wsum * wsum)).max(1e-30).log10();
                        (((db - lo) / (hi - lo)).clamp(0.0, 1.0) * 255.0) as u8
                    })
                    .collect()
            })
            .collect(),
            ),
        };
        self.covs.extend(std::iter::repeat_n(cov, rows.len()));
        self.spec_cov = cov;
        self.spec = rows.last().cloned().unwrap_or_default();
        self.rows.extend(rows);
        if self.rows.len() > 64 {
            let d = self.rows.len() - 64;
            self.rows.drain(..d);
            self.covs.drain(..d.min(self.covs.len()));
        }

        tlap(&mut tprof, "waterfall");
        // ---- receivers
        let gk = |k: &str| g(k);
        // a receiver nobody listens to is not run: RX 1 when Video out is
        // unpatched, RX 2 / RX 3 when the audio output(s) they feed are
        // (the sound is only on Audio L / R: nothing rides with Video out)
        let used = |k: usize| io.used.get(k).copied().unwrap_or(true);
        let two = gi("aout") == 1;
        let run1 = used(0);
        let run = [run1, if two { used(1) } else { used(1) || used(2) }, two && used(2)];
        let RxSetOut { out1, l, r } = run_rx_set(&mut self.rx, &gk, &fband, run, &self.band, fs, r_band, n, na, &std);
        tlap(&mut tprof, "rx");
        // Video out: RX 1 (composite, or its sound as a signal)
        if let Some(o) = io.outs.get_mut(0).filter(|o| o.len() >= n && run1) {
            match out1 {
                RxOut::Video(v) => o[..n].copy_from_slice(&v[..n]),
                RxOut::Sound(l, _) => {
                    let mut prev = self.rx[0].res_prev[0];
                    audio_to_signal(&l, &mut prev, &mut o[..n]);
                }
            }
        }
        for (k, a) in [&l, &r].into_iter().enumerate() {
            if !used(1 + k) {
                continue;
            }
            if let Some(o) = io.outs.get_mut(1 + k).filter(|o| o.len() >= n) {
                let mut prev = self.rx[1].snd.0.last().copied().unwrap_or(0.0);
                if k == 1 {
                    prev = self.rx[1].snd.1.last().copied().unwrap_or(0.0);
                }
                audio_to_signal(a, &mut prev, &mut o[..n]);
            }
        }
        self.rx[1].snd = (l, r);
        // no programme audio with Video out: a TV plays the SDR's sound only
        // through its Audio inputs (cables from Audio L / R)
        *io.audio = (vec![0.0; na], vec![0.0; na]);
        tlap(&mut tprof, "out");
        if prof_on() {
            eprintln!("sdr:{}", tprof.1);
        }
        self.frame += 1;
    }
    fn as_any(&mut self) -> &mut dyn std::any::Any {
        self
    }
}

/// WFM stereo decoder front: a PLL on the 19 kHz pilot of the
/// discriminator output `d` (rate `r1`). Hysteresis on the pilot level
/// (its in-phase part averaged at ~5 Hz: on above 3 %, off under 2 % of full
/// deviation; the pilot is 10 %) sets `rx.stereo`; while
/// on, returns L − R: `d` × 2 sin 2φ (the 38 kHz subcarrier, locked to
/// twice the pilot), still to be low-passed with L + R. Mono: None, and
/// `d` is left as it is.
fn stereo_pilot(rx: &mut Rx, d: &[f32], r1: f64) -> Option<Vec<f32>> {
    let f0 = 19e3 / r1;
    if rx.pll.1 == 0.0 {
        rx.pll.1 = f0;
    }
    // loop: natural frequency 30 Hz, damping 0.7; I / Q low-pass 300 Hz
    let wn = 2.0 * std::f64::consts::PI * 30.0 / r1;
    let (k1, k2) = (2.0 * 0.7 * wn / (2.0 * std::f64::consts::PI), wn * wn / (2.0 * std::f64::consts::PI));
    let a = (2.0 * std::f64::consts::PI * 300.0 / r1) as f32;
    let (mut ph, mut fr) = rx.pll;
    let (mut li, mut lq) = rx.pll_iq;
    let mut lvl = rx.pll_lvl;
    let b = (2.0 * std::f64::consts::PI * 5.0 / r1) as f32;
    let mut sub = Vec::with_capacity(d.len());
    for &x in d {
        let (s, c) = (2.0 * std::f64::consts::PI * ph).sin_cos();
        // pilot A sin θ: x sin φ → A/2 cos(θ−φ), x cos φ → A/2 sin(θ−φ)
        li += a * (x * s as f32 - li);
        lq += a * (x * c as f32 - lq);
        let e = (lq / (li * li + lq * lq).sqrt().max(1e-6)) as f64;
        fr = (fr + k2 * e).clamp(f0 * 0.99, f0 * 1.01);
        // the 38 kHz subcarrier: sin 2φ = 2 sin φ cos φ
        sub.push((4.0 * s * c) as f32);
        ph = (ph + fr + k1 * e).rem_euclid(1.0);
        lvl += b * (li - lvl);
    }
    rx.pll = (ph, fr);
    rx.pll_iq = (li, lq);
    rx.pll_lvl = lvl;
    let level = 2.0 * lvl.max(0.0);
    rx.stereo = if rx.stereo { level > 0.02 } else { level > 0.03 };
    rx.stereo.then(|| d.iter().zip(&sub).map(|(x, s)| x * s).collect())
}

/// A receiver's settings for this frame.
struct RxP {
    f: f64,
    mode: usize,
    bw: f64,
    opp: f64,
    inb: f64,
    tv_dev: f64,
    sql: Option<f32>,
    tau: f64,
    att: f64,
    dec: f64,
    pitch: f64,
    vol: f32,
    /// Positive-modulation TV AGC detector: 0 black level (back porch,
    /// gated, fast), 1 peak white (slow). See `TV_AGC`.
    tv_agc: usize,
}

enum RxOut {
    Video(Vec<f32>),
    Sound(Vec<f32>, Vec<f32>),
}

/// A receiver's squelch, as software SDRs (SDR#, SDR++, GNU Radio's power
/// squelch) and FM radios behave:
/// * the channel power (after the channel filter) is measured continuously
///   — a one-pole average, `SQ_AVG_S` — not per frame;
/// * it opens as soon as the power reaches the level and closes
///   `SQ_HYST_DB` (3 dB) below it (hysteresis: a signal sitting on the level
///   does not chatter);
/// * closing waits a *tail*: short after a strong signal, long after a
///   weak one (Motorola's noise squelch: ~30 ms at 20 dB above, ~200 ms near
///   the threshold) — the burst of noise heard at the end of a transmission,
///   and no chopping on a fluttering weak one;
/// * the gain ramps (raised cosine, `SQ_RAMP_S`) instead of switching.
#[derive(Clone, Copy, Default)]
pub(crate) struct Squelch {
    /// Smoothed channel power (linear), open, tail samples left, gain ramp
    /// (0…1), level above the threshold while open (dB, smoothed).
    pow: f32,
    open: bool,
    hang: u32,
    ramp: f32,
    margin: f32,
}

const SQ_AVG_S: f64 = 0.004;
const SQ_RAMP_S: f64 = 0.004;
const SQ_HYST_DB: f32 = 3.0;
const SQ_TAIL_MIN_S: f64 = 0.03;
const SQ_TAIL_MAX_S: f64 = 0.2;
/// dB above the level at which the tail is shortest.
const SQ_TAIL_DB: f32 = 20.0;

impl Squelch {
    /// The gate (one gain per channel sample `z`, rate `r1`) for squelch
    /// level `level` dBFS (None: off → all 1).
    fn run(&mut self, z: &[C], level: Option<f32>, r1: f64) -> Vec<f32> {
        let Some(level) = level else {
            self.open = true;
            self.ramp = 1.0;
            self.hang = 0;
            return vec![1.0; z.len()];
        };
        let a = (1.0 - (-1.0 / (SQ_AVG_S * r1)).exp()) as f32;
        let step = (1.0 / (SQ_RAMP_S * r1)) as f32;
        let fall = (1.0 - (-1.0 / (0.1 * r1)).exp()) as f32;
        let (on, off) = (10f32.powf(level / 10.0), 10f32.powf((level - SQ_HYST_DB) / 10.0));
        let mut g = Vec::with_capacity(z.len());
        for s in z {
            self.pow += a * (s.norm_sqr() - self.pow);
            if self.pow >= on {
                self.open = true;
                // (how far above: sets the tail when it goes)
                // (rises at once, falls slowly: the strength just before
                // a fade, not the fade itself, sets the tail)
                let m = 10.0 * (self.pow / on).max(1e-12).log10();
                self.margin += if m > self.margin { m - self.margin } else { fall * (m - self.margin) };
                let t = SQ_TAIL_MAX_S - (SQ_TAIL_MAX_S - SQ_TAIL_MIN_S) * (self.margin / SQ_TAIL_DB).clamp(0.0, 1.0) as f64;
                self.hang = (t * r1) as u32;
            } else if self.open && self.pow < off {
                if self.hang > 0 {
                    self.hang -= 1;
                } else {
                    self.open = false;
                    self.margin = 0.0;
                }
            }
            self.ramp = if self.open { (self.ramp + step).min(1.0) } else { (self.ramp - step).max(0.0) };
            // raised cosine
            g.push(0.5 - 0.5 * (std::f32::consts::PI * self.ramp).cos());
        }
        g
    }
}

/// What a set of three receivers makes in a frame: RX 1's output and
/// Audio L / R.
struct RxSetOut {
    out1: RxOut,
    l: Vec<f32>,
    r: Vec<f32>,
}

/// The three receivers (RX 1 → Video out; RX 2 / RX 3 → Audio L / R) on the
/// frame's band, with the settings `g` gives (the channel keys: frequencies
/// re the band start, modes, filters, pairing, Audio L / R choice). `run`:
/// which receivers someone listens to (the others are not run).
#[allow(clippy::too_many_arguments)]
fn run_rx_set(rxs: &mut [Rx; 3], g: &dyn Fn(&str) -> f32, fband: &(dyn Fn(f32) -> f64 + Sync), run: [bool; 3], band: &[C], fs: f64, r_band: usize, n: usize, na: usize, std: &Standard) -> RxSetOut {
    let gi = |k: &str| -> usize { g(k).round().max(0.0) as usize };
    // RX 2 paired: the offset away from RX 1 (RX 1's modulation included)
    // RX 3 paired: the offset away from RX 2 (wherever RX 2 is)
    let pair = g("rx_pair") >= 0.5;
    let pair3 = g("rx3_pair") >= 0.5;
    let f2 = if pair { g(fkey("rx", 1, "f")) + g("rx_pair_off") } else { g(fkey("rx", 2, "f")) };
    let f_rx = |r: usize| -> f32 {
        match r {
            2 => f2,
            3 if pair3 => f2 + g("rx3_pair_off"),
            _ => g(fkey("rx", r, "f")),
        }
    };
    let rp: Vec<RxP> = (1..=3)
        .map(|r| RxP {
            f: fband(f_rx(r)),
            mode: gi(fkey("rx", r, "mode")).min(RX_MODES.len() - 1),
            bw: g(fkey("rx", r, "bw")) as f64 * 1e3,
            opp: g(fkey("rx", r, "tv_opp")) as f64 * 1e6,
            inb: g(fkey("rx", r, "tv_in")) as f64 * 1e6,
            tv_dev: g(fkey("rx", r, "tv_dev")) as f64 * 1e6,
            sql: if g(fkey("rx", r, "sql_on")) >= 0.5 { Some(g(fkey("rx", r, "sql"))) } else { None },
            tau: [0.0, 50e-6, 75e-6][gi(fkey("rx", r, "emph")).min(2)],
            att: g(fkey("rx", r, "agc_att")) as f64 * 1e-3,
            dec: g(fkey("rx", r, "agc_dec")) as f64 * 1e-3,
            pitch: g(fkey("rx", r, "pitch")) as f64,
            vol: g(fkey("rx", r, "vol")),
            tv_agc: gi(fkey("rx", r, "tv_agc")).min(TV_AGC.len() - 1),
        })
        .collect();
    let two = gi("aout") == 1;
    let (out1, (out2, out3)) = {
        let [rx1, rx2, rx3] = &mut *rxs;
        let silent = |rx: &mut Rx| {
            rx.pow_db = -200.0;
            rx.stereo = false;
            RxOut::Sound(vec![0.0; na], vec![0.0; na])
        };
        rayon::join(
            || if run[0] { run_rx(rx1, &rp[0], band, fs, r_band, n, na, std) } else { rx1.pow_db = -200.0; RxOut::Video(vec![std.v_sync; n]) },
            || {
                rayon::join(
                    || if run[1] { run_rx(rx2, &rp[1], band, fs, r_band, n, na, std) } else { silent(rx2) },
                    || if run[2] { run_rx(rx3, &rp[2], band, fs, r_band, n, na, std) } else { silent(rx3) },
                )
            },
        )
    };
    // Audio L / R: RX 2 (sound, or its composite as sound); two streams:
    // L = RX 2, R = RX 3 (each as mono: (L + R) / 2 of a stereo or RAW
    // receiver, the sound itself otherwise)
    let mut sound = |o: RxOut, k: usize| -> (Vec<f32>, Vec<f32>) {
        match o {
            RxOut::Sound(l, r) => (l, r),
            RxOut::Video(v) => {
                let a = signal_to_audio(&v, na, &mut rxs[k].hp);
                (a.clone(), a)
            }
        }
    };
    let (l, r) = sound(out2, 1);
    let (l, r) = if two {
        let (l3, r3) = sound(out3, 2);
        let mono = |a: &[f32], b: &[f32]| -> Vec<f32> { a.iter().zip(b).map(|(x, y)| 0.5 * (x + y)).collect() };
        (mono(&l, &r), mono(&l3, &r3))
    } else {
        (l, r)
    };
    RxSetOut { out1, l, r }
}

/// One receiver over the frame's band.
#[allow(clippy::too_many_arguments)]
fn run_rx(rx: &mut Rx, p: &RxP, band: &[C], fs: f64, r: usize, n: usize, na: usize, std: &Standard) -> RxOut {
    let nb = band.len();
    let fsv = fs / r as f64;
    let tv = rx_is_tv(p.mode);
    let am = rx_tv_am(p.mode);
    // to baseband: the tuned frequency (TV AM: the vision carrier) to the
    // rate the next stage expects
    let fv_hz = am.map_or(0.0, |(sh, _)| sh.carrier_hz());
    let f = p.f - fv_hz / fs;
    let ph0 = rx.ph_band;
    rx.ph_band = (rx.ph_band + f * nb as f64).rem_euclid(1.0);
    // the shift to baseband is folded into the first decimation stage
    // (`decim_tuned`); only TV FM at a ×2 band needs a full-rate copy
    // (TV FM, ×2 band: the whole band shifted, in parallel chunks, one
    // pass: copy and shift together)
    let shift_all = || -> Vec<C> {
        let os = Osc::new(-f);
        let mut x = vec![C::new(0.0, 0.0); nb];
        x.par_chunks_mut(CH).zip(band.par_chunks(CH)).enumerate().for_each(|(ci, (o, src))| {
            let mut p = cis64(-(ph0 + f * (ci * CH) as f64));
            for (db, sb) in o.chunks_mut(SB).zip(src.chunks(SB)) {
                rot_copy(db, sb, p, &os.tab);
                p = os.next(p);
            }
        });
        x
    };
    // the first stage of the TV down chain, tuned; then the rest
    let down_tuned = |rx: &mut Rx, stages: usize| -> Vec<C> {
        let mut v = Vec::new();
        for (si, (fl, d)) in rx.down.iter_mut().take(stages).enumerate() {
            v = if si == 0 { fl.decim_tuned(band, *d, f, ph0) } else { fl.decim(&v, *d) };
        }
        v
    };
    if tv {
        if p.mode == 2 {
            // TV FM at 2× the video rate (×3 band: at the video rate):
            // channel filter, discriminator, ↓ to the video rate
            let (x2, rate, last_down) = match r {
                2 => (shift_all(), 2.0 * fsv, true),
                3 => (down_tuned(rx, 1), fsv, false),
                // ×4: its own ↓2 (the AM chain goes ↓4 in one stage)
                _ => (rx.fm_pre.decim_tuned(band, 2, f, ph0), 2.0 * fsv, true),
            };
            let bw = p.inb * 2.0 + p.tv_dev * 2.0;
            let key = vec![bw as u32, rate as u32];
            if rx.tv.as_ref().is_none_or(|o| o.key != key) {
                let c = (bw * 0.5 / rate).min(0.49);
                rx.tv = Some(Ols::new(2048, 127, move |f| C::new(if f.abs() < c { 1.0 } else { 0.0 }, 0.0), key));
            }
            let z = rx.tv.as_mut().unwrap().process_ref(&x2);
            let k = (rate / (2.0 * std::f64::consts::PI * p.tv_dev)) as f32;
            let span_v = std.v_white - std.v_sync;
            let mid = 0.5 * (std.v_white + std.v_sync);
            // discriminator: the phase step from sample to sample, every
            // sample on its own (parallel, `atan2_fast`: vectorises; the
            // libm atan2 alone took ~20 ms a frame at twice the video rate)
            let g = k * span_v * 0.5 * p.vol;
            let mut d = vec![0f32; z.len()];
            let prev0 = rx.fm_last;
            d.par_chunks_mut(CH).enumerate().for_each(|(ci, o)| {
                let s0 = ci * CH;
                let len = o.len();
                // z[i] · conj(z[i − 1]) over two shifted slices (the first
                // sample of the frame against the last of the previous)
                let (o, cur, prv) = if s0 == 0 {
                    if len == 0 {
                        return;
                    }
                    let w = z[0] * prev0.conj();
                    o[0] = mid + atan2_fast(w.im, w.re) * g;
                    (&mut o[1..], &z[1..len], &z[..len - 1])
                } else {
                    (o, &z[s0..s0 + len], &z[s0 - 1..s0 - 1 + len])
                };
                for ((y, c), q) in o.iter_mut().zip(cur).zip(prv) {
                    let w = *c * q.conj();
                    *y = mid + atan2_fast(w.im, w.re) * g;
                }
            });
            if let Some(&last) = z.last() {
                rx.fm_last = last;
            }
            // ↓2 to the video rate (real, half-band) when demodulated at 2×
            let mut out = if last_down { decim2_real(&d, &mut rx.fm_rhist) } else { d };
            out.resize(n, 0.0);
            rx.pow_db = 10.0 * mean_pow(z).max(1e-30).log10();
            return RxOut::Video(out);
        }
        let mut tp = (std::time::Instant::now(), String::new());
        let x4 = down_tuned(rx, usize::MAX);
        tlap(&mut tp, "down");
        // IF filter: Nyquist slope (±opp around the carrier, ½ at the carrier),
        // flat to the in-band cutoff (raised-cosine edge); inverted VSB its
        // mirror; DSB flat on both sides to the in-band cutoff (×½: the
        // envelope's ×2 below then gives the same level). Only the shape
        // differs: the same filter cost for every mode.
        let (shape, neg) = am.unwrap_or((TvShape::Vsb, true));
        let key = vec![p.opp as u32, p.inb as u32, fsv as u32, shape as u32];
        if rx.tv.as_ref().is_none_or(|o| o.key != key) {
            let (opp, inb) = (p.opp / fsv, p.inb / fsv);
            let fc = fv_hz / fsv;
            let tr = 0.25e6 / fsv;
            rx.tv = Some(Ols::new(4096, 255, move |f| {
                let r = match shape {
                    TvShape::Vsb => f - fc,
                    TvShape::VsbInv => fc - f,
                    TvShape::Dsb => (f - fc).abs(),
                };
                let g = if shape == TvShape::Dsb {
                    0.5 * if r < inb - tr {
                        1.0
                    } else if r < inb + tr {
                        0.5 + 0.5 * (std::f64::consts::PI * (r - (inb - tr)) / (2.0 * tr)).cos()
                    } else {
                        0.0
                    }
                } else if r < -opp {
                    0.0
                } else if r < opp {
                    0.5 + 0.5 * r / opp
                } else if r < inb - tr {
                    1.0
                } else if r < inb + tr {
                    0.5 + 0.5 * (std::f64::consts::PI * (r - (inb - tr)) / (2.0 * tr)).cos()
                } else {
                    0.0
                };
                C::new(g as f32, 0.0)
            }, key));
        }
        let z = rx.tv.as_mut().unwrap().process_ref(&x4);
        tlap(&mut tp, "if");
        rx.pow_db = 10.0 * mean_pow(z).max(1e-30).log10();
        // envelope (×2: the Nyquist slope halves the carrier) → AGC → volts
        let span_v = std.v_white - std.v_sync;
        let spl = std.spl.max(1);
        let mut out = vec![std.v_sync; n];
        // envelope of the whole frame first (vectorised sqrt; no hypot),
        // in parallel chunks
        let env: Vec<f32> = z.par_iter().with_min_len(8192).map(|v| 2.0 * v.norm_sqr().sqrt()).collect();
        // 1. per line (independent: in parallel): the sync-tip (neg.) / white
        // (pos.) level: find the peak of the envelope averaged over ~1.1 µs
        // (16 samples; the 4.7 µs sync tip keeps its height there, noise
        // spikes don't), then average 48 samples (3.4 µs) around it. Picking
        // a maximum among noisy values reads high, so the wide mean is what
        // counts. Positive modulation, black-level AGC: the sync tip is the
        // lowest box instead, and the back porch after it (0.5–4 µs after
        // the sync's end: blanking, the burst averaging out) is read and
        // scaled to the white level it implies (the transmitter's blanking
        // carrier, 0.02 + 0.98·(blank − sync) / (white − sync)); a line
        // whose "porch" is not well above its "tip" (the broad pulses of
        // the vertical sync) gives no reading (NaN: the AGC holds).
        const BOX: usize = 16;
        const WIDE: usize = 48;
        let black_agc = !neg && p.tv_agc == 0;
        let x_blank = -std.v_sync / span_v;
        let c_blank = 0.02 + 0.98 * x_blank;
        let (p0, p1) = (
            ((0.5 * std.hsync_w + 0.5e-6) * std.fs) as usize,
            ((0.5 * std.hsync_w + 4.0e-6) * std.fs) as usize,
        );
        // (as many lines as both the envelope and the output have)
        let nl = env.len().div_ceil(spl).min(out.len().div_ceil(spl));
        let envr = &env;
        let pks: Vec<f32> = env
            .par_chunks(spl)
            .take(nl)
            .enumerate()
            .map_init(
                || Vec::with_capacity(spl),
                |bx: &mut Vec<f32>, (_li, e): (usize, &[f32])| {
                    // box sums of every position (16 shifted adds: no serial
                    // running sum), then the first maximum (minimum)
                    let at = if e.len() > BOX {
                        let m = e.len() - BOX + 1;
                        bx.clear();
                        bx.extend_from_slice(&e[..m]);
                        for i in 1..BOX {
                            for (b, v) in bx.iter_mut().zip(&e[i..i + m]) {
                                *b += v;
                            }
                        }
                        let best = if black_agc { bx.iter().fold(f32::MAX, |a, &b| a.min(b)) } else { bx.iter().fold(f32::MIN, |a, &b| a.max(b)) };
                        bx.iter().position(|&b| b == best).unwrap_or(0)
                    } else {
                        0
                    };
                    let c = at + BOX / 2;
                    if black_agc {
                        // (pass 1: this line's sync-tip centre — the middle
                        // of the run of boxes below a fifth of the way from
                        // the lowest box to the line's mean: low in the
                        // sync's edges, below blanking even under a white
                        // line (blanking is 29 % of the way from the tip to
                        // white) and under a tilted porch (a mistuned
                        // receiver's) — returned as a position; the porch is
                        // read in pass 3 at the gate's position)
                        if e.len() <= BOX {
                            return f32::NAN;
                        }
                        let best = bx[at];
                        let mean = bx.iter().sum::<f32>() / bx.len() as f32;
                        let thr = best + 0.2 * (mean - best);
                        let (mut l, mut r) = (at, at);
                        while l > 0 && bx[l - 1] < thr {
                            l -= 1;
                        }
                        while r + 1 < bx.len() && bx[r + 1] < thr {
                            r += 1;
                        }
                        return 0.5 * (l + r) as f32 + (BOX / 2) as f32;
                    }
                    let lo = c.saturating_sub(WIDE / 2).min(e.len().saturating_sub(WIDE));
                    let hi = (lo + WIDE).min(e.len());
                    e[lo..hi].iter().sum::<f32>() / (hi - lo).max(1) as f32
                },
            )
            .collect();
        // Black-level AGC: the porch gate is keyed by the line timing (a
        // flywheel on the tip centres: the sync separator / H PLL that keys
        // a gated AGC, US 5272531), not placed from each line's lowest box —
        // on a flat tip that box lands anywhere along it, the gate then
        // started inside the tip: row streaks even without noise (NTSC
        // row SD 1.7 codes) and a black level moving with the noise
        // (before v0.8.98).
        let pks: Vec<f32> = if black_agc {
            let sp = spl as f32;
            let wrap = |d: f32| (d + 0.5 * sp).rem_euclid(sp) - 0.5 * sp;
            let mut ph = match rx.gate {
                Some(g) => g,
                None => {
                    // (cold start: the tip centre most lines agree on)
                    let mut v: Vec<f32> = pks.iter().copied().filter(|x| x.is_finite()).collect();
                    v.sort_by(f32::total_cmp);
                    v.get(v.len() / 2).copied().unwrap_or(0.0)
                }
            };
            let hold = 0.5 * std.hsync_w as f32 * std.fs as f32;
            let gates: Vec<f32> = pks
                .iter()
                .map(|&cen| {
                    if cen.is_finite() {
                        let d = wrap(cen - ph);
                        // (a pulse in the tip's place pulls the flywheel;
                        // broad pulses, picture: ignored)
                        if d.abs() < hold {
                            ph = (ph + 0.1 * d).rem_euclid(sp);
                        }
                    }
                    ph
                })
                .collect();
            rx.gate = Some(ph);
            gates
                .par_iter()
                .enumerate()
                .map(|(li, &g)| {
                    // the porch after the tip (into the next line's samples
                    // when the sync is near this one's end)
                    let g0 = li * spl + g.round() as usize;
                    let n = envr.len();
                    let (ta, tb) = (g0.saturating_sub(BOX / 2).min(n), (g0 + BOX / 2).min(n));
                    let (a, b) = ((g0 + p0).min(n), (g0 + p1).min(n));
                    if b <= a + 8 || tb <= ta {
                        return f32::NAN;
                    }
                    let tip = envr[ta..tb].iter().sum::<f32>() / (tb - ta) as f32;
                    let porch = envr[a..b].iter().sum::<f32>() / (b - a) as f32;
                    if porch > 4.0 * tip.max(0.0) && porch > 0.0 { porch / c_blank } else { f32::NAN }
                })
                .collect()
        } else {
            pks
        };
        // 2. the AGC, line after line: averaging over ~20 lines (1.3 ms); one
        // line can lift it at most 1.5× (an impulse doesn't pump the
        // picture), the first line sets it. Peak-white AGC (positive): the
        // same fast attack, but a ≈ 0.5 s decay (white is not on every line).
        let slow = !neg && p.tv_agc == 1;
        let k_dec = 1.0 / (0.5 * std.fh) as f32;
        let lines: Vec<(f32, f32)> = pks
            .iter()
            .map(|&pk| {
                if pk.is_finite() {
                    rx.peak = if rx.peak <= 1e-6 {
                        pk
                    } else if slow && pk < rx.peak {
                        rx.peak + k_dec * (pk - rx.peak)
                    } else {
                        rx.peak + 0.05 * (pk.min(1.5 * rx.peak) - rx.peak)
                    };
                }
                let pkv = rx.peak.max(1e-6);
                // x = (1 − r) / 0.875 (neg.) or (r − 0.02) / 0.98 (pos.), r = v / peak
                if neg { (1.0 / 0.875, -1.0 / (0.875 * pkv)) } else { (-0.02 / 0.98, 1.0 / (0.98 * pkv)) }
            })
            .collect();
        // 3. the picture, line by line in parallel
        let (vs, vol) = (std.v_sync, p.vol);
        out.par_chunks_mut(spl).zip(env.par_chunks(spl)).zip(lines.par_iter()).for_each(|((ol, e), &(xa, xb))| {
            for (o, &v) in ol.iter_mut().zip(e) {
                *o = vs + ((xa + xb * v) * vol).clamp(-0.2, 1.3) * span_v;
            }
        });
        tlap(&mut tp, "agc");
        if prof_on() {
            eprintln!("rxtv:{}", tp.1);
        }
        return RxOut::Video(out);
    }

    // ---- sound modes: one FIR ↓K to ~384 kHz
    let k = ((fs / (AUDIO_RATE * RA_MUL as f64)).round() as usize).max(1);
    if rx.dec.as_ref().is_none_or(|d| d.0 != k) {
        rx.dec = Some((k, Fir::new(design_lp(4 * k + 1, 0.42 / k as f64))));
    }
    let r1 = fs / k as f64;
    let mut tp = (std::time::Instant::now(), String::new());
    let y = rx.dec.as_mut().unwrap().1.decim_tuned(band, k, f, ph0);
    tlap(&mut tp, "dec");
    // CW: the carrier moved up to the pitch
    let y: Vec<C> = if p.mode == 9 {
        let mut ph = Vec::new();
        phasors(rx.res_pos.fract(), p.pitch / r1, y.len(), &mut ph);
        rx.res_pos = (rx.res_pos + p.pitch / r1 * y.len() as f64).fract();
        y.iter().zip(&ph).map(|(a, b)| a * b).collect()
    } else {
        y
    };
    // channel filter (by mode)
    let bw = p.bw.max(50.0);
    let key = vec![p.mode as u32, bw as u32, r1 as u32, p.pitch as u32];
    // A new response (filter width, mode or CW pitch changed — every block
    // while it is dragged or glides) must not start from an empty history:
    // the output would drop to nothing and come back (a click). The new
    // filter takes over the old one's input history, and over this block
    // the output crossfades from the old response to the new one.
    let mut chan_old: Option<Ols> = None;
    if rx.chan.as_ref().is_none_or(|o| o.key != key) {
        let (mode, half, pitch) = (p.mode, bw * 0.5 / r1, p.pitch / r1);
        let full = bw / r1;
        let lc = 100.0 / r1;
        let old = rx.chan.take();
        rx.chan = Some(Ols::new(2048, 511, move |f| {
            let g = match mode {
                7 => f > lc && f < full,
                8 => f < -lc && f > -full,
                9 => (f - pitch).abs() < half,
                _ => f.abs() < half,
            };
            C::new(if g { 1.0 } else { 0.0 }, 0.0)
        }, key));
        let n = rx.chan.as_mut().unwrap();
        // (only at the same rate: older samples at another rate are no
        // history of this signal)
        if let Some(o) = old.filter(|o| o.key[2] == n.key[2] && o.hist.len() == n.hist.len()) {
            n.hist.clone_from(&o.hist);
            chan_old = Some(o);
        }
    }
    let fade = chan_old.map(|mut o| o.process_ref(&y).to_vec());
    let ch = rx.chan.as_mut().unwrap();
    ch.process_ref(&y);
    if let Some(a) = fade {
        xfade(&a, &mut ch.out);
    }
    let z: &[C] = &rx.chan.as_ref().unwrap().out;
    tlap(&mut tp, "chan");
    let pw = mean_pow(z);
    // squelch: a gain per channel sample (1 = open), from the channel power
    let gate = rx.sq.run(z, p.sql, r1);
    rx.pow_db = 10.0 * pw.max(1e-30).log10();
    // detector
    let att = (-1.0 / (p.att * r1)).exp() as f32;
    let dec = (-1.0 / (p.dec * r1)).exp() as f32;
    let target = 0.25f32;
    let agc = |v: f32, st: &mut f32| -> f32 {
        let e = v.abs();
        *st = if e > *st { e + (*st - e) * att } else { e + (*st - e) * dec };
        v * target / st.max(1e-6)
    };
    let de = if p.tau > 0.0 { (-1.0 / (p.tau * r1)).exp() as f32 } else { 0.0 };
    let mut stereo_now = false;
    let (l, r): (Vec<f32>, Vec<f32>) = match p.mode {
        3 | 4 => {
            // FM discriminator; WFM full scale = 75 kHz, NFM = half the filter
            let refd = if p.mode == 3 { 75e3 } else { bw * 0.5 };
            let kd = (r1 / (2.0 * std::f64::consts::PI * refd)) as f32;
            let kd0 = if rx.kd > 0.0 { rx.kd } else { kd };
            rx.kd = kd;
            let dk = (kd - kd0) / z.len().max(1) as f32;
            let d: Vec<f32> = z
                .iter()
                .enumerate()
                .map(|(i, &s)| {
                    let w = s * rx.last.conj();
                    rx.last = s;
                    atan2_fast(w.im, w.re) * (kd0 + dk * (i + 1) as f32)
                })
                .collect();
            // WFM: a 19 kHz pilot → stereo (L + R, and L − R on 38 kHz)
            let diff = if p.mode == 3 { stereo_pilot(rx, &d, r1) } else { rx.stereo = false; None };
            stereo_now = diff.is_some();
            let mut v = d;
            for x in v.iter_mut() {
                rx.deemph = if de > 0.0 { *x + (rx.deemph - *x) * de } else { *x };
                *x = rx.deemph;
            }
            match diff {
                Some(mut dd) => {
                    for x in dd.iter_mut() {
                        rx.deemph_d = if de > 0.0 { *x + (rx.deemph_d - *x) * de } else { *x };
                        *x = rx.deemph_d;
                    }
                    (v, dd)
                }
                None => (v.clone(), v),
            }
        }
        5 => {
            // envelope, DC removed, AGC
            let v: Vec<f32> = z
                .iter()
                .map(|s| {
                    let e = s.norm_sqr().sqrt();
                    rx.hp.0 += 0.0005 * (e - rx.hp.0);
                    agc(e - rx.hp.0, &mut rx.agc)
                })
                .collect();
            (v.clone(), v)
        }
        10 => (z.iter().map(|s| s.re * 4.0).collect(), z.iter().map(|s| s.im * 4.0).collect()),
        _ => {
            let v: Vec<f32> = z.iter().map(|s| agc(s.re, &mut rx.agc)).collect();
            (v.clone(), v)
        }
    };
    // audio low-pass and ↓8 (≈ 48 kHz), then exactly na samples
    let cut = match p.mode {
        3 | 10 => 15e3,
        4 | 5 => (bw * 0.5).min(15e3),
        _ => bw.min(15e3),
    };
    let ak = (cut as u32 / 500).max(1);
    // (a new cutoff: as the channel filter, the history carried over and
    // the output crossfaded over the block — no click)
    let mut alp_old: Option<Fir> = None;
    if rx.alp_key != ak {
        let mut n = Fir::new(design_lp(63, (cut / r1).min(0.06)));
        if n.hist.len() == rx.alp.hist.len() {
            n.hist.clone_from(&rx.alp.hist);
            n.next = rx.alp.next;
        }
        let o = std::mem::replace(&mut rx.alp, n);
        // (the first one made: nothing to fade from)
        if rx.alp_key != 0 {
            alp_old = Some(o);
        }
        rx.alp_key = ak;
    }
    // (the squelch gate before the audio low-pass: its ramps are smoothed
    // further, no click)
    let lr: Vec<C> = l.iter().zip(&r).zip(gate.iter().chain(std::iter::repeat(&1.0))).map(|((a, b), g)| C::new(*a * g, *b * g)).collect();
    let d8 = if stereo_now {
        // stereo: a sharper low-pass (the 19 kHz pilot and the 38 kHz
        // products out), then L = (S + D) / 0.9, R = (S − D) / 0.9
        let sk = r1 as u32;
        if rx.alp_st.as_ref().is_none_or(|a| a.0 != sk) {
            // L − R rides at 38 kHz in the multiplex, L + R at the audio
            // frequency: what the path does to 38 kHz relative to 0 Hz is
            // made up (a tuner's separation trim) — the first decimation
            // filter's slope on the FM sidebands, the discriminator (a
            // phase difference: sinc), the band mixer's 64-sample
            // interpolation of sound carriers (sinc²)
            let fm = 38e3;
            let hd = rx.dec.as_ref().map_or(1.0, |(_, f)| {
                let x = fm / fs;
                let (mut re, mut im) = (0.0f64, 0.0f64);
                for (i, &h) in f.h.iter().enumerate() {
                    let a = 2.0 * std::f64::consts::PI * x * i as f64;
                    re += h as f64 * a.cos();
                    im += h as f64 * a.sin();
                }
                (re * re + im * im).sqrt() / f.h.iter().map(|&h| h as f64).sum::<f64>()
            });
            let sinc = |x: f64| if x.abs() < 1e-12 { 1.0 } else { (std::f64::consts::PI * x).sin() / (std::f64::consts::PI * x) };
            let g = hd * sinc(fm / r1) * sinc(fm * SB as f64 / fs).powi(2);
            rx.alp_st = Some((sk, Fir::new(design_lp(383, 15.8e3 / r1)), (1.0 / g) as f32));
        }
        let d = rx.alp_st.as_mut().unwrap().1.decim(&lr, RA_MUL);
        {
            let gd = rx.alp_st.as_ref().map_or(1.0, |a| a.2);
            d.iter().map(|c| C::new((c.re + gd * c.im) / 0.9, (c.re - gd * c.im) / 0.9)).collect()
        }
    } else {
        let mut d = rx.alp.decim(&lr, RA_MUL);
        if let Some(mut o) = alp_old {
            let a = o.decim(&lr, RA_MUL);
            xfade(&a, &mut d);
        }
        d
    };
    let mut ol = Vec::with_capacity(na);
    let mut or = Vec::with_capacity(na);
    let m = d8.len();
    let step = if na > 0 { m as f64 / na as f64 } else { 1.0 };
    for i in 0..na {
        let u = i as f64 * step;
        let j = u as usize;
        let fr = (u - j as f64) as f32;
        let (a0, b0) = if j == 0 { (rx.res_prev[0], rx.res_prev[1]) } else { (d8[j - 1].re, d8[j - 1].im) };
        let (a1, b1) = d8.get(j.min(m.saturating_sub(1))).map(|c| (c.re, c.im)).unwrap_or((a0, b0));
        let gg = p.vol;
        ol.push(((a0 + (a1 - a0) * fr) * gg).clamp(-1.0, 1.0));
        or.push(((b0 + (b1 - b0) * fr) * gg).clamp(-1.0, 1.0));
    }
    if let Some(c) = d8.last() {
        rx.res_prev = [c.re, c.im];
    }
    tlap(&mut tp, "rest");
    if prof_on() {
        eprintln!("rxsnd:{}", tp.1);
    }
    RxOut::Sound(ol, or)
}

#[cfg(test)]
mod tests {

    // ---- tuner / band artefacts on whole frames of the module

    /// Run the SDR `frames` frames with the given settings and the audio
    /// inputs `a` patched (silent: unmodulated carriers); returns the band
    /// of the last frame.
    fn band_after(set: &[(&str, f32)], a: &[usize], frames: usize) -> (Vec<C>, f64) {
        use crate::patch::{Io, Module};
        use crate::patch::Raster;
        let std = Standard::new(crate::standard::System::NtscM);
        let r = Raster::new(&std);
        let mut m = Sdr::new(&std);
        m.p.set("noise", -140.0);
        for &(k, v) in set {
            m.p.set(k, v);
        }
        m.reset(&std);
        let n = std.samples_per_frame();
        let na = 1602;
        let zero = vec![0.0f32; n];
        let ins: Vec<Option<&[f32]>> = (0..NV + NA).map(|i| if i >= NV && a.contains(&(i - NV + 1)) { Some(&zero[..]) } else { None }).collect();
        let pm = Vec::new();
        let used = [false; 3];
        for f in 0..frames {
            let mut outs = vec![vec![0.0f32; n]; 3];
            let mut audio = (vec![0.0; na], vec![0.0; na]);
            let mut io = Io { std: &std, r: &r, abs: (f * n) as u64, frame: f as u64, n, ins: &ins, outs: outs.iter_mut().map(|o| &mut o[..]).collect(), band_in: &[], band_out: Vec::new(), pm: &pm, audio: &mut audio, audio2: None, used: &used, native: None, t0: 0.0, hold: 1 };
            m.process(&mut io);
        }
        let fs = std.fs * m.r as f64;
        (m.band.clone(), fs)
    }

    /// Power spectrum (2^18 points, Hann) of the band: (bin frequency in
    /// the band from its start (Hz), power).
    fn spectrum(band: &[C], fs: f64) -> Vec<(f64, f32)> {
        let nf = 1 << 18;
        let mut buf: Vec<C> = (0..nf).map(|i| band[i] * (0.5 - 0.5 * (std::f64::consts::TAU * i as f64 / nf as f64).cos()) as f32).collect();
        FftPlanner::<f32>::new().plan_fft_forward(nf).process(&mut buf);
        (0..nf)
            .map(|i| {
                let k = (i + nf / 2) % nf; // fft-shift: band start first
                (i as f64 * fs / nf as f64, buf[k].norm_sqr())
            })
            .collect()
    }

    fn peak_near(sp: &[(f64, f32)], hz: f64, win: f64) -> (f64, f32) {
        sp.iter().filter(|(f, _)| (f - hz).abs() < win).fold((0.0, 0.0), |b, &(f, p)| if p > b.1 { (f, p) } else { b })
    }

    #[test]
    fn tuner_error_moves_the_stations() {
        // A1: 18.3 MHz in the band (NFM, no sound: a carrier)
        let (b0, fs) = band_after(&[("a1_mod", 1.0)], &[1], 2);
        let (b1, _) = band_after(&[("a1_mod", 1.0), ("ppm", 50.0)], &[1], 2);
        let (f0, _) = peak_near(&spectrum(&b0, fs), 18.3e6, 50e3);
        let (f1, _) = peak_near(&spectrum(&b1, fs), 18.3e6, 50e3);
        // −50 ppm of the LO (band centre: 54 + 21.5 MHz, the default ×3 band)
        let want = -50e-6 * (54e6 + fs * 0.5);
        assert!(((f1 - f0) - want).abs() < 300.0, "moved {} Hz, want {want}", f1 - f0);
    }

    #[test]
    fn lna_distortion_makes_intermodulation() {
        let set = |ip3: f32| vec![("a1_mod", 1.0), ("a2_mod", 1.0), ("a1_f", 18.3), ("a2_f", 18.8), ("a1_db", -6.0), ("a2_db", -6.0), ("ip3", ip3)];
        let (clean, fs) = band_after(&set(40.0), &[1, 2], 2);
        let (dist, _) = band_after(&set(0.0), &[1, 2], 2);
        let p_clean = peak_near(&spectrum(&clean, fs), 17.8e6, 20e3).1;
        let p_dist = peak_near(&spectrum(&dist, fs), 17.8e6, 20e3).1;
        let fund = peak_near(&spectrum(&dist, fs), 18.3e6, 20e3).1;
        assert!(p_dist > 1000.0 * p_clean.max(1e-12), "2f1 − f2: {p_dist} vs {p_clean}");
        assert!(p_dist < fund, "below the fundamentals");
    }

    #[test]
    fn real_anti_alias_filter_folds_stations_in() {
        // A1 at 40 MHz: beyond the ×2 band (28.6 MHz wide)
        let (ideal, fs) = band_after(&[("rate", 0.0), ("a1_mod", 1.0), ("a1_f", 40.0)], &[1], 2);
        let (real, _) = band_after(&[("rate", 0.0), ("a1_mod", 1.0), ("a1_f", 40.0), ("aa", 1.0), ("aa_slope", 1.0), ("aa_edge", 85.0)], &[1], 2);
        let alias_mhz = (40e6 - fs) / 1e6;
        let (inband, _) = band_after(&[("rate", 0.0), ("a1_mod", 1.0), ("a1_f", alias_mhz as f32)], &[1], 2);
        let alias = 40e6 - fs;
        let sp_i = spectrum(&ideal, fs);
        let sp_r = spectrum(&real, fs);
        // ideal: at the band's edge, nothing at the alias place
        assert!(peak_near(&sp_i, alias, 50e3).1 < 1e-6 * peak_near(&sp_i, fs - 1e3, 200e3).1.max(1e-12));
        // real: folded in, ~13.5 dB down (1 dB/MHz beyond 85 % of 14.3 MHz)
        let (fa, pa) = peak_near(&sp_r, alias, 50e3);
        let p_in = peak_near(&spectrum(&inband, fs), alias, 50e3).1;
        let db = 10.0 * (pa / p_in).log10();
        assert!((fa - alias).abs() < 1e3, "at {fa}");
        let want = -((40e6 - fs * 0.5) - 0.85 * fs * 0.5) / 1e6;
        assert!((db as f64 - want).abs() < 1.0, "{db} dB, want {want}");
    }

    #[test]
    fn moving_echo_beats_and_phase_noise_spreads() {
        let base = [("a1_mod", 1.0), ("mp_us", 2.0), ("mp_db", -6.0)];
        let (still, fs) = band_after(&base, &[1], 2);
        let mut mv = base.to_vec();
        mv.push(("mp_dop", 200.0));
        let (moving, _) = band_after(&mv, &[1], 2);
        // the carrier's envelope: steady with a still echo, beating with a
        // Doppler-shifted one
        let spread = |b: &[C]| {
            let m: Vec<f32> = b[1000..].iter().map(|v| v.norm()).collect();
            let (lo, hi) = m.iter().fold((f32::MAX, 0f32), |(l, h), &v| (l.min(v), h.max(v)));
            hi - lo
        };
        assert!(spread(&moving) > 10.0 * spread(&still).max(1e-6), "{} vs {}", spread(&moving), spread(&still));
        // phase noise: power leaves the carrier's own bins
        let (clean, _) = band_after(&[("a1_mod", 1.0)], &[1], 2);
        let (noisy, _) = band_after(&[("a1_mod", 1.0), ("pn_deg", 10.0), ("pn_khz", 20.0)], &[1], 2);
        let frac = |b: &[C]| {
            let sp = spectrum(b, fs);
            let (fp, _) = peak_near(&sp, 18.3e6, 50e3);
            let near: f32 = sp.iter().filter(|(f, _)| (f - fp).abs() < 500.0).map(|x| x.1).sum();
            let wide: f32 = sp.iter().filter(|(f, _)| (f - fp).abs() < 200e3).map(|x| x.1).sum();
            1.0 - near / wide
        };
        assert!(frac(&noisy) > 0.01 && frac(&noisy) > 20.0 * frac(&clean), "{} vs {}", frac(&noisy), frac(&clean));
    }

    /// The FM transmitters' real interpolation = the complex up chain's
    /// real part (two calls: the history carries over).
    #[test]
    fn real_interpolation_matches_the_chain() {
        for r in [2usize, 3, 4] {
            let mut c = up_chain(r);
            let mut ir = InterpR::new(&c[0].0.h, c[0].1);
            for part in 0..2 {
                let x: Vec<f32> = (0..5001).map(|i| ((i + part * 5001) as f32 * 0.071).sin() + 0.3 * ((i * 7) % 13) as f32 / 13.0).collect();
                let xc: Vec<C> = x.iter().map(|&v| C::new(v, 0.0)).collect();
                let a = run_up(&mut c, &xc);
                let b = ir.run(&x);
                assert_eq!(a.len(), b.len());
                let worst = a.iter().zip(&b).map(|(p, q)| (p.re - q).abs()).fold(0f32, f32::max);
                assert!(worst < 1e-5, "r {r} part {part}: {worst}");
            }
        }
    }

    /// Changing a sound receiver's filter width (as dragging its edge does,
    /// a new width every frame) makes no click: the largest jump of the
    /// audio (second difference) while the width keeps changing stays near
    /// the steady tone's.
    #[test]
    fn filter_width_change_does_not_click() {
        let std = Standard::new(crate::standard::System::NtscM);
        let n = std.samples_per_frame();
        let fs = std.fs;
        let na = 1601;
        // the receiver's audio over 14 frames, the width per frame from `bw`
        let run = |mode: usize, bw: &dyn Fn(usize) -> f64| -> Vec<f32> {
            let mut rx = Rx::new(1);
            let f0 = 0.1;
            let mut ph = 0.0f64;
            let mut out = Vec::new();
            for blk in 0..14 {
                let band: Vec<C> = (0..n)
                    .map(|i| {
                        let t = (blk * n + i) as f64 / fs;
                        // NFM: 1 kHz tone, ±2 kHz deviation; USB: a 1 kHz tone
                        let inst = if mode == 4 { 2e3 * (2.0 * std::f64::consts::PI * 1e3 * t).sin() } else { 1e3 };
                        ph = (ph + f0 + inst / fs).fract();
                        cis64(ph) * 0.1
                    })
                    .collect();
                let p = RxP { f: f0, mode, bw: bw(blk), opp: 0.0, inb: 0.0, tv_dev: 0.0, sql: None, tau: 0.0, att: 0.01, dec: 0.5, pitch: 600.0, vol: 1.0, tv_agc: 0 };
                match run_rx(&mut rx, &p, &band, fs, 1, n, na, &std) {
                    RxOut::Sound(l, _) => out.extend(l),
                    RxOut::Video(_) => panic!("not a sound mode"),
                }
            }
            out
        };
        let d2 = |a: &[f32]| a.windows(3).map(|w| (w[2] - 2.0 * w[1] + w[0]).abs()).fold(0f32, f32::max);
        // (mode, widths: steady, then alternating while "dragged"; NFM's
        // level follows the width: the reference is the narrowest, steady)
        for (mode, w0, wa, wb) in [(4usize, 12e3, 9e3, 6e3), (7, 2.8e3, 2.4e3, 2.0e3)] {
            let out = run(mode, &|b| if b < 7 { w0 } else if b % 2 == 0 { wa } else { wb });
            let steady = d2(&run(mode, &|_| wb)[3 * na..]);
            let moving = d2(&out[7 * na..]);
            println!("mode {mode}: steady max |d2| {steady:.4}, while the width changes {moving:.4}");
            assert!(moving < steady * 1.3, "mode {mode}: click {moving} vs steady {steady}");
        }
    }

    /// The squelch opens within a few ms of a carrier above the level,
    /// stays shut on noise, and closes after a tail: short after a strong
    /// carrier, long after a weak one; off = always open.
    #[test]
    fn squelch_opens_fast_and_has_a_tail() {
        let r1 = 384e3;
        let mut rng = crate::dsp::Rng(12345);
        let noise = |rng: &mut crate::dsp::Rng, db: f32| -> C {
            let a = 10f32.powf(db / 20.0) / std::f32::consts::SQRT_2;
            C::new(rng.gauss() * a, rng.gauss() * a)
        };
        // returns (ms to open after the carrier starts, ms to close after it stops)
        let mut run = |carrier_db: f32| -> (f64, f64) {
            let mut sq = Squelch::default();
            let n = (0.3 * r1) as usize;
            let mut z = Vec::new();
            for i in 0..3 * n {
                let c = if (n..2 * n).contains(&i) { 10f32.powf(carrier_db / 20.0) } else { 0.0 };
                z.push(C::new(c, 0.0) + noise(&mut rng, -85.0));
            }
            let g = sq.run(&z, Some(-60.0), r1);
            assert!(g[..n].iter().all(|&x| x < 1e-6), "opened on noise");
            let open_at = g[n..].iter().position(|&x| x > 0.5).unwrap();
            let close_at = g[2 * n..].iter().position(|&x| x < 0.5).unwrap();
            (open_at as f64 / r1 * 1e3, close_at as f64 / r1 * 1e3)
        };
        let (o_strong, c_strong) = run(-30.0);
        let (o_weak, c_weak) = run(-56.0);
        println!("squelch: strong carrier opens {o_strong:.1} ms, tail {c_strong:.0} ms; weak opens {o_weak:.1} ms, tail {c_weak:.0} ms");
        assert!(o_strong < 6.0 && o_weak < 12.0, "open {o_strong} / {o_weak} ms");
        assert!((25.0..80.0).contains(&c_strong), "strong tail {c_strong} ms");
        assert!((120.0..260.0).contains(&c_weak), "weak tail {c_weak} ms");
        let mut off = Squelch::default();
        assert!(off.run(&[C::new(0.0, 0.0); 10], None, r1).iter().all(|&x| x == 1.0));
    }

    #[test]
    fn channels_hold_and_restore_receiver_settings() {
        let std = Standard::new(crate::standard::System::NtscM);
        let mut m = Sdr::new(&std);
        let ps = m.params_mut();
        ps.set(key("rx", 1, "mode"), 2.0); // TV FM
        ps.set(key("rx", 2, "mode"), 8.0); // LSB
        ps.set(key("rx", 3, "f"), 12.5);
        ps.set("aout", 1.0);
        let mut chs = Channels::default();
        chs.ch.push(Channels::capture(ps, "FM stereo".into()));
        let c1 = ps.clone();
        // channel 2: RX 1 TV AM-VSB, Audio L / R from RX 2 alone
        ps.set(key("rx", 1, "mode"), 0.0);
        ps.set("aout", 0.0);
        ps.set("start", 100.0); // (the band is not a channel setting)
        chs.ch.push(Channels::capture(ps, String::new()));
        chs.cur = 1;
        let back = Channels::parse(&chs.to_json());
        assert_eq!(back, chs);
        assert!(!Channels::differs(&back.ch[1], ps));
        Channels::apply(&back.ch[0], ps);
        // (as saved: within each control's range)
        for k in channel_keys() {
            let p = c1.0.iter().find(|p| p.key == k).unwrap();
            assert_eq!(ps.get(k), in_range(p), "{k}");
        }
        assert_eq!(ps.get("start"), 100.0);
        assert!(Channels::differs(&back.ch[1], ps));
        assert!(Channels::summary(&back.ch[0], 54.0).starts_with("RX1 TV FM"));
        assert_eq!(Channels::parse(""), Channels::default());
        assert_eq!(Channels::default().to_json(), "");
    }
    use super::*;

    /// Zoomed FFT: two tones 0.0003 cycles / sample apart (closer than a
    /// 4096-bin whole-band FFT's ~2.5 bins with its window) come out as two
    /// separate peaks at their frequencies, at the right level.
    #[test]
    fn zoom_fft_resolves_close_tones() {
        let n = 1 << 20;
        let (f1, f2) = (0.1003f64, 0.1006f64);
        let band: Vec<C> = (0..n)
            .map(|i| {
                let (a, b) = (2.0 * std::f64::consts::PI * f1 * i as f64, 2.0 * std::f64::consts::PI * f2 * i as f64);
                C::new((a.cos() + b.cos()) as f32, (a.sin() + b.sin()) as f32)
            })
            .collect();
        let nfft = 4096;
        let (dc, dfir) = zoom_plan(51.2, n / nfft).unwrap();
        assert_eq!((dc, dfir), (8, 4));
        let d = (dc * dfir) as f64;
        let c = 0.5 + 0.10045; // the view centre (band fraction)
        let fir = zoom_fir(dfir);
        let need = zoom_need(nfft, dc, dfir, fir.len());
        let mut x = zoom_decimate(&band, 1000, need, c - 0.5, dc, dfir, &fir, nfft);
        let win: Vec<f32> = (0..nfft)
            .map(|i| {
                let t = 2.0 * std::f64::consts::PI * i as f64 / (nfft - 1) as f64;
                (0.355768 - 0.487396 * t.cos() + 0.144232 * (2.0 * t).cos() - 0.012604 * (3.0 * t).cos()) as f32
            })
            .collect();
        let wsum: f32 = win.iter().sum();
        for (v, w) in x.iter_mut().zip(&win) {
            *v *= *w;
        }
        FftPlanner::<f32>::new().plan_fft_forward(nfft).process(&mut x);
        let droop = zoom_droop(nfft, dc, dfir, &fir);
        let p: Vec<f32> = (0..nfft).map(|i| x[(i + nfft / 2) % nfft].norm_sqr() / (wsum * wsum) / droop[i]).collect();
        // the two strongest local maxima
        let mut peaks: Vec<(usize, f32)> = (1..nfft - 1).filter(|&i| p[i] > p[i - 1] && p[i] >= p[i + 1]).map(|i| (i, p[i])).collect();
        peaks.sort_by(|a, b| b.1.partial_cmp(&a.1).unwrap());
        let mut pk: Vec<usize> = peaks.iter().take(2).map(|p| p.0).collect();
        pk.sort();
        let bin = |f: f64| ((f + 0.5 - (c - 0.5 / d)) * d * nfft as f64).round() as i64;
        assert!((pk[0] as i64 - bin(f1)).abs() <= 1 && (pk[1] as i64 - bin(f2)).abs() <= 1, "{pk:?} vs {} {}", bin(f1), bin(f2));
        // unit tones: 0 dB each, and a dip between them
        for &k in &pk {
            assert!((10.0 * p[k].log10()).abs() < 1.0, "{}", 10.0 * p[k].log10());
        }
        let mid = (pk[0] + pk[1]) / 2;
        assert!(p[mid] < 0.01 * p[pk[0]]);
    }

    fn sig(n: usize) -> Vec<C> {
        (0..n).map(|i| C::new((i as f32 * 0.37).sin() + 0.3 * (i as f32 * 0.051).cos(), (i as f32 * 0.21).cos())).collect()
    }

    /// The shift folded into the decimator = shifting first, then decimating
    /// (across two calls: history and phase carried over).
    #[test]
    fn tuned_decimation_matches_shift_then_decimate() {
        let h = design_lp(37, 1.0 / 6.0);
        let (mut a, mut b) = (Fir::new(h.clone()), Fir::new(h));
        let x = sig(6000);
        let f = 0.0731;
        let mut got = a.decim_tuned(&x[..3001], 3, f, 0.2);
        got.extend(a.decim_tuned(&x[3001..], 3, f, (0.2 + f * 3001.0).rem_euclid(1.0)));
        let sh: Vec<C> = x.iter().enumerate().map(|(m, v)| v * cis64(-(0.2 + f * m as f64))).collect();
        let mut want = b.decim(&sh[..3001], 3);
        want.extend(b.decim(&sh[3001..], 3));
        assert_eq!(got.len(), want.len());
        let err = got.iter().zip(&want).map(|(g, w)| (g - w).norm()).fold(0f32, f32::max);
        assert!(err < 1e-3, "max error {err}");
    }

    /// Dev: decimator speed (`cargo test --profile fastdev --lib bench_decim -- --ignored --nocapture`).
    #[test]
    #[ignore]
    fn bench_decim() {
        let x = sig(1_433_250);
        for (l, d, tuned) in [(37usize, 3usize, true), (37, 3, false), (449, 112, true), (449, 112, false), (23, 2, true)] {
            let h = design_lp(l, 0.5 / d as f64);
            let mut fir = Fir::new(h);
            let t = std::time::Instant::now();
            let reps = 10;
            for _ in 0..reps {
                let y = if tuned { fir.decim_tuned(&x, d, 0.0123, 0.1) } else { fir.decim(&x, d) };
                std::hint::black_box(&y);
            }
            println!("L {l} D {d} tuned {tuned}: {:.2} ms per 1.43 M samples", t.elapsed().as_secs_f64() * 1e3 / reps as f64);
        }
        // parts, D = 3, L = 37, blocks of 2048 outputs
        let (d, l, ko) = (3usize, 37usize, 2048usize);
        let h = design_lp(l, 0.5 / d as f64);
        let m_len = ko + (l - 1) / d + 1;
        let mut st = vec![C::new(0.0, 0.0); m_len * d];
        let mut o = vec![C::new(0.0, 0.0); ko];
        let blocks = x.len() / (ko * d);
        let t = std::time::Instant::now();
        for b in 0..blocks {
            deinterleave::<3>(&x[b * ko * d..b * ko * d + m_len * d], &mut st, m_len);
        }
        println!("deinterleave: {:.2} ms", t.elapsed().as_secs_f64() * 1e3);
        let t = std::time::Instant::now();
        for _ in 0..blocks {
            taps_into(&h, l, d, m_len, &st, &mut o);
            std::hint::black_box(&o);
        }
        println!("taps: {:.2} ms", t.elapsed().as_secs_f64() * 1e3);
        let t = std::time::Instant::now();
        let mut y = x.clone();
        for _ in 0..10 {
            rotate(&mut y, 0.1, 0.0123);
        }
        println!("rotate: {:.2} ms", t.elapsed().as_secs_f64() * 1e3 / 10.0);
        // VSB filter: complex path (map + filter + rotate) vs real-input path
        let v: Vec<f32> = (0..477_750).map(|i| (i as f32 * 0.013).sin()).collect();
        let mk = || Ols::new(4096, 255, |f| C::new(if (-0.05..0.3).contains(&f) { 1.0 } else { 0.0 }, 0.0), vec![1]);
        let (mut o1, mut o2) = (mk(), mk());
        let mut out = vec![C::new(0.0, 0.0); v.len()];
        let t = std::time::Instant::now();
        for _ in 0..10 {
            let e: Vec<C> = v.iter().map(|&s| C::new((1.0 - 0.875 * s).clamp(0.0, 1.2), 0.0)).collect();
            o1.process_into(&e, &mut out);
            rotate(&mut out, 0.1, -501.0 / 4096.0);
        }
        println!("vsb complex: {:.2} ms", t.elapsed().as_secs_f64() * 1e3 / 10.0);
        let t = std::time::Instant::now();
        for _ in 0..10 {
            o2.process_real_shift(v.len(), |s| (1.0 - 0.875 * s).clamp(0.0, 1.2), &v, -501, 0.1, &mut out);
        }
        println!("vsb real+shift: {:.2} ms", t.elapsed().as_secs_f64() * 1e3 / 10.0);
    }

    /// The fast atan2 matches the library one within 2e-5 rad all round.
    #[test]
    fn atan2_fast_is_accurate() {
        let mut worst = 0f32;
        for i in 0..100_000 {
            let a = i as f32 * 0.000_062_83;
            for r in [1e-3f32, 1.0, 7.5] {
                let (y, x) = (r * a.sin(), r * a.cos());
                let e = (atan2_fast(y, x) - y.atan2(x)).abs();
                // (±π are the same angle)
                worst = worst.max(e.min((e - 2.0 * std::f32::consts::PI).abs()));
            }
        }
        assert!(worst < 2e-5, "worst {worst}");
    }

    /// The fast oscillator matches cos / sin within 1e-6 over many turns.
    #[test]
    fn cis_fast_is_accurate() {
        let mut worst = 0f64;
        for i in 0..200_000 {
            let ph = (i as f64 * 0.000_731_9) - 37.3;
            let a = cis_fast(ph as f32);
            let w = 2.0 * std::f64::consts::PI * (ph as f32) as f64;
            worst = worst.max((a.re as f64 - w.cos()).abs()).max((a.im as f64 - w.sin()).abs());
        }
        assert!(worst < 1e-6, "worst {worst}");
    }

    /// The decimator = a direct convolution, kept every D-th sample
    /// (odd call sizes: history and phase across calls).
    #[test]
    fn decimation_matches_direct_convolution() {
        for (l, d) in [(37usize, 3usize), (23, 2), (449, 112), (63, 1)] {
            let h: Vec<f32> = (0..l).map(|i| ((i as f32 * 0.7).sin() + 0.2) / l as f32).collect();
            let mut fir = Fir::new(h.clone());
            let x = sig(20000);
            let mut got = Vec::new();
            for part in [&x[..777], &x[777..9001], &x[9001..9002], &x[9002..]] {
                got.extend(fir.decim(part, d));
            }
            // direct: y[p] = Σ h[i] x[p − i] (zeros before the start), p = L−1, L−1+D, …
            let want: Vec<C> = (0..)
                .map(|k| l - 1 + k * d)
                .take_while(|&p| p < l - 1 + x.len())
                .map(|p| (0..l).filter(|&i| p >= i + l - 1).map(|i| x[p - i - (l - 1)] * h[i]).sum::<C>())
                .collect();
            assert_eq!(got.len(), want.len(), "L={l} D={d}");
            let err = got.iter().zip(&want).map(|(g, w)| (g - w).norm()).fold(0f32, f32::max);
            assert!(err < 1e-4, "L={l} D={d}: {err}");
        }
    }

    /// Interpolation by L keeps a constant (gain L on the zero-stuffed
    /// samples) and its output length is L × the input.
    #[test]
    fn interpolation_keeps_dc() {
        for (l, n) in [(2usize, 23usize), (3, 37), (32, TA_MUL * 16 + 1)] {
            let mut fir = Fir::new(design_lp(n, 0.5 / l as f64));
            let x = vec![C::new(1.0, -0.5); 400];
            let y = fir.interp(&x, l);
            assert_eq!(y.len(), 400 * l);
            for v in &y[n..] {
                assert!((v - C::new(1.0, -0.5)).norm() < 2e-3, "L={l}: {v}");
            }
        }
    }

    /// A carrier interpolated up each chain (×2, ×3, ×4) leaves no image
    /// above −60 dB at multiples of the video rate away.
    #[test]
    fn up_chain_images_are_small() {
        let n = 4096;
        let f = -1.75 / 14.318; // the vision carrier at the video rate
        let x: Vec<C> = (0..n).map(|i| cis64(f * i as f64)).collect();
        for r in R_CHOICES {
            let mut c = up_chain(r);
            let y = run_up(&mut c, &x);
            let rf = r as f64;
            // level at the carrier and at its images (+k/R of the band rate)
            let tone = |fr: f64| -> f32 {
                let s: C = y[300..].iter().enumerate().map(|(i, v)| v * cis64(-fr * (i + 300) as f64)).sum();
                s.norm() / (y.len() - 300) as f32
            };
            let main = tone(f / rf);
            for k in 1..r {
                let image = tone(f / rf + k as f64 / rf);
                assert!(image / main < 1e-3, "R {r} image {k}: {} dB", 20.0 * (image / main).log10());
            }
        }
    }
}
#[cfg(test)]
mod zoom_bench {
    use super::*;
    #[test]
    #[ignore]
    fn zoom_cost() {
        let band: Vec<C> = (0..1 << 21).map(|i| C::new((i as f32 * 0.1).sin(), (i as f32 * 0.1).cos())).collect();
        for &(dc, dfir) in &[(64usize, 4usize), (8, 4), (1, 2)] {
            let fir = zoom_fir(dfir);
            let need = zoom_need(4096, dc, dfir, fir.len());
            let t = std::time::Instant::now();
            for _ in 0..5 {
                std::hint::black_box(zoom_decimate(&band, 0, need, 0.1, dc, dfir, &fir, 4096));
            }
            eprintln!("dc {dc} dfir {dfir}: need {need}: {:.2} ms", t.elapsed().as_secs_f64() * 1e3 / 5.0);
        }
    }
}

#[cfg(test)]
mod band_tests {
    use super::*;
    use crate::patch::{Io, Module, Raster};
    use crate::standard::System;

    /// One SDR on a test bench, frame by frame.
    struct Bench {
        std: Standard,
        r: Raster,
        m: Sdr,
        f: usize,
    }

    impl Bench {
        fn new(sys: System, set: &[(&str, f32)]) -> Self {
            let std = Standard::new(sys);
            let r = Raster::new(&std);
            let mut m = Sdr::new(&std);
            m.p.set("noise", -140.0);
            m.p.set("adc_bits", 16.0);
            for &(k, v) in set {
                m.p.set(k, v);
            }
            m.reset(&std);
            Bench { std, r, m, f: 0 }
        }
        fn fs(&self) -> f64 {
            self.std.fs * self.m.r as f64
        }
        fn centre(&self) -> f64 {
            band::centre_of(self.m.p.get("start") as f64, self.std.fs, self.m.r)
        }
        /// One frame: transmitter inputs `ins` (by input index), the band at
        /// Band in, the outputs in use; returns the signal outputs and Band out.
        fn frame(&mut self, ins: &[(usize, &[f32])], bin: Option<&BandFrame>, used: [bool; 4]) -> (Vec<Vec<f32>>, BandFrame) {
            let n = self.r.frame_len;
            let na = (AUDIO_RATE / self.std.frame_rate).round() as usize;
            let mut ins_all: Vec<Option<&[f32]>> = vec![None; NV + NA + 1];
            for &(i, x) in ins {
                ins_all[i] = Some(x);
            }
            let mut bands: Vec<Option<&BandFrame>> = vec![None; NV + NA + 1];
            bands[BAND_IN] = bin;
            let mut outs = vec![vec![0f32; n], vec![0f32; n], vec![0f32; n], Vec::new()];
            let mut bo = BandFrame::default();
            let pm = Vec::new();
            let mut audio = (vec![0.0; na], vec![0.0; na]);
            {
                let band_out: Vec<Option<&mut BandFrame>> = vec![None, None, None, used[3].then_some(&mut bo)];
                let mut io = Io { std: &self.std, r: &self.r, abs: (self.f * n) as u64, frame: self.f as u64, n, ins: &ins_all, outs: outs.iter_mut().map(|o| &mut o[..]).collect(), band_in: &bands, band_out, pm: &pm, audio: &mut audio, audio2: None, used: &used, native: None, t0: 0.0, hold: 1 };
                self.m.process(&mut io);
            }
            self.f += 1;
            (outs, bo)
        }
    }

    /// Frame `f` of a band (`r` × `fsv` around `c`) with a carrier of
    /// `dbm` at RF `f_rf`.
    fn tone(f: usize, n: usize, r: usize, fsv: f64, c: f64, f_rf: f64, dbm: f64) -> BandFrame {
        let fs = r as f64 * fsv;
        let a = band::dbm_amp(dbm);
        let data = (0..n * r)
            .map(|i| {
                let ph = ((f_rf - c) * ((f * n * r + i) as f64 / fs)).rem_euclid(1.0);
                cis64(ph) * a as f32
            })
            .collect();
        BandFrame { centre_hz: c, fs, r: r as u8, data }
    }

    /// Level (dBFS) of the carrier at baseband `f_bb` (Hz) in `band`, and
    /// what is left beside it (dB under the carrier).
    fn carrier(band: &[C], fs: f64, f_bb: f64) -> (f64, f64) {
        let k = band.len() as f64;
        let mut s = (0.0f64, 0.0f64);
        for (i, v) in band.iter().enumerate() {
            let w = cis64(-(f_bb * i as f64 / fs).rem_euclid(1.0));
            let z = *v * w;
            s.0 += z.re as f64 / k;
            s.1 += z.im as f64 / k;
        }
        let a2 = s.0 * s.0 + s.1 * s.1;
        let total: f64 = band.iter().map(|v| v.norm_sqr() as f64).sum::<f64>() / k;
        (10.0 * a2.log10(), 10.0 * ((total - a2).max(1e-30) / a2).log10())
    }

    /// A carrier on Band in is received at its frequency and at its level
    /// for every band width (×2 / ×3 / ×4, NTSC and PAL): −40 dBm with the
    /// antenna input's full scale −10 dBm reads −30 dBFS in the band and in
    /// RX 2 (AM, 10 kHz) tuned to it — the same band as the cable's (taken
    /// as it is) and a band of another width shifted 3.3 MHz (resampled).
    /// The antenna gain adds; the tuner's error moves the carrier as it moves
    /// the SDR's own stations.
    #[test]
    fn sdr_band_tone_is_received_at_its_frequency_and_level() {
        for sys in [System::NtscM, System::PalBG] {
            for ri in 0..3usize {
                let r = R_CHOICES[ri];
                for (r_src, shift) in [(r, 0.0), ([4, 2, 3][ri], 3.3e6)] {
                    let mut b = Bench::new(sys, &[("rate", ri as f32), ("rx2_mode", 5.0), ("rx2_bw", 10.0)]);
                    let (fsv, c) = (b.std.fs, b.centre());
                    // inside both bands
                    let f_rf = c + 0.3 * (0.5 * fsv * r.min(r_src) as f64 - 1.5e6 - shift);
                    b.m.p.set("rx2_f", ((f_rf - (c - 0.5 * b.fs())) / 1e6) as f32);
                    let n = b.r.frame_len;
                    for f in 0..3 {
                        let t = tone(f, n, r_src, fsv, c + shift, f_rf, -40.0);
                        b.frame(&[], Some(&t), [false, true, false, false]);
                    }
                    let (lvl, rest) = carrier(&b.m.band, b.fs(), f_rf - c);
                    let tag = format!("{sys:?} ×{r} from ×{r_src} shift {shift}");
                    assert!((lvl + 30.0).abs() < 0.02, "{tag}: {lvl} dBFS");
                    assert!(rest < -60.0, "{tag}: rest {rest} dB");
                    assert!((b.m.rx[1].pow_db as f64 + 30.0).abs() < 0.3, "{tag}: RX 2 reads {} dBFS", b.m.rx[1].pow_db);
                }
            }
        }
        // antenna gain +6 dB; tuner error 20 ppm moves it by −20e-6 × the LO
        let mut b = Bench::new(System::NtscM, &[("ant_db", 6.0), ("ppm", 20.0)]);
        let (fsv, c) = (b.std.fs, b.centre());
        let f_rf = c + 5.0e6;
        for f in 0..3 {
            let t = tone(f, b.r.frame_len, 3, fsv, c, f_rf, -40.0);
            b.frame(&[], Some(&t), [false; 4]);
        }
        let (lvl, _) = carrier(&b.m.band, b.fs(), f_rf - c - 20e-6 * c);
        assert!((lvl + 24.0).abs() < 0.02, "with gain: {lvl} dBFS");
    }

    /// Band out (the clean transmitters) into a second SDR's Band in gives
    /// that SDR the band its own transmitters would make with the same
    /// settings — video and sound transmitters, the tuner error and the
    /// receiver noise of the reader: its ADC band and its TV receiver's
    /// output match (the default full scales: −10 dBm both ways).
    #[test]
    fn sdr_band_out_into_band_in_equals_own_transmitters() {
        let std = Standard::new(System::NtscM);
        let n = Raster::new(&std).frame_len;
        // a composite-like video: sync-level pulses and a ramp per line
        let v: Vec<f32> = (0..n).map(|i| { let x = i % std.spl; if x < 60 { std.v_sync } else { std.v_black + (std.v_white - std.v_black) * (x as f32 / std.spl as f32) } }).collect();
        let a: Vec<f32> = (0..n).map(|i| 0.5 * (2.0 * std::f32::consts::PI * 1000.0 * i as f32 / std.fs as f32).sin()).collect();
        let ins: [(usize, &[f32]); 2] = [(0, &v), (NV, &a)];
        for ppm in [0.0f32, 20.0] {
            let common = [("noise", -55.0), ("ppm", ppm), ("rx1_f", 1.25)];
            // (the exciter: its clean sum as received (fast) / mixed again
            // with a tuner error and fading of its own receiver)
            let tx_set: &[(&str, f32)] = if ppm == 0.0 { &[] } else { &[("ppm", 37.0), ("fade", 12.0)] };
            let mut tx = Bench::new(System::NtscM, tx_set);
            let mut rx = Bench::new(System::NtscM, &common);
            let mut own = Bench::new(System::NtscM, &common);
            let (mut o_rx, mut o_own) = (Vec::new(), Vec::new());
            for _ in 0..4 {
                let (_, bo) = tx.frame(&ins, None, [false, false, false, true]);
                o_rx = rx.frame(&[], Some(&bo), [true, false, false, false]).0;
                o_own = own.frame(&ins, None, [true, false, false, false]).0;
            }
            let (x, y) = (&rx.m.band, &own.m.band);
            let rms = |z: &mut dyn Iterator<Item = f64>| { let v: Vec<f64> = z.collect(); (v.iter().sum::<f64>() / v.len() as f64).sqrt() };
            let d = rms(&mut x.iter().zip(y.iter()).map(|(p, q)| (*p - *q).norm_sqr() as f64));
            let s = rms(&mut y.iter().map(|q| q.norm_sqr() as f64));
            let dmax = x.iter().zip(y.iter()).map(|(p, q)| (*p - *q).norm()).fold(0.0f32, f32::max);
            eprintln!("loopback ppm {ppm}: band rms diff {:.2e} of {:.3e} (rel {:.2e}), max {:.2e}", d, s, d / s, dmax);
            // (16-bit ADC: 1 LSB = 3.05e-5; the two sums round differently,
            // and with a tuner error the carriers' f32 block phasors drift
            // apart by ~1e-7 rad per 64 samples within a chunk — measured
            // rel 4.6e-6 / 6.0e-5, i.e. −107 / −84 dB)
            let lim = if ppm == 0.0 { 1e-5 } else { 1e-4 };
            assert!(d / s < lim, "ppm {ppm}: band differs by {:.2e}", d / s);
            assert!(dmax <= 2.0 * 2f32.powi(-15), "ppm {ppm}: max {dmax}");
            let dv = (o_rx[0].iter().zip(&o_own[0]).map(|(p, q)| ((p - q) as f64).powi(2)).sum::<f64>() / n as f64).sqrt();
            eprintln!("loopback ppm {ppm}: TV receiver output rms diff {dv:.2e} V");
            assert!(dv < 1e-4, "ppm {ppm}: video differs by {dv} V rms");
        }
    }

    /// Band out is the exciter's clean sum: the SDR's fading, tuner error,
    /// noise, real anti-alias filter and front end are its receiver's and
    /// leave it untouched (bit-identical between two such settings; the
    /// received sum less the noise, taken when nothing differs, to 1e-7);
    /// its level follows `tx_fs_dbm`; the second choice re-sends the ADC's
    /// band at that level.
    #[test]
    fn sdr_band_out_is_the_clean_transmitters() {
        let std = Standard::new(System::PalBG);
        let n = Raster::new(&std).frame_len;
        let a = vec![0.0f32; n];
        let ins: [(usize, &[f32]); 1] = [(NV, &a)];
        let run = |set: &[(&str, f32)]| {
            let mut b = Bench::new(System::PalBG, set);
            let mut bo = BandFrame::default();
            for _ in 0..3 {
                bo = b.frame(&ins, None, [false, false, false, true]).1;
            }
            (bo, b)
        };
        let (clean, b) = run(&[("noise", -55.0)]);
        let (dirty, _) = run(&[("fade", 20.0), ("ppm", 50.0), ("aa", 1.0), ("noise", -30.0), ("rf_gain", 20.0), ("adc_bits", 6.0), ("pn_deg", 5.0), ("mp_us", 2.0)]);
        let (dirty2, _) = run(&[("fade", 3.0), ("ppm", -20.0), ("noise", -80.0), ("ip3", 0.0)]);
        assert_eq!(dirty.data, dirty2.data);
        let peak = dirty.data.iter().map(|v| v.norm()).fold(0.0f32, f32::max);
        let dmax = clean.data.iter().zip(&dirty.data).map(|(x, y)| (*x - *y).norm()).fold(0.0f32, f32::max);
        assert!(dmax <= 1e-6 * peak, "as received less the noise: {dmax} of {peak}");
        assert_eq!((clean.centre_hz, clean.fs, clean.r), (b.centre(), b.fs(), 3));
        // A1 (WFM, silent: a carrier) at −30 dBFS → −40 dBm at Band out
        let fa = b.m.p.get("a1_f") as f64 * 1e6 - 0.5 * b.fs();
        let (lvl, _) = carrier(&clean.data, b.fs(), fa);
        assert!((lvl + 40.0).abs() < 0.01, "Band out {lvl} dBm");
        let (louder, _) = run(&[("tx_fs_dbm", 0.0)]);
        assert!((carrier(&louder.data, b.fs(), fa).0 + 30.0).abs() < 0.01);
        // second choice: the ADC's band × the exciter's level
        let (adc, b) = run(&[("band_out", 1.0), ("noise", -60.0)]);
        let k = amp(-10.0);
        assert!(adc.data.iter().zip(&b.m.band).all(|(x, y)| *x == *y * k));
    }
}
