//! The SDR's transmitters (video: AM-VSB −/+, inverted VSB, DSB −/+, FM; sound: WFM, NFM, AM,
//! DSB, USB, LSB, FM stereo), shared by the SDR and the radio-waves module's TX antennas with
//! built-in modulators (design D3). Moved here from `sdr.rs` without any change to the arithmetic:
//! the SDR's output is bit-identical (regression patches, `up_chain_images_are_small` and the
//! other SDR tests).
//!
//! Per frame a transmitter is *prepared* (`prepare_video` / `prepare_audio`: envelope, sideband
//! filter, sound carrier, the carrier moved to −1.75 MHz at the video rate, the interpolation to
//! the band rate deferred; sound modulated at 1.536 MHz) into a `VOut` / `AOut`; a band mixer then
//! sums the prepared transmitters chunk by chunk (`Mixer::chunk` → `Chunk::block`: one 64-sample
//! block at a time, block phasor × the carrier's table) — all of them (the SDR's band) or one
//! (`Sel`: the RF module's feed of one TX antenna).
//!
//! Levels: a 0 dBFS transmitter is a unit-amplitude carrier (negative AM: sync tip = 1); the
//! caller scales (the SDR: dBFS; the RF module: √mW of the transmitter's power).

use super::sdr::{cis64, cis_fast, design_lp, fm_phases, phasors, preemph, stepped_phases, tx_tv, Fir, Interp, InterpR, Ols, Osc, TvShape, CH, TA_MUL};
use super::sdr::{mix_block, mix_ramp, up_chain};
use crate::stage::AUDIO_RATE;
use crate::standard::Standard;
use rayon::prelude::*;
use rustfft::num_complex::Complex32 as C;

pub(crate) struct VideoTx {
    vsb: Option<Ols>,
    pub(crate) up: Vec<(Fir, usize)>,
    /// Phase of the sound carrier / subcarrier, of the video-rate rotation
    /// and of the band rotation (cycles).
    ph_snd: f64,
    ph_v: f64,
    ph_band: f64,
    /// FM video: integrated phase (cycles).
    ph_fm: f64,
    /// The same two phases for Band out (the clean exciter: no tuner error).
    ph_band_c: f64,
    ph_fm_c: f64,
    emph: (f32, f32),
    pub(crate) fade: f32,
    /// The VSB-filtered signal (kept: no new buffer every frame).
    bbuf: Vec<C>,
    /// FM: the video's interpolation to the band rate (real; made with
    /// the up chain's filter when FM is first used).
    up_fm: Option<InterpR>,
    /// FM: the band-rate video (kept from frame to frame).
    fm_buf: Vec<f32>,
}

impl VideoTx {
    pub(crate) fn new(r: usize) -> Self {
        VideoTx {
            vsb: None,
            up: up_chain(r),
            ph_snd: 0.0,
            ph_v: 0.0,
            ph_band: 0.0,
            ph_fm: 0.0,
            ph_band_c: 0.0,
            ph_fm_c: 0.0,
            emph: (0.0, 0.0),
            fade: 1.0,
            bbuf: Vec::new(),
            up_fm: None,
            fm_buf: Vec::new(),
        }
    }
}

pub(crate) struct AudioTx {
    up: Fir,
    hilb: Fir,
    /// The Hilbert transformer's delay (31 samples) for the real part.
    dly: Fir,
    emph: (f32, f32),
    ph_fm: f64,
    ph_band: f64,
    /// Band out's carrier phase (no tuner error).
    ph_band_c: f64,
    /// Last modulated sample of the previous frame (interpolation start).
    prev: C,
    pub(crate) fade: f32,
    /// FM stereo: the right channel's pre-emphasis, the 15 kHz low-pass of
    /// L / R (as re / im) and the 19 kHz pilot's phase (cycles).
    emph_r: (f32, f32),
    st_lp: Fir,
    ph_pilot: f64,
}

impl AudioTx {
    pub(crate) fn new() -> Self {
        // Hilbert transformer (63 taps) as a band-pass shifted to +¼ of the
        // rate is overkill: the analytic signal is taken by an FIR of the
        // ideal 90° response
        let n = 63;
        let m = (n - 1) / 2;
        let hil: Vec<f32> = (0..n)
            .map(|i| {
                let t = i as isize - m as isize;
                if t % 2 == 0 {
                    0.0
                } else {
                    let w = 0.42 - 0.5 * (2.0 * std::f64::consts::PI * i as f64 / (n - 1) as f64).cos() + 0.08 * (4.0 * std::f64::consts::PI * i as f64 / (n - 1) as f64).cos();
                    (2.0 / (std::f64::consts::PI * t as f64) * w) as f32
                }
            })
            .collect();
        let mut dly = vec![0.0f32; n];
        dly[m] = 1.0;
        AudioTx { up: Fir::new(design_lp(TA_MUL * 16 + 1, 0.5 / TA_MUL as f64 * 0.9)), hilb: Fir::new(hil), dly: Fir::new(dly), emph: (0.0, 0.0), ph_fm: 0.0, ph_band: 0.0, ph_band_c: 0.0, prev: C::new(0.0, 0.0), fade: 1.0, emph_r: (0.0, 0.0), st_lp: Fir::new(design_lp(95, 15.5e3 / AUDIO_RATE)), ph_pilot: 0.0 }
    }
}

/// A video transmitter's signal for the mixer: at the band rate
/// (FM), or the deferred last interpolation stage (AM).
pub(crate) enum Sig {
    Up(Interp),
    /// FM video: the band-rate video `x`, the phase at each mixer
    /// chunk's start, carrier and deviation (cycles / band sample):
    /// the carrier is made in the mixer, chunk by chunk (no
    /// band-rate complex buffer: the same values, half the memory
    /// traffic).
    /// (`starts_c`, `fcc`: the same for Band out, without the
    /// tuner error)
    Fm { x: Vec<f32>, starts: Vec<f64>, fc: f64, dev: f64, starts_c: Vec<f64>, fcc: f64 },
}

pub(crate) struct VOut {
    pub(crate) u: Sig,
    /// cycles / band sample to rotate by, its start phase, amplitude
    pub(crate) f: f64,
    pub(crate) ph: f64,
    pub(crate) a0: f32,
    pub(crate) a1: f32,
    /// Band out (the clean exciter): carrier without the tuner error,
    /// its start phase, the level without fading / anti-alias filter
    pub(crate) fcl: f64,
    pub(crate) phc: f64,
    pub(crate) ac: f32,
}

pub(crate) struct AOut {
    pub(crate) z: Vec<C>,
    pub(crate) prev: C,
    pub(crate) f: f64,
    pub(crate) ph: f64,
    pub(crate) a0: f32,
    pub(crate) a1: f32,
    /// Band out: as `VOut`
    pub(crate) fcl: f64,
    pub(crate) phc: f64,
    pub(crate) ac: f32,
}

/// A video transmitter's settings for one frame (the caller reads its knobs).
pub(crate) struct VSet {
    /// modulation (`TX_V_MODES` index)
    pub modu: usize,
    /// carrier (cycles / band sample) as received, as sent (Band out: no tuner error)
    pub fc: f64,
    pub fcc: f64,
    /// level as received (× anti-alias attenuation), as sent
    pub level: f32,
    pub lc: f32,
    /// fading gain at the frame's start / end
    pub fade0: f32,
    pub fade1: f32,
    /// FM deviation, MHz
    pub dev_mhz: f32,
    /// sound carrier level (amplitude)
    pub snd_a: f32,
}

/// Prepare a video transmitter for this frame: composite `v` (n samples), its sound `snd`
/// (48 kHz) — the SDR's per-transmitter work before the mixer.
pub(crate) fn prepare_video(tx: &mut VideoTx, v: &[f32], snd: Option<&Vec<f32>>, s: &VSet, std: &Standard, r_band: usize, n: usize) -> VOut {
    let fsv = std.fs;
    let fs = fsv * r_band as f64;
    let nb = n * r_band;
    let v_white = std.v_white;
    let v_sync = std.v_sync;
    let snd_off = std.sound_offset;
    let snd_dev = std.sound_dev;
    let (modu, fc, fcc, level, lc, fade0, fade1, snd_a) = (s.modu, s.fc, s.fcc, s.level, s.lc, s.fade0, s.fade1, s.snd_a);
    let span_v = (v_white - v_sync).max(1e-3);
    if modu == 2 {
        // wideband FM: video (+ a 6.5 MHz sound subcarrier) → band
        // rate → phase
        let dev = s.dev_mhz as f64 * 1e6 / fs;
        let mid = 0.5 * (v_white + v_sync);
        let mut x: Vec<f32> = v.iter().map(|&s| ((s - mid) * 2.0 / span_v).clamp(-1.5, 1.5)).collect();
        if let Some(a) = snd {
            let a = preemph(a, 75e-6, &mut tx.emph);
            let step = 6.5e6 / fsv;
            let dv = 50e3 / fsv;
            let last = a.len().saturating_sub(1);
            let mut phs = Vec::with_capacity(n);
            stepped_phases(&mut tx.ph_snd, n, a.len(), |i| step + dv * a[i.min(last)] as f64, &mut phs);
            x.par_chunks_mut(8192).zip(phs.par_chunks(8192)).for_each(|(xc, pc)| {
                for (s, &p) in xc.iter_mut().zip(pc) {
                    *s += 0.2 * snd_a * cis_fast(p).im;
                }
            });
        }
        // to the band rate (real: the chain's one stage, its filter)
        if tx.up_fm.as_ref().is_none_or(|u| u.l != tx.up[0].1) {
            tx.up_fm = Some(InterpR::new(&tx.up[0].0.h, tx.up[0].1));
        }
        let mut x4 = std::mem::take(&mut tx.fm_buf);
        tx.up_fm.as_mut().unwrap().run_into(&x, &mut x4);
        // phase: chunk prefix sums, then each chunk on its own
        let sums: Vec<f64> = x4.par_chunks(CH).map(|c| c.iter().map(|&v| v as f64).sum()).collect();
        let mut starts = Vec::with_capacity(sums.len());
        let mut starts_c = Vec::with_capacity(sums.len());
        let mut acc = tx.ph_fm;
        let mut accc = tx.ph_fm_c;
        for (ci, s) in sums.iter().enumerate() {
            starts.push(acc + fc * (ci * CH) as f64);
            starts_c.push(accc + fcc * (ci * CH) as f64);
            acc += dev * s;
            accc += dev * s;
        }
        tx.ph_fm = (acc + fc * nb as f64).fract();
        tx.ph_fm_c = (accc + fcc * nb as f64).fract();
        return VOut { u: Sig::Fm { x: x4, starts, fc, dev, starts_c, fcc }, f: 0.0, ph: 0.0, a0: level * fade0, a1: level * fade1, fcl: 0.0, phc: 0.0, ac: lc };
    }
    // AM: envelope (negative: sync tip 100 %, white 12.5 %;
    // positive: sync 2 %, white 100 %), mapped as the sideband
    // filter reads it
    let (shape, neg) = tx_tv(modu).unwrap_or((TvShape::Vsb, true));
    let (ea, eb) = if neg { (1.0, -0.875 / span_v) } else { (0.02, 0.98 / span_v) };
    let env = move |s: f32| -> f32 { (ea + eb * (s - v_sync)).clamp(0.0, 1.2) };
    // sideband filter: VSB keeps the lower sideband to the
    // vestige and the upper to the video band; inverted VSB the
    // mirror; DSB the video band on both sides (the same filter,
    // the same cost: only its shape differs)
    let vest = std.vsb_lower.max(0.5e6);
    let upper = std.rf_video_bw;
    let kv = vec![vest as u32, upper as u32, fsv as u32, shape as u32];
    const VL: usize = 4096;
    if tx.vsb.as_ref().is_none_or(|o| o.key != kv) {
        let (lo, hi) = match shape {
            TvShape::Vsb => (-vest / fsv, upper / fsv),
            TvShape::VsbInv => (-upper / fsv, vest / fsv),
            TvShape::Dsb => (-upper / fsv, upper / fsv),
        };
        let tr = 0.3e6 / fsv;
        tx.vsb = Some(Ols::new(VL, 255, move |f| {
            let g = if f < lo - tr || f > hi + tr {
                0.0
            } else if f < lo + tr {
                0.5 - 0.5 * (std::f64::consts::PI * (f - (lo - tr)) / (2.0 * tr)).cos()
            } else if f > hi - tr {
                0.5 + 0.5 * (std::f64::consts::PI * (f - (hi - tr)) / (2.0 * tr)).cos()
            } else {
                1.0
            };
            C::new(g as f32, 0.0)
        }, kv));
    }
    // the carrier moves to fv (the channel then fits the
    // interpolation filter) inside the sideband filter: fv on the
    // filter's bin grid (−501 bins ≈ −1.751 MHz in NTSC; inverted
    // +501, DSB 0)
    let sbins = (shape.carrier_hz() / fsv * VL as f64).round() as isize;
    let fvt = sbins as f64 / VL as f64; // cycles / video sample
    let lup = tx.up[0].1;
    let stage = &mut tx.up[0].0;
    let hl = stage.hist_len();
    // [interpolator history | this frame]: filled in place
    let mut ext = std::mem::take(&mut tx.bbuf);
    ext.resize(hl + n, C::new(0.0, 0.0));
    tx.vsb.as_mut().unwrap().process_real_shift(n, env, &v[..n], sbins, tx.ph_v, &mut ext[hl..]);
    tx.ph_v = (tx.ph_v + fvt * n as f64).rem_euclid(1.0);
    // sound carrier (FM; AM for System L) at the standard's
    // offset (inverted VSB: below the vision carrier, the FM
    // mirrored too), already moved by fv
    if let Some(a) = snd {
        let a = preemph(a, std.sound_preemph, &mut tx.emph);
        let sg = if shape == TvShape::VsbInv { -1.0 } else { 1.0 };
        let step = sg * snd_off / fsv + fvt;
        let dv = sg * snd_dev / fsv;
        let ra = a.len() as f64 / n as f64;
        let last = a.len().saturating_sub(1);
        let fm = std.sound_fm;
        // phases (FM: the sound moves the frequency, one step
        // per sound sample), then the carrier in one vectorised
        // pass
        let mut phs = Vec::with_capacity(n);
        stepped_phases(&mut tx.ph_snd, n, a.len(), |i| step + if fm { dv * a[i.min(last)] as f64 } else { 0.0 }, &mut phs);
        const T: usize = 8192;
        if fm {
            ext[hl..].par_chunks_mut(T).zip(phs.par_chunks(T)).for_each(|(ec, pc)| {
                for (s, &p) in ec.iter_mut().zip(pc) {
                    *s += cis_fast(p) * snd_a;
                }
            });
        } else {
            ext[hl..].par_chunks_mut(T).zip(phs.par_chunks(T)).enumerate().for_each(|(c, (ec, pc))| {
                for (jj, (s, &p)) in ec.iter_mut().zip(pc).enumerate() {
                    let j = c * T + jj;
                    let av = a[((j as f64 * ra) as usize).min(last)];
                    *s += cis_fast(p) * (snd_a * (1.0 + 0.8 * av));
                }
            });
        }
    }
    let u = Sig::Up(stage.interp_defer_ext(ext, lup));
    let f = fc - fvt / r_band as f64;
    let ph0 = tx.ph_band;
    tx.ph_band = (tx.ph_band + f * nb as f64).rem_euclid(1.0);
    let fcl = fcc - fvt / r_band as f64;
    let phc = tx.ph_band_c;
    tx.ph_band_c = (tx.ph_band_c + fcl * nb as f64).rem_euclid(1.0);
    VOut { u, f, ph: ph0, a0: level * fade0, a1: level * fade1, fcl, phc, ac: lc }
}

/// A sound transmitter's settings for one frame.
pub(crate) struct ASet {
    /// modulation (`TX_A_MODES` index)
    pub modu: usize,
    /// carrier (cycles / band sample) as received, as sent
    pub f: f64,
    pub fcl: f64,
    /// level as received (× anti-alias attenuation), as sent
    pub level: f32,
    pub ac: f32,
    pub fade0: f32,
    pub fade1: f32,
    /// FM pre-emphasis τ (s; 0 = off)
    pub tau: f64,
    /// FM deviation, kHz
    pub dev_khz: f32,
    /// AM depth (0…1)
    pub depth: f32,
}

/// Prepare a sound transmitter for this frame: its sound `a` (48 kHz) and, for WFM stereo, the
/// right channel `ar` (L = `a`); other modes send a stereo pair as mono (L + R)/2.
pub(crate) fn prepare_audio(tx: &mut AudioTx, a: &Vec<f32>, ar: Option<&Vec<f32>>, s: &ASet, nb: usize) -> AOut {
    let modu = s.modu;
    // other modes than WFM carry a stereo pair as mono (L+R)/2
    let mixed: Option<Vec<f32>> = ar.filter(|_| modu != 0).map(|r| a.iter().zip(r).map(|(x, y)| 0.5 * (x + y)).collect());
    let a = mixed.as_ref().unwrap_or(a);
    let ar = ar.filter(|_| modu == 0);
    let level = s.level;
    let (fade0, fade1) = (s.fade0, s.fade1);
    let tau = s.tau;
    let ra = AUDIO_RATE * TA_MUL as f64;
    if let Some(ar) = ar {
        // FM stereo multiplex (Zenith-GE pilot-tone system): L and
        // R pre-emphasised, low-passed to 15 kHz, interpolated
        // together (L = re, R = im), then
        // mpx = 0.45 (L+R) + 0.45 (L−R) sin 2θ + 0.1 sin θ,
        // θ the 19 kHz pilot; the 75 kHz deviation for mpx = 1
        let l = preemph(a, tau, &mut tx.emph);
        let r = preemph(ar, tau, &mut tx.emph_r);
        let x: Vec<C> = l.iter().zip(&r).map(|(&a, &b)| C::new(a, b)).collect();
        let x = tx.st_lp.decim(&x, 1);
        let up = tx.up.interp(&x, TA_MUL);
        let dev = s.dev_khz as f64 * 1e3 / ra;
        let dp = 19e3 / ra;
        let mut pil = Vec::with_capacity(up.len());
        phasors(tx.ph_pilot, dp, up.len(), &mut pil);
        tx.ph_pilot = (tx.ph_pilot + dp * up.len() as f64).rem_euclid(1.0);
        let mpx = up.iter().zip(&pil).map(|(v, p)| {
            let (s1, c1) = (p.im, p.re);
            let s2 = 2.0 * s1 * c1;
            0.45 * (v.re + v.im) + 0.45 * (v.re - v.im) * s2 + 0.1 * s1
        });
        let mut phs = Vec::with_capacity(up.len());
        fm_phases(&mut tx.ph_fm, mpx.map(|m| dev * m as f64), &mut phs);
        let z: Vec<C> = phs.iter().map(|&p| cis_fast(p)).collect();
        let f = s.f;
        let ph0 = tx.ph_band;
        tx.ph_band = (tx.ph_band + f * nb as f64).rem_euclid(1.0);
        let (fcl, phc) = (s.fcl, tx.ph_band_c);
        tx.ph_band_c = (phc + fcl * nb as f64).rem_euclid(1.0);
        let prev = tx.prev;
        tx.prev = z.last().copied().unwrap_or(prev);
        return AOut { z, prev, f, ph: ph0, a0: level * fade0, a1: level * fade1, fcl, phc, ac: s.ac };
    }
    let base: Vec<C> = match modu {
        0 | 1 => {
            let a = preemph(a, tau, &mut tx.emph);
            a.iter().map(|&x| C::new(x, 0.0)).collect()
        }
        4 | 5 => {
            // analytic signal: x + j·H{x} (USB), x − j·H{x} (LSB)
            let x: Vec<C> = a.iter().map(|&v| C::new(v, 0.0)).collect();
            let hq = tx.hilb.decim(&x, 1);
            let s = if modu == 4 { 1.0 } else { -1.0 };
            // (the real part delayed as the transformer delays)
            let delayed = tx.dly.decim(&x, 1);
            delayed.iter().zip(&hq).map(|(xr, h)| C::new(xr.re, s * h.re)).collect()
        }
        _ => a.iter().map(|&x| C::new(x, 0.0)).collect(),
    };
    let up = tx.up.interp(&base, TA_MUL);
    let z: Vec<C> = match modu {
        0 | 1 => {
            let dev = s.dev_khz as f64 * 1e3 / ra;
            let mut phs = Vec::with_capacity(up.len());
            fm_phases(&mut tx.ph_fm, up.iter().map(|v| dev * v.re as f64), &mut phs);
            phs.iter().map(|&p| cis_fast(p)).collect()
        }
        2 => {
            let m = s.depth;
            up.iter().map(|v| C::new((1.0 + m * v.re).max(0.0), 0.0)).collect()
        }
        3 => up.iter().map(|v| C::new(v.re, 0.0)).collect(),
        _ => up,
    };
    let f = s.f;
    let ph0 = tx.ph_band;
    tx.ph_band = (tx.ph_band + f * nb as f64).rem_euclid(1.0);
    let (fcl, phc) = (s.fcl, tx.ph_band_c);
    tx.ph_band_c = (phc + fcl * nb as f64).rem_euclid(1.0);
    let prev = tx.prev;
    tx.prev = z.last().copied().unwrap_or(prev);
    AOut { z, prev, f, ph: ph0, a0: level * fade0, a1: level * fade1, fcl, phc, ac: s.ac }
}

/// The transmitters' frame buffers go back for the next frame.
pub(crate) fn recycle(vtx: &mut [VideoTx], vouts: Vec<Option<VOut>>) {
    for (tx, vo) in vtx.iter_mut().zip(vouts) {
        match vo {
            Some(VOut { u: Sig::Up(ip), .. }) => tx.bbuf = ip.ext,
            Some(VOut { u: Sig::Fm { x, .. }, .. }) => tx.fm_buf = x,
            _ => {}
        }
    }
}

/// Which prepared transmitters a chunk mixes.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(crate) enum Sel {
    All,
    /// video transmitter i (index into the `vouts` slice) only
    Video(usize),
    /// sound transmitter j only
    Audio(usize),
}

/// The band mixer's per-frame part: the prepared transmitters and their carrier tables (the
/// received carriers, and the clean ones for the SDR's Band out when `clean`).
pub(crate) struct Mixer<'a> {
    vouts: &'a [Option<VOut>],
    aouts: &'a [Option<AOut>],
    v_osc: Vec<Osc>,
    a_osc: Vec<Osc>,
    v_osc_c: Vec<Osc>,
    a_osc_c: Vec<Osc>,
    clean: bool,
    nb: usize,
}

/// Linear interpolation of a sound-rate signal at band sample m (of nb).
#[inline]
fn at(ao: &AOut, m: usize, nb: usize) -> C {
    let l = ao.z.len();
    let u = m as f64 * (l as f64 / nb as f64);
    let i = u as usize;
    let f = (u - i as f64) as f32;
    let x0 = if i == 0 { ao.prev } else { ao.z[(i - 1).min(l - 1)] };
    let x1 = ao.z[i.min(l - 1)];
    x0 + (x1 - x0) * f
}

impl<'a> Mixer<'a> {
    /// Per-carrier oscillator tables (built once per frame). `clean`: also mix every
    /// transmitter's clean carrier into the second accumulator (SDR Band out).
    pub(crate) fn new(vouts: &'a [Option<VOut>], aouts: &'a [Option<AOut>], clean: bool, nb: usize) -> Self {
        let v_osc: Vec<Osc> = vouts.iter().map(|v| v.as_ref().map_or_else(|| Osc::new(0.0), |v| Osc::new(v.f))).collect();
        let a_osc: Vec<Osc> = aouts.iter().map(|v| v.as_ref().map_or_else(|| Osc::new(0.0), |v| Osc::new(v.f))).collect();
        let v_osc_c: Vec<Osc> = vouts.iter().map(|v| v.as_ref().filter(|_| clean).map_or_else(|| Osc::new(0.0), |v| Osc::new(v.fcl))).collect();
        let a_osc_c: Vec<Osc> = aouts.iter().map(|v| v.as_ref().filter(|_| clean).map_or_else(|| Osc::new(0.0), |v| Osc::new(v.fcl))).collect();
        Mixer { vouts, aouts, v_osc, a_osc, v_osc_c, a_osc_c, clean, nb }
    }
    fn vsel(sel: Sel, i: usize) -> bool {
        matches!(sel, Sel::All) || sel == Sel::Video(i)
    }
    fn asel(sel: Sel, j: usize) -> bool {
        matches!(sel, Sel::All) || sel == Sel::Audio(j)
    }
    /// Deferred interpolations a chunk of `sel` runs (× chunk length = the scratch it needs).
    pub(crate) fn n_up(&self, sel: Sel) -> usize {
        self.vouts.iter().enumerate().filter(|(i, v)| Self::vsel(sel, *i) && v.as_ref().is_some_and(|v| matches!(v.u, Sig::Up(_)))).count()
    }
    /// The state of chunk `ci` (band samples ci·CH …, `len` of them): the deferred
    /// interpolations of this chunk into `vb` (scratch of `n_up(sel)`·len, at least len), the
    /// carrier phasors at the chunk start.
    pub(crate) fn chunk<'b>(&'b self, ci: usize, len: usize, vb: &'b mut [C], sel: Sel) -> Chunk<'b> {
        let m0 = ci * CH;
        // per video transmitter: its band-rate samples for this chunk
        let mut vsrc: Vec<&[C]> = Vec::with_capacity(self.vouts.len());
        {
            let mut rest: &mut [C] = vb;
            for (_, vo) in self.vouts.iter().enumerate().filter(|(i, _)| Self::vsel(sel, *i)).filter_map(|(i, v)| v.as_ref().map(|v| (i, v))) {
                match &vo.u {
                    // (made in the block loop below)
                    Sig::Fm { .. } => vsrc.push(&[]),
                    Sig::Up(ip) => {
                        let (mine, r) = std::mem::take(&mut rest).split_at_mut(len);
                        // (chunks start on whole interpolation groups: CH)
                        ip.block(m0 / ip.l, mine);
                        vsrc.push(mine);
                        rest = r;
                    }
                }
            }
        }
        let vos: Vec<(&VOut, &Osc)> = self.vouts.iter().zip(&self.v_osc).enumerate().filter(|(i, _)| Self::vsel(sel, *i)).filter_map(|(_, (v, os))| v.as_ref().map(|v| (v, os))).collect();
        let aos: Vec<(&AOut, &Osc)> = self.aouts.iter().zip(&self.a_osc).enumerate().filter(|(j, _)| Self::asel(sel, *j)).filter_map(|(_, (a, os))| a.as_ref().filter(|a| !a.z.is_empty()).map(|a| (a, os))).collect();
        let vosc_c: Vec<&Osc> = self.vouts.iter().zip(&self.v_osc_c).enumerate().filter(|(i, _)| Self::vsel(sel, *i)).filter_map(|(_, (v, os))| v.as_ref().map(|_| os)).collect();
        let aosc_c: Vec<&Osc> = self.aouts.iter().zip(&self.a_osc_c).enumerate().filter(|(j, _)| Self::asel(sel, *j)).filter_map(|(_, (a, os))| a.as_ref().filter(|a| !a.z.is_empty()).map(|_| os)).collect();
        let vpc: Vec<C> = vos.iter().map(|(vo, _)| cis64(vo.phc + vo.fcl * m0 as f64)).collect();
        let fmpc: Vec<f64> = vos.iter().map(|(vo, _)| if let Sig::Fm { starts_c, .. } = &vo.u { starts_c[ci].rem_euclid(1.0) } else { 0.0 }).collect();
        let apc: Vec<C> = aos.iter().map(|(ao, _)| cis64(ao.phc + ao.fcl * m0 as f64)).collect();
        // carrier phasors at the chunk start
        let vp: Vec<C> = vos.iter().map(|(vo, _)| cis64(vo.ph + vo.f * m0 as f64)).collect();
        // FM video: the phase of the next sample (wrapped to 0…1)
        let fmp: Vec<f64> = vos.iter().map(|(vo, _)| if let Sig::Fm { starts, .. } = &vo.u { starts[ci].rem_euclid(1.0) } else { 0.0 }).collect();
        let ap: Vec<C> = aos.iter().map(|(ao, _)| cis64(ao.ph + ao.f * m0 as f64)).collect();
        let nb = self.nb;
        let ax0: Vec<C> = aos.iter().map(|(ao, _)| at(ao, m0, nb)).collect();
        Chunk { vsrc, vos, aos, vosc_c, aosc_c, vpc, fmpc, apc, vp, fmp, ap, ax0, clean: self.clean, nb }
    }
}

/// One chunk of the band mixer in progress (see `Mixer::chunk`).
pub(crate) struct Chunk<'b> {
    vsrc: Vec<&'b [C]>,
    vos: Vec<(&'b VOut, &'b Osc)>,
    aos: Vec<(&'b AOut, &'b Osc)>,
    vosc_c: Vec<&'b Osc>,
    aosc_c: Vec<&'b Osc>,
    vpc: Vec<C>,
    fmpc: Vec<f64>,
    apc: Vec<C>,
    vp: Vec<C>,
    fmp: Vec<f64>,
    ap: Vec<C>,
    ax0: Vec<C>,
    clean: bool,
    nb: usize,
}

impl Chunk<'_> {
    /// Add the chunk's transmitters to block `bi` (band samples m … m + bl, bl ≤ SB) of `acc`
    /// (the clean carriers to `acc2` when the mixer is `clean`); `tfrac` = where the block is in
    /// the frame (fading ramp).
    #[inline]
    pub(crate) fn block(&mut self, acc: &mut [C], acc2: &mut [C], m: usize, bi: usize, bl: usize, tfrac: f32) {
        use super::sdr::SB;
        let clean = self.clean;
        // video: u · carrier (block phasor × table), fade ramp
        for (k, (vo, os)) in self.vos.iter().enumerate() {
            let a = vo.a0 + (vo.a1 - vo.a0) * tfrac;
            if let Sig::Fm { x, fc, dev, fcc, .. } = &vo.u {
                // the FM carrier: phase after phase (the
                // increment after each sample), × the level as
                // `mix_block` multiplies by (a, 0)
                // (the phases first — a serial sum —, then the
                // carrier in a loop that vectorises)
                let p = &mut self.fmp[k];
                let mut phs = [0f32; SB];
                for (ph, &xv) in phs.iter_mut().zip(&x[m..m + bl]) {
                    *ph = *p as f32;
                    let mut q = *p + (fc + dev * xv as f64);
                    if q >= 1.0 {
                        q -= 1.0;
                    } else if q < 0.0 {
                        q += 1.0;
                    }
                    *p = q;
                }
                for (y, &ph) in acc.iter_mut().zip(&phs[..bl]) {
                    let c = cis_fast(ph);
                    *y += C::new(c.re * a - c.im * 0.0, c.re * 0.0 + c.im * a);
                }
                if clean {
                    // (Band out: the same, from its own phase)
                    let p = &mut self.fmpc[k];
                    for (ph, &xv) in phs.iter_mut().zip(&x[m..m + bl]) {
                        *ph = *p as f32;
                        let mut q = *p + (fcc + dev * xv as f64);
                        if q >= 1.0 {
                            q -= 1.0;
                        } else if q < 0.0 {
                            q += 1.0;
                        }
                        *p = q;
                    }
                    for (y, &ph) in acc2.iter_mut().zip(&phs[..bl]) {
                        *y += cis_fast(ph) * vo.ac;
                    }
                }
                continue;
            }
            mix_block(acc, &self.vsrc[k][bi * SB..bi * SB + bl], self.vp[k] * a, &os.tab);
            self.vp[k] = os.next(self.vp[k]);
            if clean {
                mix_block(acc2, &self.vsrc[k][bi * SB..bi * SB + bl], self.vpc[k] * vo.ac, &self.vosc_c[k].tab);
                self.vpc[k] = self.vosc_c[k].next(self.vpc[k]);
            }
        }
        // sound: a straight line between the exact values at the
        // block ends (one sound sample spans ~19–46 band samples),
        // (x0 + dx·j) on the carrier
        let nb = self.nb;
        for (k, (ao, os)) in self.aos.iter().enumerate() {
            let x1 = at(ao, m + bl, nb);
            let dx = (x1 - self.ax0[k]) / bl as f32;
            let a = ao.a0 + (ao.a1 - ao.a0) * tfrac;
            let pa = self.ap[k] * a;
            mix_ramp(acc, self.ax0[k] * pa, dx * pa, &os.tab, &os.jtab);
            self.ap[k] = os.next(self.ap[k]);
            if clean {
                let pc = self.apc[k] * ao.ac;
                mix_ramp(acc2, self.ax0[k] * pc, dx * pc, &self.aosc_c[k].tab, &self.aosc_c[k].jtab);
                self.apc[k] = self.aosc_c[k].next(self.apc[k]);
            }
            self.ax0[k] = x1;
        }
    }
}
