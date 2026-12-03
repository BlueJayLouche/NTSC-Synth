//! (v0.8.115) The channel's sound through the cable plant.
//!
//! Headend: the programme audio (48 kHz, L / R) on the aural carrier, `snd_db` under the vision
//! carrier at +sound_offset: FM at the standard's rated deviation with its pre-emphasis; on
//! NTSC-M and PAL-M ("Auto") BTSC stereo as rf.rs builds it ((L+R)/2, the pilot at fH, the
//! dbx-compressed (L−R)/2 on 2fH, locked to the line); SECAM-L: AM, 80 %, no pre-emphasis.
//! Worked at fd = fs/32 round the aural carrier (its phasor, the carrier's offset taken out):
//! the intercarrier sound needs nothing of the picture's spectrum but the vision carrier.
//! Plant: the aural carrier's level at its frequency (the in-channel tilt; the amplifiers'
//! noise is flat, so the tilt moves the sound's C/N), the two micro-reflections (delayed copies
//! of the carrier: multipath distortion of the FM), the amplifiers' hum (AM: heard on AM sound;
//! the FM receiver's limiter drops it), thermal noise at the plant's C/N (the vision carrier's
//! noise density, the C/N quoted to its peak).
//! Set-top: intercarrier (the aural carrier beaten against the vision carrier `V` as the IF
//! passes it — with the envelope detector V's own phase, sample by sample, with the PLL
//! detector as the loop follows it: V's phase, the quadrature the vestigial sideband and the
//! receiver's Nyquist slope give the picture, more of it when mistuned, lands in the sound as
//! a line-rate whine) or
//! quasi-split (against V as a 2 kHz loop follows it: the picture's quadrature, the line-rate
//! whine with it, mostly gone);
//! either way the tuner's LO (fine tuning, phase noise) cancels; a phase discriminator; the
//! BTSC decoder (pilot PLL, dbx expander, its noise detector's blend to mono: rf.rs's) or the
//! mono path; de-emphasis; 48 kHz.
//! Not modelled: A2 / NICAM (mono FM on the standards that used them; the RF link has them);
//! the scrambler's tag (AM on the aural carrier, under the FM limiter); XMOD and the beats on
//! the aural carrier (the beats fall on the vision carriers and ±0.75 / ±1.25 MHz from them,
//! not on the sound); the IF's sound shelf (it takes the carrier and the noise round it alike).

use super::{frac64, sincos_poly};
use crate::rf::stereo::{disc_cycles, lock_phase, Aud48, AudioPath, BtscRx, Dbx, Interp48};
use ntsc_base::dsp::{cubic_at, lowpass, Biquad, Rng, StreamFir};
use ntsc_base::stage::{Block, AUDIO_RATE};
use ntsc_base::standard::{Standard, System};
use rayon::prelude::*;
use std::f64::consts::PI;

/// The sound's composite / discriminator rate: fs / SND_D (rf.rs's fd).
pub(super) const SND_D: usize = 32;
/// Transmit look-ahead (s): the composite reads the 48 kHz programme this much earlier (the
/// 48 kHz interpolator's taps ahead stay inside the frame's audio).
const TX_LAT: f64 = 0.6e-3;
/// Receive latency (s): the 48 kHz output reads the demodulated composite this much earlier
/// (the resampler's taps ahead stay inside the frame).
const RX_LAT: f64 = 1.0e-3;
/// BTSC: stereo blends to mono as the decoder's noise detector reads (dB; rf.rs's).
const BLEND_LO_DB: f32 = 45.0;
const BLEND_HI_DB: f32 = 55.0;
/// SECAM-L AM sound depth; the receiver is aligned for it.
const AM_DEPTH: f32 = 0.8;
/// The quasi-split reference's loop bandwidth (Hz). (A real one takes its reference from a
/// flat sound SAW, no Nyquist slope: the slope's quadrature, most of the picture's, is not in it.
/// Here V passes the slope, so the loop is made narrow enough to leave the line rate out: −18 dB
/// at fH.)
const QSS_HZ: f64 = 2e3;
/// (v0.8.115) Intercarrier with the synchronous (PLL) vision detector: the 4.5 MHz beat forms
/// against the loop's regenerated carrier, which follows the vision carrier's phase as the
/// loop's closed-loop band does (ωn 2π·18 kHz, ζ 0.707: −3 dB at 37.1 kHz; one pole here;
/// (v0.8.136) 10 kHz / 20.6 kHz before, half a real loop's).
const PLL_HZ: f64 = 37.1e3;
/// Start: the output held silent this long, then faded in (the filters and the reference fill:
/// a click otherwise).
const MUTE_N: usize = 96;
const FADE_N: usize = 240;
/// FM pre-emphasis pole (Hz), as rf.rs's multichannel transmitter (the receiver's de-emphasis
/// is its exact inverse at 48 kHz).
const PRE_POLE: f64 = 18_000.0;

/// The carrier's history kept across frames (composite samples): the longest
/// micro-reflection (5 µs) is under 3 of them at every standard's fd.
const HIST: usize = 3;
/// White Gaussian noise table (complex, unit variance per component), read from a random
/// place each frame: two Gaussian draws a sample cost more than the rest of the plant.
const NZ_LEN: usize = 1 << 17;

/// What the plant and the set-top do to the aural carrier, from the stage.
pub(super) struct Plant<'a> {
    /// Vision C/N (dB, in the video bandwidth, to the vision carrier's peak), the aural carrier
    /// to the vision peak (dB).
    pub cnr: f64,
    pub snd_db: f64,
    pub tilt_db: f64,
    /// The channel's RF frequency (the echoes' phase).
    pub rf_hz: f64,
    /// (delay s, level dBc; ≤ −79.9: none)
    pub echoes: [(f64, f64); 2],
    /// Hum (p-p fraction of the carrier, all amplifiers) and the mains frequency.
    pub hum: f64,
    pub mains: f64,
    /// Quasi-split sound (else intercarrier).
    pub qss: bool,
    /// The vision detector is the synchronous one (its loop's carrier is the intercarrier
    /// reference).
    pub sync_det: bool,
    /// The headend's modulator is mono.
    pub mono: bool,
    /// The vision carrier at the frame's composite samples, from `c0`: the IF's unit phasor
    /// averaged over each composite sample's 32 video samples (the envelope detector's and a
    /// limiter's reference), and the IF itself averaged (a PLL's phase detector weighs by the
    /// amplitude).
    pub vref: &'a [(f32, f32)],
    pub vref_z: &'a [(f32, f32)],
    pub c0: i64,
}

/// The composite samples a frame of video samples [v0, v0 + n) holds: [first, end) (sample c
/// is video sample 32·c).
pub(super) fn span(v0: u64, n: usize) -> (i64, i64) {
    let d = SND_D as u64;
    (v0.div_ceil(d) as i64, (v0 + n as u64).div_ceil(d) as i64)
}

pub(super) struct Sound {
    fm: bool,
    btsc: bool,
    // --- transmitter
    ip: Interp48,
    aud: Aud48,
    fir: [StreamFir; 2],
    pre: Biquad,
    dbx_tx: Dbx,
    tmp: [Vec<f32>; 2],
    /// Absolute 48 kHz index of the next programme sample (set by the first frame).
    aud_next: Option<i64>,
    /// FM phase (cycles).
    phase: f64,
    /// Next composite sample to make.
    comp_next: Option<i64>,
    /// The carrier's phase (cycles) and amplitude, the last HIST of the previous frame first
    /// (the echoes reach back into them).
    ph: Vec<f32>,
    amp: Vec<f32>,
    nz_r: Vec<f32>,
    nz_i: Vec<f32>,
    // --- receiver
    vq: (f32, f32),
    prev: (f32, f32),
    /// 48 kHz samples put out since the path was made (the start's mute and fade).
    out_n: usize,
    am_avg: f32,
    rx: BtscRx,
    mono_path: AudioPath,
    dem_s: Vec<f32>,
    dem_d: Vec<f32>,
    dem_sap: Vec<f32>,
    /// Composite index of `dem_s[0]`.
    dem_c0: i64,
    deem: Biquad,
    dbx_rx: Dbx,
    blend: f32,
    rng: Rng,
    y: Vec<f32>,
    car_r: Vec<f32>,
    car_i: Vec<f32>,
    v_r: Vec<f32>,
    v_i: Vec<f32>,
    yd: Vec<f32>,
}

impl Sound {
    pub fn new(s: &Standard, salt: u64) -> Sound {
        let fd = s.fs / SND_D as f64;
        let fz = 1.0 / (2.0 * PI * s.sound_preemph.max(1e-6));
        let lp = || StreamFir::new(lowpass(15_000.0, AUDIO_RATE, 95));
        Sound {
            fm: s.sound_fm,
            btsc: s.sound_fm && matches!(s.system, System::NtscM | System::PalM),
            ip: Interp48::new(),
            aud: Aud48::new(),
            fir: [lp(), lp()],
            pre: Biquad::lead_lag(fz, PRE_POLE, AUDIO_RATE),
            dbx_tx: Dbx::encoder(AUDIO_RATE),
            tmp: [Vec::new(), Vec::new()],
            aud_next: None,
            phase: 0.0,
            comp_next: None,
            ph: vec![0.0; HIST],
            amp: vec![0.0; HIST],
            nz_r: Vec::new(),
            nz_i: Vec::new(),
            vq: (1.0, 0.0),
            prev: (1.0, 0.0),
            out_n: 0,
            am_avg: 0.0,
            rx: BtscRx::new(fd, s.fs / s.spl as f64),
            mono_path: AudioPath::new(fd, None),
            dem_s: Vec::new(),
            dem_d: Vec::new(),
            dem_sap: Vec::new(),
            dem_c0: 0,
            deem: Biquad::lead_lag(PRE_POLE, fz, AUDIO_RATE),
            dbx_rx: Dbx::decoder(AUDIO_RATE),
            blend: 0.0,
            rng: Rng(ntsc_base::dsp::salted(0x5EED_50D0_A0D1_0001, salt) | 1),
            y: Vec::new(),
            car_r: Vec::new(),
            car_i: Vec::new(),
            v_r: Vec::new(),
            v_i: Vec::new(),
            yd: Vec::new(),
        }
    }

    /// One frame: video samples [v0, v0 + n); the programme audio in `b.audio` / `b.audio_r`
    /// (48 kHz) goes through the plant and comes back in them, TX_LAT + RX_LAT and the 15 kHz
    /// filters (≈ 2.6 ms) later.
    pub fn process(&mut self, s: &Standard, v0: u64, n: usize, b: &mut Block, pl: &Plant) {
        let la = b.audio.len();
        if la == 0 {
            return;
        }
        let fs = s.fs;
        let fd = fs / SND_D as f64;
        let stereo = self.btsc && !pl.mono;
        // ---- transmitter, 48 kHz: S = (L+R)/2, pre-emphasised (FM); D = (L−R)/2,
        //      dbx-compressed (BTSC); both band-limited to 15 kHz
        let a_first = *self.aud_next.get_or_insert_with(|| (v0 as f64 / fs * AUDIO_RATE).round() as i64);
        if self.comp_next.is_none() {
            // (the history's zeros just before the first programme sample)
            self.aud.h0 = a_first - self.aud.ch[0].len() as i64;
        }
        self.aud.trim();
        let r_in = if b.audio_r.len() == la { &b.audio_r } else { &b.audio };
        let [t0, t1] = &mut self.tmp;
        t0.clear();
        t1.clear();
        t0.extend(b.audio.iter().zip(r_in).map(|(&l, &r)| 0.5 * (l + r).clamp(-3.0, 3.0)));
        if stereo {
            t1.extend(b.audio.iter().zip(r_in).map(|(&l, &r)| 0.5 * (l - r).clamp(-3.0, 3.0)));
        } else {
            t1.resize(la, 0.0);
        }
        self.fir[0].process(t0);
        self.fir[1].process(t1);
        if self.fm {
            for v in t0.iter_mut() {
                *v = self.pre.tick(*v);
            }
        }
        if stereo {
            for v in t1.iter_mut() {
                // (deviation limit ±1 inside the encoder, as rf.rs)
                *v = self.dbx_tx.encode(*v, 1.0);
            }
        }
        self.aud.ch[0].extend_from_slice(t0);
        self.aud.ch[1].extend_from_slice(t1);
        let l2 = self.aud.ch[0].len();
        self.aud.ch[2].resize(l2, 0.0);
        self.aud_next = Some(a_first + la as i64);

        // ---- the composite (units of the rated deviation; AM: of the depth) at fd, in parallel
        let (first, end) = span(v0, n);
        let c_start = *self.comp_next.get_or_insert(first);
        let cnt = (end - c_start).max(0) as usize;
        self.comp_next = Some(c_start + cnt as i64);
        self.y.resize(cnt, 0.0);
        {
            let (aud, ip, spl) = (&self.aud, &self.ip, s.spl);
            let lo = aud.h0 as f64 + 8.0;
            let hi = (aud.h0 as f64 + aud.ch[0].len() as f64 - 10.0).max(lo);
            self.y.par_chunks_mut(512).enumerate().for_each(|(ch, o)| {
                for (j, v) in o.iter_mut().enumerate() {
                    let c = c_start + (ch * 512 + j) as i64;
                    let pos = ((c as f64 / fd - TX_LAT) * AUDIO_RATE).clamp(lo, hi);
                    let (sv, dv) = aud.at2(ip, pos);
                    *v = if stereo {
                        // S + pilot 0.2·cos θ + 2·D·cos 2θ, θ locked to the line (rf.rs)
                        let (cp, sp) = sincos_poly(lock_phase(c, spl, 1, 1));
                        sv + 0.2 * cp + 2.0 * dv * (cp * cp - sp * sp)
                    } else {
                        sv
                    };
                }
            });
        }

        // ---- the aural carrier through the plant. In passes the compiler can vectorise; only
        //      the FM phase (and the AM receiver's average, below) run sample after sample.
        let a_snd = 10f64.powf((pl.snd_db + pl.tilt_db * s.sound_offset / s.channel_width) / 20.0) as f32;
        let dev = s.sound_dev;
        let keep = self.ph.len() - HIST;
        self.ph.drain(..keep);
        self.amp.drain(..keep);
        if self.fm {
            let k = (dev / fd) as f32;
            let mut ph = self.phase;
            for &y in &self.y {
                self.ph.push(ph as f32);
                ph = frac64(ph + (k * y) as f64);
            }
            self.phase = ph;
            self.amp.resize(HIST + cnt, a_snd);
        } else {
            let w0 = 2.0 * PI * pl.mains / fd;
            for (k, &y) in self.y.iter().enumerate() {
                let hm = if pl.hum > 0.0 {
                    let w = w0 * (c_start + k as i64) as f64;
                    (1.0 - 0.5 * pl.hum * (w.sin() + 0.3 * (2.0 * w + 0.7).sin())).max(0.0) as f32
                } else {
                    1.0
                };
                self.ph.push(0.0);
                self.amp.push(a_snd * (1.0 + AM_DEPTH * y).max(0.0) * hm);
            }
        }
        self.car_r.resize(cnt, 0.0);
        self.car_i.resize(cnt, 0.0);
        for (k, (r, i)) in self.car_r.iter_mut().zip(self.car_i.iter_mut()).enumerate() {
            let (c, sn) = sincos_poly(self.ph[HIST + k]);
            let a = self.amp[HIST + k];
            *r = a * c;
            *i = a * sn;
        }
        // (micro-reflections: the carrier d samples back, phase and amplitude between the kept
        //  samples, × the echo's level and phase at the aural carrier's RF frequency)
        for &(tau, db) in pl.echoes.iter().filter(|e| e.1 > -79.9) {
            let a = 10f64.powf(db / 20.0);
            let pe = -2.0 * PI * frac64((pl.rf_hz + s.sound_offset) * tau);
            let (er, ei) = ((a * pe.cos()) as f32, (a * pe.sin()) as f32);
            let d = (tau * fd).min(HIST as f64 - 1e-3) as f32;
            let j = d as usize;
            let f = d - j as f32;
            let (ph, am) = (&self.ph[HIST - j..HIST - j + cnt], &self.amp[HIST - j..HIST - j + cnt]);
            let (ph1, am1) = (&self.ph[HIST - j - 1..HIST - j - 1 + cnt], &self.amp[HIST - j - 1..HIST - j - 1 + cnt]);
            const M: f32 = 12_582_912.0;
            for k in 0..cnt {
                let dp = ph[k] - ph1[k];
                let dp = dp - ((dp + M) - M);
                let (ec, es) = sincos_poly(ph[k] - f * dp);
                let ad = am[k] + f * (am1[k] - am[k]);
                self.car_r[k] += ad * (er * ec - ei * es);
                self.car_i[k] += ad * (er * es + ei * ec);
            }
        }
        if pl.cnr < 99.0 {
            let sigma = (10f64.powf(-pl.cnr / 10.0) * fd / s.rf_video_bw / 2.0).sqrt() as f32;
            if self.nz_r.is_empty() {
                self.nz_r = (0..NZ_LEN).map(|_| self.rng.gauss()).collect();
                self.nz_i = (0..NZ_LEN).map(|_| self.rng.gauss()).collect();
            }
            let o = (self.rng.next_u64() % NZ_LEN as u64) as usize;
            for k in 0..cnt {
                let q = (o + k) & (NZ_LEN - 1);
                self.car_r[k] += sigma * self.nz_r[q];
                self.car_i[k] += sigma * self.nz_i[q];
            }
        }

        // ---- set-top: intercarrier / quasi-split and the discriminator, or the AM envelope
        self.yd.clear();
        if self.fm {
            // the reference: the vision carrier (envelope detector: as it is; PLL: as its loop
            // follows it; quasi-split: limited, through its narrow loop), as a unit phasor
            self.v_r.clear();
            self.v_i.clear();
            let pll = !pl.qss && pl.sync_det;
            let src = if pll { pl.vref_z } else { pl.vref };
            let at = |k: usize| src.get((c_start + k as i64 - pl.c0) as usize).copied().unwrap_or((1.0, 0.0));
            if pl.qss || pll {
                let hz = if pl.qss { QSS_HZ } else { PLL_HZ };
                let aq = (1.0 - (-2.0 * PI * hz / fd).exp()) as f32;
                for k in 0..cnt {
                    let v = at(k);
                    self.vq.0 += aq * (v.0 - self.vq.0);
                    self.vq.1 += aq * (v.1 - self.vq.1);
                    self.v_r.push(self.vq.0);
                    self.v_i.push(self.vq.1);
                }
            } else {
                for k in 0..cnt {
                    let v = at(k);
                    self.v_r.push(v.0);
                    self.v_i.push(v.1);
                }
            }
            // (the aural carrier × conj(V)/|V|: the 4.5 MHz beat, its phase the sound's; kept in
            //  the car_ arrays)
            for k in 0..cnt {
                let (vr, vi) = (self.v_r[k], self.v_i[k]);
                let m = 1.0 / (vr * vr + vi * vi).max(1e-30).sqrt();
                let (r, i) = (self.car_r[k], self.car_i[k]);
                self.car_r[k] = (r * vr + i * vi) * m;
                self.car_i[k] = (i * vr - r * vi) * m;
            }
            let kd = (fd / dev) as f32;
            self.yd.resize(cnt, 0.0);
            if cnt > 0 {
                if self.out_n == 0 {
                    // (the first step from the first sample, not from an arbitrary phase)
                    self.prev = (self.car_r[0], self.car_i[0]);
                }
                self.yd[0] = disc_cycles(self.prev, self.car_r[0], self.car_i[0]) * kd;
                let (cr, ci) = (&self.car_r, &self.car_i);
                for (k, o) in self.yd.iter_mut().enumerate().skip(1) {
                    *o = disc_cycles((cr[k - 1], ci[k - 1]), cr[k], ci[k]) * kd;
                }
                self.prev = (self.car_r[cnt - 1], self.car_i[cnt - 1]);
            }
        } else {
            let ka = (1.0 - (-1.0 / (0.05 * fd)).exp()) as f32;
            if self.am_avg <= 0.0 {
                self.am_avg = a_snd.max(1e-6);
            }
            for k in 0..cnt {
                let (r, i) = (self.car_r[k], self.car_i[k]);
                let e = (r * r + i * i).sqrt();
                self.am_avg += ka * (e - self.am_avg);
                self.yd.push((e / self.am_avg.max(1e-9) - 1.0) / AM_DEPTH);
            }
        }
        if self.dem_s.is_empty() {
            self.dem_c0 = c_start;
        }
        if stereo {
            self.rx.process(&self.yd, false, &mut self.dem_s, &mut self.dem_d, &mut self.dem_sap);
            self.dem_sap.clear();
        } else {
            for &y in &self.yd {
                self.dem_s.push(self.mono_path.tick(y));
            }
        }
        self.dem_d.resize(self.dem_s.len(), 0.0);
        if self.dem_s.is_empty() {
            b.audio.fill(0.0);
            b.audio_r.clear();
            b.audio_r.resize(la, 0.0);
            return;
        }

        // ---- 48 kHz: output sample a carries the composite of time a / 48 k − RX_LAT
        let secs = n as f32 / fs as f32;
        let (b0, b1) = if stereo {
            let snr = -10.0 * self.rx.noise.max(1e-14).log10();
            let tgt = if self.rx.stereo { ((snr - BLEND_LO_DB) / (BLEND_HI_DB - BLEND_LO_DB)).clamp(0.0, 1.0) } else { 0.0 };
            let tau = if tgt < self.blend { 0.1 } else { 0.5 };
            (self.blend, self.blend + (tgt - self.blend) * (1.0 - (-secs / tau).exp()))
        } else {
            (0.0, 0.0)
        };
        b.audio_r.resize(la, 0.0);
        for j in 0..la {
            let t = (a_first + j as i64) as f64 / AUDIO_RATE - RX_LAT;
            let p = t * fd - self.dem_c0 as f64;
            let s48 = cubic_at(&self.dem_s, p);
            let (l, r) = if stereo {
                let sum = self.deem.tick(s48);
                let d = self.dbx_rx.decode(cubic_at(&self.dem_d, p));
                let bl = b0 + (b1 - b0) * (j + 1) as f32 / la as f32;
                (sum + bl * d, sum - bl * d)
            } else {
                let m = if self.fm { self.deem.tick(s48) } else { s48 };
                (m, m)
            };
            // (the start: silent while the filters and the reference fill, then faded in)
            let g = match self.out_n + j {
                k if k < MUTE_N => 0.0,
                k if k < MUTE_N + FADE_N => 0.5 - 0.5 * (std::f32::consts::PI * (k - MUTE_N) as f32 / FADE_N as f32).cos(),
                _ => 1.0,
            };
            b.audio[j] = g * l;
            b.audio_r[j] = g * r;
        }
        self.out_n += la;
        self.blend = b1;
        // (keep what the next frame's first outputs still read)
        let next = ((a_first + la as i64) as f64 / AUDIO_RATE - RX_LAT) * fd - self.dem_c0 as f64;
        let drop = (next.floor() as i64 - 4).clamp(0, self.dem_s.len() as i64) as usize;
        self.dem_s.drain(..drop);
        self.dem_d.drain(..drop);
        self.dem_c0 += drop as i64;
    }
}
