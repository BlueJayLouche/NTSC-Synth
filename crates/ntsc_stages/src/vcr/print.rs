//! Print-through beyond the linear track's post-echo (v0.8.88):
//!
//! * **Pre-echo**: the reel layer on the other side prints the sound one
//!   turn *ahead* — heard before the sound itself. It needs the sound one
//!   turn early, so with it on the VCR's picture and sound leave one reel
//!   turn late (the deck's output is delayed by a whole number of lines
//!   ≈ the turn time; the picture kept as 16-bit samples: 2 bytes per
//!   sample, ~29 MB per second of turn for 525 lines, ~35 MB for 625).
//!   The echoes are then made here (pre and post, each muffled like the
//!   existing post-echo) instead of in the audio deck. Tape stored
//!   rewound (heads out, as the sim assumes): the pre-echo is the louder
//!   one; played to the end and stored tails out: the post-echo.
//! * **Picture ghost**: the FM luma of the layers one turn away prints too,
//!   very weakly (short wavelengths print poorly). At playback it is a
//!   weak co-channel FM interferer: the demodulator's output moves by
//!   r · (Y_i − Y_s) · cos Δφ, where Δφ runs at the two pictures'
//!   brightness difference × the FM deviation — a faint ghost of the other
//!   picture made of fine beat patterns (none where both are alike). The
//!   helical tracks of the next layer do not line up with this one's: the
//!   ghost comes in a few fragments per field, each from its own place
//!   (offset lines / µs, own phase). Its source is the VCR's input luma
//!   (low-passed, kept at half rate as 8-bit: ~7 MB per second; the ring
//!   holds two turns, three with the pre-echo on).

use ntsc_base::dsp::{salted, Biquad};
use ntsc_base::stage::AUDIO_RATE;
use ntsc_base::standard::Standard;
use std::f64::consts::PI;

/// Picture delay scale: 16-bit sample = volts × this (±4 V range).
const VSCALE: f32 = 8192.0;
/// Ghost source scale: 8-bit luma = volts × this (±1.3 V range).
const YSCALE: f32 = 96.0;

/// One frame's settings.
#[derive(Clone, Copy)]
pub struct PtCfg {
    /// Pre-echo on (the output is delayed one turn).
    pub pre: bool,
    /// Echo levels (linear; 0 = none): the sound one turn before / after.
    pub post_a: f32,
    pub pre_a: f32,
    /// Picture ghost level (linear; 0 = off) and fragments per field.
    pub ghost: f32,
    pub frags: usize,
    /// The reel turn (s); the tape speed (m/s: the echoes' spectrum, `audio::print_filter`).
    pub turn_s: f64,
    pub v_tape: f64,
    /// Linear track (the echoes; Hi-Fi does not print audibly).
    pub linear: bool,
}

pub struct PrintThrough {
    /// Picture delay (pre-echo): ring of 16-bit samples, its length (a
    /// multiple of the line), samples written so far.
    vring: Vec<i16>,
    vdel: usize,
    vw: u64,
    /// (v0.8.122) The deck's S-Video Y and C the same turn late (their own rings, written as
    /// `vw` counts; restarted when they start or stop being taken).
    yc_ring: [Vec<i16>; 2],
    ycw: u64,
    /// Sound (48 kHz) ring per channel (two turns), the turn (samples),
    /// samples written so far.
    aring: [Vec<f32>; 2],
    adel: usize,
    aw: u64,
    /// The echoes' muffling low-passes (pre, post) per channel.
    lp: [[[Biquad; 2]; 2]; 2],
    /// Ghost source: input luma at half rate (8-bit), written so far;
    /// the ghost's FM demodulator low-pass.
    yring: Vec<i8>,
    yw: u64,
    ylen: usize,
    lp_err: Biquad,
    salt: u64,
    /// What the rings were made for (turn in lines, pre, ghost, spl).
    key: (usize, bool, bool, usize, i64),
}

/// cos(x) for |x| ≤ π (error < 1e-3: the ghost is faint).
#[inline(always)]
fn cos_pi(x: f32) -> f32 {
    use std::f32::consts::PI;
    // by symmetry around ±π/2
    let a = x.abs();
    let (y, sg) = if a > PI / 2.0 { (PI - a, -1.0) } else { (a, 1.0) };
    let y2 = y * y;
    sg * (1.0 + y2 * (-0.5 + y2 * (1.0 / 24.0 - y2 / 720.0)))
}

/// The 4-sample box (it nulls the subcarrier at 4 fsc) at half rate:
/// out[m] = mean of x[2m … 2m+3] (zero past the end), `n` input samples.
fn box4(x: &[f32], n: usize) -> Vec<f32> {
    let n2 = n.div_ceil(2);
    let mut o = Vec::with_capacity(n2);
    let full = if n >= 4 { (n - 4) / 2 + 1 } else { 0 };
    for m in 0..full.min(n2) {
        let k = 2 * m;
        o.push(0.25 * (x[k] + x[k + 1] + x[k + 2] + x[k + 3]));
    }
    for m in o.len()..n2 {
        let k = 2 * m;
        let s: f32 = (k..k + 4).map(|i| if i < n { x[i] } else { 0.0 }).sum();
        o.push(0.25 * s);
    }
    o
}

/// Deterministic uniform 0…1.
fn h01(z: u64) -> f64 {
    (super::mech::hash64(z) >> 11) as f64 / (1u64 << 53) as f64
}

impl PrintThrough {
    pub fn new() -> Self {
        PrintThrough {
            vring: Vec::new(),
            yc_ring: [Vec::new(), Vec::new()],
            ycw: 0,
            vdel: 0,
            vw: 0,
            aring: [Vec::new(), Vec::new()],
            adel: 0,
            aw: 0,
            lp: [[[Biquad::default(); 2]; 2]; 2],
            yring: Vec::new(),
            yw: 0,
            ylen: 0,
            lp_err: Biquad::default(),
            salt: 0,
            key: (0, false, false, 0, 0),
        }
    }

    pub fn set_salt(&mut self, s: u64) {
        self.salt = s;
    }

    /// Bytes the rings hold.
    #[cfg(test)]
    pub fn bytes(&self) -> usize {
        self.vring.len() * 2 + self.yring.len() + (self.aring[0].len() + self.aring[1].len()) * 4
    }

    /// Is anything to do for these settings? (v0.8.119 critic: the pre-echo's turn of delay
    /// only with an echo to make — it held picture and sound seconds late with both off.)
    pub fn active(c: &PtCfg) -> bool {
        c.pre && (c.pre_a > 0.0 || c.post_a > 0.0) || c.ghost > 0.0
    }

    /// One frame: `input` = the VCR's input composite (the recording),
    /// `video` the deck's output (in place), `al` / `ar` its sound. With
    /// the pre-echo on, all leave one turn late.
    /// `yc`: (v0.8.122) the deck's S-Video Y and C, delayed and ghosted with the picture.
    pub fn process(&mut self, std: &Standard, input: &[f32], video: &mut [f32], mut yc: Option<(&mut [f32], &mut [f32])>, al: &mut [f32], ar: &mut [f32], c: &PtCfg) {
        let spl = std.spl;
        let turn_lines = ((c.turn_s * std.fs / spl as f64).round() as usize).max(1);
        let key = (turn_lines, c.pre, c.ghost > 0.0, spl, (c.v_tape * 1e6) as i64);
        if key != self.key {
            self.key = key;
            self.vdel = if c.pre { turn_lines * spl } else { 0 };
            self.vring = if c.pre { vec![0; self.vdel] } else { Vec::new() };
            self.vw = 0;
            self.yc_ring = [Vec::new(), Vec::new()];
            self.ycw = 0;
            self.adel = if c.pre { (turn_lines as f64 * spl as f64 / std.fs * AUDIO_RATE).round() as usize } else { 0 };
            // sound: two turns (the post-echo is two turns behind the input)
            let alen = if c.pre { 2 * self.adel + 1 } else { 0 };
            self.aring = [vec![0.0; alen], vec![0.0; alen]];
            self.aw = 0;
            let pf = super::audio::print_filter(c.v_tape);
            self.lp = [[pf; 2]; 2];
            // ghost source: the turn behind the output (one more with the
            // pre-echo's delay)
            self.ylen = if c.ghost > 0.0 { (if c.pre { 3 } else { 2 }) * turn_lines * spl / 2 + spl } else { 0 };
            self.yring = vec![0; self.ylen];
            self.yw = 0;
            let fs = std.fs;
            // (the error is worked out at half rate)
            self.lp_err = Biquad::lowpass(2.5e6, 0.6, fs * 0.5);
        }
        let n = video.len();
        // ---- ghost source: the recording's luma (half rate, 8-bit): a
        // 4-sample box (nulls the subcarrier at 4 fsc: the chroma out)
        if c.ghost > 0.0 && self.ylen > 0 {
            let mut wi = (self.yw % self.ylen as u64) as usize;
            let yb = box4(input, n);
            for &y in &yb {
                // (+0.5 then truncation toward zero: rounding without a libm
                // call; the ghost does not need the last bit)
                self.yring[wi] = (y * YSCALE + 0.5f32.copysign(y)).clamp(-127.0, 127.0) as i8;
                wi += 1;
                if wi == self.ylen {
                    wi = 0;
                }
            }
            self.yw += n.div_ceil(2) as u64;
        }
        // ---- the picture one turn late (pre-echo); the S-Video pair through rings of their own
        if c.pre && self.vdel > 0 {
            match yc.as_mut() {
                Some((y, cc)) => {
                    if self.yc_ring[0].len() != self.vdel {
                        self.yc_ring = [vec![0; self.vdel], vec![0; self.vdel]];
                        self.ycw = 0;
                    }
                    let len = self.vdel as u64;
                    for (ring, buf) in self.yc_ring.iter_mut().zip([&mut **y, &mut **cc]) {
                        let mut w = self.ycw;
                        for v in buf.iter_mut() {
                            let i = (w % len) as usize;
                            let old = ring[i] as f32 / VSCALE;
                            ring[i] = (*v * VSCALE).round().clamp(-32767.0, 32767.0) as i16;
                            *v = if w >= len { old } else { 0.0 };
                            w += 1;
                        }
                    }
                    self.ycw += y.len() as u64;
                }
                None => self.yc_ring = [Vec::new(), Vec::new()],
            }
            let len = self.vdel as u64;
            for v in video.iter_mut() {
                let i = (self.vw % len) as usize;
                let old = self.vring[i] as f32 / VSCALE;
                self.vring[i] = (*v * VSCALE).round().clamp(-32767.0, 32767.0) as i16;
                *v = if self.vw >= len { old } else { 0.0 };
                self.vw += 1;
            }
        }
        // ---- picture ghost: weak co-channel FM from the layers one turn
        // away (behind; and ahead with the pre-echo's delay), worked out at
        // half rate, fragment runs in parallel
        if c.ghost > 0.0 && self.ylen > 0 {
            use rayon::prelude::*;
            let fs2 = std.fs * 0.5;
            // deviation: sync tip → white = 1 MHz (VHS-like)
            let dev = 1.0e6 / (std.v_white - std.v_sync) as f64;
            let w = (2.0 * PI * dev / fs2) as f32;
            let frags = c.frags.clamp(1, 8);
            let field2 = (std.samples_per_field() * 0.5).round() as i64;
            let n2 = n / 2;
            // the playback luma at half rate (same box)
            let ys = box4(video, n2 * 2);
            // output sample 2m of this frame: its tape position, in ghost
            // (half-rate) samples
            let out0 = self.yw as i64 - n2 as i64 - (self.vdel / 2) as i64;
            let turn = (self.key.0 * spl / 2) as i64;
            let sources: &[i64] = if c.pre { &[-1, 1] } else { &[-1] };
            // the runs: one fragment of one field each
            let mut runs: Vec<(usize, usize, u64)> = Vec::new();
            let mut m = 0usize;
            while m < n2 {
                let tape = out0 + m as i64;
                let fld = tape.div_euclid(field2);
                let pos = tape.rem_euclid(field2);
                let fr = (pos * frags as i64 / field2) as usize;
                let fr_end = ((fr as i64 + 1) * field2 + frags as i64 - 1) / frags as i64;
                let len = ((fr_end - pos).max(1) as usize).min(n2 - m);
                runs.push((m, len, (fld as u64).wrapping_mul(0x9E37_79B9) ^ ((fr as u64) << 40)));
                m += len;
            }
            let (yw, ylen, ring, salt, ghost) = (self.yw as i64, self.ylen as i64, &self.yring, self.salt, c.ghost);
            let parts: Vec<Vec<f32>> = runs
                .par_iter()
                .map(|&(m0, len, hk)| {
                    let mut e = vec![0.0f32; len];
                    for (si, &dir) in sources.iter().enumerate() {
                        let h = salted(0x9817_7ACE, salt) ^ hk ^ ((si as u64) << 56);
                        // this fragment's misregistration: ±20 lines, ±8 µs
                        let off = ((h01(h) - 0.5) * 40.0) as i64 * (spl / 2) as i64 + ((h01(h ^ 1) - 0.5) * 16e-6 * fs2) as i64;
                        let mut ph = (2.0 * PI * h01(h ^ 2) - PI) as f32;
                        let s0 = out0 + m0 as i64 + dir * turn + off;
                        // the samples of the run the ring holds (written,
                        // not yet overwritten)
                        let lo = (yw - ylen + 1).max(0) - s0;
                        let hi = yw - s0;
                        let (j0, j1) = (lo.clamp(0, len as i64) as usize, hi.clamp(0, len as i64) as usize);
                        if j0 >= j1 {
                            continue;
                        }
                        let mut ri = ((s0 + j0 as i64) % ylen) as usize;
                        let ylen_u = ylen as usize;
                        for j in j0..j1 {
                            let yi = ring[ri] as f32 * (1.0 / YSCALE);
                            ri += 1;
                            if ri == ylen_u {
                                ri = 0;
                            }
                            let d = yi - ys[m0 + j];
                            // (|w·d| < π: one conditional wrap keeps ±π)
                            ph += w * d;
                            ph -= if ph > std::f32::consts::PI { std::f32::consts::TAU } else { 0.0 };
                            ph += if ph < -std::f32::consts::PI { std::f32::consts::TAU } else { 0.0 };
                            e[j] += ghost * d * cos_pi(ph);
                        }
                    }
                    e
                })
                .collect();
            let mut err: Vec<f32> = parts.concat();
            // the FM demodulator's low-pass, then back to the full rate
            self.lp_err.process(&mut err);
            let ne = err.len();
            // (the ghost is in the luma's FM channel: the S-Video Y carries it too)
            let mut outs: Vec<&mut [f32]> = vec![&mut *video];
            if let Some((y, _)) = yc {
                outs.push(y);
            }
            for o in outs {
                for (m, pair) in o.chunks_mut(2).enumerate() {
                    let e0 = err[m.min(ne - 1)];
                    let e1 = 0.5 * (e0 + err[(m + 1).min(ne - 1)]);
                    pair[0] += e0;
                    if let Some(v) = pair.get_mut(1) {
                        *v += e1;
                    }
                }
            }
        }
        // ---- sound: one turn late, with the echoes from both sides
        if c.pre && self.adel > 0 {
            let len = self.aring[0].len() as u64;
            let d = self.adel as u64;
            for (ch, buf) in [&mut *al, &mut *ar].into_iter().enumerate() {
                if buf.is_empty() {
                    continue;
                }
                let mut w = self.aw;
                for v in buf.iter_mut() {
                    self.aring[ch][(w % len) as usize] = *v;
                    let at = |back: u64| if w >= back { self.aring[ch][((w - back) % len) as usize] } else { 0.0 };
                    let (now, mid, old) = (at(0), at(d), at(2 * d));
                    let [pre, post] = &mut self.lp[ch];
                    let (p0, q0) = (pre[0].tick(now), post[0].tick(old));
                    let (e_pre, e_post) = (pre[1].tick(p0), post[1].tick(q0));
                    *v = mid + if c.linear { c.pre_a * e_pre + c.post_a * e_post } else { 0.0 };
                    w += 1;
                }
            }
            self.aw += al.len() as u64;
        }
    }
}

impl Default for PrintThrough {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use ntsc_base::standard::System;

    fn cfg() -> PtCfg {
        PtCfg { pre: true, post_a: 0.1, pre_a: 0.2, ghost: 0.0, frags: 3, turn_s: 0.01, v_tape: 0.03335, linear: true }
    }

    /// With the pre-echo on, picture and sound leave one turn late, and
    /// the sound's echoes sit one turn before (louder) and after it.
    #[test]
    fn pre_echo_comes_a_turn_early() {
        let std = Standard::new(System::NtscM);
        let mut pt = PrintThrough::new();
        let c = cfg();
        let (nv, na) = (std.spl * 20, 800);
        let mut outv = Vec::new();
        let mut outa = Vec::new();
        let mut inv = Vec::new();
        for f in 0..12 {
            let v: Vec<f32> = (0..nv).map(|i| (((f * nv + i) as f32) * 0.001).sin() * 0.5).collect();
            let mut vv = v.clone();
            inv.extend_from_slice(&v);
            let mut al: Vec<f32> = (0..na).map(|i| if f * na + i == 3000 { 1.0 } else { 0.0 }).collect();
            let mut ar = al.clone();
            pt.process(&std, &v, &mut vv, None, &mut al, &mut ar, &c);
            outv.extend_from_slice(&vv);
            outa.extend_from_slice(&al);
        }
        let vd = pt.vdel;
        assert_eq!(vd % std.spl, 0);
        assert!((vd as f64 - 0.01 * std.fs).abs() <= std.spl as f64);
        for i in (0..inv.len() - vd).step_by(997) {
            assert!((outv[i + vd] - inv[i]).abs() < 2e-4);
        }
        let d = pt.adel;
        assert!((outa[3000 + d] - 1.0).abs() < 1e-6, "main {}", outa[3000 + d]);
        // echoes: impulses through the print's spectrum (`audio::print_filter`) starting at
        // 3000 (pre) and 3000 + 2d (post), at their levels
        let mut pf = super::super::audio::print_filter(c.v_tape);
        let e_f: f32 = (0..400).map(|i| {
            let x = pf[0].tick(if i == 0 { 1.0 } else { 0.0 });
            pf[1].tick(x).powi(2)
        }).sum();
        let pre: f32 = outa[3000..3400].iter().map(|v| v * v).sum::<f32>() / e_f;
        let post: f32 = outa[3000 + 2 * d..3000 + 2 * d + 400].iter().map(|v| v * v).sum::<f32>() / e_f;
        assert!((pre.sqrt() - 0.2).abs() < 0.01 && (post.sqrt() - 0.1).abs() < 0.005, "pre {} post {}", pre.sqrt(), post.sqrt());
        assert!(outa[..3000].iter().all(|&v| v == 0.0));
        assert!(pt.bytes() > vd * 2);
    }

    /// Per-frame cost of the picture ghost (printed; `--ignored`).
    #[test]
    #[ignore]
    fn ghost_cost() {
        let std = Standard::new(System::NtscM);
        let mut pt = PrintThrough::new();
        let c = PtCfg { pre: false, ghost: 0.03, turn_s: 0.05, ..cfg() };
        let n = std.samples_per_frame();
        let inp: Vec<f32> = (0..n).map(|i| ((i as f32) * 0.0003).sin()).collect();
        for f in 0..8 {
            let mut v: Vec<f32> = inp.iter().map(|x| x * 0.9).collect();
            let t = std::time::Instant::now();
            pt.process(&std, &inp, &mut v, None, &mut [], &mut [], &c);
            eprintln!("frame {f}: {:.2} ms", t.elapsed().as_secs_f64() * 1e3);
        }
    }

    /// The picture ghost: nothing where the other layer's picture is the
    /// same; a faint pattern (at most ghost × the difference) where it
    /// differs.
    #[test]
    fn ghost_only_where_pictures_differ() {
        let std = Standard::new(System::NtscM);
        let run = |diff: bool| {
            let mut pt = PrintThrough::new();
            let c = PtCfg { pre: false, ghost: 0.01, ..cfg() };
            let n = std.samples_per_frame();
            let mut dmax = 0.0f32;
            for f in 0..4 {
                // the recording alternates its brightness every 5 ms (a turn
                // is 10 ms): its layers a turn apart differ when `diff`
                let lvl = |i: usize| if diff && ((f * n + i) as f64 / std.fs / 0.005) as usize % 2 == 1 { 0.6 } else { 0.3 };
                let inp: Vec<f32> = (0..n).map(lvl).collect();
                let mut v = inp.clone();
                pt.process(&std, &inp, &mut v, None, &mut [], &mut [], &c);
                if f >= 2 {
                    for (a, b) in v.iter().zip(&inp).skip(1000) {
                        dmax = dmax.max((a - b).abs());
                    }
                }
            }
            dmax
        };
        let (same, diff) = (run(false), run(true));
        assert!(same < 1e-3, "same {same}");
        assert!(diff > 5e-4 && diff < 0.01, "diff {diff}");
    }
}
