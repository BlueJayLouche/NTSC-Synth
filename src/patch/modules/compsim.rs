//! A composite video round trip at picture resolution, and a small
//! burst-locked composite decoder: the "dirty" mode of Video feedback.
//!
//! * [`Loop`]: the picture goes out as composite and comes back — the
//!   camera's encoder (Y and the colour difference signals band-limited, QAM
//!   on the subcarrier with its real phase per line and frame: NTSC, PAL with
//!   the V switch), the cable (noise), and a TV / monitor decoder
//!   (a notch filter: cross-colour and dot crawl; or a line comb: hanging
//!   dots on vertical colour changes), with a demodulation phase error (NTSC:
//!   the hue turns every pass; PAL: the delay line averages it into a loss
//!   of saturation). SECAM: band-limited colour shared by two lines (the
//!   receiver's delay line), noise. Each pass of a feedback loop adds one
//!   round trip, so the picture degrades as it travels down the tunnel.
//! * [`decode_raw`]: decodes a composite input (whole lines with their
//!   burst, as the patch carries them) into a picture: the burst gives the
//!   subcarrier's phase per line (PAL: averaged over two lines, and the
//!   swing gives the V switch), synchronous demodulation, luma by notch.
//!   SECAM: luma only.

use super::digital::RawIn;
use super::hash01;
use crate::standard::{ColorSystem, Standard};
use rayon::prelude::*;
use std::f64::consts::TAU;

/// Gaussian low-pass taps for a −3 dB frequency `f3` (Hz) at sample rate
/// `fs` (σ = 0.1325 / f3 s); a single tap when it is wider than the band.
pub(crate) fn lp_taps(f3: f64, fs: f64) -> Vec<f32> {
    let sig = 0.1325 * fs / f3.max(1.0);
    if sig < 0.25 {
        return vec![1.0];
    }
    let r = (3.0 * sig).ceil() as i32;
    let mut t: Vec<f32> = (-r..=r).map(|k| (-(k * k) as f64 / (2.0 * sig * sig)).exp() as f32).collect();
    let s: f32 = t.iter().sum();
    for v in t.iter_mut() {
        *v /= s;
    }
    t
}

/// Symmetric FIR of a row (edges clamped).
pub(crate) fn fir(src: &[f32], dst: &mut [f32], taps: &[f32]) {
    let n = src.len();
    if taps.len() == 1 {
        dst[..n].copy_from_slice(src);
        return;
    }
    let r = taps.len() / 2;
    for x in 0..n {
        let mut a = 0.0f32;
        if x >= r && x + r < n {
            let s = &src[x - r..=x + r];
            for (v, t) in s.iter().zip(taps) {
                a += v * t;
            }
        } else {
            for (j, t) in taps.iter().enumerate() {
                let k = (x as isize + j as isize - r as isize).clamp(0, n as isize - 1) as usize;
                a += src[k] * t;
            }
        }
        dst[x] = a;
    }
}

/// The chroma band-pass of a decoder: the signal minus its low-pass below
/// ~1.5 MHz (luma's low frequencies out, the subcarrier band in; luma
/// detail near the subcarrier stays in it: cross-colour). Taps and the gain
/// at the subcarrier (the band is scaled back to it).
fn chroma_bp(fs: f64, fsc: f64) -> (Vec<f32>, f32) {
    let t = lp_taps(1.5e6, fs);
    let r = (t.len() / 2) as f64;
    let h: f64 = t.iter().enumerate().map(|(k, &v)| v as f64 * (TAU * fsc * (k as f64 - r) / fs).cos()).sum();
    (t, (1.0 - h) as f32)
}

/// `out` = (x − LP(x)) / gain.
fn bandpass(x: &[f32], out: &mut [f32], taps: &[f32], gain: f32) {
    fir(x, out, taps);
    let k = 1.0 / gain.max(0.05);
    for (o, &v) in out.iter_mut().zip(x) {
        *o = (v - *o) * k;
    }
}

#[inline(always)]
fn yuv(c: [f32; 3]) -> [f32; 3] {
    let y = 0.299 * c[0] + 0.587 * c[1] + 0.114 * c[2];
    [y, 0.492 * (c[2] - y), 0.877 * (c[0] - y)]
}

#[inline(always)]
fn rgb(y: f32, u: f32, v: f32) -> [f32; 3] {
    [y + 1.140 * v, y - 0.395 * u - 0.581 * v, y + 2.032 * u]
}

/// Settings of one round trip.
#[derive(Clone, Copy, Debug)]
pub(crate) struct LoopCfg {
    /// Colour difference bandwidth, luma bandwidth (Hz; the subcarrier
    /// passes the channel unfiltered).
    pub chroma_bw: f64,
    pub luma_bw: f64,
    /// Line comb (else notch) decoder.
    pub comb: bool,
    /// Noise added to the composite signal (fraction of white, ~ RMS × 3.5).
    pub noise: f32,
    /// Demodulation phase error (radians).
    pub phase_err: f32,
}

/// The subcarrier geometry of the picture (from the standard).
#[derive(Clone, Copy, Debug)]
struct Geo {
    sys: ColorSystem,
    /// Subcarrier cycles per pixel, per line, at pixel 0 from 0H.
    cyc_px: f64,
    cyc_line: f64,
    cyc_x0: f64,
    lines: usize,
    px_rate: f64,
}

impl Geo {
    fn of(std: &Standard) -> Geo {
        Geo { sys: std.color, cyc_px: std.fsc / std.pix_rate, cyc_line: std.fsc / std.fh, cyc_x0: std.fsc * std.pix_start, lines: std.lines, px_rate: std.pix_rate }
    }
    /// Line count since a fixed point of the 8-frame sequence (PAL repeats
    /// every 4 frames, NTSC every 2), and the subcarrier phase (cycles) at
    /// pixel 0 of that line.
    #[inline(always)]
    fn line(&self, frame: u64, line: usize) -> (u64, f64) {
        let n = (frame % 8) * self.lines as u64 + line as u64;
        let c = n as f64 * self.cyc_line + self.cyc_x0;
        (n, c - c.floor())
    }
}

/// Composite round trip buffers.
#[derive(Default)]
pub(crate) struct Loop {
    comp: Vec<f32>,
    u: Vec<f32>,
    v: Vec<f32>,
}

impl Loop {
    /// One round trip of the `w` × `h` RGB picture `c` (rows: frame lines
    /// `line_of_row`, empty = row number) at stream frame `frame`.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn run(&mut self, c: &mut [Vec<f32>; 3], w: usize, h: usize, std: &Standard, line_of_row: &[usize], frame: u64, cfg: &LoopCfg) {
        let g = Geo::of(std);
        let n = w * h;
        for b in [&mut self.comp, &mut self.u, &mut self.v] {
            b.resize(n, 0.0);
        }
        let (tc, ty) = (lp_taps(cfg.chroma_bw, g.px_rate), lp_taps(cfg.luma_bw, g.px_rate));
        let lof = |row: usize| line_of_row.get(row).copied().unwrap_or(row);
        let secam = g.sys == ColorSystem::Secam;
        let pal = g.sys == ColorSystem::Pal;
        let nz = cfg.noise;
        // 1. encode: Y + (band-limited U, V) on the subcarrier; channel band
        //    limit; noise. (SECAM: Y and U / V kept apart: no subcarrier.)
        {
            let [c0, c1, c2] = &*c;
            self.comp.par_chunks_mut(w).zip(self.u.par_chunks_mut(w)).zip(self.v.par_chunks_mut(w)).enumerate().for_each(|(row, ((co, uo), vo))| {
                let mut yr = vec![0.0f32; w];
                let mut ur = vec![0.0f32; w];
                let mut vr = vec![0.0f32; w];
                for x in 0..w {
                    let i = row * w + x;
                    let [y, u, v] = yuv([c0[i], c1[i], c2[i]]);
                    yr[x] = y;
                    ur[x] = u;
                    vr[x] = v;
                }
                fir(&ur, uo, &tc);
                fir(&vr, vo, &tc);
                let (ln, base) = g.line(frame, lof(row));
                let seed = (frame << 32) ^ ((row as u64) << 12) ^ 0xC0;
                if secam {
                    fir(&yr, co, &ty);
                    for x in 0..w {
                        co[x] += nz * (hash01(seed ^ (x as u64) << 1) - 0.5);
                        // FM chroma noise ("fire"): stronger in the colour
                        uo[x] += 2.0 * nz * (hash01(seed ^ ((x as u64) << 1) ^ 0x5) - 0.5);
                        vo[x] += 2.0 * nz * (hash01(seed ^ ((x as u64) << 1) ^ 0x9) - 0.5);
                    }
                    return;
                }
                let sw = if pal && ln % 2 == 1 { -1.0 } else { 1.0 };
                // (the luma band limit: the camera / encoder's; the channel
                // then passes the subcarrier)
                fir(&yr, co, &ty);
                for x in 0..w {
                    let ph = (TAU * (base + x as f64 * g.cyc_px)) as f32;
                    let (s, cs) = ph.sin_cos();
                    co[x] += uo[x] * s + sw * vo[x] * cs;
                }
                if nz > 0.0 {
                    for (x, v) in co.iter_mut().enumerate() {
                        *v += nz * (hash01(seed ^ x as u64) - 0.5);
                    }
                }
            });
        }
        if secam {
            // the receiver's delay line: each line's colour from two lines
            // (this one and the one before in the same field)
            let (u0, v0) = (self.u.clone(), self.v.clone());
            let [c0, c1, c2] = c;
            let comp = &self.comp;
            c0.par_chunks_mut(w).zip(c1.par_chunks_mut(w)).zip(c2.par_chunks_mut(w)).enumerate().for_each(|(row, ((r, gg), b))| {
                let pr = if row >= 2 { row - 2 } else { row };
                for x in 0..w {
                    let (i, j) = (row * w + x, pr * w + x);
                    let o = rgb(comp[i], 0.5 * (u0[i] + u0[j]), 0.5 * (v0[i] + v0[j]));
                    r[x] = o[0];
                    gg[x] = o[1];
                    b[x] = o[2];
                }
            });
            return;
        }
        // 2. decode: chroma by notch (from the signal) or line comb (the
        //    previous line of the field has the subcarrier inverted: NTSC 1
        //    line, PAL 2), synchronous demodulation with the phase error
        let comp = &self.comp;
        let d = if pal { 4 } else { 2 };
        let (hp, hg) = chroma_bp(g.px_rate, std.fsc);
        let pe = cfg.phase_err as f64 / TAU;
        let comb = cfg.comb;
        {
            let [c0, _, _] = &mut *c;
            c0.par_chunks_mut(w).zip(self.u.par_chunks_mut(w)).zip(self.v.par_chunks_mut(w)).enumerate().for_each(|(row, ((yo, uo), vo))| {
                let l0 = &comp[row * w..row * w + w];
                // the chroma band: from the line (notch set), or from
                // (L0 − L1) / 2 (comb: the luma common to both lines cancels)
                let mut cr = vec![0.0f32; w];
                if comb && row >= d {
                    let l1 = &comp[(row - d) * w..(row - d) * w + w];
                    let dd: Vec<f32> = l0.iter().zip(l1).map(|(a, b)| 0.5 * (a - b)).collect();
                    bandpass(&dd, &mut cr, &hp, hg);
                } else {
                    bandpass(l0, &mut cr, &hp, hg);
                }
                let (ln, base) = g.line(frame, lof(row));
                let sw = if pal && ln % 2 == 1 { -1.0 } else { 1.0 };
                let mut ds = vec![0.0f32; w];
                let mut dc = vec![0.0f32; w];
                let mut sc = vec![(0.0f32, 0.0f32); w];
                for x in 0..w {
                    let ph = (TAU * (base + pe + x as f64 * g.cyc_px)) as f32;
                    let (s, co) = ph.sin_cos();
                    sc[x] = (s, co);
                    ds[x] = 2.0 * cr[x] * s;
                    dc[x] = 2.0 * cr[x] * co;
                }
                fir(&ds, uo, &tc);
                fir(&dc, vo, &tc);
                for x in 0..w {
                    let (s, co) = sc[x];
                    // luma: the line minus the chroma found (notch), or the
                    // comb's separated chroma
                    let chroma = if comb && row >= d { cr[x] } else { uo[x] * s + vo[x] * co };
                    yo[x] = l0[x] - chroma;

                    vo[x] *= sw;
                }
            });
        }
        // 3. PAL: the delay line averages each line's U / V with the line
        //    before (phase errors cancel into a loss of saturation)
        let (u0, v0) = if pal { (Some(self.u.clone()), Some(self.v.clone())) } else { (None, None) };
        let (u, v) = (&self.u, &self.v);
        let [c0, c1, c2] = c;
        c0.par_chunks_mut(w).zip(c1.par_chunks_mut(w)).zip(c2.par_chunks_mut(w)).enumerate().for_each(|(row, ((r, gg), b))| {
            for x in 0..w {
                let i = row * w + x;
                let (uu, vv) = match (&u0, &v0) {
                    (Some(a), Some(bb)) if row >= 2 => {
                        let j = i - 2 * w;
                        (0.5 * (a[i] + a[j]), 0.5 * (bb[i] + bb[j]))
                    }
                    _ => (u[i], v[i]),
                };
                let o = rgb(r[x], uu, vv);
                r[x] = o[0];
                gg[x] = o[1];
                b[x] = o[2];
            }
        });
    }
}

/// Subcarrier phase (cycles, 0…1) of stream sample `n` (exact rational).
#[inline(always)]
fn sc_phase(std: &Standard, n: u64) -> f64 {
    let den = std.sc_den as u128;
    ((n as u128 % den) * (std.sc_num as u128 % den) % den) as f64 / den as f64
}

/// Decodes composite input `k` of `raw` into the `w` × `h` picture `out`
/// (RGB 0…1): burst-locked (see the module doc). False: not patched.
pub(crate) fn decode_raw(raw: &RawIn, k: usize, std: &Standard, line_of_row: &[usize], w: usize, h: usize, out: &mut [Vec<f32>; 3]) -> bool {
    let Some(src) = raw.ins.get(k).copied().flatten() else { return false };
    let (spl, flen) = (raw.spl, raw.frame_len);
    let at = |i: usize| src.get(raw.idx(i % flen)).copied().unwrap_or(0.0);
    let span = (std.v_white - std.v_black).max(1e-6);
    let q = std.sc_num as f64 / std.sc_den as f64;
    // subcarrier phase at sample 0 of a line (cycles); the line runs on at
    // q per sample (a line that wraps the block end is re-anchored per
    // sample)
    let ph_at = |i: usize| sc_phase(std, raw.abs_of(i));
    let fs = std.fs;
    let lead = std.lead as f64;
    let (b0, b1) = ((lead + (std.burst_start + 1.0 / std.fsc) * fs) as usize, (lead + (std.burst_start + (std.burst_cycles - 1.0) / std.fsc) * fs) as usize);
    let lines = flen / spl;
    let color = std.color;
    // 1. burst phasors per line (absolute phase reference)
    let burst: Vec<(f64, f64)> = (0..lines)
        .into_par_iter()
        .map(|l| {
            if color == ColorSystem::Secam {
                return (0.0, 0.0);
            }
            let i0 = l * spl;
            let (mut re, mut im) = (0.0, 0.0);
            for kk in b0..b1.min(spl) {
                let x = at(i0 + kk) as f64;
                let p = TAU * ph_at(i0 + kk);
                re += x * p.cos();
                im -= x * p.sin();
            }
            (re, im)
        })
        .collect();
    // 2. lines: demodulate around the active picture, sample the columns
    let (kc0, kc1) = (raw.col.first().map_or(0, |c| c.0), raw.col.last().map_or(spl - 1, |c| c.0 + 1));
    let tc = lp_taps(1.3e6, fs);
    let ty = lp_taps(4.2e6, fs);
    let (hp, hg) = chroma_bp(fs, std.fsc);
    let m = tc.len() / 2 + hp.len() / 2 + 4;
    let (k0, k1) = (kc0.saturating_sub(m), (kc1 + m).min(spl - 1));
    let nk = k1 - k0 + 1;
    let [o0, o1, o2] = out;
    for o in [&mut *o0, &mut *o1, &mut *o2] {
        o.resize(w * h, 0.0);
    }
    o0.par_chunks_mut(w).zip(o1.par_chunks_mut(w)).zip(o2.par_chunks_mut(w)).enumerate().for_each(|(row, ((r, g), b))| {
        let l = line_of_row.get(row).copied().unwrap_or(row);
        let i0 = l * spl;
        let x: Vec<f32> = (k0..=k1).map(|kk| at(i0 + kk)).collect();
        let mut y = vec![0.0f32; nk];
        let mut u = vec![0.0f32; nk];
        let mut v = vec![0.0f32; nk];
        if color == ColorSystem::Secam {
            // luma only: the FM colour carriers filtered off
            fir(&x, &mut y, &lp_taps(3.0e6, fs));
        } else {
            // the U axis: from this line's and the previous line's burst
            // (PAL: their swing averages to −U; which side this line's is
            // gives the V switch)
            let bl = burst[l];
            let bp = burst[(l + lines - 1) % lines];
            let a = if color == ColorSystem::Pal { (bl.0 + bp.0, bl.1 + bp.1) } else { bl };
            let ang = a.1.atan2(a.0);
            let gam = ang - TAU / 4.0;
            let sw = if color == ColorSystem::Pal && (bl.1 * a.0 - bl.0 * a.1) > 0.0 { -1.0 } else { 1.0 };
            let mut ds = vec![0.0f32; nk];
            let mut dc = vec![0.0f32; nk];
            let mut sc = vec![(0.0f32, 0.0f32); nk];
            let mut cb = vec![0.0f32; nk];
            bandpass(&x, &mut cb, &hp, hg);
            let p0 = ph_at(i0 + k0);
            let contiguous = raw.idx(i0 + k0) + nk <= flen;
            for j in 0..nk {
                let p = if contiguous { p0 + q * j as f64 } else { ph_at(i0 + k0 + j) };
                let (s, c) = ((TAU * p + gam) as f32).sin_cos();
                sc[j] = (s, c);
                ds[j] = 2.0 * cb[j] * s;
                dc[j] = 2.0 * cb[j] * c;
            }
            fir(&ds, &mut u, &tc);
            fir(&dc, &mut v, &tc);
            let mut yy = vec![0.0f32; nk];
            for j in 0..nk {
                let (s, c) = sc[j];
                yy[j] = x[j] - (u[j] * s + v[j] * c);
                v[j] *= sw;
            }
            fir(&yy, &mut y, &ty);
        }
        for xx in 0..w {
            let (kk, f) = raw.col[xx];
            let j = (kk - k0).min(nk - 2);
            let li = |a: &[f32]| a[j] + f * (a[j + 1] - a[j]);
            let yv = (li(&y) - std.v_black) / span;
            let o = rgb(yv, li(&u) / span, li(&v) / span);
            r[xx] = o[0];
            g[xx] = o[1];
            b[xx] = o[2];
        }
    });
    true
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::patch::{Io, PMod, Raster};
    use crate::standard::System;

    /// One frame of the Encoder module's composite output for a flat colour.
    fn encode_flat(std: &Standard, r: &Raster, c: [f32; 3], frames: u64) -> Vec<f32> {
        let mut m = super::super::make("encoder", std).unwrap();
        m.reset(std);
        let fl = r.frame_len;
        let planes: Vec<Vec<f32>> = c.iter().map(|&v| vec![v; fl]).collect();
        let ins = [Some(&planes[0][..]), Some(&planes[1][..]), Some(&planes[2][..])];
        let pm: Vec<PMod> = Vec::new();
        let mut audio = (Vec::new(), Vec::new());
        let used = [true; 9];
        let mut outs: Vec<Vec<f32>> = (0..9).map(|_| vec![0.0; fl]).collect();
        for f in 0..frames {
            let mut io = Io { std, r, abs: f * fl as u64, frame: f, n: fl, ins: &ins, outs: outs.iter_mut().map(|o| &mut o[..]).collect(), band_in: &[], band_out: Vec::new(), pm: &pm, audio: &mut audio, audio2: None, used: &used, native: None, t0: 0.0, hold: 1 };
            m.process(&mut io);
        }
        outs.swap_remove(0)
    }

    fn cols(r: &Raster) -> Vec<(usize, f32)> {
        (0..r.width)
            .map(|x| {
                let k = r.k_of_px(x as f64);
                let k0 = k.floor().clamp(0.0, (r.spl - 2) as f64);
                (k0 as usize, (k - k0).clamp(0.0, 1.0) as f32)
            })
            .collect()
    }

    /// The composite input decoder locks to the Encoder's burst: a colour
    /// comes back as itself (NTSC and PAL, two frames apart: the subcarrier
    /// phase differs).
    #[test]
    fn composite_input_decodes_the_encoders_colours() {
        for sys in [System::NtscM, System::PalBG] {
            let std = Standard::new(sys);
            let r = Raster::new(&std);
            let c = [0.7f32, 0.3, 0.2];
            for frames in [2u64, 3] {
                let video = encode_flat(&std, &r, c, frames);
                let col = cols(&r);
                let raw = RawIn { ins: vec![Some(&video[..])], pos0: 0, abs: (frames - 1) * r.frame_len as u64, frame_len: r.frame_len, spl: r.spl, col: &col };
                let mut out: [Vec<f32>; 3] = Default::default();
                assert!(decode_raw(&raw, 0, &std, &r.line_of_row, r.width, r.height, &mut out));
                for row in [100, 101, r.height / 2] {
                    let i = row * r.width + r.width / 2;
                    let got = [out[0][i], out[1][i], out[2][i]];
                    for k in 0..3 {
                        assert!((got[k] - c[k]).abs() < 0.05, "{sys:?} frame {frames} row {row}: {got:?} for {c:?}");
                    }
                }
            }
        }
    }

    fn flat_pic(w: usize, h: usize, c: [f32; 3]) -> [Vec<f32>; 3] {
        [vec![c[0]; w * h], vec![c[1]; w * h], vec![c[2]; w * h]]
    }

    fn hue_sat(c: [f32; 3]) -> (f32, f32) {
        let [_, u, v] = yuv(c);
        (v.atan2(u), (u * u + v * v).sqrt())
    }

    /// One clean round trip keeps a flat colour; with a decoder phase error
    /// NTSC turns the hue by it, PAL keeps the hue and loses saturation.
    #[test]
    fn round_trip_phase_error_turns_ntsc_fades_pal() {
        let c = [0.7f32, 0.35, 0.2];
        let (h0, s0) = hue_sat(c);
        for (sys, comb) in [(System::NtscM, false), (System::NtscM, true), (System::PalBG, false), (System::PalBG, true)] {
            let std = Standard::new(sys);
            let r = Raster::new(&std);
            let (w, h) = (r.width, r.height);
            let mut lp = Loop::default();
            let clean = LoopCfg { chroma_bw: 1.3e6, luma_bw: 4.2e6, comb, noise: 0.0, phase_err: 0.0 };
            let mut p = flat_pic(w, h, c);
            lp.run(&mut p, w, h, &std, &r.line_of_row, 0, &clean);
            let i = (h / 2) * w + w / 2;
            for k in 0..3 {
                assert!((p[k][i] - c[k]).abs() < 0.03, "{sys:?} comb {comb}: {:?}", [p[0][i], p[1][i], p[2][i]]);
            }
            let err = LoopCfg { phase_err: 20f32.to_radians(), ..clean };
            let mut p = flat_pic(w, h, c);
            lp.run(&mut p, w, h, &std, &r.line_of_row, 0, &err);
            let (h1, s1) = hue_sat([p[0][i], p[1][i], p[2][i]]);
            let dh = (h1 - h0).to_degrees();
            if sys == System::NtscM {
                assert!((dh.abs() - 20.0).abs() < 3.0, "NTSC hue moved {dh}°");
            } else {
                assert!(dh.abs() < 3.0, "PAL hue moved {dh}°");
                assert!((s1 / s0 - 20f32.to_radians().cos()).abs() < 0.04, "PAL saturation {s1} / {s0}");
            }
        }
    }
}
