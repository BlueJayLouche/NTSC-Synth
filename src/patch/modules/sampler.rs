//! Sampler: cut a piece out of the signal — a stretch of time on a range
//! of lines — and paste it somewhere else in the frame.
//!
//! Works on the raw waveform (composite, or any signal): line numbers are
//! the standard's frame lines (1…525 / 1…625), times are µs after the line's
//! 0H (the leading edge of its H sync). The piece is *Source lines* lines
//! from *Source first line*, *Length* µs from *Source start* on each; it is
//! pasted from *Destination first line*, *Destination start*, line for line,
//! *Copies down* times stacked below each other and *Copies across* times
//! side by side. A stretch running past the end of a line continues on the
//! next one (the signal is one stream), past the last line back at the top.
//! Paste: Replace, Mix (by *Amount*), Add, or Swap (the destination goes to
//! the source place too). *Edge softness* fades each pasted stretch in and
//! out (raised cosine) instead of cutting hard. *Hold* keeps the piece
//! captured when it was switched on; a rising edge on Trigger (> 0.5)
//! captures a new one. Output 2 = the pasted pieces alone (0 elsewhere).
//!
//! Composite colour: the subcarrier phase differs from line to line and
//! frame to frame (NTSC 180° per line, PAL's V switch), so chroma pasted to
//! another line can come out in other colours or lose its colour — as with a
//! real line store. Sync pasted over the picture area makes the receiver
//! jump.

use super::desc;
use crate::patch::{port, Category, Desc, Io, Module, Port};
use crate::stage::{Param, ParamSet};
use crate::standard::Standard;

const IN: [Port; 2] = [port("in", "In"), port("trig", "Trigger (capture)")];
const OUT: [Port; 2] = [port("out", "Out"), port("sample", "Sample only")];
const MODES: &[&str] = &["Replace", "Mix", "Add", "Swap"];

pub struct Sampler {
    d: Desc,
    p: ParamSet,
    /// The frame (frame positions 0…frame_len).
    frame: Vec<f32>,
    out: Vec<f32>,
    smp: Vec<f32>,
    /// The piece: lines × samples, and its size; captured (for Hold).
    piece: Vec<f32>,
    dims: (usize, usize),
    held: bool,
    trig_prev: f32,
    fs: f64,
    lead: usize,
}

impl Sampler {
    pub fn new() -> Self {
        let ps = vec![
            Param::int("l0", "Source first line", 1, 625, 100).in_group("Source"),
            Param::int("nl", "Source lines", 1, 625, 20).in_group("Source"),
            Param::float("t0", "Source start", 0.0, 64.0, 20.0, "µs").in_group("Source"),
            Param::float("len", "Length", 0.05, 64.0, 10.0, "µs").in_group("Source"),
            Param::int("dl", "Destination first line", 1, 625, 200).in_group("Destination"),
            Param::float("dt", "Destination start", 0.0, 64.0, 30.0, "µs").in_group("Destination"),
            Param::choice("mode", "Paste", MODES, 0).in_group("Destination"),
            Param::float("amt", "Amount (mix)", 0.0, 1.0, 1.0, "").in_group("Destination"),
            Param::int("rv", "Copies down", 1, 64, 1).in_group("Destination"),
            Param::int("rh", "Copies across", 1, 16, 1).in_group("Destination"),
            Param::float("edge", "Edge softness", 0.0, 4.0, 0.0, "µs").in_group("Destination"),
            Param::toggle("hold", "Hold (keep the captured piece)", false).in_group("Source"),
        ];
        let mut d = desc(
            "sampler",
            Category::Process,
            "Sampler: cuts a piece of the signal — Length µs from Source start (after 0H) on Source lines lines from Source first line — and pastes it at Destination first line / start, Copies down × Copies across times. Paste: Replace, Mix (Amount), Add, Swap. Edge softness fades the pasted stretches in and out. Hold keeps the piece; Trigger (rising edge) captures a new one. Out 2: the pasted pieces alone. Lines are the standard's frame lines (interlaced: the second field's lines start at 264 in 525, 314 in 625); a stretch past the line's end goes on to the next line.",
            &IN,
            &OUT,
            Some(0),
        );
        d.frame_only = true;
        Sampler {
            d,
            p: ParamSet::new(ps),
            frame: Vec::new(),
            out: Vec::new(),
            smp: Vec::new(),
            piece: Vec::new(),
            dims: (0, 0),
            held: false,
            trig_prev: 0.0,
            fs: 0.0,
            lead: 0,
        }
    }
}

impl Default for Sampler {
    fn default() -> Self {
        Self::new()
    }
}

impl Module for Sampler {
    fn desc(&self) -> &Desc {
        &self.d
    }
    fn params(&self) -> &ParamSet {
        &self.p
    }
    fn params_mut(&mut self) -> &mut ParamSet {
        &mut self.p
    }
    fn reset(&mut self, std: &Standard) {
        self.fs = std.fs;
        self.lead = std.lead;
        self.piece.clear();
        self.dims = (0, 0);
        self.held = false;
    }
    fn process(&mut self, io: &mut Io) {
        let r = io.r;
        let (spl, flen, n) = (r.spl, r.frame_len, io.n);
        if spl == 0 || flen == 0 {
            return;
        }
        let lines = flen / spl;
        let pos0 = io.pos0();
        let pv: Vec<f32> = (0..self.p.0.len()).map(|i| io.pv(&self.p, i).at(0)).collect();
        let gi = |i: usize, lo: usize, hi: usize| -> usize { (pv[i].round() as i64).clamp(lo as i64, hi as i64) as usize };
        let (l0, nl) = (gi(0, 1, lines), gi(1, 1, lines));
        let (t0, len) = (pv[2] as f64, pv[3].max(0.05) as f64);
        let (dl, dt) = (gi(4, 1, lines), pv[5] as f64);
        let mode = gi(6, 0, MODES.len() - 1);
        let amt = pv[7].clamp(0.0, 1.0);
        let (rv, rh) = (gi(8, 1, 64), gi(9, 1, 16));
        let edge = (pv[10].max(0.0) as f64 * 1e-6 * self.fs).round() as usize;
        let hold = pv[11] >= 0.5;
        // the frame from this block (frame position of sample j: pos0 + j)
        self.frame.resize(flen, 0.0);
        if let Some(x) = io.input(0) {
            for (j, &v) in x.iter().take(n).enumerate() {
                self.frame[(pos0 + j) % flen] = v;
            }
        } else {
            self.frame.fill(0.0);
        }
        // trigger: a rising edge captures a new piece (while held)
        let mut trig = false;
        if let Some(t) = io.input(1) {
            for &v in t {
                if self.trig_prev < 0.5 && v >= 0.5 {
                    trig = true;
                }
                self.trig_prev = v;
            }
        }
        // where a stretch starts: line L (1-based), t µs after its 0H
        let at = |line: usize, t: f64| -> usize { (line - 1) * spl + self.lead + (t * 1e-6 * self.fs).round().max(0.0) as usize };
        let ns = ((len * 1e-6 * self.fs).round() as usize).clamp(1, flen);
        let capture = !hold || !self.held || trig || self.dims != (nl, ns);
        if capture {
            self.piece.resize(nl * ns, 0.0);
            for i in 0..nl {
                let s0 = at(l0 + i, t0);
                for s in 0..ns {
                    self.piece[i * ns + s] = self.frame[(s0 + s) % flen];
                }
            }
            self.dims = (nl, ns);
        }
        self.held = hold;
        // the fade of a pasted stretch (raised cosine over `edge` samples)
        let e = edge.min(ns / 2);
        let wgt = |s: usize| -> f32 {
            let d = s.min(ns - 1 - s);
            if e == 0 || d >= e {
                1.0
            } else {
                (0.5 - 0.5 * (std::f64::consts::PI * (d as f64 + 0.5) / e as f64).cos()) as f32
            }
        };
        self.out.clear();
        self.out.extend_from_slice(&self.frame);
        let want_smp = io.used.get(1).copied().unwrap_or(false);
        self.smp.resize(flen, 0.0);
        if want_smp {
            self.smp.fill(0.0);
        }
        let blend = |dst: f32, src: f32, w: f32| -> f32 {
            match mode {
                1 => dst + amt * w * (src - dst),
                2 => dst + amt * w * src,
                _ => dst + w * (src - dst),
            }
        };
        for cv in 0..rv {
            for ch in 0..rh {
                for i in 0..nl {
                    let d0 = at(dl + ((cv * nl + i) % lines), dt) + ch * ns;
                    for s in 0..ns {
                        let pos = (d0 + s) % flen;
                        let w = wgt(s);
                        let v = self.piece[i * ns + s];
                        self.out[pos] = blend(self.out[pos], v, w);
                        if want_smp {
                            self.smp[pos] = v * w;
                        }
                    }
                }
            }
        }
        if mode == 3 {
            // swap: what was at the (first) destination goes to the source
            for i in 0..nl {
                let (s0, d0) = (at(l0 + i, t0), at(dl + (i % lines), dt));
                for s in 0..ns {
                    let w = wgt(s);
                    let (ps, pd) = ((s0 + s) % flen, (d0 + s) % flen);
                    self.out[ps] += w * (self.frame[pd] - self.out[ps]);
                }
            }
        }
        // out to this block's positions
        if let Some(o) = io.outs.get_mut(0) {
            for (j, v) in o.iter_mut().enumerate().take(n) {
                *v = self.out[(pos0 + j) % flen];
            }
        }
        if want_smp {
            if let Some(o) = io.outs.get_mut(1) {
                for (j, v) in o.iter_mut().enumerate().take(n) {
                    *v = self.smp[(pos0 + j) % flen];
                }
            }
        }
    }
    fn as_any(&mut self) -> &mut dyn std::any::Any {
        self
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::patch::{PMod, Raster};

    /// A ramp frame: the piece from line 10 lands on line 50 at the same
    /// time position (Replace), the rest is untouched.
    #[test]
    fn cut_and_paste_a_piece() {
        let std = Standard::new(crate::standard::System::NtscM);
        let r = Raster::new(&std);
        let mut m = Sampler::new();
        m.reset(&std);
        let set = |m: &mut Sampler, k: &str, v: f32| m.p.set(k, v);
        set(&mut m, "l0", 10.0);
        set(&mut m, "nl", 3.0);
        set(&mut m, "t0", 20.0);
        set(&mut m, "len", 5.0);
        set(&mut m, "dl", 50.0);
        set(&mut m, "dt", 20.0);
        let flen = r.frame_len;
        let x: Vec<f32> = (0..flen).map(|i| i as f32).collect();
        let ins = [Some(&x[..]), None];
        let mut o0 = vec![0.0f32; flen];
        let mut o1 = vec![0.0f32; flen];
        let pm: Vec<PMod> = Vec::new();
        let mut audio = (Vec::new(), Vec::new());
        let used = [true, true];
        let mut io = Io {
            std: &std,
            r: &r,
            abs: 0,
            frame: 0,
            n: flen,
            ins: &ins,
            outs: vec![&mut o0[..], &mut o1[..]],
            band_in: &[],
            band_out: Vec::new(),
            pm: &pm,
            audio: &mut audio,
            audio2: None,
            used: &used,
            native: None,
            t0: 0.0,
            hold: 1,
        };
        m.process(&mut io);
        let spl = r.spl;
        let k = (20.0 * 1e-6 * std.fs).round() as usize + std.lead;
        let ns = (5.0 * 1e-6 * std.fs).round() as usize;
        for i in 0..3 {
            for s in 0..ns {
                let d = (49 + i) * spl + k + s;
                assert_eq!(o0[d], ((9 + i) * spl + k + s) as f32);
                assert_eq!(o1[d], o0[d]);
            }
        }
        // untouched elsewhere
        assert_eq!(o0[5], 5.0);
        assert_eq!(o0[49 * spl + k - 1], (49 * spl + k - 1) as f32);
        assert_eq!(o1[5], 0.0);
    }
}
