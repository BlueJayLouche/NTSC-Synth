//! Standards converter: composite video of one standard in, composite of
//! another (or the same) standard out — NTSC → PAL, PAL → SECAM, 59.94 →
//! 50 fields, interlaced → progressive…
//!
//! It is the only module that changes a patch's standard: everything it
//! feeds runs in its target standard (with that standard's sample rate,
//! lines and frame clock), everything feeding it in the source's standard.
//! The engine hands it the source's recent frames as they were made
//! (`Io::native`) with their stream times; it works like a real box:
//!
//! 1. **Decode** the input with a full receiver (Y/C separation by notch or
//!    comb) into fields, each stamped with the moment it shows.
//! 2. **Pick the source fields** for each output field by time: drop /
//!    repeat (the latest field), nearest, or a blend of the two fields
//!    either side (the soft double images of a cheap converter).
//! 3. **Build the picture**: the woven frame (both fields: combing on
//!    motion) or one line-doubled field, scaled to the output line count
//!    (line drop / repeat, linear or cubic).
//! 4. **Output motion**: interlaced (each output field its own moment),
//!    progressive (both fields of a frame from one moment: 29.97p / 25p
//!    motion, the way film or a frame-based camera moves) or interlaced
//!    with the field order reversed (fields step back and forth in time).
//! 5. **Encode** in the target standard (sync, burst; the vertical
//!    interval blanked: no data of its own) and output composite plus the
//!    picture as R, G, B raster signals.
//!
//! The decoded picture is about one field late; `Delay` adds more (it can
//! also sit "ahead" by up to the lead the engine gives other standards).

use super::desc;
use crate::decoder::{decoder_params, Decoder};
use crate::encoder::{encoder_params, row_field, EncSrc, Encoder};
use crate::patch::{port, Category, Desc, Io, Module, NativeFrame, Port, Raster};
use crate::stage::{Block, FieldImage, Param, ParamSet};
use crate::standard::{Scan, Standard};
use std::collections::VecDeque;

const CV_IN: [Port; 1] = [port("video", "Composite in")];
const CV_OUT: [Port; 4] = [port("video", "Composite out"), port("r", "R"), port("g", "G"), port("b", "B")];

// parameter indices (0 = the target standard: read by the engine)
const RATE: usize = 1;
const MOTION: usize = 2;
const PIC: usize = 3;
const VSCALE: usize = 4;
const YC: usize = 5;
const DELAY: usize = 6;
const COLOUR: usize = 7;
const VBI: usize = 8;

/// Output standards, in `System::ALL` order (the engine reads param 0 as
/// an index into it).
const TARGETS: [&str; 10] = ["NTSC-M", "NTSC-J", "NTSC-4.43", "PAL-B/G", "PAL-I", "PAL-M", "PAL-N (Nc)", "SECAM-B/G", "SECAM-D/K", "SECAM-L"];

/// One decoded source field.
struct SrcField {
    /// Moment it shows (stream time of the field's middle, s).
    t: f64,
    /// Rows carrying this field's lines (0 even, 1 odd).
    parity: u8,
    /// The decoder's woven frame after this field (RGBA).
    rgba: Vec<u8>,
}

pub struct Converter {
    d: Desc,
    p: ParamSet,
    /// Input side: decoder in the source's standard.
    dec: Option<Decoder>,
    dec_params: ParamSet,
    /// Last source frame fed, and stream time of the decoder's sample 0.
    fed: Option<u64>,
    dec_t0: f64,
    src_w: usize,
    src_h: usize,
    src_field_rate: f64,
    fields: VecDeque<SrcField>,
    /// Output side (the converter's own = target standard).
    enc: Option<Encoder>,
    enc_params: ParamSet,
    raster: Option<Raster>,
    out: [FieldImage; 2],
    planes: [Vec<f32>; 3],
    /// (v0.8.159) The encoder's block, kept between frames (its video buffer reused).
    blk: Block,
    /// The source's frames were decoded by `prefeed` this step (in another
    /// standard: alongside the source's modules): `process` does not
    /// decode the newest frame in series after them (it is picked up by
    /// the next step's `prefeed`, as a converter in its source's standard
    /// works one frame behind too).
    prefed: bool,
}

impl Converter {
    pub fn new() -> Self {
        let d = Desc {
            frame_only: true,
            modulatable: false,
            native_in: true,
            audio_in: None,
            audio_in2: None,
            viz: false,
            ..desc(
                "convert",
                Category::Io,
                "Standards converter: decodes composite video of any standard and re-encodes it in the target standard (NTSC, PAL, SECAM, in any direction), converting the field rate and line count. Everything after it runs in the target standard. Frame rate: drop / repeat, nearest or blend of fields. Output motion: interlaced, progressive (one moment per frame: 29.97p / 25p) or reversed field order.",
                &CV_IN,
                &CV_OUT,
                Some(0),
            )
        };
        let p = ParamSet::new(vec![
            Param::choice("target", "Output standard", &TARGETS, 3),
            Param::choice("rate", "Frame-rate conversion", &["Drop / repeat fields", "Nearest field", "Field blend"], 0),
            Param::choice("motion", "Output motion", &["Interlaced (field rate)", "Progressive (frame rate)", "Interlaced, reversed field order"], 0),
            Param::choice("pic", "Picture from", &["Field pairs (weave)", "Single field (line doubled)"], 0),
            Param::choice("vscale", "Line conversion", &["Drop / repeat lines", "Linear", "Cubic"], 1),
            Param::choice("yc", "Input Y/C separation", &["Notch", "Comb"], 1),
            Param::float("delay", "Delay", 0.0, 4.0, 0.0, "fields"),
            Param::toggle("color", "Colour", true),
            // (a frame-synchroniser-type pass of the received VBI lines,
            // possible only between standards of the same lines and colour
            // system: off, the vertical interval is blanked)
            Param::toggle("vbi", "VBI data passed (same line and colour standard)", false),
        ]);
        Converter {
            d,
            p,
            dec: None,
            dec_params: decoder_params(),
            fed: None,
            dec_t0: 0.0,
            src_w: 0,
            src_h: 0,
            src_field_rate: 59.94,
            fields: VecDeque::new(),
            enc: None,
            enc_params: {
                // The vertical interval goes out blanked: a converter's
                // encoder has no data of its own to insert, and 525-line
                // data (line-21 captions, NTSC VIR / VITS) has no place in
                // 625 lines nor teletext / WSS in 525. (Before v0.8.98 the
                // encoder's own generators ran: default captions over the
                // received ones, teletext and ITS from nothing; VITC was
                // dropped. Same principle as the TV's Composite out, which
                // never adds data of its own.)
                let mut ep = encoder_params();
                for k in ["vits", "cc", "teletext", "wss", "vitc", "vir", "cp_mode"] {
                    ep.set(k, 0.0);
                }
                ep
            },
            raster: None,
            out: [FieldImage::black(1, 1), FieldImage::black(1, 1)],
            planes: Default::default(),
            blk: Block::new(),
            prefed: false,
        }
    }

    /// Feed the source frames not fed yet; collect the decoded fields.
    fn feed(&mut self, native: &[NativeFrame]) {
        let Some(last) = native.last() else { return };
        // a new source standard, or a jump in the frames: start over
        let sys = last.system;
        let restart = self.dec.as_ref().is_none_or(|d| d.std.system != sys) || self.fed.is_some_and(|f| !native.iter().any(|n| n.frame == f + 1) && last.frame > f);
        if restart {
            let std = Standard::new(sys);
            let mut dec = Decoder::new(std.clone());
            dec.want_times = true;
            self.dec = Some(dec);
            self.src_w = std.width;
            self.src_h = std.height;
            self.src_field_rate = std.field_rate;
            self.fed = None;
            self.fields.clear();
        }
        let dec = self.dec.as_mut().unwrap();
        // (the received VBI lines, with the frame they came with)
        dec.want_vbi = self.p.0[VBI].value >= 0.5;
        dec.want_pair = dec.want_vbi;
        self.dec_params.set("yc", self.p.0[YC].value);
        dec.set_params(&self.dec_params);
        let fs = dec.std.fs;
        for nf in native {
            if self.fed.is_some_and(|f| nf.frame <= f) {
                continue;
            }
            if self.fed.is_none() {
                self.dec_t0 = nf.t0;
            }
            dec.feed(&nf.data);
            self.fed = Some(nf.frame);
        }
        let half = 0.5 / self.src_field_rate;
        let times = std::mem::take(&mut dec.fields_t);
        for ((rgba, parity, ..), t) in dec.fields_out.drain(..).zip(times) {
            self.fields.push_back(SrcField { t: self.dec_t0 + t / fs + half, parity, rgba });
        }
        while self.fields.len() > 10 {
            self.fields.pop_front();
        }
    }

    /// Source fields (index, weight) to show at moment `m`.
    fn pick(&self, m: f64) -> Vec<(usize, f32)> {
        let n = self.fields.len();
        if n == 0 {
            return Vec::new();
        }
        // last field at or before m (or the first one)
        let a = self.fields.iter().rposition(|f| f.t <= m);
        let mode = self.p.0[RATE].value.round() as usize;
        match a {
            None => vec![(0, 1.0)],
            Some(a) if a + 1 >= n => vec![(a, 1.0)],
            Some(a) => {
                let (ta, tb) = (self.fields[a].t, self.fields[a + 1].t);
                let x = ((m - ta) / (tb - ta).max(1e-9)).clamp(0.0, 1.0) as f32;
                match mode {
                    1 => vec![(if x < 0.5 { a } else { a + 1 }, 1.0)],
                    2 => vec![(a, 1.0 - x), (a + 1, x)],
                    _ => vec![(a, 1.0)],
                }
            }
        }
    }

    /// Output field image `k` (only the rows of that field are filled) from
    /// the source fields `pick` (weighted).
    fn build(&mut self, k: usize, pick: &[(usize, f32)], ow: usize, oh: usize, s525: bool) {
        let img = &mut self.out[k];
        if img.w != ow || img.h != oh {
            *img = FieldImage::black(ow, oh);
        }
        let (sw, sh) = (self.src_w, self.src_h);
        if pick.is_empty() || sw == 0 || sh == 0 {
            img.rgb.fill(0.0);
            return;
        }
        let single = self.p.0[PIC].value >= 0.5;
        let vmode = self.p.0[VSCALE].value.round() as usize;
        let colour = self.p.0[COLOUR].value >= 0.5;
        let fields = &self.fields;
        let rows: Vec<usize> = (0..oh).filter(|&r| row_field(s525, r) == k).collect();
        use rayon::prelude::*;
        let rgb_rows: Vec<(usize, Vec<f32>)> = rows
            .par_iter()
            .map(|&r| {
                let mut acc = vec![0.0f32; ow * 3];
                // source row position (centres aligned)
                let ys = (r as f64 + 0.5) * sh as f64 / oh as f64 - 0.5;
                for &(fi, wgt) in pick {
                    let f = &fields[fi];
                    if f.rgba.len() < sw * sh * 4 {
                        continue;
                    }
                    // rows usable: all (weave) or this field's (line doubled)
                    let (step, first) = if single { (2usize, f.parity as usize) } else { (1, 0) };
                    let nrows = (sh - first).div_ceil(step);
                    // position in the usable rows
                    let u = ((ys - first as f64) / step as f64).clamp(0.0, (nrows - 1) as f64);
                    let i0 = u.floor() as isize;
                    let fx = (u - i0 as f64) as f32;
                    let row_px = |i: isize| -> &[u8] {
                        let i = i.clamp(0, nrows as isize - 1) as usize;
                        let sr = first + i * step;
                        &f.rgba[sr * sw * 4..(sr + 1) * sw * 4]
                    };
                    let taps: Vec<(&[u8], f32)> = match vmode {
                        0 => vec![(row_px(if fx < 0.5 { i0 } else { i0 + 1 }), 1.0)],
                        1 => vec![(row_px(i0), 1.0 - fx), (row_px(i0 + 1), fx)],
                        _ => {
                            // Catmull-Rom weights
                            let t = fx;
                            let w0 = 0.5 * (-t + 2.0 * t * t - t * t * t);
                            let w1 = 0.5 * (2.0 - 5.0 * t * t + 3.0 * t * t * t);
                            let w2 = 0.5 * (t + 4.0 * t * t - 3.0 * t * t * t);
                            let w3 = 0.5 * (-t * t + t * t * t);
                            vec![(row_px(i0 - 1), w0), (row_px(i0), w1), (row_px(i0 + 1), w2), (row_px(i0 + 2), w3)]
                        }
                    };
                    if sw == ow {
                        // equal widths (the usual case): pixel x of the source
                        // row (the interpolation weight is 0, so this is the
                        // same arithmetic), taps accumulated row-wise
                        let mut vrow = vec![0.0f32; ow * 3];
                        for (px, tw) in &taps {
                            for (v, p) in vrow.chunks_exact_mut(3).zip(px.chunks_exact(4)) {
                                v[0] += tw * p[0] as f32;
                                v[1] += tw * p[1] as f32;
                                v[2] += tw * p[2] as f32;
                            }
                        }
                        for (a, v) in acc.iter_mut().zip(&vrow) {
                            *a += wgt * v * (1.0 / 255.0);
                        }
                        continue;
                    }
                    for x in 0..ow {
                        // horizontal: linear
                        let xs = ((x as f32 + 0.5) * sw as f32 / ow as f32 - 0.5).clamp(0.0, (sw - 1) as f32);
                        let x0 = xs as usize;
                        let x1 = (x0 + 1).min(sw - 1);
                        let hx = xs - x0 as f32;
                        for c in 0..3 {
                            let mut v = 0.0f32;
                            for (px, tw) in &taps {
                                let a = px[x0 * 4 + c] as f32;
                                let b = px[x1 * 4 + c] as f32;
                                v += tw * (a + hx * (b - a));
                            }
                            acc[x * 3 + c] += wgt * v * (1.0 / 255.0);
                        }
                    }
                }
                if !colour {
                    for px in acc.chunks_exact_mut(3) {
                        let y = 0.299 * px[0] + 0.587 * px[1] + 0.114 * px[2];
                        px.fill(y);
                    }
                }
                for v in acc.iter_mut() {
                    *v = v.clamp(0.0, 1.0);
                }
                (r, acc)
            })
            .collect();
        for (r, row) in rgb_rows {
            img.rgb[r * ow * 3..(r + 1) * ow * 3].copy_from_slice(&row);
        }
    }
}

impl Default for Converter {
    fn default() -> Self {
        Self::new()
    }
}

impl Module for Converter {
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
        // the output standard changed: new encoder (the input side follows
        // the frames it gets)
        if self.enc.as_ref().is_none_or(|e| e.base.system != std.system) {
            self.enc = None;
            self.raster = None;
        }
    }
    fn prefeed(&mut self, native: &[NativeFrame]) {
        let mut pm = crate::prof::start();
        self.feed(native);
        self.prefed = true;
        pm.lap(38, "conv decode");
    }
    fn process(&mut self, io: &mut Io) {
        let std = io.std;
        if self.enc.as_ref().is_none_or(|e| e.base.system != std.system) {
            self.enc = Some(Encoder::new(std.clone()));
            self.raster = Some(Raster::new(std));
        }
        let mut pm = crate::prof::start();
        if std::mem::take(&mut self.prefed) {
            // (decoded alongside the source's standard this step)
        } else if let Some(native) = io.native {
            self.feed(native);
        }
        pm.lap(38, "conv decode");
        // the two output fields: their start times and the moment each shows
        let (ow, oh) = (std.width, std.height);
        let s525 = std.scan == Scan::L525;
        let ff = 1.0 / std.field_rate;
        let delay = self.p.0[DELAY].value as f64 * ff;
        let starts = match self.p.0[MOTION].value.round() as usize {
            1 => [io.t0, io.t0],
            2 => [io.t0 + ff, io.t0],
            _ => [io.t0, io.t0 + ff],
        };
        // weave: a field with the other field of its own source frame (the
        // decoder's woven frame after the frame-ending field), as a frame
        // store would pair them
        let src525 = self.dec.as_ref().is_some_and(|d| d.std.scan == Scan::L525);
        let end_par = if src525 { 0 } else { 1 };
        let weave = self.p.0[PIC].value < 0.5;
        for (k, &st) in starts.iter().enumerate() {
            let mut pick = self.pick(st + 0.5 * ff - delay);
            if weave {
                for (fi, _) in pick.iter_mut() {
                    if self.fields[*fi].parity != end_par {
                        // its partner, or (not decoded yet) the frame before
                        if *fi + 1 < self.fields.len() {
                            *fi += 1;
                        } else if *fi > 0 {
                            *fi -= 1;
                        }
                    }
                }
            }
            self.build(k, &pick, ow, oh, s525);
        }
        pm.lap(39, "conv build");
        let enc = self.enc.as_mut().unwrap();
        enc.abs_sample = io.abs;
        enc.frame_index = io.frame;
        self.enc_params.set("color", self.p.0[COLOUR].value);
        // VBI pass (`vbi`): only into a standard of the same lines and
        // colour system (the lines are taken as they were received, their
        // chroma re-phased to the output's burst; teletext, captions, VITC
        // need their own line structure); else blanked
        enc.vbi_pass.clear();
        if let Some(d) = self.dec.as_ref().filter(|d| self.p.0[VBI].value >= 0.5 && d.std.lines == std.lines && d.std.color == std.color && d.std.spl == std.spl) {
            let fresh = d.status.fields.saturating_sub(4);
            enc.vbi_pass.extend(d.pair_vbi.iter().map(|(f, v)| if *f >= fresh && *f > 0 { v.clone() } else { Vec::new() }));
        }
        // ((v0.8.159) the block kept between frames, not a new one each frame: the encoder
        // writes every sample of its video, the length a frame's — the same output)
        let mut blk = std::mem::take(&mut self.blk);
        enc.encode_src(EncSrc::Fields([&self.out[0], &self.out[1]]), &mut blk, &self.enc_params);
        pm.lap(40, "conv encode");
        let n = io.n;
        if let Some(o) = io.outs.get_mut(0) {
            let m = blk.video.len().min(n);
            o[..m].copy_from_slice(&blk.video[..m]);
        }
        self.blk = blk;
        if (1..4).any(|k| io.used.get(k).copied().unwrap_or(false)) {
            let r = self.raster.as_ref().unwrap();
            r.rasterize(s525, [&self.out[0], &self.out[1]], &mut self.planes);
            for (o, p) in io.outs.iter_mut().skip(1).zip(&self.planes) {
                o.copy_from_slice(&p[..n]);
            }
        }
    }
    fn as_any(&mut self) -> &mut dyn std::any::Any {
        self
    }
}
