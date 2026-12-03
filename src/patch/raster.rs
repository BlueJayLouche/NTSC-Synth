//! House raster geometry: where every sample of a frame sits on the screen.
//!
//! All patch signals are locked to this raster (sample `i` of a frame is
//! line `i / spl`, position `i % spl`). Generators use it to make
//! line-/field-locked patterns, spatial modules to address their frame
//! store, Source / Encoder / picture devices to convert between the image
//! grid (720 Rec.601 pixels × active rows) and the sample grid.

use crate::standard::Standard;

pub struct Raster {
    pub spl: usize,
    pub lines: usize,
    pub frame_len: usize,
    /// `x_of(k)` for every sample of a line (table: no division per sample).
    pub x_tab: Vec<f32>,
    /// Active picture samples within a line: [act0, act1).
    pub act0: usize,
    pub act1: usize,
    /// Picture rows (interlaced, 0 = top).
    pub height: usize,
    /// Image width (720 Rec.601 pixels).
    pub width: usize,
    /// Per frame line (0-based): picture row or −1 (vertical interval).
    pub row_of_line: Vec<i32>,
    /// Per row: frame line (0-based).
    pub line_of_row: Vec<usize>,
    /// Per frame line: field (0/1).
    pub field_of_line: Vec<u8>,
    /// Per frame line: vertical position (rows / height), extrapolated
    /// through the vertical interval (negative above the picture).
    pub y_of_line: Vec<f32>,
    /// Per frame line: first frame line of its field (V-locked phase; 525's
    /// second field wraps the frame boundary: its last lines are lines 1–3).
    pub field_first: Vec<usize>,
    /// Per frame line: its index within its field (0 = the field's first line).
    pub line_in_field: Vec<usize>,
    /// Per frame line: its line number within its field half (1-based,
    /// adjacent picture lines of both fields share a number).
    pub field_line_no: Vec<usize>,
    /// Per line sample: image pixel position (Rec.601).
    pub px_of_k: Vec<f64>,
    /// Per frame sample: 1 outside the active picture (H/V blanking).
    pub blank: Vec<u8>,
    /// Per frame sample: 1 inside a sync pulse (H, equalising, broad).
    pub sync: Vec<u8>,
}

impl Raster {
    pub fn new(std: &Standard) -> Self {
        let spl = std.spl;
        let lines = std.lines;
        let k_of_t = |t: f64| (t * std.fs + std.lead as f64).round().clamp(0.0, spl as f64) as usize;
        let act0 = k_of_t(std.active_start);
        let act1 = k_of_t(std.active_end);
        let table = std.line_table(0);
        let mut row_of_line = vec![-1i32; lines];
        let mut line_of_row = vec![0usize; std.height];
        let mut field_of_line = vec![0u8; lines];
        let mut y_of_line = vec![0f32; lines];
        let mut field_first = vec![0usize; lines];
        // first line of each field (1-based numbering in std): where the field
        // begins, i.e. its line before belongs to the other field — with wrap,
        // since in 525 the second field runs over the frame boundary (its last
        // lines are frame lines 1–3), so line 1 is not where it starts
        let prev = |l: usize| if l == 1 { lines } else { l - 1 };
        let first = |f: usize| (1..=lines).find(|&l| std.field_of(l) == f && std.field_of(prev(l)) != f).unwrap_or(1);
        let f_first = [first(0), first(1)];
        for l in 1..=lines {
            let i = l - 1;
            let f = std.field_of(l);
            field_of_line[i] = f as u8;
            field_first[i] = f_first[f] - 1;
            if let Some((row, _)) = table[i].video {
                if row < std.height {
                    row_of_line[i] = row as i32;
                    line_of_row[row] = i;
                }
            }
            let (a, _, off) = std.active[f];
            // a field running over the frame boundary (525's second field:
            // its last lines are frame lines 1–3) keeps counting across it,
            // in the numbering its active start `a` uses
            let lw = if l < f_first[f] && a >= f_first[f] {
                (l + lines) as f32
            } else if l >= f_first[f] && a < f_first[f] {
                l as f32 - lines as f32
            } else {
                l as f32
            };
            y_of_line[i] = (2.0 * (lw - a as f32) + off as f32) / std.height as f32;
        }
        // line within its field, counted from the field's first line (wraps)
        let line_in_field: Vec<usize> = (0..lines).map(|i| (i + lines - field_first[i]) % lines).collect();
        // per-field line numbers as broadcast engineers count them: the
        // second half of the frame restarts so that vertically adjacent
        // picture lines of the two fields share a number (525: 283 ↔ 21,
        // 625: 336 ↔ 23)
        let delta = if std.height >= 2 { line_of_row[0].abs_diff(line_of_row[1]) } else { lines / 2 };
        let field_line_no: Vec<usize> = (0..lines).map(|i| if i + 1 > delta { i + 1 - delta } else { i + 1 }).collect();
        let px_of_k: Vec<f64> = (0..spl).map(|k| (std.t_of(k as f64) - std.pix_start) * std.pix_rate).collect();
        let n = spl * lines;
        let mut blank = vec![1u8; n];
        for (i, &r) in row_of_line.iter().enumerate() {
            if r >= 0 {
                blank[i * spl + act0..i * spl + act1].fill(0);
            }
        }
        // sync pulse windows from the line table's half-line pulses
        let mut sync = vec![0u8; n];
        let half = spl / 2;
        let w_of = |p: crate::standard::Pulse| -> f64 {
            use crate::standard::Pulse;
            match p {
                Pulse::None => 0.0,
                Pulse::HSync => std.hsync_w,
                Pulse::Eq => std.eq_w,
                Pulse::Broad => std.broad_w,
            }
        };
        let s0 = k_of_t(-std.sync_rise * 2.0);
        for (i, li) in table.iter().enumerate() {
            for (h, p) in [(0usize, li.first), (1, li.second)] {
                let w = w_of(p);
                if w > 0.0 {
                    let a = i * spl + h * half + s0.min(half);
                    let e = i * spl + h * half + k_of_t(w + std.sync_rise * 2.0).min(half);
                    sync[a.min(n)..e.min(n)].fill(1);
                }
            }
        }
        let x_tab = (0..spl).map(|k| (k as f32 - act0 as f32) / (act1 - act0) as f32).collect();
        Raster {
            spl,
            lines,
            frame_len: n,
            x_tab,
            act0,
            act1,
            height: std.height,
            width: std.width,
            row_of_line,
            line_of_row,
            field_of_line,
            y_of_line,
            field_first,
            line_in_field,
            field_line_no,
            px_of_k,
            blank,
            sync,
        }
    }

    /// Horizontal position of sample k: 0 at the left edge of the active
    /// picture, 1 at the right edge.
    #[inline]
    pub fn x_of(&self, k: usize) -> f32 {
        match self.x_tab.get(k) {
            Some(&x) => x,
            None => (k as f32 - self.act0 as f32) / (self.act1 - self.act0) as f32,
        }
    }

    /// Sample position (fractional) of image pixel x.
    #[inline]
    pub fn k_of_px(&self, x: f64) -> f64 {
        // px_of_k is affine: px = a + b k
        let a = self.px_of_k[0];
        let b = self.px_of_k[1] - self.px_of_k[0];
        (x - a) / b
    }

    /// Rasterise one frame of a picture (two field images, RGB 0..1) into
    /// three sample planes (frame_len each). Each line takes the row of its
    /// own field image; lines without picture are 0.
    pub fn rasterize(&self, s525: bool, fields: [&crate::stage::FieldImage; 2], out: &mut [Vec<f32>; 3]) {
        for o in out.iter_mut() {
            o.resize(self.frame_len, 0.0);
        }
        let [r, g, b] = out;
        self.rasterize_into(s525, fields, [&mut r[..], &mut g[..], &mut b[..]]);
    }

    /// `rasterize` into given planes (frame_len each). The interpolation
    /// position of every sample of a line is computed once per call (it is
    /// the same on every line).
    pub fn rasterize_into(&self, s525: bool, fields: [&crate::stage::FieldImage; 2], out: [&mut [f32]; 3]) {
        use rayon::prelude::*;
        let (spl, w) = (self.spl, self.width);
        // band-limited interpolation (`dsp::interp_at`: flat to 5 MHz; a
        // linear one's sinc² loses 1.3 dB at 3 MHz, 3 dB at 4.2 MHz of
        // the picture's detail), edge pixels extended (as the encoder does)
        let [r, g, b] = out;
        // ((v0.8.157) the row's R, G, B split into a scratch per thread, `for_each_init`, not a
        // new buffer per line: every value of it is written before it is read)
        r.par_chunks_mut(spl).zip(g.par_chunks_mut(spl)).zip(b.par_chunks_mut(spl)).enumerate().for_each_init(Vec::new, |rgb: &mut Vec<f32>, (i, ((r, g), b))| {
            let row = self.row_of_line[i];
            if row < 0 {
                r.fill(0.0);
                g.fill(0.0);
                b.fill(0.0);
                return;
            }
            let row = row as usize;
            let img = fields[crate::encoder::row_field(s525, row)];
            if img.w != w || (row + 1) * w * 3 > img.rgb.len() {
                r.fill(0.0);
                g.fill(0.0);
                b.fill(0.0);
                return;
            }
            let src = &img.rgb[row * w * 3..(row + 1) * w * 3];
            // the row split into R, G, B first (contiguous reads below)
            rgb.resize(3 * w, 0.0);
            let (pr, rest) = rgb.split_at_mut(w);
            let (pg, pb) = rest.split_at_mut(w);
            for (x, px) in src.chunks_exact(3).enumerate() {
                pr[x] = px[0];
                pg[x] = px[1];
                pb[x] = px[2];
            }
            let (pr, pg, pb) = (&pr[..w], &pg[..w], &pb[..w]);
            // (px_of_k is affine: one line of positions)
            let (x0, dx) = (self.px_of_k[0], self.px_of_k[1] - self.px_of_k[0]);
            let n = r.len().min(spl);
            crate::dsp::sinc().line3([pr, pg, pb], x0, dx, [&mut r[..n], &mut g[..n], &mut b[..n]]);
        });
    }

    /// Sample three planes back into two field images (720 px rows), for
    /// picture-domain devices. Both images get the whole frame (every row,
    /// from its own line): a device processes the rows of its field but may
    /// read between them (camera registration / geometry, vertical aperture
    /// correction), which must see the picture, not black rows.
    pub fn to_fields(&self, planes: [&[f32]; 3], fields: &mut [crate::stage::FieldImage; 2]) {
        use rayon::prelude::*;
        let (spl, w, h) = (self.spl, self.width, self.height);
        for f in fields.iter_mut() {
            if f.w != w || f.h != h {
                *f = crate::stage::FieldImage::black(w, h);
            }
        }
        // sample position of every pixel (the same on every line);
        // band-limited interpolation, as `rasterize_into`
        let (k0, dk) = (self.k_of_px(0.0), self.k_of_px(1.0) - self.k_of_px(0.0));
        let sc = crate::dsp::sinc();
        let [f0, f1] = fields;
        // ((v0.8.157) the pixel row in a scratch per thread, `for_each_init`, not a new buffer
        // per row: `line` writes all of it before it is read)
        f0.rgb.par_chunks_mut(w * 3).enumerate().take(h).for_each_init(Vec::new, |px: &mut Vec<f32>, (row, dst)| {
            let base = self.line_of_row[row] * spl;
            px.resize(w, 0.0);
            for c in 0..3 {
                let p = planes[c];
                // (a plane shorter than the frame: its line as far as it goes, 0 after)
                let line: std::borrow::Cow<[f32]> = match p.get(base..base + spl) {
                    Some(l) => std::borrow::Cow::Borrowed(l),
                    None => {
                        let mut l = vec![0.0f32; spl];
                        if base < p.len() {
                            l[..p.len() - base].copy_from_slice(&p[base..]);
                        }
                        std::borrow::Cow::Owned(l)
                    }
                };
                sc.line(&line, k0, dk, &mut px[..]);
                for (x, &v) in px.iter().enumerate() {
                    dst[3 * x + c] = v;
                }
            }
        });
        f1.rgb.par_chunks_mut(1 << 16).zip(f0.rgb.par_chunks(1 << 16)).for_each(|(d, s)| d.copy_from_slice(s));
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    use crate::standard::{Standard, System};

    /// Vertically adjacent picture rows (one from each field) have about the
    /// same line-in-field index, and every field starts at index 0.
    #[test]
    fn line_in_field_is_consistent() {
        for sys in System::ALL {
            let std = Standard::new(sys);
            let r = Raster::new(&std);
            for row in 0..std.height - 1 {
                let (a, b) = (r.line_of_row[row], r.line_of_row[row + 1]);
                let d = r.line_in_field[a] as i64 - r.line_in_field[b] as i64;
                assert!(d.abs() <= 1, "{sys:?} rows {row}/{}: {} vs {}", row + 1, r.line_in_field[a], r.line_in_field[b]);
            }
            for l in 0..std.lines {
                assert_eq!(r.line_in_field[l] == 0, l == r.field_first[l], "{sys:?} line {l}");
            }
            // per-field numbers: the first two picture rows (one per field) share theirs
            let (a, b) = (r.line_of_row[0], r.line_of_row[1]);
            assert_eq!(r.field_line_no[a], r.field_line_no[b], "{sys:?}");
            // and the standard's own pairs: 525 lines 21/283, 625 lines 23/336
            if std.lines == 625 {
                assert_eq!(r.field_line_no[22], r.field_line_no[335]);
            } else {
                assert_eq!(r.field_line_no[20], r.field_line_no[282]);
            }
        }
    }
}
