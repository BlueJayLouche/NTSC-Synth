//! (v0.8.162) The Help pages' general figures: a chain of boxes (`Chain`), a graph of functions
//! (`Plot`) and small pictures made from a function of the position (`Pics`), all data a page
//! holds, so a page needs no drawing code of its own.

use super::{arrow, inter, shrink, HelpUi, IN_WELL, RULE};
use crate::patch_ui::theme as th;
use eframe::egui::{Align2, Color32, ColorImage, Pos2, Rect, Sense, Shape, Stroke, StrokeKind, TextureOptions, Ui, Vec2};
use ntsc_core::patch::modules::{self, digital::{FxCtx, Img, PicFx}};
use ntsc_core::patch::{Io, PMod, Raster};
use ntsc_core::standard::{Standard, System};
use ntsc_core::stage::ParamSet;

/// A chain of boxes joined by arrows: what feeds what.
pub struct Chain {
    /// The boxes, left to right.
    pub boxes: &'static [&'static str],
    /// The words over each arrow (one fewer than the boxes; "" for none).
    pub words: &'static [&'static str],
    /// The box filled with the accent (the module itself); `usize::MAX` for none.
    pub lit: usize,
    /// Arrows back under the boxes (a loop): from box, to box, their words.
    pub back: &'static [(usize, usize, &'static str)],
}

/// Small pictures side by side, each made from a function of the position (u across 0…1, v
/// down 0…1) and the settings now, giving R, G, B 0…1; made again when a setting changes.
pub struct Pics {
    pub pics: &'static [Pic],
    /// Each picture's width (points); its height from `aspect` (width / height).
    pub w: f32,
    pub aspect: f32,
}

/// (v0.8.163) A picture through the module's own picture effect with the settings now: the
/// effect's code makes the figure (a new module of the type, its effect run on a picture of the
/// module's size, 720 × 480, `frames` times, the last shown), so it is what the module does to
/// that picture.
pub struct Fx {
    /// The module type (a picture effect: `PicFx`).
    pub kind: &'static str,
    /// The picture fed in (u across, v down, 0…1; the frame number: a moving picture for the
    /// effects that work across frames): R, G, B 0…1.
    pub src: fn(f32, f32, u32) -> [f32; 3],
    /// Frames run, the last one shown (effects that work across frames need several).
    pub frames: u32,
    /// Show the effect's second set of outputs (`Img::more`: the temporal filter's high-pass)
    /// instead of its picture.
    pub more: bool,
    /// The picture fed in shown beside the result ("In", "Out").
    pub with_in: bool,
    /// Each picture's width on the page (points).
    pub w: f32,
}

/// (v0.8.163) A picture through the module itself, run on the raster as in a patch: a new
/// module of the type with the settings now, the picture put on its inputs as raster signals
/// (0 V in the blanking), its `process` run `frames` frames (the source may move), the picture
/// read back from its first three outputs. For the modules that work sample by sample (no
/// picture effect to call); what is shown is what the module makes of that picture.
pub struct Run {
    /// The module type.
    pub kind: &'static str,
    /// The picture on inputs 1–3 (None: nothing patched, a generator).
    pub src: Option<fn(f32, f32, u32) -> [f32; 3]>,
    /// A second picture on inputs 4–6 (or its R and G on inputs 4–5: Displace's X and Y).
    pub src2: Option<fn(f32, f32, u32) -> [f32; 3]>,
    /// Frames run, the last one shown.
    pub frames: u32,
    /// The picture fed in shown beside the result ("In", "Out").
    pub with_in: bool,
    /// Each picture's width on the page (points).
    pub w: f32,
}

pub struct Pic {
    pub name: &'static str,
    pub f: fn(f32, f32, &ParamSet) -> [f32; 3],
    /// A point to ring on the picture (u, v), from the settings: the colour picked …
    pub mark: Option<fn(&ParamSet) -> (f32, f32)>,
}

/// A graph: curves of functions of x. A curve's function gets the module's settings now, so
/// a graph can follow them (most ignore them).
pub struct Plot {
    pub curves: &'static [Curve],
    /// The range shown each way.
    pub x: (f32, f32),
    pub y: (f32, f32),
    /// x on a logarithmic scale (frequencies).
    pub log_x: bool,
    /// The axes' names ("" for none).
    pub x_name: &'static str,
    pub y_name: &'static str,
    /// Values marked along each axis, with their words.
    pub x_marks: &'static [(f32, &'static str)],
    pub y_marks: &'static [(f32, &'static str)],
    /// Each curve in a small graph of its own, side by side (shapes); else all on one graph
    /// with a key.
    pub apart: bool,
    /// (with `apart`) the small graphs one under another, across the whole width (signals
    /// against the same time: a timing diagram).
    pub stack: bool,
    /// The graph's height (points).
    pub h: f32,
}

/// A curve: its name and its function (`f32::NAN` breaks the line: a jump).
pub struct Curve {
    pub name: &'static str,
    pub f: fn(f32, &ParamSet) -> f32,
}

/// A curve named for a colour channel drawn in that colour.
fn curve_col(name: &str) -> Option<Color32> {
    match name {
        "R" => Some(Color32::from_rgb(240, 90, 90)),
        "G" => Some(Color32::from_rgb(100, 210, 110)),
        "B" => Some(Color32::from_rgb(100, 150, 255)),
        _ => None,
    }
}

/// Curves' colours on one graph (the first the accent).
const PAL: [Color32; 5] = [Color32::from_rgb(245, 185, 80), Color32::from_rgb(110, 200, 140), Color32::from_rgb(230, 120, 200), Color32::from_rgb(130, 170, 255), Color32::from_rgb(220, 220, 225)];

/// (v0.8.163) The widths of one row of a chain's boxes in `w`: each at least its longest word
/// (a label wraps only between words), then as wide as its label on one line, then the gaps
/// opened to 40 points and the boxes widened to 150 — or None when the words alone do not fit.
/// Returns the widths and the gap.
fn chain_row(words: &[f32], full: &[f32], w: f32) -> Option<(Vec<f32>, f32)> {
    const PAD: f32 = 14.0;
    const GMIN: f32 = 16.0;
    let n = words.len();
    let gaps = n.saturating_sub(1) as f32;
    let base: Vec<f32> = words.iter().map(|x| x + PAD).collect();
    let mut extra = w - base.iter().sum::<f32>() - GMIN * gaps;
    if extra < 0.0 {
        return None;
    }
    let want: Vec<f32> = base.iter().zip(full).map(|(b, f)| (f + PAD).min(150.0).max(*b)).collect();
    let deficit: f32 = want.iter().zip(&base).map(|(a, b)| a - b).sum();
    let mut bw: Vec<f32> = if deficit <= extra {
        extra -= deficit;
        want
    } else {
        let k = extra / deficit;
        extra = 0.0;
        base.iter().zip(&want).map(|(b, a)| b + (a - b) * k).collect()
    };
    let mut gap = GMIN;
    if n > 1 {
        let g = (extra / gaps).min(40.0 - GMIN);
        gap += g;
        extra -= g * gaps;
    }
    // the rest widens the boxes evenly (each to 150 at most)
    for _ in 0..3 {
        let open = bw.iter().filter(|b| **b < 150.0).count();
        if open == 0 || extra <= 0.5 {
            break;
        }
        let each = extra / open as f32;
        for b in bw.iter_mut().filter(|b| **b < 150.0) {
            let add = each.min(150.0 - *b);
            *b += add;
            extra -= add;
        }
    }
    Some((bw, gap))
}

pub fn chain(ui: &mut Ui, c: &Chain, w: f32, accent: Color32) {
    let n = c.boxes.len().max(1);
    // (v0.8.163) the boxes sized to their words: a label wraps only between words (seven boxes
    // in a narrow panel broke "Composite" into "Composit e"); a smaller type, then two rows
    // when the words do not fit in one
    let measure = |s: &str, size: f32, bold: bool| ui.painter().layout_no_wrap(s.to_string(), inter(size, bold), th::TEXT).size().x;
    let widths = |size: f32| -> (Vec<f32>, Vec<f32>) {
        let words = c.boxes.iter().enumerate().map(|(i, s)| s.split_whitespace().map(|wd| measure(wd, size, i == c.lit)).fold(0.0f32, f32::max)).collect();
        let full = c.boxes.iter().enumerate().map(|(i, s)| measure(s, size, i == c.lit)).collect();
        (words, full)
    };
    let mut size = 11.5;
    let (mut words, mut full) = widths(size);
    let rows: Vec<(usize, usize, Vec<f32>, f32)> = loop {
        if let Some((bw, gap)) = chain_row(&words, &full, w) {
            break vec![(0, c.boxes.len(), bw, gap)];
        }
        if size > 10.0 {
            size -= 0.5;
            (words, full) = widths(size);
            continue;
        }
        // two rows (a chain with loops back keeps one, at the smallest type)
        let k = c.boxes.len().div_ceil(2);
        if c.back.is_empty() && c.boxes.len() > 2 {
            let r1 = chain_row(&words[..k], &full[..k], w);
            let r2 = chain_row(&words[k..], &full[k..], w);
            if let (Some((b1, g1)), Some((b2, g2))) = (r1, r2) {
                break vec![(0, k, b1, g1), (k, c.boxes.len(), b2, g2)];
            }
        }
        // the words alone wider than the panel: as narrow as they go
        let bw: Vec<f32> = words.iter().map(|x| x + 14.0).collect();
        break vec![(0, c.boxes.len(), bw, 16.0)];
    };
    // each row's boxes as tall as their tallest label (two lines and more)
    let p = ui.painter().clone();
    let galleys: Vec<_> = rows
        .iter()
        .flat_map(|(a, _, bw, _)| bw.iter().enumerate().map(move |(j, b)| (a + j, *b)))
        .map(|(i, b)| {
            let col = if i == c.lit { th::HEAD_TEXT } else { th::TEXT };
            p.layout(c.boxes[i].to_string(), inter(size, i == c.lit), col, b - 10.0)
        })
        .collect();
    let bh = galleys.iter().map(|g| g.size().y + 16.0).fold(42.0f32, f32::max);
    let has_words = c.words.iter().any(|s| !s.is_empty());
    let top = if has_words { 22.0 } else { 4.0 };
    let below = if c.back.is_empty() { 0.0 } else { 14.0 + 22.0 * c.back.len() as f32 };
    let row_gap = 34.0;
    let total_h = top + rows.len() as f32 * (bh + 6.0) + (rows.len() - 1) as f32 * row_gap + below;
    let (r, _) = ui.allocate_exact_size(Vec2::new(w, total_h), Sense::hover());
    let p = ui.painter();
    let mut rects = vec![Rect::NOTHING; c.boxes.len()];
    for (ri, (a, _, bw, gap)) in rows.iter().enumerate() {
        let yc = r.top() + top + 3.0 + bh / 2.0 + ri as f32 * (bh + 6.0 + row_gap);
        let mut x = r.left();
        for (j, b) in bw.iter().enumerate() {
            rects[a + j] = Rect::from_min_size(Pos2::new(x, yc - bh / 2.0), Vec2::new(*b, bh));
            x += b + gap;
        }
    }
    for (i, br) in rects.iter().enumerate() {
        let (fill, col) = if i == c.lit { (accent, th::HEAD_TEXT) } else { (IN_WELL, th::TEXT) };
        p.rect_filled(*br, 7.0, fill);
        let g = galleys[i].clone();
        p.galley(br.center() - g.size() / 2.0, g, col);
    }
    for i in 0..n.saturating_sub(1) {
        let (ra, rb) = (rects[i], rects[i + 1]);
        let word = c.words.get(i).filter(|s| !s.is_empty());
        if (ra.center().y - rb.center().y).abs() < 1.0 {
            let y = ra.center().y;
            let (a, b) = (Pos2::new(ra.right() + 3.0, y), Pos2::new(rb.left() - 3.0, y));
            arrow(p, a, b, th::TEXT_DIM);
            if let Some(s) = word {
                p.text(Pos2::new((a.x + b.x) / 2.0, ra.top() - 9.0), Align2::CENTER_CENTER, *s, inter(10.5, false), th::TEXT_DIM);
            }
        } else {
            // into the next row: down from the row's last box, back along under it, down into
            // the next row's first
            let st = Stroke::new(1.6, th::TEXT_DIM);
            let ym = (ra.bottom() + rb.top()) / 2.0;
            let (xa, xb) = (ra.center().x, rb.center().x);
            p.line_segment([Pos2::new(xa, ra.bottom() + 2.0), Pos2::new(xa, ym)], st);
            p.line_segment([Pos2::new(xa, ym), Pos2::new(xb, ym)], st);
            arrow(p, Pos2::new(xb, ym), Pos2::new(xb, rb.top() - 2.0), th::TEXT_DIM);
            if let Some(s) = word {
                p.text(Pos2::new((xa + xb) / 2.0, ym - 1.0), Align2::CENTER_BOTTOM, *s, inter(10.5, false), th::TEXT_DIM);
            }
        }
    }
    // the loops back: down from a box, along under the row, up into the other
    for (k, (from, to, s)) in c.back.iter().enumerate() {
        let (Some(a), Some(b)) = (rects.get(*from), rects.get(*to)) else { continue };
        let yb = a.bottom() + 14.0 + 22.0 * k as f32;
        let (xa, xb) = (a.center().x + 8.0, b.center().x - 8.0);
        let st = Stroke::new(1.4, th::TEXT_DIM);
        p.line_segment([Pos2::new(xa, a.bottom()), Pos2::new(xa, yb)], st);
        p.line_segment([Pos2::new(xa, yb), Pos2::new(xb, yb)], st);
        arrow(p, Pos2::new(xb, yb), Pos2::new(xb, b.bottom() + 2.0), th::TEXT_DIM);
        if !s.is_empty() {
            p.text(Pos2::new((xa + xb) / 2.0, yb - 1.0), Align2::CENTER_BOTTOM, *s, inter(10.5, false), th::TEXT_DIM);
        }
    }
}

/// The pictures of `pc`, each made once for the settings now (kept as textures by the help's
/// state, made again when a setting changes).
pub fn pics(ui: &mut Ui, st: &mut HelpUi, pc: &Pics, ps: &ParamSet, w: f32, accent: Color32) {
    let gap = 14.0;
    let n = pc.pics.len().max(1);
    let cols = (((w + gap) / (pc.w + gap)).floor() as usize).clamp(1, n);
    let tw = pc.w.min((w - (cols - 1) as f32 * gap) / cols as f32);
    let th_ = (tw / pc.aspect).round();
    let rows = n.div_ceil(cols);
    let cell = th_ + 26.0;
    let (r, _) = ui.allocate_exact_size(Vec2::new(w, rows as f32 * (cell + 6.0) - 6.0), Sense::hover());
    // the settings' fingerprint: a picture is made again when one changes
    let hh = fingerprint(ps);
    let (pw, ph) = ((tw * ui.ctx().pixels_per_point()).round() as usize, (th_ * ui.ctx().pixels_per_point()).round() as usize);
    if st.pics.len() > 96 {
        st.pics.clear();
    }
    for (i, pic) in pc.pics.iter().enumerate() {
        let (cx, cy) = (i % cols, i / cols);
        let rr = Rect::from_min_size(Pos2::new(r.left() + cx as f32 * (tw + gap), r.top() + cy as f32 * (cell + 6.0)), Vec2::new(tw, th_));
        let key = (pic.f as usize, hh, pw);
        let tex = st.pics.entry(key).or_insert_with(|| {
            let mut px = Vec::with_capacity(pw * ph);
            for y in 0..ph {
                for x in 0..pw {
                    let c = (pic.f)((x as f32 + 0.5) / pw as f32, (y as f32 + 0.5) / ph as f32, ps);
                    let b = |v: f32| (v.clamp(0.0, 1.0) * 255.0).round() as u8;
                    px.push(Color32::from_rgb(b(c[0]), b(c[1]), b(c[2])));
                }
            }
            ui.ctx().load_texture(format!("help_pic_{:x}_{hh:x}", pic.f as usize), ColorImage::new([pw.max(1), ph.max(1)], px), TextureOptions::LINEAR)
        });
        let p = ui.painter();
        p.image(tex.id(), rr, Rect::from_min_max(Pos2::ZERO, Pos2::new(1.0, 1.0)), Color32::WHITE);
        p.rect_stroke(rr, 2.0, Stroke::new(1.0, RULE), StrokeKind::Outside);
        if let Some(m) = pic.mark {
            let (u, v) = m(ps);
            let c = Pos2::new(rr.left() + u.clamp(0.0, 1.0) * rr.width(), rr.top() + v.clamp(0.0, 1.0) * rr.height());
            p.circle_stroke(c, 6.0, Stroke::new(2.5, Color32::BLACK));
            p.circle_stroke(c, 6.0, Stroke::new(1.5, Color32::WHITE));
        }
        let g = p.layout(pic.name.to_string(), inter(11.0, false), th::TEXT_DIM, tw);
        p.galley(Pos2::new(rr.left(), rr.bottom() + 5.0), g, th::TEXT_DIM);
    }
    let _ = accent;
}

/// The settings' fingerprint: a figure is made again when one changes.
pub(super) fn fingerprint(ps: &ParamSet) -> u64 {
    let mut hh: u64 = 0xcbf2_9ce4_8422_2325;
    for q in &ps.0 {
        hh = (hh ^ q.value.to_bits() as u64).wrapping_mul(0x100_0000_01b3);
    }
    hh
}

/// The size the module's picture effects work at (the woven frame, 525 lines).
const FX_W: usize = 720;
const FX_H: usize = 480;

/// The picture `f` fills a 720 × 480 frame with at frame `t`, as three planes.
fn planes(f: fn(f32, f32, u32) -> [f32; 3], t: u32) -> [Vec<f32>; 3] {
    let mut c: [Vec<f32>; 3] = Default::default();
    for p in c.iter_mut() {
        p.reserve(FX_W * FX_H);
    }
    for y in 0..FX_H {
        for x in 0..FX_W {
            let v = f((x as f32 + 0.5) / FX_W as f32, (y as f32 + 0.5) / FX_H as f32, t);
            for k in 0..3 {
                c[k].push(v[k]);
            }
        }
    }
    c
}

/// (v0.8.163) A built-in test pattern as the generator draws it (720 × 480, 525 lines, still)
/// at (u, v): pictures fed to the modules' effects in the figures.
pub fn pattern_px(k: usize, u: f32, v: f32) -> [f32; 3] {
    static PAT: [std::sync::OnceLock<Vec<f32>>; 24] = [const { std::sync::OnceLock::new() }; 24];
    let Some(cell) = PAT.get(k) else { return [0.0; 3] };
    let img = cell.get_or_init(|| ntsc_core::pattern::test_image(k, FX_W, FX_H, true, 0.0).rgb);
    let (x, y) = (((u * FX_W as f32) as usize).min(FX_W - 1), ((v * FX_H as f32) as usize).min(FX_H - 1));
    let i = (y * FX_W + x) * 3;
    img.get(i..i + 3).map_or([0.0; 3], |p| [p[0], p[1], p[2]])
}

/// The Philips PM5544 test pattern (still): circle, gratings, grey steps, colour bars.
pub fn pm5544(u: f32, v: f32, _t: u32) -> [f32; 3] {
    pattern_px(3, u, v)
}

/// (v0.8.163) `Fx`: the picture fed in and what the module's effect makes of it, each made
/// once for the settings now (textures kept by the help's state, as `pics`).
pub fn fx(ui: &mut Ui, st: &mut HelpUi, f: &Fx, ps: &ParamSet, w: f32) {
    let gap = 14.0;
    let n = if f.with_in { 2 } else { 1 };
    let cols = (((w + gap) / (f.w + gap)).floor() as usize).clamp(1, n);
    let tw = f.w.min((w - (cols - 1) as f32 * gap) / cols as f32);
    let th_ = (tw * 0.75).round();
    let rows = n.div_ceil(cols);
    let named = f.with_in;
    let cell = th_ + if named { 26.0 } else { 0.0 };
    let (r, _) = ui.allocate_exact_size(Vec2::new(w, rows as f32 * (cell + 6.0) - 6.0), Sense::hover());
    let hh = fingerprint(ps);
    let ppp = ui.ctx().pixels_per_point();
    let (pw, ph) = (((tw * ppp).round() as usize).max(1), ((th_ * ppp).round() as usize).max(1));
    if st.pics.len() > 96 {
        st.pics.clear();
    }
    for i in 0..n {
        let out = i == n - 1;
        let (cx, cy) = (i % cols, i / cols);
        let rr = Rect::from_min_size(Pos2::new(r.left() + cx as f32 * (tw + gap), r.top() + cy as f32 * (cell + 6.0)), Vec2::new(tw, th_));
        // (the effect's picture: by the effect and the settings; the picture fed in: by its
        // function alone)
        let key = if out { (f.kind.as_ptr() as usize ^ f.more as usize, hh, pw) } else { (f.src as usize, 0x5EED, pw) };
        let last = f.frames.max(1) - 1;
        let tex = st.pics.entry(key).or_insert_with(|| {
            let mut img = Img::new(FX_W, FX_H);
            img.c = planes(f.src, if out { 0 } else { last });
            if out {
                let p: Vec<f32> = ps.0.iter().map(|q| q.value).collect();
                let mut m = modules::make(f.kind, &Standard::new(System::NtscM));
                if let Some(e) = m.as_mut().and_then(|m| m.as_any().downcast_mut::<PicFx>()).map(|pf| pf.effect_mut()) {
                    for fr in 0..=last {
                        if fr > 0 {
                            img.c = planes(f.src, fr);
                        }
                        e.run(&mut img, &p, &FxCtx::plain(fr as u64, false));
                    }
                }
                if f.more && img.more.iter().all(|m| m.len() == FX_W * FX_H) {
                    img.c = std::mem::take(&mut img.more);
                }
            }
            let mut rgb = Vec::with_capacity(FX_W * FX_H * 3);
            for j in 0..FX_W * FX_H {
                for k in 0..3 {
                    rgb.push(img.c[k].get(j).copied().unwrap_or(0.0));
                }
            }
            ui.ctx().load_texture(format!("help_fx_{:x}_{hh:x}_{i}", key.0), shrink(&rgb, FX_W, FX_H, pw, ph), TextureOptions::LINEAR)
        });
        let p = ui.painter();
        p.image(tex.id(), rr, Rect::from_min_max(Pos2::ZERO, Pos2::new(1.0, 1.0)), Color32::WHITE);
        p.rect_stroke(rr, 2.0, Stroke::new(1.0, RULE), StrokeKind::Outside);
        if named {
            let g = p.layout(if out { "Out".to_string() } else { "In".to_string() }, inter(11.0, false), th::TEXT_DIM, tw);
            p.galley(Pos2::new(rr.left(), rr.bottom() + 5.0), g, th::TEXT_DIM);
        }
    }
}

/// `Run`: the module run on the raster for `f.frames` frames with the settings `ps`; the picture
/// of its first three outputs, interleaved R′G′B′ (r.width × r.height), and that size.
fn run_module(f: &Run, ps: &ParamSet) -> Option<(Vec<f32>, usize, usize)> {
    let std = Standard::new(System::NtscM);
    let r = Raster::new(&std);
    let mut m = modules::make(f.kind, &std)?;
    for q in &ps.0 {
        m.params_mut().set(q.key, q.value);
    }
    let (n, spl) = (r.frame_len, r.spl);
    let (nin, nout) = (m.desc().ins.len(), m.desc().outs.len());
    let mut outs = vec![vec![0.0f32; n]; nout];
    let mut planes = vec![vec![0.0f32; n]; nin];
    let np = m.params().0.len();
    for fr in 0..f.frames.max(1) {
        // the inputs fed: 1–3 from `src`, 4–6 from `src2`
        let mut fed = vec![false; nin];
        for (k, src) in [f.src, f.src2].into_iter().enumerate() {
            let Some(src) = src else { continue };
            let ch: Vec<usize> = (3 * k..(3 * k + 3).min(nin)).collect();
            for &c in &ch {
                fed[c] = true;
            }
            for line in 0..r.lines {
                let (row, v) = (r.row_of_line[line], r.y_of_line[line]);
                for x in 0..spl {
                    let px = if row >= 0 && (r.act0..r.act1).contains(&x) { src(r.x_of(x), v, fr) } else { [0.0; 3] };
                    for &c in &ch {
                        planes[c][line * spl + x] = px[c - 3 * k];
                    }
                }
            }
        }
        let ins: Vec<Option<&[f32]>> = planes.iter().zip(&fed).map(|(p, &on)| on.then_some(&p[..])).collect();
        let pm = vec![PMod { sig: None, depth: 0.0 }; np];
        let used = vec![true; nout];
        let mut audio = (Vec::new(), Vec::new());
        let mut io = Io { std: &std, r: &r, abs: fr as u64 * n as u64, frame: fr as u64, n, ins: &ins, outs: outs.iter_mut().map(|o| &mut o[..]).collect(), band_in: &[], band_out: Vec::new(), pm: &pm, audio: &mut audio, audio2: None, used: &used, native: None, t0: 0.0, hold: 1 };
        m.process(&mut io);
    }
    let (w, h) = (r.width, r.height);
    let mut rgb = vec![0.0f32; w * h * 3];
    for row in 0..h {
        let line = r.line_of_row[row];
        for col in 0..w {
            let k = (r.act0 + ((col as f32 + 0.5) / w as f32 * (r.act1 - r.act0) as f32) as usize).min(spl - 1);
            for c in 0..3.min(nout) {
                rgb[(row * w + col) * 3 + c] = outs[c][line * spl + k];
            }
        }
    }
    Some((rgb, w, h))
}

/// (v0.8.163) `Run`: the picture fed in and what the module makes of it, each made once for
/// the settings now (textures kept by the help's state, as `pics`).
pub fn run(ui: &mut Ui, st: &mut HelpUi, f: &Run, ps: &ParamSet, w: f32) {
    let gap = 14.0;
    let with_in = f.with_in && f.src.is_some();
    let n = if with_in { 2 } else { 1 };
    let cols = (((w + gap) / (f.w + gap)).floor() as usize).clamp(1, n);
    let tw = f.w.min((w - (cols - 1) as f32 * gap) / cols as f32);
    let th_ = (tw * 0.75).round();
    let rows = n.div_ceil(cols);
    let cell = th_ + if with_in { 26.0 } else { 0.0 };
    let (r, _) = ui.allocate_exact_size(Vec2::new(w, rows as f32 * (cell + 6.0) - 6.0), Sense::hover());
    let hh = fingerprint(ps);
    let ppp = ui.ctx().pixels_per_point();
    let (pw, ph) = (((tw * ppp).round() as usize).max(1), ((th_ * ppp).round() as usize).max(1));
    if st.pics.len() > 96 {
        st.pics.clear();
    }
    let last = f.frames.max(1) - 1;
    for i in 0..n {
        let out = i == n - 1;
        let (cx, cy) = (i % cols, i / cols);
        let rr = Rect::from_min_size(Pos2::new(r.left() + cx as f32 * (tw + gap), r.top() + cy as f32 * (cell + 6.0)), Vec2::new(tw, th_));
        let key = if out { (f.kind.as_ptr() as usize ^ 0x7a11, hh, pw) } else { (f.src.map_or(0, |s| s as usize), 0x5EED ^ last as u64, pw) };
        let tex = st.pics.entry(key).or_insert_with(|| {
            let img = if out {
                run_module(f, ps).map(|(rgb, w, h)| shrink(&rgb, w, h, pw, ph))
            } else {
                f.src.map(|src| {
                    let mut rgb = Vec::with_capacity(FX_W * FX_H * 3);
                    for y in 0..FX_H {
                        for x in 0..FX_W {
                            rgb.extend(src((x as f32 + 0.5) / FX_W as f32, (y as f32 + 0.5) / FX_H as f32, last));
                        }
                    }
                    shrink(&rgb, FX_W, FX_H, pw, ph)
                })
            };
            let img = img.unwrap_or_else(|| ColorImage::new([pw, ph], vec![Color32::BLACK; pw * ph]));
            ui.ctx().load_texture(format!("help_run_{:x}_{hh:x}_{i}", key.0), img, TextureOptions::LINEAR)
        });
        let p = ui.painter();
        p.image(tex.id(), rr, Rect::from_min_max(Pos2::ZERO, Pos2::new(1.0, 1.0)), Color32::WHITE);
        p.rect_stroke(rr, 2.0, Stroke::new(1.0, RULE), StrokeKind::Outside);
        if with_in {
            let g = p.layout(if out { "Out".to_string() } else { "In".to_string() }, inter(11.0, false), th::TEXT_DIM, tw);
            p.galley(Pos2::new(rr.left(), rr.bottom() + 5.0), g, th::TEXT_DIM);
        }
    }
}

pub fn plot(ui: &mut Ui, pl: &Plot, ps: &ParamSet, w: f32, accent: Color32) {
    if pl.apart {
        apart(ui, pl, ps, w, accent);
        return;
    }
    let key_h = if pl.curves.len() > 1 { 20.0 } else { 0.0 };
    let name_h = if pl.y_name.is_empty() { 0.0 } else { 16.0 };
    let (r, _) = ui.allocate_exact_size(Vec2::new(w, name_h + key_h + pl.h + 34.0), Sense::hover());
    let p = ui.painter();
    // the curves' key, then the y axis' name, above the graph
    let mut x = r.left() + 48.0;
    if key_h > 0.0 {
        for (i, c) in pl.curves.iter().enumerate() {
            let col = curve_col(c.name).unwrap_or(PAL[i % PAL.len()]);
            let yk = r.top() + 8.0;
            p.line_segment([Pos2::new(x, yk), Pos2::new(x + 16.0, yk)], Stroke::new(2.2, col));
            let tr = p.text(Pos2::new(x + 22.0, yk), Align2::LEFT_CENTER, c.name, inter(11.0, false), th::TEXT);
            x = tr.right() + 18.0;
        }
    }
    if name_h > 0.0 {
        p.text(Pos2::new(r.left() + 48.0, r.top() + key_h + 7.0), Align2::LEFT_CENTER, pl.y_name, inter(10.5, false), th::TEXT_DIM);
    }
    let g = Rect::from_min_max(Pos2::new(r.left() + 48.0, r.top() + key_h + name_h + 6.0), Pos2::new(r.right() - 10.0, r.top() + key_h + name_h + 6.0 + pl.h));
    p.rect_filled(g, 4.0, Color32::from_rgb(8, 8, 10));
    let fx = |v: f32| -> f32 {
        let t = if pl.log_x { (v.max(1e-9).ln() - pl.x.0.max(1e-9).ln()) / (pl.x.1.ln() - pl.x.0.max(1e-9).ln()) } else { (v - pl.x.0) / (pl.x.1 - pl.x.0) };
        g.left() + t * g.width()
    };
    let fy = |v: f32| -> f32 { g.bottom() - (v - pl.y.0) / (pl.y.1 - pl.y.0) * g.height() };
    let grid = Stroke::new(1.0, RULE);
    for (v, s) in pl.x_marks {
        let xx = fx(*v);
        p.line_segment([Pos2::new(xx, g.top()), Pos2::new(xx, g.bottom())], grid);
        p.text(Pos2::new(xx, g.bottom() + 4.0), Align2::CENTER_TOP, *s, inter(10.0, false), th::TEXT_DIM);
    }
    for (v, s) in pl.y_marks {
        let yy = fy(*v);
        p.line_segment([Pos2::new(g.left(), yy), Pos2::new(g.right(), yy)], if *v == 0.0 { Stroke::new(1.0, th::TEXT_DIM.gamma_multiply(0.5)) } else { grid });
        p.text(Pos2::new(g.left() - 6.0, yy), Align2::RIGHT_CENTER, *s, inter(10.0, false), th::TEXT_DIM);
    }
    if !pl.x_name.is_empty() {
        p.text(Pos2::new(g.right(), g.bottom() + 18.0), Align2::RIGHT_TOP, pl.x_name, inter(10.5, false), th::TEXT_DIM);
    }
    let pc = p.with_clip_rect(g.expand(1.0));
    for (i, c) in pl.curves.iter().enumerate() {
        let col = if pl.curves.len() == 1 { accent } else { curve_col(c.name).unwrap_or(PAL[i % PAL.len()]) };
        trace(&pc, g, c, ps, pl, &fx, &fy, Stroke::new(2.0, col));
    }
}

/// Each curve in a small graph of its own (shapes side by side), its name under it.
fn apart(ui: &mut Ui, pl: &Plot, ps: &ParamSet, w: f32, accent: Color32) {
    let n = pl.curves.len().max(1);
    let gap = 14.0;
    let cols = if pl.stack { 1 } else { (((w + gap) / (120.0 + gap)).floor() as usize).clamp(1, n) };
    let rows = n.div_ceil(cols);
    let cw = (w - (cols - 1) as f32 * gap) / cols as f32;
    let cell = pl.h + 26.0;
    let extra = if pl.stack && !pl.x_marks.is_empty() { 18.0 } else { 0.0 };
    let (r, _) = ui.allocate_exact_size(Vec2::new(w, rows as f32 * (cell + 8.0) - 8.0 + extra), Sense::hover());
    let r = Rect::from_min_size(r.min, Vec2::new(r.width(), r.height() - extra));
    let p = ui.painter();
    for (i, c) in pl.curves.iter().enumerate() {
        let (cx, cy) = (i % cols, i / cols);
        let g = Rect::from_min_size(Pos2::new(r.left() + cx as f32 * (cw + gap), r.top() + cy as f32 * (cell + 8.0)), Vec2::new(cw, pl.h));
        p.rect_filled(g, 4.0, Color32::from_rgb(8, 8, 10));
        let fx = |v: f32| -> f32 { g.left() + 6.0 + (v - pl.x.0) / (pl.x.1 - pl.x.0) * (g.width() - 12.0) };
        let fy = |v: f32| -> f32 { g.bottom() - 6.0 - (v - pl.y.0) / (pl.y.1 - pl.y.0) * (g.height() - 12.0) };
        for (v, _) in pl.y_marks {
            let yy = fy(*v);
            p.line_segment([Pos2::new(g.left(), yy), Pos2::new(g.right(), yy)], Stroke::new(1.0, if *v == 0.0 { th::TEXT_DIM.gamma_multiply(0.45) } else { RULE }));
        }
        // (stacked: the time marks across every graph, their words under the last)
        if pl.stack {
            for (v, s) in pl.x_marks {
                let xx = fx(*v);
                p.line_segment([Pos2::new(xx, g.top()), Pos2::new(xx, g.bottom())], Stroke::new(1.0, RULE));
                if i + 1 == n && !s.is_empty() {
                    p.text(Pos2::new(xx, g.bottom() + 22.0), Align2::CENTER_TOP, *s, inter(10.0, false), th::TEXT_DIM);
                }
            }
        }
        let pc = p.with_clip_rect(g);
        trace(&pc, g, c, ps, pl, &fx, &fy, Stroke::new(2.0, accent));
        p.rect_stroke(g, 4.0, Stroke::new(1.0, RULE), StrokeKind::Inside);
        p.text(Pos2::new(g.left(), g.bottom() + 6.0), Align2::LEFT_TOP, c.name, inter(11.0, true), th::TEXT);
    }
    if pl.stack && !pl.x_name.is_empty() {
        p.text(Pos2::new(r.right(), r.bottom() - 4.0), Align2::RIGHT_TOP, pl.x_name, inter(10.0, false), th::TEXT_DIM);
    }
}

/// A curve drawn across `g` (a point every half point of width; a NaN breaks the line).
#[allow(clippy::too_many_arguments)]
fn trace(p: &eframe::egui::Painter, g: Rect, c: &Curve, ps: &ParamSet, pl: &Plot, fx: &dyn Fn(f32) -> f32, fy: &dyn Fn(f32) -> f32, s: Stroke) {
    let n = (g.width() * 2.0) as usize;
    let mut pts: Vec<Pos2> = Vec::new();
    let flush = |pts: &mut Vec<Pos2>| {
        if pts.len() > 1 {
            p.add(Shape::line(std::mem::take(pts), s));
        }
        pts.clear();
    };
    for k in 0..=n {
        let t = k as f32 / n as f32;
        let v = if pl.log_x { (pl.x.0.max(1e-9).ln() + t * (pl.x.1.ln() - pl.x.0.max(1e-9).ln())).exp() } else { pl.x.0 + t * (pl.x.1 - pl.x.0) };
        let y = (c.f)(v, ps);
        if y.is_finite() {
            pts.push(Pos2::new(fx(v), fy(y)));
        } else {
            flush(&mut pts);
        }
    }
    flush(&mut pts);
}
