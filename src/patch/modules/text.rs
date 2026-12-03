//! Text modules (Text category):
//!
//! * **Text** — renders a text (any installed font, bold / italic, fill,
//!   outline, drop shadow, background box) over the R, G, B input; a 4th
//!   output carries the text's matte (key).
//! * **ASCII art** — turns the R, G, B picture into a grid of characters:
//!   by brightness or by best-matching glyph shape, with character sets
//!   built from toggles (letters, digits, symbols…) or typed in, colour
//!   modes, edge characters, dithering.
//!
//! The text / font name live in the node's data (JSON:
//! `{"text": …, "font": …, "custom": …}`), set in the inspector. Glyphs are
//! drawn in square pixels and placed on the 720-pixel picture with its pixel
//! aspect, so letters keep their shape on a 4:3 screen.

use super::digital::{picfx_with, Effect, FxCtx, Img};
use crate::fonts;
use crate::patch::{port, Category, Module, Port};
use crate::stage::Param;
use rayon::prelude::*;

const IN3: [Port; 3] = [port("r", "R"), port("g", "G"), port("b", "B")];
const OUT4: [Port; 4] = [port("r", "R"), port("g", "G"), port("b", "B"), port("key", "Key (matte)")];

/// Node data of the text modules.
#[derive(Clone, Debug, Default, serde::Serialize, serde::Deserialize, PartialEq)]
pub struct TextData {
    #[serde(default)]
    pub text: String,
    #[serde(default)]
    pub font: String,
    /// ASCII: characters typed in for the "Custom" set.
    #[serde(default)]
    pub custom: String,
}

impl TextData {
    /// Node data -> settings (an empty node gets the default text).
    pub fn parse(s: &str) -> Self {
        if s.trim().is_empty() || s == "\u{0}" {
            return TextData { text: "NTSC SYNTH".into(), ..Default::default() };
        }
        serde_json::from_str(s).unwrap_or_default()
    }
    pub fn to_json(&self) -> String {
        serde_json::to_string(self).unwrap_or_default()
    }
}

/// Picture pixels per square pixel horizontally (720 px span a 4:3 width).
fn par(img: &Img) -> f32 {
    img.w as f32 / (img.h as f32 * 4.0 / 3.0)
}

/// A coverage map (0..1), `w` × `h`.
#[derive(Clone, Default)]
struct Cov {
    w: usize,
    h: usize,
    a: Vec<f32>,
}

impl Cov {
    fn new(w: usize, h: usize) -> Self {
        Cov { w, h, a: vec![0.0; w * h] }
    }
    #[inline]
    fn at(&self, x: isize, y: isize) -> f32 {
        if x < 0 || y < 0 || x >= self.w as isize || y >= self.h as isize {
            0.0
        } else {
            self.a[y as usize * self.w + x as usize]
        }
    }
    /// Bilinear sample (outside = 0).
    #[inline]
    fn sample(&self, x: f32, y: f32) -> f32 {
        let (x0, y0) = (x.floor(), y.floor());
        let (fx, fy) = (x - x0, y - y0);
        let (x0, y0) = (x0 as isize, y0 as isize);
        let a = self.at(x0, y0) + fx * (self.at(x0 + 1, y0) - self.at(x0, y0));
        let b = self.at(x0, y0 + 1) + fx * (self.at(x0 + 1, y0 + 1) - self.at(x0, y0 + 1));
        a + fy * (b - a)
    }
}

/// Squared Euclidean distance transform (Felzenszwalb–Huttenlocher) of the
/// pixels with coverage > ½: per pixel, squared distance to the nearest one.
fn edt(c: &Cov) -> Vec<f32> {
    const INF: f32 = 1e12;
    let (w, h) = (c.w, c.h);
    let mut d: Vec<f32> = c.a.iter().map(|&v| if v > 0.5 { 0.0 } else { INF }).collect();
    fn pass(f: &[f32], out: &mut [f32]) {
        let n = f.len();
        let mut v = vec![0usize; n];
        let mut z = vec![0f32; n + 1];
        let mut k = 0usize;
        z[0] = -f32::INFINITY;
        z[1] = f32::INFINITY;
        for q in 1..n {
            loop {
                let p = v[k];
                let s = ((f[q] + (q * q) as f32) - (f[p] + (p * p) as f32)) / (2.0 * q as f32 - 2.0 * p as f32);
                if s <= z[k] && k > 0 {
                    k -= 1;
                    continue;
                }
                if s <= z[k] {
                    // k == 0: replace
                    v[0] = q;
                    z[1] = f32::INFINITY;
                    break;
                }
                k += 1;
                v[k] = q;
                z[k] = s;
                z[k + 1] = f32::INFINITY;
                break;
            }
        }
        k = 0;
        for q in 0..n {
            while z[k + 1] < q as f32 {
                k += 1;
            }
            let p = v[k];
            out[q] = (q as f32 - p as f32).powi(2) + f[p];
        }
    }
    // columns, then rows
    let mut col = vec![0f32; h];
    let mut tmp = vec![0f32; h];
    for x in 0..w {
        for y in 0..h {
            col[y] = d[y * w + x];
        }
        pass(&col, &mut tmp);
        for y in 0..h {
            d[y * w + x] = tmp[y];
        }
    }
    d.par_chunks_mut(w).for_each(|row| {
        let f = row.to_vec();
        pass(&f, row);
    });
    d
}

/// Coverage grown by `r` pixels (anti-aliased by distance).
fn dilate(c: &Cov, r: f32) -> Cov {
    if r <= 0.0 {
        return c.clone();
    }
    let d = edt(c);
    let mut o = Cov::new(c.w, c.h);
    o.a.par_iter_mut().zip(d.par_iter()).zip(c.a.par_iter()).for_each(|((o, &d2), &a)| {
        *o = (r + 0.5 - d2.sqrt()).clamp(0.0, 1.0).max(a);
    });
    o
}

/// Box blur (twice) of a coverage map, radius r.
fn blur(c: &Cov, r: usize) -> Cov {
    if r == 0 {
        return c.clone();
    }
    let (w, h) = (c.w, c.h);
    let mut a = c.a.clone();
    let mut b = vec![0f32; w * h];
    for _ in 0..2 {
        // rows
        b.par_chunks_mut(w).zip(a.par_chunks(w)).for_each(|(o, s)| {
            for x in 0..w {
                let (l, rr) = (x.saturating_sub(r), (x + r).min(w - 1));
                o[x] = s[l..=rr].iter().sum::<f32>() / (2 * r + 1) as f32;
            }
        });
        // columns
        for x in 0..w {
            for y in 0..h {
                let (t, bb) = (y.saturating_sub(r), (y + r).min(h - 1));
                a[y * w + x] = (t..=bb).map(|yy| b[yy * w + x]).sum::<f32>() / (2 * r + 1) as f32;
            }
        }
    }
    Cov { w, h, a }
}

// ---------------------------------------------------------------------------
// Text
// ---------------------------------------------------------------------------

/// The rendered layers of a text (square pixels), cached until a setting
/// that changes the shape changes.
#[derive(Default)]
struct Layers {
    key: String,
    fill: Cov,
    outline: Cov,
    shadow: Cov,
    /// Text block (+ padding) in canvas pixels: x0, y0, x1, y1.
    bbox: [f32; 4],
    /// Canvas position of the anchor point.
    anchor: (f32, f32),
}

pub struct Text {
    data: TextData,
    layers: Layers,
}

/// Text parameter indices.
mod tp {
    pub const X: usize = 0;
    pub const Y: usize = 1;
    pub const SIZE: usize = 2;
    pub const TRACK: usize = 3;
    pub const LINE: usize = 4;
    pub const HALIGN: usize = 5;
    pub const VALIGN: usize = 6;
    pub const BOLD: usize = 7;
    pub const ITALIC: usize = 8;
    pub const FILL: usize = 9;
    pub const FILL_R: usize = 10;
    pub const OPACITY: usize = 13;
    pub const OUTLINE: usize = 14;
    pub const OUT_W: usize = 15;
    pub const OUT_R: usize = 16;
    pub const SHADOW: usize = 19;
    pub const SH_X: usize = 20;
    pub const SH_Y: usize = 21;
    pub const SH_BLUR: usize = 22;
    pub const SH_OP: usize = 23;
    pub const BOX: usize = 24;
    pub const BOX_R: usize = 25;
    pub const BOX_OP: usize = 28;
    pub const BOX_PAD: usize = 29;
}

impl Text {
    /// Lay out and rasterise the text into coverage layers.
    fn render(&mut self, p: &[f32]) {
        let size = p[tp::SIZE].clamp(4.0, 600.0);
        let (bold, italic) = (p[tp::BOLD] >= 0.5, p[tp::ITALIC] >= 0.5);
        let out_w = if p[tp::OUTLINE] >= 0.5 { p[tp::OUT_W].max(0.0) } else { 0.0 };
        let (shadow, sh_x, sh_y, sh_blur) = (p[tp::SHADOW] >= 0.5, p[tp::SH_X], p[tp::SH_Y], p[tp::SH_BLUR].max(0.0));
        let (line_k, track) = (p[tp::LINE].clamp(0.3, 4.0), p[tp::TRACK]);
        let (halign, valign) = (p[tp::HALIGN].round() as usize, p[tp::VALIGN].round() as usize);
        let pad = p[tp::BOX_PAD].max(0.0);
        let key = format!("{:?}|{size}|{bold}|{italic}|{out_w}|{shadow}|{sh_x}|{sh_y}|{sh_blur}|{line_k}|{track}|{halign}|{valign}|{pad}", self.data);
        if key == self.layers.key {
            return;
        }
        let face = fonts::face(if self.data.font.is_empty() { fonts::BUILTIN_SANS } else { &self.data.font }, bold, italic);
        let font = &face.font;
        let lm = font.horizontal_line_metrics(size);
        let (asc, desc, gap) = lm.map(|m| (m.ascent, m.descent, m.line_gap)).unwrap_or((size * 0.8, -size * 0.2, 0.0));
        let lh = (asc - desc + gap) * line_k;
        let fake_bold = if bold && !face.real_bold { (size / 28.0).max(0.6) } else { 0.0 };
        let shear = if italic && !face.real_italic { 0.21 } else { 0.0 };
        // layout: glyph origins per line
        let text = if self.data.text.is_empty() { " ".to_string() } else { self.data.text.clone() };
        let lines: Vec<&str> = text.split('\n').collect();
        let mut placed: Vec<(char, f32, f32)> = Vec::new(); // char, x, baseline y
        let mut widths = Vec::new();
        for (li, line) in lines.iter().enumerate() {
            let mut x = 0.0f32;
            let mut prev: Option<char> = None;
            let base = asc + li as f32 * lh;
            let mut row = Vec::new();
            for ch in line.chars() {
                if let Some(pc) = prev {
                    x += font.horizontal_kern(pc, ch, size).unwrap_or(0.0);
                }
                row.push((ch, x, base));
                x += font.metrics(ch, size).advance_width + track * size;
                prev = Some(ch);
            }
            let wl = (x - track * size).max(0.0);
            widths.push(wl);
            placed.extend(row);
        }
        let tw = widths.iter().cloned().fold(0.0f32, f32::max);
        let th = lines.len() as f32 * lh;
        // per-line horizontal alignment
        let mut idx = 0;
        for (li, line) in lines.iter().enumerate() {
            let dx = match halign {
                0 => 0.0,
                1 => 0.5 * (tw - widths[li]),
                _ => tw - widths[li],
            };
            for _ in line.chars() {
                placed[idx].1 += dx;
                idx += 1;
            }
        }
        let margin = (out_w + fake_bold + pad + sh_x.abs().max(sh_y.abs()) + 3.0 * sh_blur + shear * size + 4.0).ceil();
        let (cw, chh) = ((tw + 2.0 * margin).ceil() as usize + 1, (th + 2.0 * margin).ceil() as usize + 1);
        let mut fill = Cov::new(cw, chh);
        for &(ch, gx, base) in &placed {
            let (m, bmp) = font.rasterize(ch, size);
            for gy in 0..m.height {
                let y = base + margin - m.ymin as f32 - m.height as f32 + gy as f32;
                let sh = shear * (base + margin - y);
                for gxi in 0..m.width {
                    let v = bmp[gy * m.width + gxi] as f32 / 255.0;
                    if v <= 0.0 {
                        continue;
                    }
                    let x = gx + margin + m.xmin as f32 + gxi as f32 + sh;
                    let (xi, fx) = (x.floor() as isize, x - x.floor());
                    let yi = y.round() as isize;
                    if yi < 0 || yi >= chh as isize {
                        continue;
                    }
                    for (xx, wgt) in [(xi, 1.0 - fx), (xi + 1, fx)] {
                        if xx >= 0 && (xx as usize) < cw {
                            let a = &mut fill.a[yi as usize * cw + xx as usize];
                            *a = (*a + v * wgt).min(1.0);
                        }
                    }
                }
            }
        }
        if fake_bold > 0.0 {
            fill = dilate(&fill, fake_bold);
        }
        let outline = if out_w > 0.0 { dilate(&fill, out_w) } else { Cov::new(cw, chh) };
        let shadow_l = if shadow {
            let mut base = Cov::new(cw, chh);
            for (i, v) in base.a.iter_mut().enumerate() {
                *v = fill.a[i].max(outline.a[i]);
            }
            // offset
            let mut s = Cov::new(cw, chh);
            let (ox, oy) = (sh_x.round() as isize, sh_y.round() as isize);
            for y in 0..chh as isize {
                for x in 0..cw as isize {
                    s.a[y as usize * cw + x as usize] = base.at(x - ox, y - oy);
                }
            }
            blur(&s, sh_blur.round() as usize)
        } else {
            Cov::new(cw, chh)
        };
        // anchor in canvas coordinates
        let ax = margin + [0.0, 0.5, 1.0][halign.min(2)] * tw;
        let ay = margin + [0.0, 0.5, 1.0][valign.min(2)] * th;
        self.layers = Layers {
            key,
            fill,
            outline,
            shadow: shadow_l,
            bbox: [margin - pad, margin - pad, margin + tw + pad, margin + th + pad],
            anchor: (ax, ay),
        };
    }
}

impl Effect for Text {
    fn set_data(&mut self, s: &str) {
        self.data = TextData::parse(s);
    }
    fn run(&mut self, img: &mut Img, p: &[f32], _cx: &FxCtx) {
        self.render(p);
        let l = &self.layers;
        let (w, h) = (img.w, img.h);
        let k = par(img);
        // picture position of the anchor (square pixels across a 4:3 width)
        let (px, py) = (p[tp::X] * (w as f32 / k), p[tp::Y] * h as f32);
        let (ox, oy) = (px - l.anchor.0, py - l.anchor.1);
        let op = p[tp::OPACITY].clamp(0.0, 1.0);
        let fill_on = p[tp::FILL] >= 0.5;
        let out_on = p[tp::OUTLINE] >= 0.5;
        let sh_on = p[tp::SHADOW] >= 0.5;
        let box_on = p[tp::BOX] >= 0.5;
        let fc = [p[tp::FILL_R], p[tp::FILL_R + 1], p[tp::FILL_R + 2]];
        let oc = [p[tp::OUT_R], p[tp::OUT_R + 1], p[tp::OUT_R + 2]];
        let bc = [p[tp::BOX_R], p[tp::BOX_R + 1], p[tp::BOX_R + 2]];
        let (sh_op, box_op) = (p[tp::SH_OP].clamp(0.0, 1.0), p[tp::BOX_OP].clamp(0.0, 1.0));
        let b = l.bbox;
        // (v0.8.158) where no layer's samples can be non-zero (a sample at canvas (sx, sy)
        // reads the cells floor(sx) and floor(sx) + 1, floor(sy) and floor(sy) + 1; outside
        // the layers every one is 0) and the box does not reach, every `over` gets 0 and the
        // fill cut-out a 0: the pixel stays and its key is 0 — written directly there. Per
        // column (the same `cx` expression as the loop): may a layer / the box be reached.
        let (lw, lh) = [&l.fill, &l.outline, &l.shadow].iter().fold((0usize, 0usize), |(a, b), c| (a.max(c.w), b.max(c.h)));
        let near = |s: f32, n: usize| -> bool {
            let i = (s - 0.5).floor() as isize;
            i >= -1 && i < n as isize
        };
        let cols: Vec<(bool, bool)> = (0..w)
            .map(|x| {
                let cx = (x as f32 + 0.5) / k - ox;
                (near(cx, lw), cx >= b[0] && cx < b[2])
            })
            .collect();
        let (p0, rest) = img.c.split_at_mut(1);
        let (p1, p2) = rest.split_at_mut(1);
        p0[0].par_chunks_mut(w)
            .zip(p1[0].par_chunks_mut(w))
            .zip(p2[0].par_chunks_mut(w))
            .zip(img.aux.par_chunks_mut(w))
            .enumerate()
            .for_each(|(y, (((r0, r1), r2), key))| {
                let cy = y as f32 + 0.5 - oy;
                let (row_layers, row_box) = (near(cy, lh), box_on && cy >= b[1] && cy < b[3]);
                if !row_layers && !row_box {
                    key.iter_mut().for_each(|v| *v = 0.0);
                    return;
                }
                for x in 0..w {
                    let (col_layers, col_box) = cols[x];
                    if !(row_layers && col_layers) && !(row_box && col_box) {
                        key[x] = 0.0;
                        continue;
                    }
                    let cx = (x as f32 + 0.5) / k - ox;
                    let mut col = [r0[x], r1[x], r2[x]];
                    let mut alpha = 0.0f32;
                    let mut over = |c: [f32; 3], a: f32, col: &mut [f32; 3]| {
                        if a > 0.0 {
                            for i in 0..3 {
                                col[i] += a * (c[i] - col[i]);
                            }
                            alpha = alpha + a * (1.0 - alpha);
                        }
                    };
                    if box_on && cx >= b[0] && cx < b[2] && cy >= b[1] && cy < b[3] {
                        over(bc, box_op * op, &mut col);
                    }
                    if sh_on {
                        over([0.0; 3], l.shadow.sample(cx - 0.5, cy - 0.5) * sh_op * op, &mut col);
                    }
                    if out_on {
                        over(oc, l.outline.sample(cx - 0.5, cy - 0.5) * op, &mut col);
                    }
                    if fill_on {
                        over(fc, l.fill.sample(cx - 0.5, cy - 0.5) * op, &mut col);
                    } else if out_on {
                        // border only: cut the letters out of the outline
                        let f = l.fill.sample(cx - 0.5, cy - 0.5);
                        if f > 0.0 {
                            for i in 0..3 {
                                let orig = [r0[x], r1[x], r2[x]][i];
                                col[i] += f * (orig - col[i]);
                            }
                            alpha *= 1.0 - f;
                        }
                    }
                    r0[x] = col[0];
                    r1[x] = col[1];
                    r2[x] = col[2];
                    key[x] = alpha;
                }
            });
    }
}

pub fn text() -> Box<dyn Module> {
    let c = |k: &'static str, l: &'static str, v: f32| Param::float(k, l, 0.0, 1.0, v, "");
    picfx_with(
        "text",
        Category::Text,
        "Text over the picture (the R, G, B input; black when unpatched). Type the text and pick the font (any installed font) in the inspector. Position = anchor point (0…1), alignment decides which point of the text block sits there. Fill, outline (border; fill off = outline only), drop shadow, background box. The 4th output is the text's matte for keyers.",
        &IN3,
        &OUT4,
        vec![
            c("x", "X", 0.5),
            c("y", "Y", 0.5),
            Param::log("size", "Size", 6.0, 400.0, 48.0, "px"),
            Param::float("track", "Letter spacing", -0.3, 2.0, 0.0, "em"),
            Param::float("line", "Line spacing", 0.5, 3.0, 1.15, "×"),
            Param::choice("halign", "Horizontal", &["Left", "Centre", "Right"], 1),
            Param::choice("valign", "Vertical", &["Top", "Middle", "Bottom"], 1),
            Param::toggle("bold", "Bold", false),
            Param::toggle("italic", "Italic", false),
            Param::toggle("fill", "Fill", true),
            c("fill_r", "Fill R", 1.0),
            c("fill_g", "Fill G", 1.0),
            c("fill_b", "Fill B", 1.0),
            c("opacity", "Opacity", 1.0),
            Param::toggle("outline", "Outline", false),
            Param::float("out_w", "Outline width", 0.5, 24.0, 2.0, "px"),
            c("out_r", "Outline R", 0.0),
            c("out_g", "Outline G", 0.0),
            c("out_b", "Outline B", 0.0),
            Param::toggle("shadow", "Shadow", false),
            Param::float("sh_x", "Shadow X", -40.0, 40.0, 3.0, "px"),
            Param::float("sh_y", "Shadow Y", -40.0, 40.0, 3.0, "px"),
            Param::float("sh_blur", "Shadow blur", 0.0, 24.0, 2.0, "px"),
            c("sh_op", "Shadow opacity", 0.7),
            Param::toggle("box", "Background box", false),
            c("box_r", "Box R", 0.0),
            c("box_g", "Box G", 0.0),
            c("box_b", "Box B", 0.0),
            c("box_op", "Box opacity", 0.6),
            Param::float("box_pad", "Box padding", 0.0, 60.0, 8.0, "px"),
        ],
        Box::new(Text { data: TextData { text: "NTSC SYNTH".into(), font: String::new(), custom: String::new() }, layers: Layers::default() }),
    )
}

// ---------------------------------------------------------------------------
// ASCII art
// ---------------------------------------------------------------------------

pub const ASCII_SETS: &[&str] = &[
    "From the toggles",
    "Classic ramp  .:-=+*#%@",
    "Detailed ramp (70 characters)",
    "Blocks  ░▒▓█",
    "Binary 0 1",
    "Custom (inspector text)",
];

/// One glyph of the current set: its cell bitmap (coverage) and features.
struct Glyph {
    ch: char,
    bmp: Vec<f32>,
    /// Mean ink (0..1).
    ink: f32,
    /// 3 × 3 mean coverage, for shape matching.
    feat: [f32; 9],
}

#[derive(Default)]
struct Atlas {
    key: String,
    cw: usize,
    ch: usize,
    glyphs: Vec<Glyph>,
    /// Glyph indices sorted by ink (light -> dense).
    ramp: Vec<usize>,
    /// Edge glyphs: - / | \ (indices; None when not in the font).
    edges: [Option<usize>; 4],
}

pub struct Ascii {
    data: TextData,
    atlas: Atlas,
}

mod ap {
    pub const SET: usize = 0;
    pub const UPPER: usize = 1;
    pub const LOWER: usize = 2;
    pub const DIGITS: usize = 3;
    pub const SYMBOLS: usize = 4;
    pub const SPACE: usize = 5;
    pub const SIZE: usize = 6;
    pub const ASPECT: usize = 7;
    pub const MATCH: usize = 8;
    pub const COLOUR: usize = 9;
    pub const FG_R: usize = 10;
    pub const BG: usize = 13;
    pub const BG_R: usize = 14;
    pub const DIM: usize = 17;
    pub const INVERT: usize = 18;
    pub const CONTRAST: usize = 19;
    pub const BRIGHT: usize = 20;
    pub const GAMMA: usize = 21;
    pub const DITHER: usize = 22;
    pub const EDGES: usize = 23;
    pub const EDGE_THR: usize = 24;
    pub const SWAP: usize = 25;
}

impl Ascii {
    /// The characters of the chosen set.
    fn charset(&self, p: &[f32]) -> Vec<char> {
        let mut v: Vec<char> = match p[ap::SET].round() as usize {
            1 => " .:-=+*#%@".chars().collect(),
            2 => " .'`^\",:;Il!i><~+_-?][}{1)(|\\/tfjrxnuvczXYUJCLQ0OZmwqpdbkhao*#MW&8%B@$".chars().collect(),
            3 => " ░▒▓█".chars().collect(),
            4 => " 01".chars().collect(),
            5 => {
                let c: Vec<char> = self.data.custom.chars().filter(|c| !c.is_control()).collect();
                if c.is_empty() {
                    " .:-=+*#%@".chars().collect()
                } else {
                    c
                }
            }
            _ => {
                let mut c = Vec::new();
                if p[ap::SPACE] >= 0.5 {
                    c.push(' ');
                }
                if p[ap::UPPER] >= 0.5 {
                    c.extend('A'..='Z');
                }
                if p[ap::LOWER] >= 0.5 {
                    c.extend('a'..='z');
                }
                if p[ap::DIGITS] >= 0.5 {
                    c.extend('0'..='9');
                }
                if p[ap::SYMBOLS] >= 0.5 {
                    c.extend("!\"#$%&'()*+,-./:;<=>?@[\\]^_`{|}~".chars());
                }
                if c.is_empty() {
                    c.push('#');
                }
                c
            }
        };
        v.sort_unstable();
        v.dedup();
        v
    }

    /// Rasterise the set into cells and measure each glyph.
    fn build(&mut self, p: &[f32]) {
        let chs = self.charset(p);
        let size = p[ap::SIZE].clamp(3.0, 96.0);
        let aspect = p[ap::ASPECT].clamp(0.2, 2.0);
        let font_name = if self.data.font.is_empty() { fonts::BUILTIN_MONO.to_string() } else { self.data.font.clone() };
        let key = format!("{chs:?}|{size}|{aspect}|{font_name}");
        if key == self.atlas.key {
            return;
        }
        let ch = size.round().max(3.0) as usize;
        let cw = (size * aspect).round().max(2.0) as usize;
        let face = fonts::face(&font_name, false, false);
        let font = &face.font;
        // glyph size so that the font's line fits the cell height
        let lm = font.horizontal_line_metrics(1.0);
        let (asc, desc) = lm.map(|m| (m.ascent, m.descent)).unwrap_or((0.8, -0.2));
        let px = ch as f32 / (asc - desc).max(0.5);
        let base = asc * px;
        let mut glyphs = Vec::new();
        for &c in &chs {
            let (m, bm) = font.rasterize(c, px);
            let mut bmp = vec![0f32; cw * ch];
            // centred horizontally on its advance, on the common baseline
            let x0 = (cw as f32 - m.advance_width) * 0.5 + m.xmin as f32;
            let y0 = base - m.ymin as f32 - m.height as f32;
            for gy in 0..m.height {
                for gx in 0..m.width {
                    let x = (x0 + gx as f32).round() as isize;
                    let y = (y0 + gy as f32).round() as isize;
                    if x >= 0 && y >= 0 && (x as usize) < cw && (y as usize) < ch {
                        let a = &mut bmp[y as usize * cw + x as usize];
                        *a = a.max(bm[gy * m.width + gx] as f32 / 255.0);
                    }
                }
            }
            let ink = bmp.iter().sum::<f32>() / (cw * ch) as f32;
            let mut feat = [0f32; 9];
            for y in 0..ch {
                for x in 0..cw {
                    feat[(y * 3 / ch) * 3 + x * 3 / cw] += bmp[y * cw + x];
                }
            }
            let cell = (cw * ch) as f32 / 9.0;
            feat.iter_mut().for_each(|f| *f /= cell);
            glyphs.push(Glyph { ch: c, bmp, ink, feat });
        }
        let mut ramp: Vec<usize> = (0..glyphs.len()).collect();
        ramp.sort_by(|&a, &b| glyphs[a].ink.total_cmp(&glyphs[b].ink));
        // edge characters (rendered on their own, whatever the set)
        let mut edges = [None; 4];
        for (k, c) in ['-', '/', '|', '\\'].into_iter().enumerate() {
            if let Some(i) = glyphs.iter().position(|g| g.ch == c) {
                edges[k] = Some(i);
            } else {
                let (m, bm) = font.rasterize(c, px);
                if m.width > 0 {
                    let mut bmp = vec![0f32; cw * ch];
                    let x0 = (cw as f32 - m.advance_width) * 0.5 + m.xmin as f32;
                    let y0 = base - m.ymin as f32 - m.height as f32;
                    for gy in 0..m.height {
                        for gx in 0..m.width {
                            let (x, y) = ((x0 + gx as f32).round() as isize, (y0 + gy as f32).round() as isize);
                            if x >= 0 && y >= 0 && (x as usize) < cw && (y as usize) < ch {
                                bmp[y as usize * cw + x as usize] = bm[gy * m.width + gx] as f32 / 255.0;
                            }
                        }
                    }
                    glyphs.push(Glyph { ch: c, bmp, ink: 0.0, feat: [0.0; 9] });
                    edges[k] = Some(glyphs.len() - 1);
                }
            }
        }
        self.atlas = Atlas { key, cw, ch, glyphs, ramp, edges };
    }
}

impl Effect for Ascii {
    fn set_data(&mut self, s: &str) {
        self.data = TextData::parse(s);
    }
    fn run(&mut self, img: &mut Img, p: &[f32], _cx: &FxCtx) {
        self.build(p);
        let a = &self.atlas;
        if a.ramp.is_empty() {
            return;
        }
        let (w, h) = (img.w, img.h);
        let k = par(img);
        // cell size in picture pixels
        let (cwp, chp) = (a.cw as f32 * k, a.ch as f32);
        let (ncx, ncy) = ((w as f32 / cwp).ceil() as usize, (h as f32 / chp).ceil() as usize);
        // per cell: mean colour, and 3 × 3 luminance features
        // ((v0.8.159) the picture borrowed, not copied: the cells are all made before the
        // drawing below writes it — the same values)
        let src = &*img;
        let (contrast, bright, gamma, invert) = (p[ap::CONTRAST], p[ap::BRIGHT], p[ap::GAMMA].max(0.05), p[ap::INVERT] >= 0.5);
        let tone = |l: f32| -> f32 {
            let v = (((l - 0.5) * contrast + 0.5 + bright).clamp(0.0, 1.0)).powf(1.0 / gamma);
            if invert {
                1.0 - v
            } else {
                v
            }
        };
        struct Cell {
            col: [f32; 3],
            lum: f32,
            feat: [f32; 9],
        }
        let cells: Vec<Cell> = (0..ncx * ncy)
            .into_par_iter()
            .map(|ci| {
                let (cx, cy) = (ci % ncx, ci / ncx);
                let (x0, y0) = ((cx as f32 * cwp) as usize, (cy as f32 * chp) as usize);
                let (x1, y1) = ((((cx + 1) as f32 * cwp) as usize).min(w), (((cy + 1) as f32 * chp) as usize).min(h));
                let mut col = [0f32; 3];
                let mut feat = [0f32; 9];
                let mut fc = [0f32; 9];
                let n = ((x1 - x0) * (y1 - y0)).max(1) as f32;
                for y in y0..y1 {
                    for x in x0..x1 {
                        let i = y * w + x;
                        let c = [src.c[0][i], src.c[1][i], src.c[2][i]];
                        for k in 0..3 {
                            col[k] += c[k];
                        }
                        let fi = ((y - y0) * 3 / (y1 - y0).max(1)) * 3 + (x - x0) * 3 / (x1 - x0).max(1);
                        feat[fi] += tone(0.299 * c[0] + 0.587 * c[1] + 0.114 * c[2]);
                        fc[fi] += 1.0;
                    }
                }
                col.iter_mut().for_each(|c| *c /= n);
                for i in 0..9 {
                    feat[i] /= fc[i].max(1.0);
                }
                let lum = tone(0.299 * col[0] + 0.587 * col[1] + 0.114 * col[2]);
                Cell { col, lum, feat }
            })
            .collect();
        // character per cell
        let nr = a.ramp.len();
        let (imin, imax) = (a.glyphs[a.ramp[0]].ink, a.glyphs[a.ramp[nr - 1]].ink.max(1e-6));
        let mut lum: Vec<f32> = cells.iter().map(|c| c.lum).collect();
        let dither = p[ap::DITHER] >= 0.5;
        let shape = p[ap::MATCH].round() as usize == 1;
        let pick_ramp = |l: f32| -> (usize, f32) {
            // glyph whose ink (normalised over the set) is closest to l
            let target = imin + l.clamp(0.0, 1.0) * (imax - imin);
            let mut best = 0;
            for (j, &g) in a.ramp.iter().enumerate() {
                if (a.glyphs[g].ink - target).abs() < (a.glyphs[a.ramp[best]].ink - target).abs() {
                    best = j;
                }
            }
            let g = a.ramp[best];
            (g, (a.glyphs[g].ink - imin) / (imax - imin).max(1e-6))
        };
        let fmax = a.ramp.iter().flat_map(|&g| a.glyphs[g].feat).fold(1e-6f32, f32::max);
        let mut chosen = vec![0usize; cells.len()];
        if dither && !shape {
            // Floyd–Steinberg over the cell grid
            for cy in 0..ncy {
                for cx in 0..ncx {
                    let i = cy * ncx + cx;
                    let (g, q) = pick_ramp(lum[i]);
                    chosen[i] = g;
                    let e = lum[i] - q;
                    let mut add = |dx: isize, dy: usize, f: f32| {
                        let (x, y) = (cx as isize + dx, cy + dy);
                        if x >= 0 && (x as usize) < ncx && y < ncy {
                            lum[y * ncx + x as usize] += e * f;
                        }
                    };
                    add(1, 0, 7.0 / 16.0);
                    add(-1, 1, 3.0 / 16.0);
                    add(0, 1, 5.0 / 16.0);
                    add(1, 1, 1.0 / 16.0);
                }
            }
        } else {
            chosen.par_iter_mut().enumerate().for_each(|(i, g)| {
                *g = if shape {
                    // best glyph shape (3 × 3 coverage vs cell brightness)
                    let f = &cells[i].feat;
                    let mut best = (f32::MAX, a.ramp[0]);
                    for &gi in &a.ramp {
                        let gf = &a.glyphs[gi].feat;
                        // glyph coverage scaled so the inkiest region of the
                        // set = full brightness
                        let e: f32 = (0..9).map(|k| (gf[k] / fmax - f[k]).powi(2)).sum();
                        if e < best.0 {
                            best = (e, gi);
                        }
                    }
                    best.1
                } else {
                    pick_ramp(lum[i]).0
                };
            });
        }
        // edge characters where the brightness changes strongly
        if p[ap::EDGES] >= 0.5 {
            let thr = p[ap::EDGE_THR].clamp(0.01, 1.0);
            let lu = |x: isize, y: isize| cells[(y.clamp(0, ncy as isize - 1) as usize) * ncx + x.clamp(0, ncx as isize - 1) as usize].lum;
            for cy in 0..ncy as isize {
                for cx in 0..ncx as isize {
                    let gx = (lu(cx + 1, cy - 1) + 2.0 * lu(cx + 1, cy) + lu(cx + 1, cy + 1)) - (lu(cx - 1, cy - 1) + 2.0 * lu(cx - 1, cy) + lu(cx - 1, cy + 1));
                    let gy = (lu(cx - 1, cy + 1) + 2.0 * lu(cx, cy + 1) + lu(cx + 1, cy + 1)) - (lu(cx - 1, cy - 1) + 2.0 * lu(cx, cy - 1) + lu(cx + 1, cy - 1));
                    if (gx * gx + gy * gy).sqrt() * 0.25 > thr {
                        // the edge runs across the gradient
                        let ang = gy.atan2(gx) + std::f32::consts::FRAC_PI_2;
                        let o = (((ang / std::f32::consts::PI * 4.0).round() as isize).rem_euclid(4)) as usize;
                        // 0: -, 1: /, 2: |, 3: \  (screen y points down)
                        let slot = [0usize, 3, 2, 1][o];
                        if let Some(g) = a.edges[slot] {
                            chosen[cy as usize * ncx + cx as usize] = g;
                        }
                    }
                }
            }
        }
        // draw
        let cmode = p[ap::COLOUR].round() as usize;
        let fg = [p[ap::FG_R], p[ap::FG_R + 1], p[ap::FG_R + 2]];
        let bgm = p[ap::BG].round() as usize;
        let bgc = [p[ap::BG_R], p[ap::BG_R + 1], p[ap::BG_R + 2]];
        let dim = p[ap::DIM].clamp(0.0, 1.0);
        let swap = p[ap::SWAP] >= 0.5;
        let (p0, rest) = img.c.split_at_mut(1);
        let (p1, p2) = rest.split_at_mut(1);
        p0[0].par_chunks_mut(w)
            .zip(p1[0].par_chunks_mut(w))
            .zip(p2[0].par_chunks_mut(w))
            .zip(img.aux.par_chunks_mut(w))
            .enumerate()
            .for_each(|(y, (((r0, r1), r2), key))| {
                let cy = ((y as f32 / chp) as usize).min(ncy - 1);
                let gy = ((y as f32 - cy as f32 * chp) as usize).min(a.ch - 1);
                for x in 0..w {
                    let cx = ((x as f32 / cwp) as usize).min(ncx - 1);
                    let gx = (((x as f32 - cx as f32 * cwp) / k) as usize).min(a.cw - 1);
                    let ci = cy * ncx + cx;
                    let cell = &cells[ci];
                    let cov = a.glyphs[chosen[ci]].bmp[gy * a.cw + gx];
                    let i = [r0[x], r1[x], r2[x]];
                    let fgc = match cmode {
                        // the cell's average colour fills the letter
                        0 => cell.col,
                        1 => {
                            let m = cell.col[0].max(cell.col[1]).max(cell.col[2]).max(1e-4);
                            [cell.col[0] / m, cell.col[1] / m, cell.col[2] / m]
                        }
                        // the picture itself shows through the letter
                        2 => i,
                        4 => [0.2, 1.0, 0.35],
                        5 => [1.0, 0.7, 0.15],
                        _ => fg,
                    };
                    let bg = match bgm {
                        1 => bgc,
                        2 => [i[0] * dim, i[1] * dim, i[2] * dim],
                        3 => i,
                        4 => [cell.col[0] * dim, cell.col[1] * dim, cell.col[2] * dim],
                        _ => [0.0; 3],
                    };
                    // inverse: the letters take the background, around them the text colour
                    let (fgc, bg, cov) = if swap { (bg, fgc, cov) } else { (fgc, bg, cov) };
                    r0[x] = bg[0] + cov * (fgc[0] - bg[0]);
                    r1[x] = bg[1] + cov * (fgc[1] - bg[1]);
                    r2[x] = bg[2] + cov * (fgc[2] - bg[2]);
                    key[x] = if swap { 1.0 - cov } else { cov };
                }
            });
    }
}

pub fn ascii() -> Box<dyn Module> {
    let c = |k: &'static str, l: &'static str, v: f32| Param::float(k, l, 0.0, 1.0, v, "");
    picfx_with(
        "ascii",
        Category::Text,
        "ASCII art: the picture becomes a grid of characters. Character set: built from the toggles (capitals, small letters, digits, symbols, space) or a preset ramp, blocks, binary or your own characters (inspector); glyphs are ordered by how much ink they really have in the chosen font. Brightness picks by density, Shape picks the glyph whose shape matches the cell. Letter colour: the picture's average colour under each letter (default), the same at full brightness, the picture itself showing through the letters, one colour, phosphor green / amber; background black, a colour, the dimmed picture, the picture or the dimmed cell colour; Inverse swaps letters and background (e.g. black letters cut out of the picture). Edge characters (- / | \\) follow strong outlines.",
        &IN3,
        &OUT4,
        vec![
            Param::choice("set", "Characters", ASCII_SETS, 0),
            Param::toggle("upper", "Capitals A–Z", true),
            Param::toggle("lower", "Small letters a–z", false),
            Param::toggle("digits", "Digits 0–9", true),
            Param::toggle("symbols", "Symbols / punctuation", true),
            Param::toggle("space", "Space (empty cell)", true),
            Param::float("size", "Character height", 4.0, 64.0, 10.0, "px"),
            Param::float("aspect", "Character width", 0.3, 1.5, 0.6, "× height"),
            Param::choice("match", "Choose by", &["Brightness", "Shape"], 0),
            Param::choice(
                "colour",
                "Letter colour",
                &["Picture: cell average", "Picture: cell average, full brightness", "Picture through the letters", "Colour knobs", "Green phosphor", "Amber"],
                0,
            ),
            c("fg_r", "Text R", 1.0),
            c("fg_g", "Text G", 1.0),
            c("fg_b", "Text B", 1.0),
            Param::choice("bg", "Background", &["Black", "Background colour knobs", "Dimmed picture", "Picture", "Cell average (dimmed)"], 0),
            c("bg_r", "Background R", 0.0),
            c("bg_g", "Background G", 0.0),
            c("bg_b", "Background B", 0.0),
            c("dim", "Dimmed picture level", 0.25),
            Param::toggle("invert", "Invert (dark = dense)", false),
            Param::float("contrast", "Contrast", 0.2, 4.0, 1.0, ""),
            Param::float("bright", "Brightness", -1.0, 1.0, 0.0, ""),
            Param::log("gamma", "Gamma", 0.3, 3.0, 1.0, ""),
            Param::toggle("dither", "Dither (brightness)", false),
            Param::toggle("edges", "Edge characters", false),
            Param::float("edge_thr", "Edge threshold", 0.01, 1.0, 0.2, ""),
            Param::toggle("swap", "Inverse (swap letters / background)", false),
        ],
        Box::new(Ascii { data: TextData::default(), atlas: Atlas::default() }),
    )
}
