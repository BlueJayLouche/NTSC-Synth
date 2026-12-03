//! (v0.8.144) The patch bay's look. Owner (showing a mock-up): "This is partly the look I want for
//! the patchbay, can you make this happen please. (Do not use dots or the dot matrix thematic
//! here. But do use those metro cables, just don't make them dotted/dashed) Same for the knobs,
//! not dots. No dots over the window title colors either."
//!
//! A black canvas; near-black modules with a solid title bar in their category's colour (dark
//! title text, monospaced); ports and captions in monospaced capitals, bright when patched and
//! dim when not; jacks as rings — a patched one a white bead in its ring; knobs as a grey arc
//! track with the value's arc in the category's colour and a white pointer across it; settings
//! as outlined rounded fields; cables as metro lines: solid, 45° corners, each with a dark casing
//! so that crossings read as separate lines. Geometry (sizes, positions) is the patch bay's own:
//! only the drawing changed (saved patches lay out as before).

use eframe::egui::{self, Color32, FontFamily, FontId, Painter, Pos2, Rect, Shape, Stroke, Vec2};
use std::collections::HashMap;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Arc, OnceLock};
use ntsc_core::patch::Category;

/// The canvas (no grid drawn: v0.8.145).
pub const CANVAS: Color32 = Color32::from_rgb(7, 7, 8);
/// A module's body and outline.
pub const BODY: Color32 = Color32::from_rgb(18, 19, 21);
pub const EDGE: Color32 = Color32::from_rgb(42, 44, 48);
/// Text on a title bar; text on the body (patched / not patched or secondary).
pub const HEAD_TEXT: Color32 = Color32::from_rgb(14, 14, 16);
pub const TEXT: Color32 = Color32::from_rgb(232, 232, 234);
pub const TEXT_DIM: Color32 = Color32::from_rgb(118, 120, 126);
/// Knob captions (small: a little brighter than the dim labels).
pub const CAPTION: Color32 = Color32::from_rgb(130, 133, 140);
/// An unpatched modulation jack's ring.
pub const MOD_RING: Color32 = Color32::from_rgb(66, 68, 74);
/// A knob's track; a field's fill and outline.
pub const TRACK: Color32 = Color32::from_rgb(50, 52, 57);
pub const FIELD: Color32 = Color32::from_rgb(25, 26, 29);
pub const FIELD_EDGE: Color32 = Color32::from_rgb(54, 56, 61);
/// Modulation: depth arcs, a patched modulation jack.
pub const MOD: Color32 = Color32::from_rgb(255, 96, 176);
/// Corner radius of a module (canvas units).
pub const RADIUS: u8 = 8;

/// Title bar colour by category: the categories' hues, vivid (dark title text reads on all).
pub fn cat(c: Category) -> Color32 {
    let rgb = |r, g, b| Color32::from_rgb(r, g, b);
    match c {
        Category::Io => rgb(64, 132, 255),
        Category::Generator => rgb(38, 200, 182),
        Category::Color => rgb(255, 146, 48),
        Category::Mix => rgb(150, 112, 255),
        Category::Process => rgb(84, 204, 92),
        Category::Spatial => rgb(255, 84, 146),
        Category::Time => rgb(56, 196, 128),
        Category::Digital => rgb(222, 82, 222),
        Category::Text => rgb(246, 202, 64),
        Category::Device => rgb(232, 166, 62),
        Category::Picture => rgb(204, 204, 76),
        Category::Visual => rgb(48, 186, 214),
        Category::Motion => rgb(255, 108, 62),
        Category::New => rgb(168, 170, 176),
    }
}

/// Signal cables' colours (by source module and port): metro-line colours.
pub const CABLES: [Color32; 8] = [
    Color32::from_rgb(255, 196, 30),
    Color32::from_rgb(56, 128, 255),
    Color32::from_rgb(255, 82, 110),
    Color32::from_rgb(46, 204, 113),
    Color32::from_rgb(190, 86, 255),
    Color32::from_rgb(255, 138, 36),
    Color32::from_rgb(34, 200, 230),
    Color32::from_rgb(214, 214, 218),
];

// ---- fonts (v0.8.145) -------------------------------------------------------------------
// Owner: "see what other font options and aliasing we have because when zoomed in into the new
// UI the text legibility is much lower." The patch bay draws its text in one monospaced font,
// chosen in Patch settings → Font: egui's built-in Hack or one of four free fonts built into the
// program (assets/fonts, SIL Open Font Licence / Ubuntu Font Licence). Every font is drawn at
// the size that gives it Hack's x-height, so all of them look the same size; they differ in
// width and shape.

/// A font the patch bay can be drawn in. `xh`, `cap`, `adv`: its x-height, capital height and
/// advance per character in ems (read from its tables); `coords`: its variable axes' settings.
pub struct PatchFont {
    pub name: &'static str,
    /// The font file (None: egui's built-in Hack).
    pub data: Option<&'static [u8]>,
    pub xh: f32,
    pub cap: f32,
    pub adv: f32,
    pub coords: &'static [(&'static [u8; 4], f32)],
}

/// Hack's x-height (ems): the sizes in this file were chosen in Hack.
const HACK_XH: f32 = 0.547;

/// The fonts, in the order Patch settings lists them.
pub const FONTS: [PatchFont; 5] = [
    PatchFont { name: "Hack", data: None, xh: HACK_XH, cap: 0.729, adv: 0.6025, coords: &[] },
    PatchFont { name: "JetBrains Mono", data: Some(include_bytes!("../assets/fonts/JetBrainsMono-wght.ttf")), xh: 0.550, cap: 0.730, adv: 0.600, coords: &[(b"wght", 400.0)] },
    PatchFont { name: "IBM Plex Mono", data: Some(include_bytes!("../assets/fonts/IBMPlexMono-Regular.ttf")), xh: 0.516, cap: 0.698, adv: 0.600, coords: &[] },
    PatchFont { name: "Ubuntu Mono", data: Some(include_bytes!("../assets/fonts/UbuntuMono-Regular.ttf")), xh: 0.520, cap: 0.693, adv: 0.500, coords: &[] },
    PatchFont { name: "Inconsolata", data: Some(include_bytes!("../assets/fonts/Inconsolata-wdth-wght.ttf")), xh: 0.457, cap: 0.623, adv: 0.500, coords: &[(b"wght", 400.0), (b"wdth", 100.0)] },
];

/// The font a new session starts with (an index into `FONTS`).
pub const DEFAULT_FONT: usize = 3;

static FONT: AtomicUsize = AtomicUsize::new(DEFAULT_FONT);

/// The font in use.
pub fn font() -> &'static PatchFont {
    &FONTS[FONT.load(Ordering::Relaxed).min(FONTS.len() - 1)]
}

/// The egui family of the patch bay's text: the font in use, then egui's own as fallbacks for
/// characters it lacks.
fn family() -> FontFamily {
    static F: OnceLock<FontFamily> = OnceLock::new();
    F.get_or_init(|| FontFamily::Name(Arc::from("patch"))).clone()
}

/// Puts font `idx` (into `FONTS`) in the "patch" family — at startup, before anything is drawn
/// (a family egui does not know stops the program), and when the setting changes (from the
/// next frame on).
pub fn install_fonts(ctx: &egui::Context, idx: usize) {
    let idx = idx.min(FONTS.len() - 1);
    let mut defs = egui::FontDefinitions::default();
    for f in &FONTS {
        if let Some(d) = f.data {
            let tweak = egui::epaint::text::FontTweak { coords: egui::epaint::text::VariationCoords::new(f.coords.iter().copied()), ..Default::default() };
            defs.font_data.insert(f.name.to_string(), Arc::new(egui::FontData::from_static(d).tweak(tweak)));
        }
    }
    let mut fam = defs.families.get(&FontFamily::Monospace).cloned().unwrap_or_default();
    if FONTS[idx].data.is_some() {
        fam.insert(0, FONTS[idx].name.to_string());
    }
    // ((v0.8.146) the whole program in it: its panels in the patch bay's look, `ui_kit`)
    defs.families.insert(FontFamily::Proportional, fam.clone());
    defs.families.insert(FontFamily::Monospace, fam.clone());
    // ((v0.8.147) the module titles' Inter, the patch font after it for what it lacks)
    for (name, data, fam_of) in [("Inter SemiBold", TITLE_NAME_FONT, title_family(false)), ("Inter Regular", TITLE_DESC_FONT, title_family(true))] {
        defs.font_data.insert(name.to_string(), Arc::new(egui::FontData::from_static(data)));
        let mut l = vec![name.to_string()];
        l.extend(fam.iter().cloned());
        defs.families.insert(fam_of, l);
    }
    defs.families.insert(family(), fam);
    ctx.set_fonts(defs);
    FONT.store(idx, Ordering::Relaxed);
}

/// Glyph rendering (global: egui's text options): hinting snaps the outlines to the pixel grid
/// (sharper stems, less faithful shapes); sub-pixel positions place each glyph at a quarter
/// pixel (even spacing, softer glyphs). Set when either changes.
pub fn text_options(ctx: &egui::Context, hinting: bool, subpixel: bool) {
    ctx.all_styles_mut(|s| {
        s.visuals.text_options.font_hinting = hinting;
        s.visuals.text_options.subpixel_binning = subpixel;
    });
}

// ---- module titles (v0.8.147) ---------------------------------------------------------------
// Owner, shown twenty ways of writing a module's title: "Let's go with 14" — the module's name in
// Inter SemiBold, the words in its brackets after it (without them) in Inter Regular, quieter;
// "->" an arrow. Inter (assets/fonts, SIL Open Font Licence) whatever the patch font.

const TITLE_NAME_FONT: &[u8] = include_bytes!("../assets/fonts/Inter-SemiBold.otf");
const TITLE_DESC_FONT: &[u8] = include_bytes!("../assets/fonts/Inter-Regular.otf");
/// Inter's capital height (ems): a title sits on the middle of its capitals, as all the text.
const INTER_CAP: f32 = 0.7275;
/// A title's size (the name's and the description's: one size, so they share a baseline in
/// every zoom — in two sizes egui's pixel rounding put the description a pixel high).
const TITLE_SIZE: f32 = 12.5;

/// The egui family of a title's name (`desc` false: Inter SemiBold) or its description (Inter
/// Regular).
fn title_family(desc: bool) -> FontFamily {
    static N: OnceLock<FontFamily> = OnceLock::new();
    static D: OnceLock<FontFamily> = OnceLock::new();
    if desc {
        D.get_or_init(|| FontFamily::Name(Arc::from("title_desc"))).clone()
    } else {
        N.get_or_init(|| FontFamily::Name(Arc::from("title_name"))).clone()
    }
}

/// A module title's name and its description: the words in brackets at its end, without them
/// ("Encoder (RGB -> composite)": "Encoder", "RGB → composite"); "->" an arrow.
pub fn split_title(t: &str) -> (String, Option<String>) {
    let t = t.replace("->", "→");
    match t.find(" (") {
        Some(i) if t.ends_with(')') && i > 0 => (t[..i].to_string(), Some(t[i + 2..t.len() - 1].to_string())),
        _ => (t, None),
    }
}

/// A module's title from `x`, the middle of its capitals on `y`, in `room` points: the name in
/// `col`, then its description in `quiet` (each ends in "…" where the room ends; a description
/// with less than 24 points left is not drawn). One laid-out line: the two parts keep one
/// baseline when the canvas lays its text out again at the zoom (`sharpen_text`).
pub fn title(p: &Painter, x: f32, y: f32, room: f32, text: &str, col: Color32, quiet: Color32) {
    let (name, desc) = split_title(text);
    let fname = FontId::new(TITLE_SIZE, title_family(false));
    let fdesc = FontId::new(TITLE_SIZE, title_family(true));
    let name = fit(p, &name, fname.clone(), room);
    let w = p.layout_no_wrap(name.clone(), fname.clone(), col).size().x;
    let fmt = |font_id: FontId, color: Color32| egui::TextFormat { font_id, color, ..Default::default() };
    let mut job = egui::text::LayoutJob::default();
    job.append(&name, 0.0, fmt(fname, col));
    if let Some(d) = desc {
        let gap = 6.0;
        let rest = room - (w + gap);
        if rest > 24.0 {
            job.append(&fit(p, &d, fdesc.clone(), rest), gap, fmt(fdesc, quiet));
        }
    }
    let g = p.layout_job(job);
    let at = mid_pos_cap(&g, Pos2::new(x, y), egui::Align::Min, TITLE_SIZE, INTER_CAP);
    p.galley(at, g, col);
}

/// The size a nominal size is drawn at in the font in use (its x-height Hack's at that size).
pub fn scaled(size: f32) -> f32 {
    size * HACK_XH / font().xh
}

/// The patch bay's text: the font in use at nominal `size`.
pub fn mono(size: f32) -> FontId {
    FontId::new(scaled(size), family())
}

/// A face's text (the faces' own words): 0.9 of a nominal proportional size.
pub fn face(size: f32) -> FontId {
    mono((size * 0.9).max(7.0))
}

/// The width (canvas units) of `n` characters at nominal `size` in the font in use.
#[cfg(test)]
pub fn chars_width(n: usize, size: f32) -> f32 {
    n as f32 * font().adv * scaled(size)
}

/// The nominal size of every knob's value in the font in use — one size, whatever the value
/// (owner: "the number changes size on the UI in the codec module depending on the number, this
/// is bad"): ten characters in 54 units (a cell is 57 wide), 10 at most.
pub fn value_size() -> f32 {
    (54.0 / (10.0 * font().adv * HACK_XH / font().xh)).min(10.0)
}

/// Text placed by the middle of its capitals: `at.y` is where that middle goes; `at.x` its left,
/// centre or right by `h`. egui centres a row's whole height, line gap and descent included,
/// which leaves a monospaced font's letters off the middle of a field, a switch or a jack.
pub fn text_mid(p: &Painter, at: Pos2, h: egui::Align, text: impl ToString, font: FontId, col: Color32) -> Rect {
    let g = p.layout_no_wrap(text.to_string(), font.clone(), col);
    let pos = mid_pos(&g, at, h, font.size);
    let r = Rect::from_min_size(pos, g.size());
    p.galley(pos, g, col);
    r
}

/// Where a laid-out text goes for the middle of its capitals to sit on `at.y` (`text_mid`);
/// `size`: its font's size.
pub fn mid_pos(g: &egui::Galley, at: Pos2, h: egui::Align, size: f32) -> Pos2 {
    mid_pos_cap(g, at, h, size, font().cap)
}

/// `mid_pos` for a font whose capitals are `cap` ems tall (not the patch font: the titles'
/// Inter).
pub fn mid_pos_cap(g: &egui::Galley, at: Pos2, h: egui::Align, size: f32, cap: f32) -> Pos2 {
    let base = g.rows.first().and_then(|r| r.glyphs.first().map(|gl| r.pos.y + gl.pos.y)).unwrap_or(0.8 * g.size().y);
    let x = match h {
        egui::Align::Min => at.x,
        egui::Align::Center => at.x - 0.5 * g.size().x,
        egui::Align::Max => at.x - g.size().x,
    };
    Pos2::new(x, at.y - (base - 0.5 * size * cap))
}

/// (v0.8.145) A switch: a pill 22 × 12 whose round thumb slides from left (off, `t` = 0) to right
/// (on, 1), the pill taking `col` as it goes (owner: "I don't like the look of the toggles, very
/// amateurish. Does not look good. Not centered properly on the y axis"). `c`: its centre.
pub fn switch(p: &Painter, c: Pos2, t: f32, col: Color32) {
    let t = t.clamp(0.0, 1.0);
    let r = Rect::from_center_size(c, Vec2::new(22.0, 12.0));
    p.rect_filled(r, 6.0, mix(TRACK, col, t));
    let x = r.min.x + 6.0 + t * (r.width() - 12.0);
    // (white on a dark or vivid pill; on a light one — the yellow Text category, the grey of New —
    // the headers' dark text colour)
    let luma = 0.299 * col.r() as f32 + 0.587 * col.g() as f32 + 0.114 * col.b() as f32;
    let on = if luma > 150.0 { HEAD_TEXT } else { Color32::WHITE };
    p.circle_filled(Pos2::new(x, c.y), 4.5, mix(TEXT_DIM, on, t));
}

/// (v0.8.145) A close mark: a cross of two strokes `s` units across, centred on `c` (a "×" glyph
/// sat off the middle of its button).
pub fn cross(p: &Painter, c: Pos2, s: f32, col: Color32) {
    let h = 0.5 * s;
    let st = Stroke::new(1.6, col);
    p.line_segment([c + Vec2::new(-h, -h), c + Vec2::new(h, h)], st);
    p.line_segment([c + Vec2::new(-h, h), c + Vec2::new(h, -h)], st);
}

/// (v0.8.145) The canvas's text drawn at the resolution it shows at: egui lays text out at the
/// screen's pixel density and the canvas's zoom then stretches the glyphs' pictures — pixelated
/// zoomed in, grainy zoomed out (owner: "The font is also pixelated when zoomed in, too low of
/// a resolution"). Every text shape painted on `layer` from `from` on is laid out again at its
/// size × z — z in steps of an eighth of an octave, each step one more set of glyph pictures in
/// the font atlas, which egui empties when it fills — and scaled back by 1 / z: the canvas's
/// zoom then brings the glyphs to the size they were drawn at, pixel for pixel.
pub fn sharpen_text(ctx: &egui::Context, layer: egui::LayerId, from: egui::layers::ShapeIdx, z: f32) {
    let k = 2f32.powf((z.max(1e-3).log2() * 8.0).round() / 8.0).clamp(0.25, 16.0);
    if (k - 1.0).abs() < 1e-3 {
        return;
    }
    // (taken out of the layer first: laying text out locks the context, as the layer does)
    let mut texts: Vec<(usize, egui::epaint::ClippedShape)> = Vec::new();
    ctx.graphics_mut(|g| {
        let list = g.entry(layer);
        let end = list.next_idx().0;
        for i in from.0..end {
            list.mutate_shape(egui::layers::ShapeIdx(i), |cs| {
                if has_text(&cs.shape) {
                    let ph = egui::epaint::ClippedShape { clip_rect: cs.clip_rect, shape: Shape::Noop, transform_after_tessellation: cs.transform_after_tessellation };
                    texts.push((i, std::mem::replace(cs, ph)));
                }
            });
        }
    });
    let pass = ctx.cumulative_pass_nr();
    SHARP.with(|m| {
        let mut m = m.borrow_mut();
        for (_, cs) in &mut texts {
            sharpen_shape(ctx, &mut cs.shape, k, &mut m, pass);
        }
        // ((v0.8.159) what this pass and the one before did not use is let go)
        m.retain(|_, e| e.2 + 1 >= pass);
    });
    ctx.graphics_mut(|g| {
        let list = g.entry(layer);
        for (i, cs) in texts {
            list.mutate_shape(egui::layers::ShapeIdx(i), |slot| *slot = cs);
        }
    });
}

/// (v0.8.159) Text laid out again at `k` (`sharpen_shape`), kept from frame to frame: by the
/// address of the text's own galley (egui hands the same galley back while the text, its
/// font, the scale and the fonts are the same; a change of any of them, or a fresh font atlas,
/// makes a new one: it misses) and `k`'s bits — the galley (kept here: its address cannot be
/// taken by another meanwhile), the galley at `k` scaled back by 1 / k (what `TextShape::
/// transform` made of it every frame until v0.8.158; its scaling depends on nothing else) and
/// the pass it was last used in.
type SharpCache = HashMap<(usize, u32), (Arc<egui::Galley>, Arc<egui::Galley>, u64)>;
thread_local! {
    static SHARP: std::cell::RefCell<SharpCache> = std::cell::RefCell::new(HashMap::new());
}

fn has_text(s: &Shape) -> bool {
    match s {
        Shape::Text(_) => true,
        Shape::Vec(v) => v.iter().any(has_text),
        _ => false,
    }
}

fn sharpen_shape(ctx: &egui::Context, s: &mut Shape, k: f32, cache: &mut SharpCache, pass: u64) {
    match s {
        Shape::Vec(v) => {
            for s in v {
                sharpen_shape(ctx, s, k, cache, pass);
            }
        }
        Shape::Text(t) => {
            let key = (Arc::as_ptr(&t.galley) as usize, k.to_bits());
            if let Some(e) = cache.get_mut(&key) {
                // ((v0.8.159) laid out before: its galley, and the place `transform` gives
                // (its position mapped; the underline kept as below))
                e.2 = pass;
                let pos = t.pos;
                t.galley = e.1.clone();
                t.pos = egui::emath::TSTransform::new(pos.to_vec2() * (1.0 - 1.0 / k), 1.0 / k) * pos;
                return;
            }
            let orig = t.galley.clone();
            let mut job = (*t.galley.job).clone();
            for sec in &mut job.sections {
                sec.leading_space *= k;
                let f = &mut sec.format;
                f.font_id.size *= k;
                f.extra_letter_spacing *= k;
                f.expand_bg *= k;
                if let Some(h) = f.line_height.as_mut() {
                    *h *= k;
                }
                f.underline.width *= k;
                f.strikethrough.width *= k;
            }
            if job.wrap.max_width.is_finite() {
                job.wrap.max_width *= k;
            }
            job.first_row_min_height *= k;
            let galley = ctx.fonts_mut(|f| f.layout_job(job));
            let (pos, underline) = (t.pos, t.underline);
            t.galley = galley;
            // (scaled about its own corner: it stays where it was put)
            t.transform(egui::emath::TSTransform::new(pos.to_vec2() * (1.0 - 1.0 / k), 1.0 / k));
            t.underline = underline;
            cache.insert(key, (orig, t.galley.clone(), pass));
        }
        _ => {}
    }
}

/// A metro line's corners: each corner of an orthogonal polyline cut at 45° — a chamfer as long
/// as the runs allow, up to `c` — its two ends eased over `e` (no sharp joints at thick widths).
pub fn metro_corners(corners: &[Pos2], c: f32, e: f32) -> Vec<Pos2> {
    if corners.len() < 3 {
        return corners.to_vec();
    }
    // a quadratic from a to b about the joint q
    let ease = |out: &mut Vec<Pos2>, a: Pos2, q: Pos2, b: Pos2| {
        for k in 0..=4 {
            let t = k as f32 / 4.0;
            let u = 1.0 - t;
            out.push(Pos2::new(u * u * a.x + 2.0 * u * t * q.x + t * t * b.x, u * u * a.y + 2.0 * u * t * q.y + t * t * b.y));
        }
    };
    let mut out = vec![corners[0]];
    for i in 1..corners.len() - 1 {
        let (p, q, n) = (corners[i - 1], corners[i], corners[i + 1]);
        let (l1, l2) = ((q - p).length(), (n - q).length());
        if l1 < 0.5 || l2 < 0.5 {
            out.push(q);
            continue;
        }
        let (d1, d2) = ((p - q) / l1, (n - q) / l2);
        // the chamfer's length along each run, room left for the easing at both its ends
        let len = c.min(0.5 * l1 - e).min(0.5 * l2 - e);
        if len < 1.0 {
            // too short for a chamfer: an eased corner
            let r = (0.5 * l1).min(0.5 * l2).min(c);
            ease(&mut out, q + d1 * r, q, q + d2 * r);
            continue;
        }
        let (c1, c2) = (q + d1 * len, q + d2 * len);
        let dc = (c2 - c1) / (c2 - c1).length();
        let k = 0.7 * e;
        ease(&mut out, q + d1 * (len + e), c1, c1 + dc * k);
        ease(&mut out, c2 - dc * k, c2, q + d2 * (len + e));
    }
    out.push(*corners.last().unwrap());
    out
}

/// Metro bundles. Owner: "they should bunch up together like I showed you in the picture. They
/// have the right look but not the right behavior". The middle runs of orthogonal polylines
/// (corner lists: every run horizontal or vertical) that lie on one line and overlap — cables
/// routed through the same gap, or between the same columns of modules — are laid side by side
/// `pitch` apart, as metro lines sharing a corridor; each polyline's first and last runs (the
/// stubs at its jacks) stay where they are. A bundle's lanes are ordered so that its lines do
/// not cross where they join it: in a vertical run entered from the left, the line that comes
/// in highest takes the leftmost lane when the bundle climbs (it turns first) and the lowest one
/// when it falls; entered from the right, the mirror; horizontal runs likewise with the axes
/// swapped. Each corner moves with the runs it joins (the vertical run's x, the horizontal
/// run's y), so the lines stay orthogonal and turn together. Runs within two lanes of each
/// other count as one line (a router's corridors through one gap differ by a few units: a
/// bundle laid round one of them covered the other's line); a bundle is laid round its runs'
/// mean. A stub at a jack keeps at least 4 units (or its own length, when shorter) in its
/// direction: a bundle never folds a cable back over its jack.
pub fn bundle(paths: &mut [Vec<Pos2>], pitch: f32) {
    // (path, run, vertical, line coordinate, span low, span high, lane key)
    struct Run {
        path: usize,
        k: usize,
        vert: bool,
        at: f32,
        lo: f32,
        hi: f32,
        key: f32,
    }
    let mut runs: Vec<Run> = Vec::new();
    for (pi, c) in paths.iter().enumerate() {
        let n = c.len();
        if n < 4 {
            continue;
        }
        for k in 1..n - 2 {
            let (a, b, prev) = (c[k], c[k + 1], c[k - 1]);
            if (a.x - b.x).abs() < 0.01 && (a.y - b.y).abs() > 0.5 {
                let up = b.y < a.y;
                let from_left = prev.x < a.x;
                let key = a.y * if up { 1.0 } else { -1.0 } * if from_left { 1.0 } else { -1.0 };
                runs.push(Run { path: pi, k, vert: true, at: a.x, lo: a.y.min(b.y), hi: a.y.max(b.y), key });
            } else if (a.y - b.y).abs() < 0.01 && (a.x - b.x).abs() > 0.5 {
                let right = b.x > a.x;
                let from_above = prev.y < a.y;
                let key = a.x * if right { 1.0 } else { -1.0 } * if from_above { -1.0 } else { 1.0 };
                runs.push(Run { path: pi, k, vert: false, at: a.y, lo: a.x.min(b.x), hi: a.x.max(b.x), key });
            }
        }
    }
    // bundles: runs on (nearly) one line whose spans overlap (chains of them)
    runs.sort_by(|p, q| (p.vert, p.at).partial_cmp(&(q.vert, q.at)).unwrap_or(std::cmp::Ordering::Equal).then(p.lo.total_cmp(&q.lo)));
    let mut off: std::collections::HashMap<(usize, usize), f32> = std::collections::HashMap::new();
    let mut i = 0;
    while i < runs.len() {
        // the runs on this line (each within two lanes of the one before)
        let mut j = i + 1;
        while j < runs.len() && runs[j].vert == runs[i].vert && (runs[j].at - runs[j - 1].at).abs() < 2.0 * pitch {
            j += 1;
        }
        let mut line: Vec<&Run> = runs[i..j].iter().collect();
        line.sort_by(|p, q| p.lo.total_cmp(&q.lo));
        let mut s = 0;
        while s < line.len() {
            let mut e = s + 1;
            let mut hi = line[s].hi;
            while e < line.len() && line[e].lo < hi - 0.5 {
                hi = hi.max(line[e].hi);
                e += 1;
            }
            let mut group: Vec<&Run> = line[s..e].to_vec();
            if group.len() > 1 {
                group.sort_by(|p, q| p.key.total_cmp(&q.key).then(p.path.cmp(&q.path)));
                let m = group.len() as f32;
                let mid = group.iter().map(|r| r.at).sum::<f32>() / m;
                for (lane, r) in group.iter().enumerate() {
                    off.insert((r.path, r.k), mid + (lane as f32 - 0.5 * (m - 1.0)) * pitch - r.at);
                }
            }
            s = e;
        }
        i = j;
    }
    if off.is_empty() {
        return;
    }
    // the stubs at the jacks keep their direction (and 4 units, or their own length)
    for (pi, c) in paths.iter().enumerate() {
        let n = c.len();
        if n < 4 {
            continue;
        }
        // (the first middle run moves the stub's far end, the last one the near end of the
        // last stub: + o lengthens the first, shortens the last)
        for (k, s, sign) in [(1, c[1] - c[0], 1.0f32), (n - 3, c[n - 1] - c[n - 2], -1.0)] {
            if let Some(o) = off.get_mut(&(pi, k)) {
                let vert = (c[k].x - c[k + 1].x).abs() < 0.01;
                let l = if vert { s.x } else { s.y };
                let lim = (l.abs() - 4.0).max(0.0);
                // (the stub's new length: l + sign·o; same sign as l, at least l − lim long)
                *o = if l >= 0.0 { (sign * *o).max(-lim) * sign } else { (sign * *o).min(lim) * sign };
            }
        }
    }
    // the corners follow their runs
    for (pi, c) in paths.iter_mut().enumerate() {
        let n = c.len();
        if n < 4 {
            continue;
        }
        let orig = c.clone();
        let run_off = |k: usize| -> (f32, bool) {
            let vert = (orig[k].x - orig[k + 1].x).abs() < 0.01;
            (off.get(&(pi, k)).copied().unwrap_or(0.0), vert)
        };
        for k in 1..n - 1 {
            // the corner joins runs k − 1 and k
            let mut d = Vec2::ZERO;
            for r in [k - 1, k] {
                let (o, vert) = run_off(r);
                if vert {
                    d.x = o;
                } else {
                    d.y = o;
                }
            }
            c[k] = orig[k] + d;
        }
    }
}

/// A cable: its dark casing, then the line (`hover`: brighter and wider).
pub fn cable(p: &Painter, pts: &[Pos2], width: f32, col: Color32, hover: bool) {
    cable_casing(p, pts, width, hover);
    cable_line(p, pts, width, col, hover);
}

/// A cable's dark casing (where it crosses another line, a gap each side of it).
pub fn cable_casing(p: &Painter, pts: &[Pos2], width: f32, hover: bool) {
    let w = if hover { width + 1.5 } else { width };
    p.add(Shape::line(pts.to_vec(), Stroke::new(w + 3.0, CANVAS)));
}

/// A cable's line.
pub fn cable_line(p: &Painter, pts: &[Pos2], width: f32, col: Color32, hover: bool) {
    let w = if hover { width + 1.5 } else { width };
    p.add(Shape::line(pts.to_vec(), Stroke::new(w, if hover { col } else { col.gamma_multiply(0.92) })));
}

/// A jack: a ring; plugged, a bead in it. `col`: the ring's colour when plugged (white; a
/// modulation jack's pink), `ring`: when not (and its width).
pub fn jack(p: &Painter, at: Pos2, r: f32, plugged: bool, hovered: bool, col: Color32, ring: (Color32, f32)) {
    if plugged {
        p.circle_filled(at, r + 1.0, CANVAS);
        p.circle_stroke(at, r, Stroke::new(if hovered { 2.0 } else { 1.5 }, col));
        p.circle_filled(at, 0.52 * r, col);
    } else {
        p.circle_filled(at, r, BODY);
        p.circle_stroke(at, r - 0.5, Stroke::new(if hovered { ring.1 + 0.6 } else { ring.1 }, if hovered { TEXT } else { ring.0 }));
    }
}

/// A port's unpatched ring (colour, width).
pub const PORT_RING: (Color32, f32) = (Color32::from_rgb(92, 94, 100), 1.2);

/// The colour between two (t = 0: `a`, 1: `b`).
pub fn mix(a: Color32, b: Color32, t: f32) -> Color32 {
    let l = |x: u8, y: u8| (x as f32 + (y as f32 - x as f32) * t).round() as u8;
    Color32::from_rgb(l(a.r(), b.r()), l(a.g(), b.g()), l(a.b(), b.b()))
}

/// Points of an arc of a knob's sweep (270°, open at the bottom) from t0 to t1 (0…1).
pub fn knob_arc(c: Pos2, r: f32, t0: f32, t1: f32) -> Vec<Pos2> {
    // ((v0.8.159) the whole track, 0 … 1 — every knob, every frame —: its 41 directions from a
    // table made once by this very function's expressions (`arc_dirs`), so the same points to
    // the bit; until v0.8.158 82 sines and cosines a knob a frame)
    if t0.to_bits() == 0f32.to_bits() && t1.to_bits() == 1f32.to_bits() {
        return TRACK_DIRS.iter().map(|&(cs, sn)| c + Vec2::new(cs, sn) * r).collect();
    }
    let a0 = std::f32::consts::PI * 0.75;
    let span = std::f32::consts::PI * 1.5;
    let k = ((t1 - t0).abs() * 40.0).ceil().max(2.0) as usize;
    (0..=k).map(|j| {
        let a = a0 + span * (t0 + (t1 - t0) * j as f32 / k as f32);
        c + Vec2::new(a.cos(), a.sin()) * r
    }).collect()
}

/// (v0.8.159) The directions (cos, sin) of `knob_arc`'s points from `t0` to `t1`: its own
/// expressions, for the table.
fn arc_dirs(t0: f32, t1: f32) -> Vec<(f32, f32)> {
    let a0 = std::f32::consts::PI * 0.75;
    let span = std::f32::consts::PI * 1.5;
    let k = ((t1 - t0).abs() * 40.0).ceil().max(2.0) as usize;
    (0..=k).map(|j| {
        let a = a0 + span * (t0 + (t1 - t0) * j as f32 / k as f32);
        (a.cos(), a.sin())
    }).collect()
}

/// (v0.8.159) The whole track's directions, `arc_dirs(0, 1)` (the bounds through `black_box`:
/// worked out at run time, as a knob's are, never folded by the compiler).
static TRACK_DIRS: std::sync::LazyLock<Vec<(f32, f32)>> = std::sync::LazyLock::new(|| arc_dirs(std::hint::black_box(0.0), std::hint::black_box(1.0)));

/// A knob: the track, the value's arc in `col` from `t0` (0, or a two-sided range's zero), a
/// white pointer across the arc at the value; `depth`: the modulation's arc outside it
/// (patched: bright).
pub fn knob(p: &Painter, c: Pos2, r: f32, t0: f32, t: f32, col: Color32, depth: Option<(f32, bool)>) {
    let t = t.clamp(0.0, 1.0);
    p.add(Shape::line(knob_arc(c, r, 0.0, 1.0), Stroke::new(2.6, TRACK)));
    if (t - t0).abs() > 0.002 {
        p.add(Shape::line(knob_arc(c, r, t0.min(t), t0.max(t)), Stroke::new(2.8, col)));
    }
    let a = std::f32::consts::PI * 0.75 + std::f32::consts::PI * 1.5 * t;
    let dir = Vec2::new(a.cos(), a.sin());
    p.line_segment([c + dir * (r - 5.0), c + dir * (r + 1.3)], Stroke::new(2.0, Color32::WHITE));
    if let Some((d, on)) = depth {
        if d != 0.0 {
            let t1 = (t + d).clamp(0.0, 1.0);
            p.add(Shape::line(knob_arc(c, r + 4.5, t.min(t1), t.max(t1)), Stroke::new(2.0, if on { MOD } else { MOD.gamma_multiply(0.45) })));
        }
    }
}

/// The width of `text` in `font` (canvas units).
pub fn width(p: &Painter, text: &str, font: FontId) -> f32 {
    p.layout_no_wrap(text.to_string(), font, Color32::WHITE).size().x
}

/// A face's sentence in `room`: the faces' text at its one size (`face`; v0.8.145: never
/// smaller for a longer sentence — a size that changed with the words was a fault), cut with "…"
/// where it would run past the room.
pub fn prose(p: &Painter, text: &str, size: f32, room: f32) -> (String, FontId) {
    let f = face(size);
    (fit(p, text, f.clone(), room), f)
}

/// A face's sentence drawn at `at` (`align`), in `room` (`prose`).
pub fn say(p: &Painter, at: Pos2, align: egui::Align2, text: &str, size: f32, room: f32, col: Color32) {
    let (t, f) = prose(p, text, size, room);
    p.text(at, align, t, f, col);
}

/// A face's sentence of up to `chars` characters in `room`: one size for its place — the faces'
/// size, smaller where `chars` characters would not fit in the font in use — whatever the words
/// say (a value's digits never change it); longer words cut with "…".
#[allow(clippy::too_many_arguments)]
pub fn say_n(p: &Painter, at: Pos2, align: egui::Align2, text: &str, size: f32, chars: usize, room: f32, col: Color32) {
    let nominal = (0.9 * size).min(room / (chars.max(1) as f32 * font().adv * HACK_XH / font().xh));
    let f = mono(nominal.max(6.0));
    p.text(at, align, fit(p, text, f.clone(), room), f, col);
}

/// `text` cut to fit `room` (canvas units) in `font`, ending in "…" when cut.
pub fn fit(p: &Painter, text: &str, font: FontId, room: f32) -> String {
    let w = |t: &str| p.layout_no_wrap(t.to_string(), font.clone(), Color32::WHITE).size().x;
    // ((v0.8.159) the whole text's galley as before; a text cut short is then cut as the last
    // time when egui handed the same galley back — the same words, font, scale and fonts: the
    // same widths for every shorter try — for the same room (`FITS`). Until v0.8.158 every try
    // laid out again every frame.)
    let g = p.layout_no_wrap(text.to_string(), font.clone(), Color32::WHITE);
    if g.size().x <= room {
        return text.to_string();
    }
    let pass = p.ctx().cumulative_pass_nr();
    let key = (Arc::as_ptr(&g) as usize, room.to_bits());
    let hit = FITS.with(|m| {
        let mut m = m.borrow_mut();
        m.get_mut(&key).map(|e| {
            e.2 = pass;
            e.1.clone()
        })
    });
    if let Some(t) = hit {
        return t;
    }
    let cut = || {
        let chars: Vec<char> = text.chars().collect();
        let mut n = chars.len();
        while n > 1 {
            n -= 1;
            let t: String = chars[..n].iter().collect::<String>().trim_end().to_string() + "…";
            if w(&t) <= room {
                return t;
            }
        }
        "…".to_string()
    };
    let t = cut();
    FITS.with(|m| {
        let mut m = m.borrow_mut();
        // (what this pass and the one before did not use is let go)
        if m.len() > 64 {
            m.retain(|_, e| e.2 + 1 >= pass);
        }
        m.insert(key, (g, t.clone(), pass));
    });
    t
}

/// (v0.8.159) `fit`'s cuts: by the address of the whole text's galley (kept here: its address
/// cannot be taken by another meanwhile) and the room's bits — the galley, the cut text, the
/// pass it was last used in.
type FitCache = HashMap<(usize, u32), (Arc<egui::Galley>, String, u64)>;
thread_local! {
    static FITS: std::cell::RefCell<FitCache> = std::cell::RefCell::new(HashMap::new());
}

/// A setting's field: a rounded outlined box.
pub fn field(p: &Painter, r: Rect, hovered: bool) {
    p.rect_filled(r, 5.0, FIELD);
    p.rect_stroke(r, 5.0, Stroke::new(1.0, if hovered { TEXT_DIM } else { FIELD_EDGE }), eframe::egui::StrokeKind::Inside);
}

/// A field's drop-down mark: a small chevron.
pub fn chevron(p: &Painter, c: Pos2, col: Color32) {
    p.add(Shape::line(vec![c + Vec2::new(-3.5, -1.8), c + Vec2::new(0.0, 1.8), c + Vec2::new(3.5, -1.8)], Stroke::new(1.4, col)));
}

#[cfg(test)]
mod tests {
    /// (v0.8.159) The whole track from the table: the points `knob_arc` worked out until
    /// v0.8.158, to the bit (its old body, copied here), for a few centres and radii.
    #[test]
    fn knob_track_table_is_the_computed_track() {
        fn old(c: Pos2, r: f32, t0: f32, t1: f32) -> Vec<Pos2> {
            let a0 = std::f32::consts::PI * 0.75;
            let span = std::f32::consts::PI * 1.5;
            let k = ((t1 - t0).abs() * 40.0).ceil().max(2.0) as usize;
            (0..=k).map(|j| {
                let a = a0 + span * (t0 + (t1 - t0) * j as f32 / k as f32);
                c + Vec2::new(a.cos(), a.sin()) * r
            }).collect()
        }
        let bits = |v: &[Pos2]| v.iter().map(|p| (p.x.to_bits(), p.y.to_bits())).collect::<Vec<_>>();
        for (c, r) in [(Pos2::new(0.0, 0.0), 1.0), (Pos2::new(123.25, -45.5), 17.5), (Pos2::new(1e4, 3.3), 21.0), (Pos2::new(-7.1, 99.9), 0.37)] {
            for (t0, t1) in [(0.0, 1.0), (0.2, 0.7), (0.0, 0.5), (0.5, 1.0), (0.31, 0.3101)] {
                let (t0, t1) = (std::hint::black_box(t0), std::hint::black_box(t1));
                assert_eq!(bits(&knob_arc(c, r, t0, t1)), bits(&old(c, r, t0, t1)), "{c:?} {r} {t0} {t1}");
            }
        }
        assert_eq!(TRACK_DIRS.len(), 41);
    }
    use super::*;

    /// (v0.8.147) A title's name and the words in its brackets; "->" an arrow; brackets that do
    /// not end the title stay in the name.
    #[test]
    fn titles_split_into_name_and_description() {
        assert_eq!(split_title("Encoder (RGB -> composite)"), ("Encoder".to_string(), Some("RGB → composite".to_string())));
        assert_eq!(split_title("LFO"), ("LFO".to_string(), None));
        assert_eq!(split_title("Audio codec (MP3, AAC…)"), ("Audio codec".to_string(), Some("MP3, AAC…".to_string())));
        assert_eq!(split_title("Mixer (4 ch) left"), ("Mixer (4 ch) left".to_string(), None));
        assert_eq!(split_title("(x)"), ("(x)".to_string(), None));
    }

    /// Three cables between the same two columns (R, G, B going up and to the right) share
    /// the vertical run: bundled side by side a pitch apart, the top one leftmost (it turns
    /// first), their ends where they were.
    #[test]
    fn bundled_runs_lie_side_by_side_without_crossing() {
        let mk = |y0: f32, y1: f32| vec![Pos2::new(0.0, y0), Pos2::new(14.0, y0), Pos2::new(50.0, y0), Pos2::new(50.0, y1), Pos2::new(86.0, y1), Pos2::new(100.0, y1)];
        let mut paths = vec![mk(100.0, 10.0), mk(117.0, 27.0), mk(134.0, 44.0)];
        bundle(&mut paths, 6.0);
        let xs: Vec<f32> = paths.iter().map(|p| p[2].x).collect();
        assert_eq!(xs, vec![44.0, 50.0, 56.0]);
        for p in &paths {
            // the vertical run stays vertical, the stubs untouched
            assert_eq!(p[2].x, p[3].x);
            assert_eq!(p[0].x, 0.0);
            assert_eq!(p[5].x, 100.0);
        }
        // falling instead: the bottom one leftmost
        let mut down = vec![mk(10.0, 100.0), mk(27.0, 117.0), mk(44.0, 134.0)];
        bundle(&mut down, 6.0);
        let xs: Vec<f32> = down.iter().map(|p| p[2].x).collect();
        assert_eq!(xs, vec![56.0, 50.0, 44.0]);
    }

    /// Corridors a few units apart are one bundle, laid round their mean; a stub at a jack is
    /// never folded back.
    #[test]
    fn near_corridors_bundle_and_stubs_keep_their_direction() {
        let mk = |x: f32, y0: f32, y1: f32| vec![Pos2::new(0.0, y0), Pos2::new(x, y0), Pos2::new(x, y1), Pos2::new(100.0, y1)];
        let mut paths = vec![mk(50.0, 100.0, 10.0), mk(53.0, 117.0, 27.0)];
        bundle(&mut paths, 6.0);
        let xs: Vec<f32> = paths.iter().map(|p| p[1].x).collect();
        assert_eq!(xs, vec![48.5, 54.5]);
        // a stub of 5 units: kept at 4 or more, not folded back over its jack
        let mut short = vec![mk(5.0, 100.0, 10.0), mk(5.0, 117.0, 27.0), mk(5.0, 134.0, 44.0)];
        bundle(&mut short, 6.0);
        for p in &short {
            assert!(p[1].x >= 4.0 - 1e-4, "{p:?}");
            assert_eq!(p[1].x, p[2].x);
        }
    }

    /// A metro corner keeps the line's ends, cuts the corner at 45° and eases its joints.
    #[test]
    fn metro_corners_cut_at_45_degrees() {
        let pts = metro_corners(&[Pos2::new(0.0, 0.0), Pos2::new(100.0, 0.0), Pos2::new(100.0, 100.0)], 10.0, 3.0);
        assert_eq!(pts[0], Pos2::new(0.0, 0.0));
        assert_eq!(*pts.last().unwrap(), Pos2::new(100.0, 100.0));
        // the chamfer passes the corner's 45° line 10 units in: through (95, 5)
        let at = Pos2::new(95.0, 5.0);
        let d = pts
            .windows(2)
            .map(|w| {
                let (a, b) = (w[0], w[1]);
                let t = ((at - a).dot(b - a) / (b - a).length_sq().max(1e-6)).clamp(0.0, 1.0);
                (a + (b - a) * t).distance(at)
            })
            .fold(f32::INFINITY, f32::min);
        assert!(d < 0.6, "{d}");
        // no point sharper than the chamfer: every turn under 90°
        for w in pts.windows(3) {
            let (a, b) = ((w[1] - w[0]).normalized(), (w[2] - w[1]).normalized());
            if (w[1] - w[0]).length() > 0.01 && (w[2] - w[1]).length() > 0.01 {
                assert!(a.dot(b) > 0.6, "{w:?}");
            }
        }
    }
}
