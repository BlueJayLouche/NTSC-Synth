//! (v0.8.161) The inspector's Help tab (owner: "make a proper Wiki / information page that the
//! user can read in that TAB ... describe every option the module has, so every slider option
//! will have information on what it does but also information on what that thing is ... The TAB
//! can also use images and graphs to show what it is explaining"; the tab was "Module").
//!
//! A module's page (`Page`, one file per module: `source.rs` …) is data: what the module does,
//! how to use it, its jacks, then each setting — what it does, what it is, its choices one by
//! one, figures. `show` lays it out as a document: a contents column on the left (wide panels),
//! the article on the right (at most `ARTICLE_W` wide), headings, paragraphs with **bold**,
//! *italic* and `code` (`rich`), lists, "What it is" boxes, and figures drawn here (`Fig`: the
//! real test patterns rendered by the pattern generator, diagrams painted). Each setting's ⓘ
//! button in the Settings tab opens the page at that setting (`Nav::go`) and flashes it.
//! Modules without a written page get their description and their settings' ranges.

use crate::patch_ui::theme as th;
use eframe::egui::text::{LayoutJob, TextFormat, TextWrapping};
use eframe::egui::{self, Align, Align2, Color32, ColorImage, CornerRadius, FontFamily, FontId, Layout, Painter, Pos2, Rect, Sense, Shape, Stroke, StrokeKind, TextureHandle, TextureOptions, Ui, Vec2};
use ntsc_core::patch::Desc;
use ntsc_core::stage::{Param, ParamKind, ParamSet};
use std::sync::{Arc, OnceLock};

mod colmix;
mod devices;
mod devices2;
mod devices3;
mod rflink;
mod rx;
mod vcr;
mod digital;
mod figs;
mod gen;
mod iopic;
mod motion;
mod process;
mod radio;
mod source;
mod spacetime;
mod textviz;

pub use figs::{pm5544, Chain, Curve, Fx, Pic, Pics, Plot, Run};

// ---------------------------------------------------------------------------
// A page
// ---------------------------------------------------------------------------

/// A module's help page.
pub struct Page {
    /// Under the title: what the module is, in a sentence.
    pub tagline: &'static str,
    /// The sections before the settings (what it does, using it, jacks …).
    pub intro: &'static [Section],
    /// What a group of settings is about, shown where the group starts (its name as the
    /// settings list has it).
    pub groups: &'static [(&'static str, &'static [B])],
    /// The settings, by key (in the module's order on the page). A key may hold `#`: any number
    /// (`b#_gain`: every band's gain).
    pub settings: &'static [Setting],
    /// (v0.8.162) More settings, looked in after `settings`: tables pages share (the receiver's
    /// for the TV and the Decoder …).
    pub also: &'static [&'static [Setting]],
    /// (v0.8.162) The jacks, by port key (`#` as in `settings`): what each carries. Shown as a
    /// "Jacks" section after the intro, the inputs then the outputs, in the module's order.
    pub jacks: &'static [(&'static str, &'static str)],
    /// The sections after the settings (tips …).
    pub outro: &'static [Section],
}

pub struct Section {
    pub id: &'static str,
    pub head: &'static str,
    pub body: &'static [B],
}

/// A block of a page. Text takes **bold**, *italic* and `code`.
pub enum B {
    /// A paragraph.
    P(&'static str),
    /// A bulleted list.
    List(&'static [&'static str]),
    /// Terms and what they are (a term in bold, its text beside it or under it).
    Terms(&'static [(&'static str, &'static str)]),
    /// A figure and its caption.
    Fig(Fig, &'static str),
    /// A tinted box: its label (small capitals), its text.
    Note(&'static str, &'static str),
}

/// A setting's entry.
pub struct Setting {
    pub key: &'static str,
    /// What it does to the module's output.
    pub does: &'static str,
    /// What the thing is (the background a newcomer needs); "" for none.
    pub about: &'static str,
    /// Its choices, one by one (choice settings): the choice's name as the list has it, its text.
    pub choices: &'static [(&'static str, &'static str)],
    /// Figures (after the text).
    pub figs: &'static [(Fig, &'static str)],
}

/// The figures a page can show.
#[derive(Clone, Copy)]
pub enum Fig {
    /// (v0.8.162) A chain of boxes: what feeds what.
    Chain(&'static Chain),
    /// (v0.8.162) A graph of functions.
    Plot(&'static Plot),
    /// (v0.8.162) Small pictures made from functions of the position.
    Pics(&'static Pics),
    /// (v0.8.163) A picture through the module's own effect, with the settings now.
    Fx(&'static Fx),
    /// (v0.8.163) A picture through the module run on the raster, with the settings now.
    Run(&'static Run),
    /// Where a Source sits: file / pattern → Source → R, G, B, Luma → Encoder → TV.
    SourceFlow,
    /// Every built-in test pattern, as the generator draws it (the one chosen framed).
    Patterns,
    /// SMPTE colour bars, its parts named.
    SmpteBars,
    /// A frame as two interlaced fields.
    Fields,
    /// Which source picture each field shows: progressive, interlaced, 3:2 pulldown.
    Timing,
    /// A 16:9 picture put into 4:3: Fit, Fill, Stretch.
    Framing,
    /// Aspect ratios side by side.
    Aspects,
    /// Black bars carried in a file's picture, and what auto-crop keeps.
    Letterbox,
    /// A picture cropped, then framed.
    Crop,
}

/// The written pages.
pub fn page(kind: &str) -> Option<&'static Page> {
    match kind {
        "source" => Some(&source::PAGE),
        // (v0.8.162) the Generators
        "syncgen" => Some(&gen::SYNCGEN),
        "colorgen" => Some(&gen::COLORGEN),
        "osc" => Some(&gen::OSC),
        "lfo" => Some(&gen::LFO),
        "adsr" => Some(&gen::ADSR),
        "noise" => Some(&gen::NOISE),
        "shape" => Some(&gen::SHAPE),
        "wfg" => Some(&gen::WFG),
        "polarizer" => Some(&gen::POLARIZER),
        "chem" => Some(&gen::CHEM),
        "const" => Some(&gen::CONST),
        "pll" => Some(&gen::PLL),
        // (v0.8.163) Colour, Mixers
        "colorizer" => Some(&colmix::COLORIZER),
        "rgb_colorizer" => Some(&colmix::RGB_COLORIZER),
        "cospal" => Some(&colmix::COSPAL),
        "hsv2rgb" => Some(&colmix::HSV2RGB),
        "rgb2hsv" => Some(&colmix::RGB2HSV),
        "rgb_levels" => Some(&colmix::RGB_LEVELS),
        "mixer" => Some(&colmix::MIXER),
        "blend" => Some(&colmix::BLEND),
        "vca" => Some(&colmix::VCA),
        "keyer" => Some(&colmix::KEYER),
        "keyer_rgb" => Some(&colmix::KEYER_RGB),
        "pip" => Some(&colmix::PIP),
        "quadfade" => Some(&colmix::QUADFADE),
        "seqswitch" => Some(&colmix::SEQSWITCH),
        // (v0.8.163) Processors
        "envf" => Some(&process::ENVF),
        "spectrum" => Some(&process::SPECTRUM),
        "pitch" => Some(&process::PITCH),
        "shaper" => Some(&process::SHAPER),
        "math" => Some(&process::MATH),
        "filter" => Some(&process::FILTER),
        "sh" => Some(&process::SH),
        "eq" => Some(&process::EQ),
        "sampler" => Some(&process::SAMPLER),
        "slew" => Some(&process::SLEW),
        "diffint" => Some(&process::DIFFINT),
        "logic" => Some(&process::LOGIC),
        "fshift" => Some(&process::FSHIFT),
        "fx_phaser" => Some(&process::PHASER),
        // (v0.8.163) Spatial, Time
        "transform" => Some(&spacetime::TRANSFORM),
        "mirror" => Some(&spacetime::MIRROR),
        "scroll" => Some(&spacetime::SCROLL),
        "displace" => Some(&spacetime::DISPLACE),
        "cornerpin" => Some(&spacetime::CORNERPIN),
        "shape3d" => Some(&spacetime::SHAPE3D),
        "delay" => Some(&spacetime::DELAY),
        "ccd" => Some(&spacetime::CCD),
        "stopmotion" => Some(&spacetime::STOPMOTION),
        "motionblur" => Some(&spacetime::MOTIONBLUR),
        "tfilter" => Some(&spacetime::TFILTER),
        "fx_reverb" => Some(&spacetime::REVERB),
        "fx_flanger" => Some(&spacetime::FLANGER),
        "fx_chorus" => Some(&spacetime::CHORUS),
        "fx_echo" => Some(&spacetime::ECHO),
        // (v0.8.163) Digital FX
        "blur" => Some(&digital::BLUR),
        "mosaic" => Some(&digital::MOSAIC),
        "jpeg" => Some(&digital::JPEG),
        "datamosh" => Some(&digital::DATAMOSH),
        "conv3" => Some(&digital::CONV3),
        "edges" => Some(&digital::EDGES),
        "degrader" => Some(&digital::DEGRADER),
        "dither" => Some(&digital::DITHER),
        "sort" => Some(&digital::SORT),
        "acodec" => Some(&digital::ACODEC),
        // (v0.8.163) Text, Visualisers
        "text" => Some(&textviz::TEXT),
        "ascii" => Some(&textviz::ASCII),
        "scope" => Some(&textviz::SCOPE),
        "waterfall" => Some(&textviz::WATERFALL),
        // (v0.8.163) Motion graphics
        "rutt" => Some(&motion::RUTT),
        "scanlines" => Some(&motion::SCANLINES),
        "bend" => Some(&motion::BEND),
        "deflect" => Some(&motion::DEFLECT),
        "afterglow" => Some(&motion::AFTERGLOW),
        "bands" => Some(&motion::BANDS),
        "fold" => Some(&motion::FOLD),
        "solarize" => Some(&motion::SOLARIZE),
        "matte" => Some(&motion::MATTE),
        "wipe" => Some(&motion::WIPE),
        "feedback" => Some(&motion::FEEDBACK),
        "echo" => Some(&motion::ECHO_TRAILS),
        "shadow" => Some(&motion::SHADOW),
        "lissajous" => Some(&motion::LISSAJOUS),
        "moire" => Some(&motion::MOIRE),
        "tunnel" => Some(&motion::TUNNEL),
        "starfield" => Some(&motion::STARFIELD),
        // (v0.8.163) I/O, picture devices
        "encoder" => Some(&iopic::ENCODER),
        "convert" => Some(&iopic::CONVERT),
        "sync_split" => Some(&iopic::SYNC_SPLIT),
        "audio_src" => Some(&iopic::AUDIO_SRC),
        "crtx_cam" => Some(&iopic::CRTX_CAM),
        "chromademod" => Some(&iopic::CHROMADEMOD),
        "telecine" => Some(&iopic::TELECINE),
        "camera" => Some(&iopic::CAMERA),
        // (v0.8.163) devices
        "procamp" => Some(&devices::PROCAMP),
        "basic" => Some(&devices::BASIC),
        "coax" => Some(&devices::COAX),
        "ac_coupling" => Some(&devices::AC_COUPLING),
        "hum" => Some(&devices::HUM),
        "group_delay" => Some(&devices::GROUP_DELAY),
        "nonlinear" => Some(&devices::NONLINEAR),
        // (v0.8.163) studio devices
        "tbc" => Some(&devices2::TBC),
        "switcher" => Some(&devices2::SWITCHER),
        // (v0.8.164) recording and transmission devices
        "laserdisc" => Some(&devices3::LASERDISC),
        "satellite" => Some(&devices3::SATELLITE),
        "catv" => Some(&devices3::CATV),
        "rf" => Some(&rflink::RF),
        "vcr" => Some(&vcr::VCR),
        // (v0.8.164) receivers
        "tv" => Some(&rx::TV),
        "decoder" => Some(&rx::DECODER),
        "sdr" => Some(&radio::SDR),
        "rf_field" => Some(&radio::RF_FIELD),
        _ => None,
    }
}

// ---------------------------------------------------------------------------
// Where the page goes, kept by the inspector
// ---------------------------------------------------------------------------

/// The Help tab's state: where to scroll, what to flash, the pictures it drew once.
#[derive(Default)]
pub struct HelpUi {
    /// Scroll to this section (a setting's key, or a section's id) on the next drawing.
    pub go: Option<String>,
    /// Flash this section from this time (s).
    pub flash: Option<(String, f64)>,
    /// Bring this contents entry into view on the next drawing (opened from a setting's i
    /// button: its entry may be below the contents' fold).
    toc_go: Option<String>,
    /// (v0.8.162) The `Pics` figures' pictures: (function, the settings' fingerprint, width in
    /// pixels) → texture.
    pics: std::collections::HashMap<(usize, u64, usize), TextureHandle>,
    thumbs: Vec<TextureHandle>,
    bars: Option<TextureHandle>,
}

impl HelpUi {
    /// Open the page at `id` (a contents entry): scroll there, flash it.
    pub fn open_at(&mut self, id: &str, now: f64) {
        self.go = Some(id.to_string());
        self.flash = Some((id.to_string(), now));
    }

    /// Open the page at setting `key` from its i button in the Settings tab: as `open_at`, its
    /// contents entry brought into view too.
    pub fn open_setting(&mut self, key: &str, now: f64) {
        self.open_at(key, now);
        self.toc_go = Some(key.to_string());
    }
}

// ---------------------------------------------------------------------------
// Looks
// ---------------------------------------------------------------------------

/// The widest the article runs (points): longer lines are hard to read.
const ARTICLE_W: f32 = 860.0;
/// The contents column (shown when the panel is at least `TOC_MIN` wide).
const TOC_W: f32 = 200.0;
const TOC_MIN: f32 = 860.0;
const BODY: f32 = 13.5;
const WELL: Color32 = Color32::from_rgb(10, 10, 12);
const IN_WELL: Color32 = Color32::from_rgb(26, 27, 31);
const STRONG: Color32 = Color32::from_rgb(244, 244, 246);
const BODY_COL: Color32 = Color32::from_rgb(206, 208, 213);
const CODE_COL: Color32 = Color32::from_rgb(222, 196, 140);
const RULE: Color32 = Color32::from_rgb(42, 44, 48);

fn inter(size: f32, bold: bool) -> FontId {
    FontId::new(size, FontFamily::Name(Arc::from(if bold { "title_name" } else { "title_desc" })))
}

/// `s` with its marks: **bold**, *italic*, `code`; `w` wide.
fn rich(s: &str, size: f32, col: Color32, w: f32) -> LayoutJob {
    let mut job = LayoutJob::default();
    let (mut bold, mut ital, mut code) = (false, false, false);
    let mut buf = String::new();
    let flush = |job: &mut LayoutJob, buf: &mut String, bold: bool, ital: bool, code: bool| {
        if buf.is_empty() {
            return;
        }
        let font = if code { FontId::monospace(size * 0.9) } else { inter(size, bold) };
        let color = if code {
            CODE_COL
        } else if bold {
            STRONG
        } else {
            col
        };
        job.append(buf, 0.0, TextFormat { font_id: font, color, italics: ital, line_height: Some((size * 1.55).round()), ..Default::default() });
        buf.clear();
    };
    let mut it = s.chars().peekable();
    while let Some(c) = it.next() {
        match c {
            '*' if it.peek() == Some(&'*') => {
                it.next();
                flush(&mut job, &mut buf, bold, ital, code);
                bold = !bold;
            }
            '*' if !code => {
                flush(&mut job, &mut buf, bold, ital, code);
                ital = !ital;
            }
            '`' => {
                flush(&mut job, &mut buf, bold, ital, code);
                code = !code;
            }
            _ => buf.push(c),
        }
    }
    flush(&mut job, &mut buf, bold, ital, code);
    job.wrap = TextWrapping { max_width: w.max(20.0), ..Default::default() };
    job
}

/// Rich text `w` wide at the cursor (its height taken).
fn text(ui: &mut Ui, s: &str, size: f32, col: Color32, w: f32) -> Rect {
    let g = ui.painter().layout_job(rich(s, size, col, w));
    let (r, _) = ui.allocate_exact_size(Vec2::new(w, g.size().y), Sense::hover());
    ui.painter().galley(r.min, g, col);
    r
}

/// A line of text at `pos` (anchor `a`); its rectangle.
fn label(p: &Painter, pos: Pos2, a: Align2, s: &str, font: FontId, col: Color32) -> Rect {
    p.text(pos, a, s, font, col)
}

fn h2(ui: &mut Ui, s: &str, accent: Color32, w: f32) -> Rect {
    ui.add_space(18.0);
    let font = inter(17.0, true);
    let (r, _) = ui.allocate_exact_size(Vec2::new(w, 30.0), Sense::hover());
    let p = ui.painter();
    p.rect_filled(Rect::from_min_size(Pos2::new(r.left(), r.top() + 5.0), Vec2::new(3.0, 20.0)), 1.5, accent);
    label(p, Pos2::new(r.left() + 12.0, r.top() + 15.0), Align2::LEFT_CENTER, s, font, STRONG);
    p.hline(r.x_range(), r.bottom() - 0.5, Stroke::new(1.0, RULE));
    ui.add_space(8.0);
    r
}

fn h3(ui: &mut Ui, s: &str, accent: Color32, w: f32) -> Rect {
    ui.add_space(14.0);
    let (r, _) = ui.allocate_exact_size(Vec2::new(w, 22.0), Sense::hover());
    label(ui.painter(), Pos2::new(r.left(), r.center().y), Align2::LEFT_CENTER, &s.to_uppercase(), inter(11.5, true), accent);
    ui.add_space(4.0);
    r
}

/// The blocks of a section, `w` wide.
fn blocks(ui: &mut Ui, st: &mut HelpUi, bs: &[B], ps: &ParamSet, accent: Color32, w: f32) {
    for b in bs {
        match b {
            B::P(s) => {
                text(ui, s, BODY, BODY_COL, w);
                ui.add_space(8.0);
            }
            B::List(items) => {
                for s in *items {
                    let top = ui.cursor().top();
                    ui.horizontal_top(|ui| {
                        ui.add_space(6.0);
                        let (r, _) = ui.allocate_exact_size(Vec2::new(14.0, 20.0), Sense::hover());
                        ui.painter().circle_filled(Pos2::new(r.left() + 3.0, top + 10.5), 2.2, accent);
                        text(ui, s, BODY, BODY_COL, w - 20.0);
                    });
                    ui.add_space(3.0);
                }
                ui.add_space(6.0);
            }
            B::Terms(items) => terms(ui, items, None, w),
            B::Fig(f, cap) => figure(ui, st, *f, cap, ps, accent, w),
            B::Note(head, s) => note(ui, head, s, accent, w),
        }
    }
}

/// Terms beside their texts (a narrow panel: under them); `now`: the term shown as in use.
fn terms(ui: &mut Ui, items: &[(&str, &str)], now: Option<&str>, w: f32) {
    let tw = items.iter().map(|(t, _)| ui.painter().layout_no_wrap(t.to_string(), inter(BODY, true), STRONG).size().x).fold(0.0, f32::max).min(210.0) + 18.0;
    let side = w >= 560.0;
    for (t, s) in items {
        let on = now == Some(*t);
        let top = ui.cursor().top();
        let bg = ui.painter().add(Shape::Noop);
        if side {
            ui.horizontal_top(|ui| {
                ui.spacing_mut().item_spacing.x = 0.0;
                let tr = text(ui, &format!("**{t}**"), BODY, BODY_COL, tw - 14.0);
                ui.add_space(14.0);
                let sr = text(ui, s, BODY, BODY_COL, w - tw);
                if on {
                    let r = Rect::from_min_max(Pos2::new(tr.left() - 8.0, top - 4.0), Pos2::new(sr.right() + 6.0, tr.bottom().max(sr.bottom()) + 4.0));
                    now_mark(ui, r, bg);
                }
            });
        } else {
            let tr = text(ui, &format!("**{t}**"), BODY, BODY_COL, w);
            let sr = text(ui, s, BODY, BODY_COL, w);
            if on {
                now_mark(ui, Rect::from_min_max(Pos2::new(tr.left() - 8.0, top - 4.0), Pos2::new(sr.right() + 6.0, sr.bottom() + 4.0)), bg);
            }
        }
        ui.add_space(7.0);
    }
    ui.add_space(4.0);
}

/// The choice in use: a tinted background (into the placeholder `bg`, under the text) and a
/// bar at its left.
fn now_mark(ui: &Ui, r: Rect, bg: egui::layers::ShapeIdx) {
    let p = ui.painter();
    p.set(bg, Shape::rect_filled(r, 6.0, IN_WELL));
    p.rect_filled(Rect::from_min_size(r.min, Vec2::new(3.0, r.height())), CornerRadius { nw: 6, sw: 6, ne: 0, se: 0 }, th::TEXT_DIM);
}

fn note(ui: &mut Ui, head: &str, s: &str, accent: Color32, w: f32) {
    let idx = ui.painter().add(Shape::Noop);
    let top = ui.cursor().top();
    ui.add_space(10.0);
    ui.horizontal_top(|ui| {
        ui.add_space(16.0);
        ui.vertical(|ui| {
            let (r, _) = ui.allocate_exact_size(Vec2::new(w - 32.0, 16.0), Sense::hover());
            label(ui.painter(), Pos2::new(r.left(), r.center().y), Align2::LEFT_CENTER, &head.to_uppercase(), inter(10.5, true), accent);
            ui.add_space(4.0);
            text(ui, s, BODY, BODY_COL, w - 32.0);
        });
    });
    ui.add_space(10.0);
    let r = Rect::from_min_max(Pos2::new(ui.min_rect().left(), top), Pos2::new(ui.min_rect().left() + w, ui.cursor().top()));
    ui.painter().set(idx, Shape::rect_filled(r, 8.0, IN_WELL));
    ui.painter().rect_filled(Rect::from_min_size(r.min, Vec2::new(3.0, r.height())), CornerRadius { nw: 8, sw: 8, ne: 0, se: 0 }, accent.gamma_multiply(0.8));
    ui.add_space(10.0);
}

/// Numbers as a person writes them: up to three decimals, no trailing zeros.
fn num(v: f32) -> String {
    let s = format!("{v:.3}");
    let s = s.trim_end_matches('0').trim_end_matches('.').to_string();
    if s == "-0" {
        "0".into()
    } else {
        s.replace('-', "−")
    }
}

fn with_unit(v: f32, unit: &str) -> String {
    match unit {
        "" => num(v),
        "×" => format!("{}×", num(v)),
        "%" => format!("{} %", num(v)),
        u => format!("{} {u}", num(v)),
    }
}

/// A setting's range and default, and its value now.
fn facts(p: &Param) -> (String, String) {
    match &p.kind {
        ParamKind::Float { min, max, unit, .. } => (format!("{} to {}, default {}", with_unit(*min, unit), with_unit(*max, unit), with_unit(p.default, unit)), with_unit(p.value, unit)),
        ParamKind::Int { min, max } => (format!("{} to {}, default {}", num(*min as f32), num(*max as f32), num(p.default)), num(p.value)),
        ParamKind::Bool => (format!("on or off, default {}", if p.default >= 0.5 { "on" } else { "off" }), (if p.value >= 0.5 { "on" } else { "off" }).into()),
        ParamKind::Choice(opts) => {
            let at = |v: f32| opts.get(v.round().max(0.0) as usize).copied().unwrap_or("?");
            (format!("{} choices, default {}", opts.len(), at(p.default)), at(p.value).into())
        }
    }
}

/// Small rounded labels in a row.
fn chips(ui: &mut Ui, items: &[(String, bool)], accent: Color32) {
    ui.horizontal_wrapped(|ui| {
        ui.spacing_mut().item_spacing = Vec2::new(6.0, 6.0);
        for (s, now) in items {
            let font = inter(11.5, *now);
            let g = ui.painter().layout_no_wrap(s.clone(), font, if *now { th::HEAD_TEXT } else { th::TEXT_DIM });
            let (r, _) = ui.allocate_exact_size(g.size() + Vec2::new(16.0, 8.0), Sense::hover());
            ui.painter().rect_filled(r, 9.0, if *now { accent.gamma_multiply(0.85) } else { IN_WELL });
            ui.painter().galley(r.min + Vec2::new(8.0, 4.0), g, th::TEXT_DIM);
        }
    });
}

// ---------------------------------------------------------------------------
// The tab
// ---------------------------------------------------------------------------

/// A contents entry: (id, words, level).
type Toc = Vec<(String, String, u8)>;

/// The Help tab of module `kind` (`d` its description, `ps` its settings), the live figures of
/// the modules that have them first.
pub fn show(ui: &mut Ui, st: &mut HelpUi, kind: &str, d: &Desc, ps: &ParamSet, accent: Color32, figs: Option<Vec<(bool, String, bool)>>) {
    let pg = page(kind);
    let toc = contents_of(pg, ps, figs.is_some());
    let full = ui.available_size();
    let now = ui.input(|i| i.time);
    ui.horizontal_top(|ui| {
        ui.spacing_mut().item_spacing = Vec2::ZERO;
        if full.x >= TOC_MIN {
            // v0.8.161: top-down inside the row (a child takes its parent's left-to-right layout)
            ui.allocate_ui_with_layout(Vec2::new(TOC_W, full.y), Layout::top_down(Align::Min), |ui| {
                egui::ScrollArea::vertical().id_salt(("help_toc", kind)).auto_shrink([false, false]).show(ui, |ui| contents(ui, st, &toc, accent, now));
            });
            ui.add_space(18.0);
        }
        let w = ui.available_width();
        ui.allocate_ui_with_layout(Vec2::new(w, full.y), Layout::top_down(Align::Min), |ui| {
            egui::ScrollArea::vertical().id_salt(("help", kind)).auto_shrink([false, false]).show(ui, |ui| {
                ui.spacing_mut().item_spacing = Vec2::ZERO;
                let aw = (ui.available_width() - 14.0).min(ARTICLE_W);
                article(ui, st, pg, d, ps, accent, aw, figs, now);
                ui.add_space(30.0);
            });
        });
    });
    if st.flash.as_ref().is_some_and(|(_, t0)| now - t0 < FLASH) {
        ui.ctx().request_repaint();
    }
}

/// How long a section opened from a link stays lit (s).
const FLASH: f64 = 1.8;

fn contents_of(pg: Option<&Page>, ps: &ParamSet, figs: bool) -> Toc {
    let mut v = Vec::new();
    if figs {
        v.push(("now".into(), "Figures now".into(), 0));
    }
    match pg {
        Some(pg) => {
            for s in pg.intro {
                v.push((s.id.into(), s.head.into(), 0));
            }
            if !pg.jacks.is_empty() {
                v.push(("jacks".into(), "Jacks".into(), 0));
            }
        }
        None => v.push(("overview".into(), "What it does".into(), 0)),
    }
    v.push(("settings".into(), "Settings".into(), 0));
    let mut g = "";
    for p in &ps.0 {
        if p.group != g {
            g = p.group;
            if !g.is_empty() {
                v.push((format!("group:{g}"), g.into(), 1));
            }
        }
        v.push((p.key.into(), p.label.into(), 2));
    }
    if let Some(pg) = pg {
        for s in pg.outro {
            v.push((s.id.into(), s.head.into(), 0));
        }
    }
    v
}

fn contents(ui: &mut Ui, st: &mut HelpUi, toc: &Toc, accent: Color32, now: f64) {
    ui.add_space(6.0);
    label(ui.painter(), ui.cursor().min + Vec2::new(4.0, 8.0), Align2::LEFT_CENTER, "CONTENTS", inter(10.5, true), th::TEXT_DIM);
    ui.add_space(22.0);
    for (id, words, lvl) in toc {
        let indent = match lvl {
            0 => 4.0,
            1 => 14.0,
            _ => 24.0,
        };
        let font = if *lvl == 0 { inter(13.0, true) } else if *lvl == 1 { inter(11.0, true) } else { inter(12.5, false) };
        let words = if *lvl == 1 { words.to_uppercase() } else { words.clone() };
        let (r, resp) = ui.allocate_exact_size(Vec2::new(TOC_W, if *lvl == 0 { 26.0 } else { 22.0 }), Sense::click());
        if st.toc_go.as_deref() == Some(id.as_str()) {
            ui.scroll_to_rect(r, Some(Align::Center));
            st.toc_go = None;
        }
        let lit = st.flash.as_ref().is_some_and(|(f, t0)| f == id && now - t0 < FLASH);
        if resp.hovered() || lit {
            ui.painter().rect_filled(r, 5.0, IN_WELL);
        }
        let col = if *lvl == 1 {
            accent
        } else if resp.hovered() {
            STRONG
        } else if *lvl == 0 {
            th::TEXT
        } else {
            BODY_COL
        };
        let g = ui.painter().layout(words, font, col, TOC_W - indent - 6.0);
        let g = if g.rows.len() > 1 { ui.painter().layout_no_wrap(toc_cut(&g.job.text), g.job.sections[0].format.font_id.clone(), col) } else { g };
        ui.painter().galley(Pos2::new(r.left() + indent, r.center().y - g.size().y / 2.0), g, col);
        if resp.clicked() {
            st.open_at(id, now);
        }
    }
}

/// A contents entry too long for its line, cut with "…".
fn toc_cut(s: &str) -> String {
    let c: Vec<char> = s.chars().collect();
    if c.len() > 26 {
        format!("{}…", c[..25].iter().collect::<String>().trim_end())
    } else {
        s.to_string()
    }
}

/// A section the contents can open: its blocks drawn by `f`; scrolled to when asked, lit when
/// opened from a link.
fn anchor(ui: &mut Ui, st: &mut HelpUi, id: &str, accent: Color32, now: f64, w: f32, f: impl FnOnce(&mut Ui, &mut HelpUi)) {
    let idx = ui.painter().add(Shape::Noop);
    let top = ui.cursor().top();
    let left = ui.cursor().left();
    f(ui, st);
    let r = Rect::from_min_max(Pos2::new(left - 10.0, top + 4.0), Pos2::new(left + w + 10.0, ui.cursor().top() + 2.0));
    if st.go.as_deref() == Some(id) {
        ui.scroll_to_rect(Rect::from_min_size(r.min - Vec2::new(0.0, 6.0), Vec2::new(r.width(), 40.0)), Some(Align::TOP));
        st.go = None;
    }
    if let Some((f, t0)) = &st.flash {
        let t = (now - t0) / FLASH;
        if f == id && t < 1.0 {
            let a = (1.0 - t as f32).powf(1.5);
            ui.painter().set(idx, Shape::rect_filled(r, 10.0, accent.gamma_multiply(0.16 * a)));
            ui.painter().rect_stroke(r, 10.0, Stroke::new(1.5, accent.gamma_multiply(0.8 * a)), StrokeKind::Inside);
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn article(ui: &mut Ui, st: &mut HelpUi, pg: Option<&Page>, d: &Desc, ps: &ParamSet, accent: Color32, w: f32, figs: Option<Vec<(bool, String, bool)>>, now: f64) {
    ui.add_space(8.0);
    // the title, what it is
    let (name, sub) = th::split_title(d.name);
    let (r, _) = ui.allocate_exact_size(Vec2::new(w, 34.0), Sense::hover());
    let tr = label(ui.painter(), Pos2::new(r.left(), r.center().y), Align2::LEFT_CENTER, &name, inter(24.0, true), accent);
    if let Some(s) = sub {
        label(ui.painter(), Pos2::new(tr.right() + 10.0, r.center().y + 2.0), Align2::LEFT_CENTER, &s, inter(14.0, false), th::TEXT_DIM);
    }
    ui.add_space(4.0);
    if let Some(pg) = pg {
        text(ui, pg.tagline, 15.0, th::TEXT, w);
    }
    ui.add_space(4.0);
    // the live figures of the modules that show them (LaserDisc, satellite, TBC …)
    if let Some(figs) = figs {
        anchor(ui, st, "now", accent, now, w, |ui, _| {
            h2(ui, "Figures now", accent, w);
            for (head, t, warn) in figs {
                if head {
                    text(ui, &format!("**{t}**"), BODY, BODY_COL, w);
                } else {
                    text(ui, &t, BODY, if warn { Color32::from_rgb(255, 170, 60) } else { BODY_COL }, w);
                }
                ui.add_space(2.0);
            }
        });
    }
    match pg {
        Some(pg) => {
            for s in pg.intro {
                anchor(ui, st, s.id, accent, now, w, |ui, st| {
                    h2(ui, s.head, accent, w);
                    blocks(ui, st, s.body, ps, accent, w);
                });
            }
            if !pg.jacks.is_empty() {
                anchor(ui, st, "jacks", accent, now, w, |ui, _| jacks_written(ui, pg, d, accent, w));
            }
        }
        None => {
            anchor(ui, st, "overview", accent, now, w, |ui, _| {
                h2(ui, "What it does", accent, w);
                text(ui, d.help, BODY, BODY_COL, w);
                ui.add_space(8.0);
                note(ui, "This page", "This module's full help page is not written yet: above is its short description, below its settings with their ranges.", accent, w);
            });
            jacks(ui, d, accent, w);
        }
    }
    // the settings
    anchor(ui, st, "settings", accent, now, w, |ui, _| {
        h2(ui, "Settings", accent, w);
        text(ui, "Each setting below is one row of the Settings tab. The round **i** button beside a row's pin brings you straight to its entry here.", BODY, th::TEXT_DIM, w);
        ui.add_space(6.0);
        // ((v0.8.162) what a pin does, for every module: README *Patch bay*, knobs)
        let how = if d.modulatable { "sample by sample" } else { "once per frame, from the signal's average over the frame (this module takes its settings a frame at a time)" };
        text(ui, &format!("The pin puts the setting on the module's face, with a small **modulation jack**: a signal patched into it moves the setting {how}, as far as the knob's depth lets it (Alt-drag or right-drag a knob to set its depth)."), BODY, th::TEXT_DIM, w);
    });
    let mut g = "";
    for p in &ps.0 {
        if p.group != g {
            g = p.group;
            if !g.is_empty() {
                let gid = format!("group:{g}");
                anchor(ui, st, &gid, accent, now, w, |ui, st| {
                    ui.add_space(10.0);
                    h3(ui, g, accent, w);
                    if let Some(bs) = pg.and_then(|pg| pg.groups.iter().find(|(n, _)| key_match(n, g))).map(|(_, b)| *b) {
                        blocks(ui, st, bs, ps, accent, w);
                    }
                });
            }
        }
        let s = pg.and_then(|pg| find_setting(pg, p.key));
        anchor(ui, st, p.key, accent, now, w, |ui, st| setting(ui, st, p, s, ps, accent, w));
    }
    if let Some(pg) = pg {
        for s in pg.outro {
            anchor(ui, st, s.id, accent, now, w, |ui, st| {
                h2(ui, s.head, accent, w);
                blocks(ui, st, s.body, ps, accent, w);
            });
        }
    }
}

/// A page's entry for setting `key`: in its own table, then in the tables it shares; a `#` in
/// an entry's key stands for any number.
fn find_setting<'a>(pg: &'a Page, key: &str) -> Option<&'a Setting> {
    pg.settings.iter().chain(pg.also.iter().flat_map(|t| t.iter())).find(|s| key_match(s.key, key))
}

/// Does `key` fit `pat` (`#`: one or more digits)?
fn key_match(pat: &str, key: &str) -> bool {
    if !pat.contains('#') {
        return pat == key;
    }
    let (p, k) = (pat.as_bytes(), key.as_bytes());
    let (mut i, mut j) = (0, 0);
    while i < p.len() {
        if p[i] == b'#' {
            let j0 = j;
            while j < k.len() && k[j].is_ascii_digit() {
                j += 1;
            }
            if j == j0 {
                return false;
            }
        } else {
            if j >= k.len() || k[j] != p[i] {
                return false;
            }
            j += 1;
        }
        i += 1;
    }
    j == k.len()
}

/// A written page's jacks: each input and output with what it carries.
fn jacks_written(ui: &mut Ui, pg: &Page, d: &Desc, accent: Color32, w: f32) {
    h2(ui, "Jacks", accent, w);
    for (head, ports) in [("Inputs", &d.ins), ("Outputs", &d.outs)] {
        if ports.is_empty() {
            continue;
        }
        h3(ui, head, accent, w);
        // ("in:" / "out:" before a key: for a key an input and an output share)
        let side = if head == "Inputs" { "in:" } else { "out:" };
        let text_of = |key: &str| -> &str {
            pg.jacks.iter().find(|(k, _)| k.strip_prefix(side).is_some_and(|k| key_match(k, key))).or_else(|| pg.jacks.iter().find(|(k, _)| !k.contains(':') && key_match(k, key))).map_or("", |(_, t)| *t)
        };
        let items: Vec<(&str, &str)> = ports.iter().map(|p| (p.label, text_of(p.key))).collect();
        terms(ui, &items, None, w);
    }
}

/// The module's jacks (pages not written yet: their names).
fn jacks(ui: &mut Ui, d: &Desc, accent: Color32, w: f32) {
    if d.ins.is_empty() && d.outs.is_empty() {
        return;
    }
    h2(ui, "Jacks", accent, w);
    for (head, ports) in [("Inputs", &d.ins), ("Outputs", &d.outs)] {
        if !ports.is_empty() {
            let names: Vec<&str> = ports.iter().map(|p| p.label).collect();
            text(ui, &format!("**{head}:** {}", names.join(", ")), BODY, BODY_COL, w);
            ui.add_space(6.0);
        }
    }
}

/// A setting's entry: its name and facts, what it does, its choices, what it is, figures.
fn setting(ui: &mut Ui, st: &mut HelpUi, p: &Param, s: Option<&Setting>, ps: &ParamSet, accent: Color32, w: f32) {
    ui.add_space(16.0);
    let (r, _) = ui.allocate_exact_size(Vec2::new(w, 24.0), Sense::hover());
    label(ui.painter(), Pos2::new(r.left(), r.center().y), Align2::LEFT_CENTER, p.label, inter(16.0, true), STRONG);
    ui.add_space(6.0);
    let (range, now_v) = facts(p);
    chips(ui, &[(range, false), (format!("now: {now_v}"), true)], accent);
    ui.add_space(8.0);
    match s {
        Some(s) => {
            text(ui, s.does, BODY, BODY_COL, w);
            ui.add_space(8.0);
            if !s.choices.is_empty() {
                let cur = match &p.kind {
                    ParamKind::Choice(o) => o.get(p.value.round().max(0.0) as usize).copied(),
                    _ => None,
                };
                terms(ui, s.choices, cur, w);
            }
            if !s.about.is_empty() {
                note(ui, "What it is", s.about, accent, w);
            }
            for (f, cap) in s.figs {
                figure(ui, st, *f, cap, ps, accent, w);
            }
        }
        None => {
            if let ParamKind::Choice(o) = &p.kind {
                text(ui, &format!("Choices: {}.", o.join(" · ")), BODY, BODY_COL, w);
                ui.add_space(6.0);
            }
        }
    }
    let x0 = ui.cursor().left();
    ui.painter().hline(egui::Rangef::new(x0, x0 + w), ui.cursor().top() + 8.0, Stroke::new(1.0, RULE.gamma_multiply(0.6)));
    ui.add_space(10.0);
}

// ---------------------------------------------------------------------------
// Figures
// ---------------------------------------------------------------------------

/// A figure in its frame, its caption under it.
#[allow(clippy::too_many_arguments)]
fn figure(ui: &mut Ui, st: &mut HelpUi, f: Fig, cap: &str, ps: &ParamSet, accent: Color32, w: f32) {
    ui.add_space(8.0);
    let idx = ui.painter().add(Shape::Noop);
    let top = ui.cursor().top();
    let left = ui.cursor().left();
    ui.add_space(14.0);
    let iw = w - 28.0;
    ui.horizontal_top(|ui| {
        ui.add_space(14.0);
        ui.vertical(|ui| {
            match f {
                Fig::Chain(c) => figs::chain(ui, c, iw, accent),
                Fig::Plot(pl) => figs::plot(ui, pl, ps, iw, accent),
                Fig::Pics(pc) => figs::pics(ui, st, pc, ps, iw, accent),
                Fig::Fx(f) => figs::fx(ui, st, f, ps, iw),
                Fig::Run(f) => figs::run(ui, st, f, ps, iw),
                Fig::SourceFlow => fig_flow(ui, iw, accent),
                Fig::Patterns => fig_patterns(ui, st, iw, ps, accent),
                Fig::SmpteBars => fig_smpte(ui, st, iw),
                Fig::Fields => fig_fields(ui, iw),
                Fig::Timing => fig_timing(ui, iw, accent),
                Fig::Framing => fig_framing(ui, iw, accent),
                Fig::Aspects => fig_aspects(ui, iw, accent),
                Fig::Letterbox => fig_letterbox(ui, iw, accent),
                Fig::Crop => fig_crop(ui, iw, accent),
            }
            if !cap.is_empty() {
                ui.add_space(10.0);
                text(ui, cap, 12.0, th::TEXT_DIM, iw);
            }
        });
    });
    ui.add_space(12.0);
    let r = Rect::from_min_max(Pos2::new(left, top), Pos2::new(left + w, ui.cursor().top()));
    ui.painter().set(idx, Shape::rect_filled(r, 10.0, WELL));
    ui.add_space(10.0);
}

/// An arrow from `a` to `b`.
fn arrow(p: &Painter, a: Pos2, b: Pos2, col: Color32) {
    p.line_segment([a, b], Stroke::new(1.6, col));
    let d = (b - a).normalized();
    let n = Vec2::new(-d.y, d.x);
    p.add(Shape::convex_polygon(vec![b, b - d * 8.0 + n * 4.0, b - d * 8.0 - n * 4.0], col, Stroke::NONE));
}

fn fig_flow(ui: &mut Ui, w: f32, accent: Color32) {
    let h = 108.0;
    let (r, _) = ui.allocate_exact_size(Vec2::new(w, h), Sense::hover());
    let p = ui.painter();
    let bw = ((w - 4.0 * 46.0) / 5.0).clamp(92.0, 150.0);
    let gap = (w - 5.0 * bw) / 4.0;
    // the boxes' middle: room above them for the words over the arrows
    let y = r.top() + 44.0;
    let names = ["File, image or test pattern", "Source", "Encoder", "Signal chain", "TV"];
    let mut rects = Vec::new();
    for (i, n) in names.iter().enumerate() {
        let x = r.left() + i as f32 * (bw + gap);
        let br = Rect::from_min_size(Pos2::new(x, y - 22.0), Vec2::new(bw, 44.0));
        let (fill, col) = if i == 1 { (accent, th::HEAD_TEXT) } else { (IN_WELL, th::TEXT) };
        p.rect_filled(br, 7.0, fill);
        let g = p.layout(n.to_string(), inter(12.0, i == 1), col, bw - 12.0);
        p.galley(br.center() - g.size() / 2.0, g, col);
        rects.push(br);
    }
    let words = ["", "R, G, B, Luma", "composite video", "the signal, aged"];
    for i in 0..4 {
        let (a, b) = (Pos2::new(rects[i].right() + 4.0, y), Pos2::new(rects[i + 1].left() - 4.0, y));
        arrow(p, a, b, th::TEXT_DIM);
        if !words[i].is_empty() {
            // one line, centred over the gap (it may run over the boxes' tops: it sits above them)
            p.text(Pos2::new((a.x + b.x) / 2.0, y - 30.0), Align2::CENTER_CENTER, words[i], inter(11.0, false), th::TEXT_DIM);
        }
    }
    // the sound riding along
    let sy = r.top() + 93.0;
    let (a, b) = (Pos2::new(rects[1].center().x, rects[1].bottom() + 2.0), Pos2::new(rects[1].center().x, sy - 9.0));
    p.line_segment([a, b], Stroke::new(1.2, th::TEXT_DIM));
    let sr = Rect::from_min_max(Pos2::new(rects[1].left(), sy - 9.0), Pos2::new(rects[4].right(), sy + 11.0));
    p.rect_stroke(sr, 6.0, Stroke::new(1.0, RULE), StrokeKind::Inside);
    p.text(Pos2::new(sr.left() + 10.0, sr.center().y), Align2::LEFT_CENTER, "the sound rides along with the picture (and is on the Audio jacks)", inter(11.0, false), th::TEXT_DIM);
}

/// The test patterns as the generator draws them (720 × 480, 525 lines), made small (a box
/// average) on a thread of their own; `None` until done.
fn pattern_pics() -> Option<&'static Vec<ColorImage>> {
    static PICS: OnceLock<Vec<ColorImage>> = OnceLock::new();
    static STARTED: std::sync::Once = std::sync::Once::new();
    if let Some(v) = PICS.get() {
        return Some(v);
    }
    STARTED.call_once(|| {
        std::thread::Builder::new()
            .name("help-patterns".into())
            .spawn(|| {
                let mut v = Vec::new();
                for k in 0..ntsc_core::pattern::PATTERNS.len() {
                    let img = ntsc_core::pattern::test_image(k, 720, 480, true, 0.0);
                    v.push(shrink(&img.rgb, 720, 480, THUMB_W as usize, THUMB_H as usize));
                }
                // SMPTE bars larger
                let img = ntsc_core::pattern::test_image(0, 720, 480, true, 0.0);
                v.push(shrink(&img.rgb, 720, 480, 432, 324));
                let _ = PICS.set(v);
            })
            .ok();
    });
    None
}

const THUMB_W: f32 = 160.0;
const THUMB_H: f32 = 120.0;

/// An R′G′B′ picture `w` × `h` (0…1) averaged down to `ow` × `oh`.
fn shrink(rgb: &[f32], w: usize, h: usize, ow: usize, oh: usize) -> ColorImage {
    let mut acc = vec![[0f32; 4]; ow * oh];
    for y in 0..h {
        let oy = y * oh / h;
        for x in 0..w {
            let ox = x * ow / w;
            let a = &mut acc[oy * ow + ox];
            let i = (y * w + x) * 3;
            a[0] += rgb[i].clamp(0.0, 1.0);
            a[1] += rgb[i + 1].clamp(0.0, 1.0);
            a[2] += rgb[i + 2].clamp(0.0, 1.0);
            a[3] += 1.0;
        }
    }
    let px = acc.iter().map(|a| Color32::from_rgb((a[0] / a[3] * 255.0).round() as u8, (a[1] / a[3] * 255.0).round() as u8, (a[2] / a[3] * 255.0).round() as u8)).collect();
    ColorImage::new([ow, oh], px)
}

/// The patterns' pictures as textures (made once).
fn textures(ui: &Ui, st: &mut HelpUi) -> bool {
    if st.bars.is_some() {
        return true;
    }
    let Some(v) = pattern_pics() else {
        ui.ctx().request_repaint_after(std::time::Duration::from_millis(100));
        return false;
    };
    let n = ntsc_core::pattern::PATTERNS.len();
    st.thumbs = (0..n).map(|k| ui.ctx().load_texture(format!("help_pat{k}"), v[k].clone(), TextureOptions::LINEAR)).collect();
    st.bars = Some(ui.ctx().load_texture("help_smpte", v[n].clone(), TextureOptions::LINEAR));
    true
}

fn fig_patterns(ui: &mut Ui, st: &mut HelpUi, w: f32, ps: &ParamSet, accent: Color32) {
    let ready = textures(ui, st);
    let names = ntsc_core::pattern::PATTERNS;
    let chosen = ps.idx("pattern");
    let gap = 14.0;
    // as many columns as fit at 130 points or more, the pictures stretched to fill the width
    let cols = ((w + gap) / (130.0 + gap)).floor().max(1.0) as usize;
    let tw = ((w - (cols - 1) as f32 * gap) / cols as f32).min(THUMB_W * 1.25);
    let th_ = tw * 0.75;
    let cell_h = th_ + 38.0;
    let rows = names.len().div_ceil(cols);
    let (r, _) = ui.allocate_exact_size(Vec2::new(w, rows as f32 * cell_h - 8.0), Sense::hover());
    let p = ui.painter();
    for (k, name) in names.iter().enumerate() {
        let (cx, cy) = (k % cols, k / cols);
        let tr = Rect::from_min_size(Pos2::new(r.left() + cx as f32 * (tw + gap), r.top() + cy as f32 * cell_h), Vec2::new(tw, th_));
        if ready {
            p.image(st.thumbs[k].id(), tr, Rect::from_min_max(Pos2::ZERO, Pos2::new(1.0, 1.0)), Color32::WHITE);
        } else {
            p.rect_filled(tr, 2.0, IN_WELL);
        }
        if k == chosen {
            p.rect_stroke(tr.expand(3.0), 4.0, Stroke::new(2.0, accent), StrokeKind::Outside);
        } else {
            p.rect_stroke(tr, 2.0, Stroke::new(1.0, RULE), StrokeKind::Outside);
        }
        let g = p.layout(format!("{}. {}", k + 1, name), inter(11.0, k == chosen), if k == chosen { accent } else { th::TEXT_DIM }, tw);
        p.galley(Pos2::new(tr.left(), tr.bottom() + 6.0), g, th::TEXT_DIM);
    }
}

fn fig_smpte(ui: &mut Ui, st: &mut HelpUi, w: f32) {
    let ready = textures(ui, st);
    let iw = (w - 250.0).clamp(240.0, 432.0);
    let ih = iw * 0.75;
    let (r, _) = ui.allocate_exact_size(Vec2::new(w, ih), Sense::hover());
    let ir = Rect::from_min_size(r.min, Vec2::new(iw, ih));
    let p = ui.painter();
    match (&st.bars, ready) {
        (Some(t), true) => p.image(t.id(), ir, Rect::from_min_max(Pos2::ZERO, Pos2::new(1.0, 1.0)), Color32::WHITE),
        _ => p.rect_filled(ir, 2.0, IN_WELL),
    };
    // the bands, named at the right: each name centred on its band where there is room, pushed
    // down (then up, to stay inside the picture) where two would meet, and tied to its bracket
    let x = ir.right() + 14.0;
    let lx = x + 22.0;
    let tw = r.right() - lx - 4.0;
    let bands = [(0.0, 2.0 / 3.0, "Colour bars at 75 %", "grey, yellow, cyan, green, magenta, red, blue: brightest to darkest"), (2.0 / 3.0, 0.75, "Reverse bars", "blue, magenta, cyan and grey under their opposites, for setting chroma by eye"), (0.75, 1.0, "−I, white, +Q, black, PLUGE", "the I and Q test colours, 100 % white, and the black-level bars")];
    let mut placed: Vec<(f32, f32, std::sync::Arc<egui::Galley>, std::sync::Arc<egui::Galley>, f32)> = Vec::new();
    for (a, b, head, s) in bands {
        let (ya, yb) = (ir.top() + a * ih, ir.top() + b * ih);
        let c = Stroke::new(1.2, th::TEXT_DIM);
        p.line_segment([Pos2::new(x, ya + 2.0), Pos2::new(x, yb - 2.0)], c);
        p.line_segment([Pos2::new(x, ya + 2.0), Pos2::new(x - 5.0, ya + 2.0)], c);
        p.line_segment([Pos2::new(x, yb - 2.0), Pos2::new(x - 5.0, yb - 2.0)], c);
        let mid = (ya + yb) / 2.0;
        let g = p.layout(head.to_string(), inter(12.0, true), th::TEXT, tw);
        let g2 = p.layout(s.to_string(), inter(11.0, false), th::TEXT_DIM, tw);
        let total = g.size().y + 2.0 + g2.size().y;
        let y0 = (mid - total / 2.0).max(placed.last().map_or(ir.top(), |l| l.0 + l.1 + 10.0));
        placed.push((y0, total, g, g2, mid));
    }
    let over = placed.last().map_or(0.0, |l| l.0 + l.1 - ir.bottom());
    if over > 0.0 {
        let mut floor = ir.bottom();
        for l in placed.iter_mut().rev() {
            l.0 = l.0.min(floor - l.1);
            floor = l.0 - 10.0;
        }
    }
    for (y0, _, g, g2, mid) in placed {
        let h1 = g.size().y;
        p.line_segment([Pos2::new(x + 1.0, mid), Pos2::new(lx - 5.0, y0 + h1 / 2.0)], Stroke::new(1.0, th::TEXT_DIM));
        p.galley(Pos2::new(lx, y0), g, th::TEXT);
        p.galley(Pos2::new(lx, y0 + h1 + 2.0), g2, th::TEXT_DIM);
    }
    // the PLUGE under the red bar
    let (px0, px1) = (ir.left() + iw * 5.0 / 7.0, ir.left() + iw * 6.0 / 7.0);
    p.rect_stroke(Rect::from_min_max(Pos2::new(px0, ir.top() + ih * 0.75), Pos2::new(px1, ir.bottom())), 0.0, Stroke::new(1.0, Color32::from_rgb(255, 210, 90)), StrokeKind::Inside);
}

fn fig_fields(ui: &mut Ui, w: f32) {
    let sw = ((w - 2.0 * 40.0) / 3.0).min(190.0);
    let sh = sw * 0.75;
    let (r, _) = ui.allocate_exact_size(Vec2::new(w, sh + 54.0), Sense::hover());
    let p = ui.painter();
    let lines = 14;
    let c1 = Color32::from_rgb(245, 185, 80);
    let c2 = Color32::from_rgb(110, 170, 255);
    let heads = ["Field 1: lines 1, 3, 5 …", "Field 2: lines 2, 4, 6 …", "The frame: both, woven"];
    let subs = ["drawn first", "drawn about 1/60 s later (1/50 s on 625 lines)", "what the eye sees"];
    for (i, (hd, sb)) in heads.iter().zip(subs).enumerate() {
        let x = r.left() + i as f32 * (sw + 40.0);
        let sr = Rect::from_min_size(Pos2::new(x, r.top()), Vec2::new(sw, sh));
        p.rect_filled(sr, 4.0, Color32::from_rgb(4, 4, 5));
        let lh = sh / lines as f32;
        for l in 0..lines {
            let odd = l % 2 == 0;
            let show = match i {
                0 => odd,
                1 => !odd,
                _ => true,
            };
            if show {
                let y = sr.top() + (l as f32 + 0.5) * lh;
                let col = if odd { c1 } else { c2 };
                p.line_segment([Pos2::new(sr.left() + 8.0, y), Pos2::new(sr.right() - 8.0, y)], Stroke::new((lh * 0.55).max(1.5), col));
            }
        }
        p.text(Pos2::new(x, sr.bottom() + 12.0), Align2::LEFT_CENTER, hd, inter(12.0, true), th::TEXT);
        p.text(Pos2::new(x, sr.bottom() + 30.0), Align2::LEFT_CENTER, sb, inter(11.0, false), th::TEXT_DIM);
        if i < 2 {
            p.text(Pos2::new(sr.right() + 20.0, sr.center().y), Align2::CENTER_CENTER, if i == 0 { "+" } else { "=" }, inter(18.0, true), th::TEXT_DIM);
        }
    }
}

fn fig_timing(ui: &mut Ui, w: f32, accent: Color32) {
    let rows: [(&str, [usize; 10]); 3] = [("Progressive", [0, 0, 1, 1, 2, 2, 3, 3, 4, 4]), ("Interlaced", [0, 1, 2, 3, 4, 5, 6, 7, 8, 9]), ("Film, 3:2", [0, 0, 0, 1, 1, 2, 2, 2, 3, 3])];
    let lw = 104.0;
    let cw = ((w - lw) / 10.0).min(58.0);
    let rh = 30.0;
    let (r, _) = ui.allocate_exact_size(Vec2::new(w, 3.0 * (rh + 10.0) + 50.0), Sense::hover());
    let p = ui.painter();
    let pal = [accent, Color32::from_rgb(120, 180, 255), Color32::from_rgb(140, 210, 140), Color32::from_rgb(230, 150, 210), Color32::from_rgb(240, 200, 110), Color32::from_rgb(160, 160, 240), Color32::from_rgb(110, 200, 200), Color32::from_rgb(240, 140, 120), Color32::from_rgb(190, 190, 120), Color32::from_rgb(150, 220, 250)];
    let letters = ["A", "B", "C", "D", "E", "F", "G", "H", "I", "J"];
    for (ri, (name, seq)) in rows.iter().enumerate() {
        let y = r.top() + ri as f32 * (rh + 10.0);
        p.text(Pos2::new(r.left(), y + rh / 2.0), Align2::LEFT_CENTER, name, inter(12.5, true), th::TEXT);
        for (k, &pic) in seq.iter().enumerate() {
            let br = Rect::from_min_size(Pos2::new(r.left() + lw + k as f32 * cw, y), Vec2::new(cw - 4.0, rh));
            p.rect_filled(br, 4.0, pal[pic].gamma_multiply(0.85));
            p.text(br.center(), Align2::CENTER_CENTER, letters[pic], inter(12.5, true), th::HEAD_TEXT);
        }
    }
    // the frame boundaries and the time axis
    let y = r.top() + 3.0 * (rh + 10.0);
    for f in 0..5 {
        let x0 = r.left() + lw + f as f32 * 2.0 * cw;
        p.text(Pos2::new(x0 + cw - 2.0, y + 6.0), Align2::CENTER_TOP, format!("frame {}", f + 1), inter(10.5, false), th::TEXT_DIM);
        p.line_segment([Pos2::new(x0 - 2.0, r.top() - 4.0), Pos2::new(x0 - 2.0, y + 2.0)], Stroke::new(1.0, RULE));
    }
    p.text(Pos2::new(r.left() + lw, y + 34.0), Align2::LEFT_CENTER, "fields, one every 1/59.94 s (525 lines); the letter is the picture of the file each field shows", inter(11.0, false), th::TEXT_DIM);
}

/// A simple 16:9 scene (sky, sun, ground, a house) drawn into `r` (any shape: a wrong one
/// distorts it as a TV would), clipped to `clip`.
fn scene(p: &Painter, r: Rect, clip: Rect) {
    let p = p.with_clip_rect(clip);
    let map = |x: f32, y: f32| Pos2::new(r.left() + x / 16.0 * r.width(), r.top() + y / 9.0 * r.height());
    p.rect_filled(Rect::from_min_max(map(0.0, 0.0), map(16.0, 6.2)), 0.0, Color32::from_rgb(70, 130, 200));
    p.rect_filled(Rect::from_min_max(map(0.0, 6.2), map(16.0, 9.0)), 0.0, Color32::from_rgb(60, 140, 70));
    let sun: Vec<Pos2> = (0..48).map(|i| {
        let a = i as f32 / 48.0 * std::f32::consts::TAU;
        map(11.8 + 1.5 * a.cos(), 2.6 + 1.5 * a.sin())
    }).collect();
    p.add(Shape::convex_polygon(sun, Color32::from_rgb(250, 215, 80), Stroke::NONE));
    p.rect_filled(Rect::from_min_max(map(2.6, 4.4), map(5.4, 6.6)), 0.0, Color32::from_rgb(220, 220, 225));
    p.add(Shape::convex_polygon(vec![map(2.3, 4.4), map(4.0, 3.1), map(5.7, 4.4)], Color32::from_rgb(170, 60, 50), Stroke::NONE));
    // the edges of the 16:9 picture
    p.rect_stroke(r, 0.0, Stroke::new(1.0, Color32::from_rgb(255, 255, 255).gamma_multiply(0.5)), StrokeKind::Inside);
}

fn fig_framing(ui: &mut Ui, w: f32, accent: Color32) {
    // (the gap wider than what Fill cuts off, a sixth of a frame each side, so its faint sides
    // stay clear of the neighbours)
    let gap = 56.0;
    let fw = ((w - 2.0 * gap) / 3.0).min(200.0);
    let fh = fw * 0.75;
    let (r, _) = ui.allocate_exact_size(Vec2::new(w, fh + 64.0), Sense::hover());
    let p = ui.painter();
    let heads = ["Fit", "Fill", "Stretch"];
    let subs = ["all of it, black bars above and below", "the frame filled, the sides cut off", "the frame filled, everything squeezed"];
    for i in 0..3 {
        let fr = Rect::from_min_size(Pos2::new(r.left() + i as f32 * (fw + gap), r.top() + 8.0), Vec2::new(fw, fh));
        p.rect_filled(fr, 0.0, Color32::BLACK);
        let pr = match i {
            0 => Rect::from_center_size(fr.center(), Vec2::new(fw, fw * 9.0 / 16.0)),
            1 => Rect::from_center_size(fr.center(), Vec2::new(fh * 16.0 / 9.0, fh)),
            _ => fr,
        };
        if i == 1 {
            // the parts cut off, faint
            scene(&p.with_clip_rect(fr.expand2(Vec2::new(fw, 0.0))), pr, pr);
            p.rect_filled(Rect::from_min_max(pr.min, Pos2::new(fr.left(), pr.bottom())), 0.0, Color32::from_black_alpha(190));
            p.rect_filled(Rect::from_min_max(Pos2::new(fr.right(), pr.top()), pr.max), 0.0, Color32::from_black_alpha(190));
        } else {
            scene(p, pr, fr);
        }
        p.rect_stroke(fr, 0.0, Stroke::new(2.0, accent), StrokeKind::Outside);
        under(p, fr, heads[i], subs[i], fw + gap - 10.0);
    }
}

fn fig_aspects(ui: &mut Ui, w: f32, accent: Color32) {
    let h = 70.0;
    let items = [("4:3", 4.0 / 3.0, "analog TV"), ("16:9", 16.0 / 9.0, "HDTV, most video now"), ("1.85:1", 1.85, "cinema, flat"), ("2.39:1", 2.39, "cinema, scope")];
    let total: f32 = items.iter().map(|i| i.1 * h).sum::<f32>();
    let gap = ((w - total) / 3.0).clamp(12.0, 40.0);
    let k = if total + 3.0 * gap > w { (w - 3.0 * gap) / total } else { 1.0 };
    let (r, _) = ui.allocate_exact_size(Vec2::new(w, h * k + 46.0), Sense::hover());
    let p = ui.painter();
    let mut x = r.left();
    for (i, (name, a, s)) in items.iter().enumerate() {
        let br = Rect::from_min_size(Pos2::new(x, r.top()), Vec2::new(a * h * k, h * k));
        p.rect_filled(br, 2.0, if i == 0 { accent.gamma_multiply(0.35) } else { IN_WELL });
        p.rect_stroke(br, 2.0, Stroke::new(1.5, if i == 0 { accent } else { th::TEXT_DIM }), StrokeKind::Inside);
        p.text(br.center(), Align2::CENTER_CENTER, name, inter(13.0, true), th::TEXT);
        p.text(Pos2::new(br.left(), br.bottom() + 14.0), Align2::LEFT_CENTER, s, inter(11.0, false), th::TEXT_DIM);
        p.text(Pos2::new(br.left(), br.bottom() + 30.0), Align2::LEFT_CENTER, format!("{a:.2} wide per 1 high"), inter(10.5, false), th::TEXT_DIM);
        x = br.right() + gap;
    }
}

/// Auto-crop: a 4:3 programme stored pillarboxed in a 16:9 file, on the 4:3 TV with Fit, the
/// file's bars kept (black all round) and dropped.
fn fig_letterbox(ui: &mut Ui, w: f32, accent: Color32) {
    let gap = 44.0;
    let fh = ((w - 2.0 * gap) / (16.0 / 9.0 + 2.0 * 4.0 / 3.0)).min(150.0);
    let (r, _) = ui.allocate_exact_size(Vec2::new(w, fh + 62.0), Sense::hover());
    let p = ui.painter();
    let yel = Color32::from_rgb(255, 210, 90);
    // the 4:3 programme drawn into `c`: the middle of the scene
    let show = |c: Rect| scene(p, Rect::from_center_size(c.center(), Vec2::new(c.height() * 16.0 / 9.0, c.height())), c);
    // the file: 16:9, the programme in its middle, bars at its sides
    let f1 = Rect::from_min_size(r.min, Vec2::new(fh * 16.0 / 9.0, fh));
    p.rect_filled(f1, 0.0, Color32::BLACK);
    let c1 = Rect::from_center_size(f1.center(), Vec2::new(fh * 4.0 / 3.0, fh));
    show(c1);
    p.rect_stroke(f1, 0.0, Stroke::new(1.0, th::TEXT_DIM), StrokeKind::Outside);
    for x in [c1.left(), c1.right()] {
        p.extend(Shape::dashed_line(&[Pos2::new(x, f1.top()), Pos2::new(x, f1.bottom())], Stroke::new(1.2, yel), 5.0, 4.0));
    }
    // the TV, Fit, auto-crop off: the 16:9 file letterboxed, the programme pillarboxed in it
    let f2 = Rect::from_min_size(Pos2::new(f1.right() + gap, r.top()), Vec2::new(fh * 4.0 / 3.0, fh));
    p.rect_filled(f2, 0.0, Color32::BLACK);
    let file2 = Rect::from_center_size(f2.center(), Vec2::new(f2.width(), f2.width() * 9.0 / 16.0));
    show(Rect::from_center_size(file2.center(), Vec2::new(file2.height() * 4.0 / 3.0, file2.height())));
    p.extend(Shape::dashed_line(&[file2.left_top(), file2.right_top(), file2.right_bottom(), file2.left_bottom(), file2.left_top()], Stroke::new(1.0, th::TEXT_DIM), 3.0, 3.0));
    p.rect_stroke(f2, 0.0, Stroke::new(2.0, accent), StrokeKind::Outside);
    arrow(p, Pos2::new(f1.right() + 8.0, f1.center().y), Pos2::new(f2.left() - 10.0, f2.center().y), th::TEXT_DIM);
    // the TV, Fit, auto-crop on: the programme fills it
    let f3 = Rect::from_min_size(Pos2::new(f2.right() + gap, r.top()), Vec2::new(fh * 4.0 / 3.0, fh));
    show(f3);
    p.rect_stroke(f3, 0.0, Stroke::new(2.0, accent), StrokeKind::Outside);
    p.text(Pos2::new((f2.right() + f3.left()) / 2.0, f2.center().y), Align2::CENTER_CENTER, "or", inter(12.0, false), th::TEXT_DIM);
    let wrap = gap + f2.width() - 10.0;
    under(p, f1, "The file (16:9)", "a 4:3 programme, bars at its sides", f1.width() + gap - 10.0);
    under(p, f2, "Fit, auto-crop off", "the bars add up: black all round", wrap);
    under(p, f3, "Fit, auto-crop on", "the programme fills the screen", wrap);
}

/// A panel's name and a few words about it, under `fr`, wrapped at `wrap`.
fn under(p: &Painter, fr: Rect, head: &str, sub: &str, wrap: f32) {
    let g = p.layout(head.to_string(), inter(12.0, true), th::TEXT, wrap);
    let h = g.size().y;
    p.galley(Pos2::new(fr.left(), fr.bottom() + 9.0), g, th::TEXT);
    let g2 = p.layout(sub.to_string(), inter(11.0, false), th::TEXT_DIM, wrap);
    p.galley(Pos2::new(fr.left(), fr.bottom() + 11.0 + h), g2, th::TEXT_DIM);
}

fn fig_crop(ui: &mut Ui, w: f32, accent: Color32) {
    let fw = ((w - 60.0) / 2.0).min(260.0);
    let fh = fw * 9.0 / 16.0;
    let (r, _) = ui.allocate_exact_size(Vec2::new(w, fh + 58.0), Sense::hover());
    let p = ui.painter();
    let f1 = Rect::from_min_size(r.min, Vec2::new(fw, fh));
    scene(p, f1, f1);
    // crop left 10 %, right 25 %
    let (cl, cr) = (0.10, 0.25);
    let keep = Rect::from_min_max(Pos2::new(f1.left() + cl * fw, f1.top()), Pos2::new(f1.right() - cr * fw, f1.bottom()));
    p.rect_filled(Rect::from_min_max(f1.min, Pos2::new(keep.left(), f1.bottom())), 0.0, Color32::from_black_alpha(200));
    p.rect_filled(Rect::from_min_max(Pos2::new(keep.right(), f1.top()), f1.max), 0.0, Color32::from_black_alpha(200));
    p.rect_stroke(keep, 0.0, Stroke::new(1.5, Color32::from_rgb(255, 210, 90)), StrokeKind::Inside);
    p.text(Pos2::new(f1.left(), f1.bottom() + 16.0), Align2::LEFT_CENTER, "Crop left 10 %, Crop right 25 %", inter(12.0, true), th::TEXT);
    p.text(Pos2::new(f1.left(), f1.bottom() + 34.0), Align2::LEFT_CENTER, "the darkened parts are cut off first", inter(11.0, false), th::TEXT_DIM);
    // what is left, framed with Fit into 4:3
    let f2 = Rect::from_min_size(Pos2::new(f1.right() + 60.0, r.top()), Vec2::new(fh * 4.0 / 3.0, fh));
    p.rect_filled(f2, 0.0, Color32::BLACK);
    let ka = keep.width() / keep.height();
    let pw = f2.width().min(f2.height() * ka);
    let pr = Rect::from_center_size(f2.center(), Vec2::new(pw, pw / ka));
    // the kept part of the scene, drawn so it fills `pr`
    let full = Rect::from_min_size(Pos2::new(pr.left() - cl * fw * pr.width() / keep.width(), pr.top()), Vec2::new(fw * pr.width() / keep.width(), pr.height()));
    scene(p, full, pr);
    p.rect_stroke(f2, 0.0, Stroke::new(2.0, accent), StrokeKind::Outside);
    arrow(p, Pos2::new(f1.right() + 10.0, f1.center().y), Pos2::new(f2.left() - 10.0, f2.center().y), th::TEXT_DIM);
    p.text(Pos2::new(f2.left(), f2.bottom() + 16.0), Align2::LEFT_CENTER, "Then framed (Fit)", inter(12.0, true), th::TEXT);
    p.text(Pos2::new(f2.left(), f2.bottom() + 34.0), Align2::LEFT_CENTER, "the rest is the picture Fit, Fill and Stretch see", inter(11.0, false), th::TEXT_DIM);
}

// ---------------------------------------------------------------------------
// (v0.8.163) Every written page against its module
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use ntsc_core::patch::modules;
    use ntsc_core::standard::{Standard, System};

    /// Every written page against its module: each setting written (each choice by the name the
    /// module gives it, so the page can mark the one chosen), no entry for a setting the module
    /// does not have, each jack written and no jack the module does not have.
    #[test]
    fn pages_cover_their_modules() {
        let std = Standard::new(System::NtscM);
        let mut errs = Vec::new();
        let mut n = 0;
        for (kind, _, _) in modules::list() {
            let Some(pg) = page(kind) else { continue };
            n += 1;
            let Some(m) = modules::make(kind, &std) else {
                errs.push(format!("{kind}: no module"));
                continue;
            };
            let (d, ps) = (m.desc(), m.params());
            for p in &ps.0 {
                match find_setting(pg, p.key) {
                    None => errs.push(format!("{kind}: setting `{}` ({}) not written", p.key, p.label)),
                    Some(s) => {
                        if s.does.is_empty() {
                            errs.push(format!("{kind}: setting `{}` has no text", p.key));
                        }
                        if let ParamKind::Choice(o) = &p.kind {
                            for c in o.iter() {
                                if !s.choices.iter().any(|(n, _)| n == c) {
                                    errs.push(format!("{kind}.{}: choice {c:?} not written", p.key));
                                }
                            }
                            for (c, _) in s.choices {
                                if !o.contains(c) {
                                    errs.push(format!("{kind}.{}: written choice {c:?} not in the module", p.key));
                                }
                            }
                        } else if !s.choices.is_empty() {
                            errs.push(format!("{kind}.{}: choices written for a setting without choices", p.key));
                        }
                    }
                }
            }
            for s in pg.settings {
                if !ps.0.iter().any(|p| key_match(s.key, p.key)) {
                    errs.push(format!("{kind}: written setting `{}` not in the module", s.key));
                }
            }
            for (k, _) in pg.jacks {
                let (side, key) = match k.split_once(':') {
                    Some((s, k)) => (Some(s), k),
                    None => (None, *k),
                };
                let ins = d.ins.iter().any(|p| key_match(key, p.key));
                let outs = d.outs.iter().any(|p| key_match(key, p.key));
                let ok = match side {
                    Some("in") => ins,
                    Some("out") => outs,
                    _ => ins || outs,
                };
                if !ok {
                    errs.push(format!("{kind}: written jack `{k}` not in the module"));
                }
            }
            if !pg.jacks.is_empty() {
                for (side, ports) in [("in:", &d.ins), ("out:", &d.outs)] {
                    for p in ports.iter() {
                        let w = pg.jacks.iter().any(|(k, _)| k.strip_prefix(side).is_some_and(|k| key_match(k, p.key))) || pg.jacks.iter().any(|(k, _)| !k.contains(':') && key_match(k, p.key));
                        if !w {
                            errs.push(format!("{kind}: jack {side}{} ({}) not written", p.key, p.label));
                        }
                    }
                }
            }
        }
        eprintln!("{n} written pages checked");
        // (the pages not written yet: their settings and jacks, to write them from)
        if std::env::var("HELP_TODO").is_ok() {
            for (kind, name, _) in modules::list() {
                if page(kind).is_some() {
                    continue;
                }
                let Some(m) = modules::make(kind, &std) else { continue };
                let (d, ps) = (m.desc(), m.params());
                let choices = ps.0.iter().filter(|p| matches!(p.kind, ParamKind::Choice(_))).count();
                eprintln!("TODO {kind} ({name}): {} settings ({choices} choice), {} in, {} out", ps.0.len(), d.ins.len(), d.outs.len());
                if std::env::var("HELP_TODO").as_deref() == Ok(kind) || std::env::var("HELP_TODO").as_deref() == Ok("all") {
                    eprintln!("  help: {}", d.help);
                    for p in &ps.0 {
                        let k = match &p.kind {
                            ParamKind::Float { min, max, log, unit } => format!("{min}..{max}{} {unit}", if *log { " log" } else { "" }),
                            ParamKind::Int { min, max } => format!("int {min}..{max}"),
                            ParamKind::Bool => "toggle".into(),
                            ParamKind::Choice(o) => format!("choice {o:?}"),
                        };
                        eprintln!("  [{}] {} = \"{}\": {k} (default {})", p.group, p.key, p.label, p.default);
                    }
                    for (side, ports) in [("in", &d.ins), ("out", &d.outs)] {
                        for q in ports.iter() {
                            eprintln!("  {side} {} \"{}\"", q.key, q.label);
                        }
                    }
                }
            }
        }
        assert!(errs.is_empty(), "{} problems:\n{}", errs.len(), errs.join("\n"));
    }
}
