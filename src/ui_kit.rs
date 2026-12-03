//! (v0.8.146) The program's own panels in the patch bay's look — owner: "Let's put the rest of
//! the entire software UI up to par with this", look "Continuation" chosen from three mock-ups:
//! near-black panels with hairline edges, the patch bay's font everywhere, outlined fields, light
//! pills for what is selected, settings as rows (name, a track filled to the value, the value in
//! a field), on / off as switches, small capital group headings. Colours and fonts come from the
//! patch bay's theme (`patch_ui::theme`).
//!
//! `style` sets egui's visuals for every widget; `Slider` replaces `egui::Slider` (the same
//! builder calls), `toggle` replaces `Ui::checkbox`, `chevron` is every drop-down's mark.

use crate::patch_ui::theme as th;
use eframe::egui::{self, Color32, FontFamily, FontId, Pos2, Rect, Response, Sense, Stroke, TextStyle, Ui, Vec2, Widget, WidgetText};
use std::ops::RangeInclusive;

/// What a selected tab, toggle button or slider fill is drawn in: a light grey pill (dark text on
/// it, as on a module's header).
pub const PILL: Color32 = Color32::from_rgb(206, 208, 213);
/// A field's colour when hovered / pressed.
const FIELD_HOVER: Color32 = Color32::from_rgb(33, 34, 38);
const FIELD_PRESS: Color32 = Color32::from_rgb(42, 44, 49);

/// egui's visuals, spacing and text sizes for the look (text sizes scaled to the font in use, as
/// the patch bay's: every font at Hack's x-height). At startup and when the font changes.
pub fn style(ctx: &egui::Context) {
    ctx.all_styles_mut(|s| {
        let r = egui::CornerRadius::same(5);
        let vis = &mut s.visuals;
        vis.dark_mode = true;
        vis.override_text_color = None;
        vis.panel_fill = th::BODY;
        vis.window_fill = th::BODY;
        vis.extreme_bg_color = Color32::from_rgb(10, 10, 12);
        vis.faint_bg_color = Color32::from_rgb(23, 24, 27);
        vis.code_bg_color = th::FIELD;
        vis.window_stroke = Stroke::new(1.0, th::EDGE);
        vis.window_shadow = egui::epaint::Shadow::NONE;
        vis.popup_shadow = egui::epaint::Shadow::NONE;
        vis.window_corner_radius = egui::CornerRadius::same(8);
        vis.menu_corner_radius = egui::CornerRadius::same(6);
        vis.slider_trailing_fill = true;
        vis.handle_shape = egui::style::HandleShape::Circle;
        vis.hyperlink_color = Color32::from_rgb(120, 170, 255);
        vis.warn_fg_color = Color32::from_rgb(255, 176, 46);
        vis.error_fg_color = Color32::from_rgb(255, 96, 96);
        vis.selection.bg_fill = PILL;
        vis.selection.stroke = Stroke::new(1.0, th::HEAD_TEXT);
        let w = &mut vis.widgets;
        // labels, separators, frames
        w.noninteractive.bg_fill = th::BODY;
        w.noninteractive.weak_bg_fill = th::BODY;
        w.noninteractive.bg_stroke = Stroke::new(1.0, th::EDGE);
        w.noninteractive.fg_stroke = Stroke::new(1.0, Color32::from_rgb(190, 192, 198));
        w.noninteractive.corner_radius = r;
        // buttons, fields (weak_bg_fill), a slider's rail, a check box (bg_fill)
        w.inactive.weak_bg_fill = th::FIELD;
        w.inactive.bg_fill = th::TRACK;
        w.inactive.bg_stroke = Stroke::new(1.0, th::FIELD_EDGE);
        w.inactive.fg_stroke = Stroke::new(1.5, th::TEXT);
        w.inactive.corner_radius = r;
        w.inactive.expansion = 0.0;
        w.hovered.weak_bg_fill = FIELD_HOVER;
        w.hovered.bg_fill = Color32::from_rgb(72, 74, 80);
        w.hovered.bg_stroke = Stroke::new(1.0, th::TEXT_DIM);
        w.hovered.fg_stroke = Stroke::new(1.5, Color32::WHITE);
        w.hovered.corner_radius = r;
        w.hovered.expansion = 0.0;
        w.active.weak_bg_fill = FIELD_PRESS;
        w.active.bg_fill = Color32::from_rgb(92, 94, 100);
        w.active.bg_stroke = Stroke::new(1.0, th::TEXT);
        w.active.fg_stroke = Stroke::new(1.5, Color32::WHITE);
        w.active.corner_radius = r;
        w.active.expansion = 0.0;
        w.open = w.hovered;
        // a little more air; fields as tall as the patch bay's
        s.spacing.item_spacing = Vec2::new(8.0, 5.0);
        s.spacing.button_padding = Vec2::new(8.0, 3.0);
        s.spacing.interact_size.y = 20.0;
        s.spacing.slider_rail_height = 4.0;
        // text: the patch bay's font everywhere (`install_fonts`), at its x-height
        let k = th::scaled(1.0);
        for (style, size, fam) in [
            (TextStyle::Small, 10.0, FontFamily::Proportional),
            (TextStyle::Body, 12.0, FontFamily::Proportional),
            (TextStyle::Button, 12.0, FontFamily::Proportional),
            (TextStyle::Monospace, 12.0, FontFamily::Monospace),
            (TextStyle::Heading, 14.5, FontFamily::Proportional),
        ] {
            s.text_styles.insert(style, FontId::new(size * k, fam));
        }
    });
}

/// A drop-down's mark (for `ComboBox::icon`): the patch bay's chevron, pointing up while open.
pub fn chevron(ui: &Ui, rect: Rect, visuals: &egui::style::WidgetVisuals, open: bool) {
    let c = rect.center();
    let d = if open { -1.0 } else { 1.0 };
    let pts = vec![c + Vec2::new(-3.5, -1.8 * d), c + Vec2::new(0.0, 1.8 * d), c + Vec2::new(3.5, -1.8 * d)];
    ui.painter().add(egui::Shape::line(pts, Stroke::new(1.4, visuals.fg_stroke.color)));
}

/// The width a row can take: what is left of the line that can be seen (a scroll area's
/// available width can be endless: a row that took it widened its panel to the whole window).
/// In a scroll area the row stops short of its scroll bar, which egui draws over the content's
/// right edge (it hid the value fields' right edges).
pub fn row_width(ui: &Ui) -> f32 {
    let bar = if ui.stack().iter().any(|s| s.kind() == Some(egui::UiKind::ScrollArea)) { 12.0 } else { 0.0 };
    (ui.available_width().min(ui.clip_rect().right() - ui.cursor().left()) - bar).max(120.0)
}

/// The widest a settings list's row is drawn (a longer track is no finer to use; the receiver
/// column's rows take its whole width, as in the look's mock-up).
pub const LIST_MAX: f32 = 720.0;

/// A settings list's row width here: what is left of the line, at most `LIST_MAX`.
pub fn list_width(ui: &Ui) -> f32 {
    row_width(ui).min(LIST_MAX)
}

/// The width of a row's name column in a row `w` wide: the tracks and fields of a list start at
/// the same place.
pub fn name_width(w: f32) -> f32 {
    (w * 0.42).clamp(90.0, 260.0)
}

/// The words of a row's name laid out `w` wide: a name longer than that goes on to a second line,
/// past the second "…" (the whole name shows when the pointer is on the row).
fn name_galley(ui: &Ui, text: WidgetText, w: f32) -> std::sync::Arc<egui::Galley> {
    let wrap = egui::text::TextWrapping { max_width: w, max_rows: 2, break_anywhere: false, overflow_character: Some('…') };
    text.into_galley_impl(ui.ctx(), ui.style(), wrap, TextStyle::Body.into(), egui::Align::Center)
}

/// A row's height for its name `g` (one line: as tall as a field; two: the two lines and a
/// little air).
fn row_height(g: Option<&egui::Galley>) -> f32 {
    g.map_or(22.0, |g| (g.size().y + 6.0).max(22.0))
}

/// Draws a row's name `g` from `x`, its lines centred on `y` (one line: the middle of its
/// capitals on `y`, as all the look's words).
fn paint_name(ui: &Ui, clip: Rect, g: std::sync::Arc<egui::Galley>, x: f32, y: f32, col: Color32) {
    let pitch = if g.rows.len() > 1 { g.rows[1].pos.y - g.rows[0].pos.y } else { 0.0 };
    let n = g.rows.len().max(1) as f32;
    let size = ui.style().text_styles[&TextStyle::Body].size;
    let at = th::mid_pos(&g, Pos2::new(x, y - 0.5 * (n - 1.0) * pitch), egui::Align::Min, size);
    let p = ui.painter();
    p.with_clip_rect(clip.intersect(p.clip_rect())).galley(at, g, col);
}

/// A row's name colour (brighter while the pointer is on the row).
fn name_col(hovered: bool) -> Color32 {
    if hovered {
        th::TEXT
    } else {
        Color32::from_rgb(170, 172, 178)
    }
}

/// A settings row whose control is not a slider (a drop-down): its name on the left, as a
/// slider's, the control in the rest of the row, where the sliders' tracks start. `add` gets a
/// `Ui` that holds the control and the control's width; its result is returned.
pub fn named_row<R>(ui: &mut Ui, w: f32, label: &str, add: impl FnOnce(&mut Ui, f32) -> R) -> R {
    let name_w = name_width(w);
    let g = name_galley(ui, label.into(), name_w);
    let elided = g.elided;
    let h = row_height(Some(&g));
    let (rect, resp) = ui.allocate_exact_size(Vec2::new(w, h), Sense::hover());
    let name_r = Rect::from_min_size(rect.min, Vec2::new(name_w, h));
    if ui.is_rect_visible(rect) {
        paint_name(ui, name_r, g, name_r.min.x, name_r.center().y, name_col(resp.hovered()));
    }
    if elided {
        resp.on_hover_text(label);
    }
    let field = Rect::from_min_max(Pos2::new(name_r.max.x + 8.0, rect.min.y), rect.max);
    let mut child = ui.new_child(egui::UiBuilder::new().max_rect(field).layout(egui::Layout::left_to_right(egui::Align::Center)));
    // (a field in a menu keeps its look: egui's menus draw buttons clear, without edges — the
    // field takes the program's style back)
    if in_menu(ui) {
        child.set_style(ui.ctx().global_style());
    }
    add(&mut child, field.width())
}

/// Is `ui` in a menu (or another popup)?
fn in_menu(ui: &Ui) -> bool {
    ui.stack().iter().any(|s| matches!(s.kind(), Some(egui::UiKind::Menu) | Some(egui::UiKind::Popup)))
}

/// A settings row choosing one of `options` (value, its words) in a drop-down (in place of a row
/// of radio buttons): its name on the left, the chosen option's words in the field. In a menu the
/// field opens a sub-menu instead: egui keeps one drop-down open at a time, and a drop-down
/// opened from a menu took the menu's place — both closed. The response is marked changed when
/// another option is chosen.
pub fn choice_row<T: PartialEq + Clone>(ui: &mut Ui, w: f32, id: impl egui::AsIdSalt, label: &str, value: &mut T, options: &[(T, String)]) -> Response {
    let before = value.clone();
    let shown = options.iter().find(|(v, _)| v == value).map_or("?", |(_, t)| t.as_str()).to_string();
    let menu = in_menu(ui);
    let mut r = named_row(ui, w, label, |ui, fw| {
        let pick = |ui: &mut Ui| {
            // (one line each: a sub-menu keeps the width it first measured — another font's
            // wider words wrapped)
            ui.style_mut().wrap_mode = Some(egui::TextWrapMode::Extend);
            for (v, t) in options {
                ui.selectable_value(value, v.clone(), t.as_str());
            }
        };
        if menu {
            let b = egui::Button::new(egui::RichText::new(shown)).right_text(egui::containers::menu::SubMenuButton::arrow_atom(None)).min_size(Vec2::new(fw, 20.0));
            egui::containers::menu::SubMenuButton::from_button(b).ui(ui, pick).0
        } else {
            egui::ComboBox::from_id_salt(id).icon(chevron).width(fw).truncate().selected_text(shown).show_ui(ui, pick).response
        }
    });
    if *value != before {
        r.mark_changed();
    }
    r
}

/// A settings group's heading: its name in small dim capitals, a hairline after it.
pub fn group_heading(ui: &mut Ui, text: &str) {
    ui.add_space(6.0);
    let w = row_width(ui);
    let (r, _) = ui.allocate_exact_size(Vec2::new(w, 16.0), Sense::hover());
    let f = th::mono(10.0);
    let g = ui.painter().layout_no_wrap(text.to_uppercase(), f.clone(), th::TEXT_DIM);
    let gw = g.size().x;
    let at = th::mid_pos(&g, Pos2::new(r.min.x, r.center().y), egui::Align::Min, f.size);
    ui.painter().galley(at, g, th::TEXT_DIM);
    ui.painter().line_segment([Pos2::new(r.min.x + gw + 8.0, r.center().y), Pos2::new(r.max.x, r.center().y)], Stroke::new(1.0, th::EDGE));
}

/// The colour between two (t = 0: `a`, 1: `b`).
fn mix(a: Color32, b: Color32, t: f32) -> Color32 {
    th::mix(a, b, t)
}

/// A switch 22 × 12 (times `k`) centred on `c`, its thumb at `t` (0 off … 1 on).
fn pill(p: &egui::Painter, c: Pos2, t: f32, k: f32) {
    let r = Rect::from_center_size(c, Vec2::new(22.0 * k, 12.0 * k));
    p.rect_filled(r, 6.0 * k, mix(th::TRACK, PILL, t));
    p.circle_filled(Pos2::new(r.min.x + (6.0 + t * 10.0) * k, c.y), 4.5 * k, mix(th::TEXT_DIM, th::HEAD_TEXT, t));
}

/// An on / off setting inline (in place of `Ui::checkbox`, the same call): a switch, then its
/// words.
pub fn toggle(ui: &mut Ui, on: &mut bool, text: impl Into<WidgetText>) -> Response {
    toggle_k(ui, on, text, 1.0)
}

/// (v0.8.151) `toggle` with its switch `k` times its size (the top bar's, which scales with the
/// window).
pub fn toggle_k(ui: &mut Ui, on: &mut bool, text: impl Into<WidgetText>, k: f32) -> Response {
    let text: WidgetText = text.into();
    let galley = text.into_galley(ui, Some(egui::TextWrapMode::Extend), f32::INFINITY, TextStyle::Body);
    let w = 22.0 * k + if galley.size().x > 0.0 { 8.0 * k + galley.size().x } else { 0.0 };
    let (rect, mut resp) = ui.allocate_exact_size(Vec2::new(w, ui.spacing().interact_size.y.max(galley.size().y)), Sense::click());
    if resp.clicked() {
        *on = !*on;
        resp.mark_changed();
    }
    resp.widget_info(|| egui::WidgetInfo::selected(egui::Role::CheckBox, ui.is_enabled(), *on, galley.text()));
    if ui.is_rect_visible(rect) {
        let t = ui.ctx().animate_bool_with_time(resp.id, *on, 0.12);
        let p = ui.painter();
        pill(p, Pos2::new(rect.min.x + 11.0 * k, rect.center().y), t, k);
        let col = if !ui.is_enabled() {
            th::TEXT_DIM
        } else if resp.hovered() || *on {
            th::TEXT
        } else {
            Color32::from_rgb(170, 172, 178)
        };
        let at = th::mid_pos(&galley, Pos2::new(rect.min.x + 30.0 * k, rect.center().y), egui::Align::Min, ui.style().text_styles[&TextStyle::Body].size);
        p.galley(at, galley, col);
    }
    resp
}

/// `toggle` as a widget (in place of `egui::Checkbox`, for `Ui::add_enabled` and the like).
pub struct Toggle<'a> {
    on: &'a mut bool,
    text: WidgetText,
}

impl<'a> Toggle<'a> {
    pub fn new(on: &'a mut bool, text: impl Into<WidgetText>) -> Self {
        Toggle { on, text: text.into() }
    }
}

impl Widget for Toggle<'_> {
    fn ui(self, ui: &mut Ui) -> Response {
        toggle(ui, self.on, self.text)
    }
}

/// An on / off setting in a settings list: an outlined field `w` wide with its name on the left
/// and a switch on the right (as a module face's).
pub fn switch_row(ui: &mut Ui, on: &mut bool, label: &str, w: f32) -> Response {
    let (rect, mut resp) = ui.allocate_exact_size(Vec2::new(w, 22.0), Sense::click());
    if resp.clicked() {
        *on = !*on;
        resp.mark_changed();
    }
    resp.widget_info(|| egui::WidgetInfo::selected(egui::Role::CheckBox, ui.is_enabled(), *on, label));
    if ui.is_rect_visible(rect) {
        let t = ui.ctx().animate_bool_with_time(resp.id, *on, 0.12);
        let p = ui.painter();
        let fr = rect.shrink2(Vec2::new(0.0, 1.0));
        th::field(p, fr, resp.hovered());
        // (the list's text size: as a slider's name)
        let f = ui.style().text_styles[&TextStyle::Body].clone();
        let shown = th::fit(p, label, f.clone(), fr.width() - 44.0);
        let cut = shown != label;
        th::text_mid(p, Pos2::new(fr.min.x + 8.0, fr.center().y), egui::Align::Min, shown, f, if *on { th::TEXT } else { Color32::from_rgb(170, 172, 178) });
        pill(p, Pos2::new(fr.max.x - 17.0, fr.center().y), t, 1.0);
        // (a name cut short: the whole of it under the pointer)
        if cut {
            resp = resp.on_hover_text(label);
        }
    }
    resp
}

/// A slider row's name column in a row `w` wide with a value field `val_w` wide: `name_width`,
/// narrower in a narrow row so that the track keeps 40 points (a panel dragged narrow left the
/// track no width: a slider that could not be dragged).
fn list_name_w(w: f32, val_w: f32) -> f32 {
    name_width(w).min(w - val_w - 60.0).max(40.0)
}

/// A list row's value field width: a value and its unit in 10 characters.
const VAL_W: f32 = 84.0;

/// The decimals a step of `s` needs to show (1: 0, 0.5: 1, 0.25: 2; at most 6).
fn step_decimals(s: f64) -> usize {
    (0..=6usize)
        .find(|&d| {
            let k = s.abs() * 10f64.powi(d as i32);
            (k - k.round()).abs() < 1e-6 * k.max(1.0)
        })
        .unwrap_or(6)
}

/// `v` with as many of the decimals `dec` allows as leave it within `n` characters (fewer
/// decimals for a long value, so it fits its field; the whole number part is always kept).
fn fit_number(v: f64, dec: RangeInclusive<usize>, n: usize) -> String {
    let (mut lo, mut hi) = (*dec.start(), *dec.end());
    loop {
        let s = egui::emath::format_with_decimals_in_range(v, lo..=hi);
        if s.chars().count() <= n || hi == 0 {
            return s;
        }
        hi -= 1;
        lo = lo.min(hi);
    }
}

/// A slider in the look, in place of `egui::Slider` (the same builder calls): in a list, the
/// setting's name on the left, a track filled to the value with a round white thumb, the value in
/// a field on the right (drag it, or click to type); in a row of other widgets, the track, the
/// value, then the name. Drag on the track to set the value; a double-click is left to the caller
/// (the settings lists reset to the default).
pub struct Slider<'a> {
    get_set: Box<dyn 'a + FnMut(Option<f64>) -> f64>,
    range: RangeInclusive<f64>,
    integral: bool,
    text: WidgetText,
    log: bool,
    decimals: Option<usize>,
    suffix: String,
    step: Option<f64>,
    show_value: bool,
    formatter: Option<Box<dyn 'a + Fn(f64, RangeInclusive<usize>) -> String>>,
    parser: Option<Box<dyn 'a + Fn(&str) -> Option<f64>>>,
    /// (v0.8.151) in a row of widgets, its sizes times this (the top bar's, which scales with the
    /// window)
    scale: f32,
    /// (v0.8.155) in a row of widgets, values its field is as wide as from the start
    widest: Vec<String>,
    /// (v0.8.165) the glide's time constant (s): the value follows the hand with this lag, as the
    /// patch bay's knobs (`glide`); None: straight to the pointer
    glide: Option<f32>,
}

/// (v0.8.165) A slider gliding after the hand (`Slider::glide`): where the hand put it (`target`,
/// 0 … 1 on the track), where it is (`pos`) and its velocity, the value last written (a change
/// made elsewhere ends the glide) and whether the value field's drag moves it (the field then
/// shows where the hand is).
#[derive(Clone, Copy, Debug)]
struct SliderGlide {
    target: f64,
    pos: f64,
    vel: f64,
    written: f64,
    by_field: bool,
}

impl SliderGlide {
    /// One step of a critically damped spring towards the target (time constant `tau` s), the
    /// knobs' (`patch_ui::KnobAnim`): no overshoot, eased in and out. True while still moving.
    fn step(&mut self, dt: f64, tau: f64) -> bool {
        if tau <= 1e-4 {
            self.pos = self.target;
            self.vel = 0.0;
            return false;
        }
        let w = 1.0 / tau;
        // exact solution over dt (stable for any frame time)
        let x = self.pos - self.target;
        let e = (-w * dt).exp();
        let c = self.vel + w * x;
        self.pos = self.target + (x + c * dt) * e;
        self.vel = (c - w * (x + c * dt)) * e;
        let moving = (self.pos - self.target).abs() > 1e-6 || self.vel.abs() > 1e-5;
        if !moving {
            self.pos = self.target;
            self.vel = 0.0;
        }
        moving
    }
}

impl<'a> Slider<'a> {
    pub fn new<Num: egui::emath::Numeric>(value: &'a mut Num, range: RangeInclusive<Num>) -> Self {
        let range = range.start().to_f64()..=range.end().to_f64();
        Slider {
            get_set: Box::new(move |v: Option<f64>| {
                if let Some(v) = v {
                    *value = Num::from_f64(v);
                }
                value.to_f64()
            }),
            range,
            integral: Num::INTEGRAL,
            text: WidgetText::default(),
            log: false,
            decimals: None,
            suffix: String::new(),
            step: None,
            show_value: true,
            formatter: None,
            parser: None,
            scale: 1.0,
            widest: Vec::new(),
            glide: None,
        }
    }
    pub fn text(mut self, text: impl Into<WidgetText>) -> Self {
        self.text = text.into();
        self
    }
    pub fn logarithmic(mut self, log: bool) -> Self {
        self.log = log;
        self
    }
    pub fn fixed_decimals(mut self, n: usize) -> Self {
        self.decimals = Some(n);
        self
    }
    /// (egui's: rounds to "nice" values while dragging; the track here sets what it is dragged
    /// to)
    pub fn smart_aim(self, _on: bool) -> Self {
        self
    }
    pub fn suffix(mut self, s: impl ToString) -> Self {
        self.suffix = s.to_string();
        self
    }
    pub fn step_by(mut self, step: f64) -> Self {
        self.step = (step > 0.0).then_some(step);
        self
    }
    pub fn show_value(mut self, show: bool) -> Self {
        self.show_value = show;
        self
    }
    pub fn custom_formatter(mut self, f: impl 'a + Fn(f64, RangeInclusive<usize>) -> String) -> Self {
        self.formatter = Some(Box::new(f));
        self
    }
    pub fn custom_parser(mut self, f: impl 'a + Fn(&str) -> Option<f64>) -> Self {
        self.parser = Some(Box::new(f));
        self
    }

    /// (v0.8.165) The value glides after the hand — the track's press and drag, the value field's
    /// drag — with time constant `tau` seconds, as the patch bay's knobs do (their Knob glide
    /// setting; 0: straight to the pointer). A value typed in, or changed elsewhere, takes at
    /// once.
    pub fn glide(mut self, tau: f32) -> Self {
        self.glide = Some(tau.max(0.0));
        self
    }

    /// (v0.8.151) In a row of widgets: its height, field, track and thumb `k` times their size
    /// (the track's length is the style's `slider_width`, the value's font the style's).
    pub fn scale(mut self, k: f32) -> Self {
        self.scale = k;
        self
    }

    /// (v0.8.155) In a row of widgets: the value field as wide as each of `texts` written in it
    /// (the widest values its formatter writes) from the start — it does not widen, moving what
    /// comes after it, the first time the value reaches one of them.
    pub fn widest(mut self, texts: &[&str]) -> Self {
        self.widest = texts.iter().map(|t| t.to_string()).collect();
        self
    }

    /// Where `v` sits on the track (0 … 1; on a logarithmic slider by its logarithm).
    fn t_of(&self, v: f64) -> f64 {
        let (a, b) = (*self.range.start(), *self.range.end());
        if b == a {
            return 0.0;
        }
        if self.log && a > 0.0 && b > 0.0 {
            (v.max(a.min(b)).ln() - a.ln()) / (b.ln() - a.ln())
        } else {
            (v - a) / (b - a)
        }
    }
    /// The value at `t` on the track (0 … 1), on the step and a whole number where asked.
    fn value_at(&self, t: f64) -> f64 {
        let (a, b) = (*self.range.start(), *self.range.end());
        let t = t.clamp(0.0, 1.0);
        let mut v = if self.log && a > 0.0 && b > 0.0 { (a.ln() + t * (b.ln() - a.ln())).exp() } else { a + t * (b - a) };
        if let Some(s) = self.step {
            v = a + ((v - a) / s).round() * s;
        }
        if self.integral {
            v = v.round();
        }
        v.clamp(a.min(b), a.max(b))
    }
}

impl Widget for Slider<'_> {
    fn ui(mut self, ui: &mut Ui) -> Response {
        // ((v0.8.153) the inspector's rows are `settings_ui`'s now: no set width any more)
        let list = !ui.layout().is_horizontal();
        // (a row of widgets' sizes times `scale`; a list's as they are)
        let k = if list { 1.0 } else { self.scale };
        // the value field: as wide as the widest value shown so far, at least `VAL_W` in a list
        // (kept under the list's id: every row's field the same width, so they line up; a list
        // whose values and units need more widens all its fields, up to a third of the row) or 74
        // in a row of widgets (kept under the id the slider is about to get). It never narrows:
        // what comes after it keeps its place.
        let vw_id = if list { ui.scope_id().with("value column") } else { ui.next_auto_id().with("value width") };
        // (kept at scale 1: a scaled slider's field follows its scale both ways)
        let seen = if self.show_value { ui.data(|d| d.get_temp::<f32>(vw_id)).unwrap_or(0.0) * k } else { 0.0 };
        let text = std::mem::take(&mut self.text);
        let full = text.text().to_string();
        // the row's width and its name: in a list the name in its column (on to a second line
        // when longer); in a row of widgets the name after the value, as long as it is
        let (w, galley, val_w) = if list {
            let w = list_width(ui);
            let val_w = if self.show_value { seen.max(VAL_W).min((w / 3.0).max(VAL_W)) } else { 0.0 };
            (w, (!text.is_empty()).then(|| name_galley(ui, text, list_name_w(w, val_w))), val_w)
        } else {
            // (the widest values given, in the value's font, with egui's margins on both sides —
            // whole points, as egui rounds them)
            let font = ui.style().text_styles.get(&ui.style().drag_value_text_style).cloned().unwrap_or_else(|| FontId::monospace(12.0));
            let pad = 2.0 * ui.spacing().button_padding.x.round();
            let widest = self.widest.iter().map(|t| ui.fonts_mut(|f| f.layout_no_wrap(t.clone(), font.clone(), Color32::WHITE)).size().x.ceil() + pad).fold(0.0, f32::max);
            let val_w = if self.show_value { seen.max(74.0 * k).max(widest) } else { 0.0 };
            let g = (!text.is_empty()).then(|| text.into_galley(ui, Some(egui::TextWrapMode::Extend), f32::INFINITY, TextStyle::Body));
            let text_w = g.as_ref().map_or(0.0, |g| g.size().x);
            (ui.spacing().slider_width + val_w + if text_w > 0.0 { 8.0 * k + text_w } else { 0.0 } + 8.0 * k, g, val_w)
        };
        let elided = galley.as_ref().is_some_and(|g| g.elided);
        let h = if list { row_height(galley.as_deref()) } else { 22.0 * k };
        let (rect, mut resp) = ui.allocate_exact_size(Vec2::new(w, h), Sense::hover());
        // where each part goes: a list's name on the left, else the name last (the value field
        // and the track 22 tall, centred on the row)
        let mid = rect.center().y;
        let (name_r, track_r, val_r) = if list {
            let name_w = if galley.is_some() { list_name_w(w, val_w) } else { 0.0 };
            let name_r = Rect::from_min_size(rect.min, Vec2::new(name_w, h));
            let val_r = Rect::from_min_max(Pos2::new(rect.max.x - val_w, mid - 10.0), Pos2::new(rect.max.x, mid + 10.0));
            let track = Rect::from_min_max(Pos2::new(name_r.max.x + if name_w > 0.0 { 8.0 } else { 6.0 }, mid - 11.0), Pos2::new(val_r.min.x - 12.0, mid + 11.0));
            (name_r, track, val_r)
        } else {
            let track = Rect::from_min_size(Pos2::new(rect.min.x + 6.0 * k, rect.min.y), Vec2::new(ui.spacing().slider_width - 6.0 * k, h));
            let val_r = Rect::from_min_size(Pos2::new(track.max.x + 10.0 * k, rect.min.y + k), Vec2::new(val_w, h - 2.0 * k));
            let name_r = Rect::from_min_max(Pos2::new(val_r.max.x + 8.0 * k, rect.min.y), Pos2::new(rect.max.x, rect.max.y));
            (name_r, track, val_r)
        };
        // the track: press or drag sets the value where the pointer is — (v0.8.165) or, gliding,
        // where the value glides to
        let tr = ui.interact(track_r.expand2(Vec2::new(6.0 * k, 0.0)), resp.id.with("track"), Sense::click_and_drag());
        let cur = (self.get_set)(None);
        // (the glide, kept under the slider's id; a change made elsewhere — a value typed in, a
        // button, a preset — ends it)
        let gid = resp.id.with("glide");
        let mut gl = self.glide.and_then(|_| ui.data(|d| d.get_temp::<SliderGlide>(gid))).filter(|g| g.written == cur);
        if tr.is_pointer_button_down_on() {
            if let Some(pp) = tr.interact_pointer_pos() {
                let t = (((pp.x - track_r.min.x) / track_r.width().max(1.0)) as f64).clamp(0.0, 1.0);
                if self.glide.is_some() {
                    let pos = self.t_of(cur).clamp(0.0, 1.0);
                    let g = gl.get_or_insert(SliderGlide { target: t, pos, vel: 0.0, written: cur, by_field: false });
                    g.target = t;
                    g.by_field = false;
                } else {
                    let v = self.value_at(t);
                    if v != cur {
                        (self.get_set)(Some(v));
                        resp.mark_changed();
                    }
                }
            }
        }
        // (one step of the glide, the value where it has got to)
        if let (Some(tau), Some(g)) = (self.glide, gl.as_mut()) {
            let dt = ui.input(|i| i.stable_dt).clamp(0.0, 0.1) as f64;
            let moving = g.step(dt, tau as f64);
            let v = self.value_at(g.pos);
            if v != cur {
                (self.get_set)(Some(v));
                resp.mark_changed();
            }
            g.written = (self.get_set)(None);
            if moving {
                ui.ctx().request_repaint();
            } else {
                gl = None;
            }
        }
        let hov = tr.hovered() || tr.dragged() || resp.hovered();
        // the value: egui's drag value in the look's field (drag it, or click to type), in a Ui of
        // its own (it moves nothing after it). In a list the value is written to fit its field,
        // right-aligned (fewer decimals when it is long) and never widens the row: a row wider
        // than its panel widened the panel a little more every frame. In a row of widgets the
        // field is as wide as the widest value it has shown (it never shrinks: what comes after
        // it keeps its place).
        if self.show_value {
            // (dragging the value moves it as fast as the thumb on the track, as egui's slider —
            // the value's decimals follow from that speed, as egui's slider's do)
            // ((v0.8.165) gliding, what the field sets waits in `pending`: dragged, it moves the
            // glide's target — the field shows the target while it does, where the hand is —,
            // typed in, it takes at once)
            let v = (self.get_set)(None);
            let shown = match gl {
                Some(g) if g.by_field => self.value_at(g.target),
                _ => v,
            };
            let (a, b) = (*self.range.start(), *self.range.end());
            let px = track_r.width().max(1.0) as f64;
            let speed = if self.log && a > 0.0 && b > 0.0 { shown.abs().max(a.min(b)) * (b / a).ln().abs() / px } else { (b - a).abs() / px }.max(1e-12);
            let pending = std::cell::Cell::new(None::<f64>);
            let gliding = self.glide.is_some();
            let mut dv = egui::DragValue::from_get_set(|nv| match nv {
                Some(x) if gliding => {
                    pending.set(Some(x));
                    x
                }
                Some(x) => (self.get_set)(Some(x)),
                None => pending.get().unwrap_or(if gliding { shown } else { (self.get_set)(None) }),
            })
            .range(a.min(b)..=a.max(b))
            .speed(speed)
            .min_size(val_r.size())
            .clip_text(list);
            if !self.suffix.is_empty() {
                dv = dv.suffix(self.suffix.clone());
            }
            // (a whole number shows none, a stepped value its step's: egui's drag value, given
            // the value as a float, would add decimals from the drag speed — "1.0" lines. Any
            // other value gets egui's decimals from the drag speed, as egui's slider: a range of
            // 0.0001 … 0.0015 shows "0.000500", not "0.000")
            if let Some(d) = self.decimals {
                dv = dv.fixed_decimals(d);
            } else if self.integral {
                dv = dv.fixed_decimals(0);
            } else if let Some(st) = self.step {
                dv = dv.fixed_decimals(step_decimals(st));
            }
            match self.formatter.take() {
                Some(f) => dv = dv.custom_formatter(f),
                None if list => {
                    // the characters the field holds (the font is monospaced), less the unit's
                    let font = ui.style().text_styles.get(&ui.style().drag_value_text_style).cloned().unwrap_or_else(|| FontId::monospace(12.0));
                    let cw = ui.fonts_mut(|f| f.glyph_width(&font, '0')).max(1.0);
                    let room = ((val_r.width() - 2.0 * ui.spacing().button_padding.x) / cw).floor().max(1.0) as usize;
                    let n = room.saturating_sub(self.suffix.chars().count()).max(1);
                    dv = dv.custom_formatter(move |v, dec| fit_number(v, dec, n));
                }
                None => {}
            }
            if let Some(f) = self.parser.take() {
                dv = dv.custom_parser(f);
            }
            let layout = egui::Layout::top_down(if list { egui::Align::Max } else { egui::Align::Min });
            // the field drawn here (egui's button frame is off in menus): under the value, its
            // edge lighter under the pointer, and while typing a light ring over egui's text field
            let bg = ui.painter().add(egui::Shape::Noop);
            let mut vu = ui.new_child(egui::UiBuilder::new().max_rect(val_r).layout(layout));
            // (egui's frame kept for its margins — the value sits inside the field's padding —
            // but drawn clear: the field under it is this one)
            let v = vu.visuals_mut();
            v.button_frame = true;
            for wv in [&mut v.widgets.inactive, &mut v.widgets.hovered, &mut v.widgets.active] {
                wv.weak_bg_fill = Color32::TRANSPARENT;
                wv.bg_stroke = Stroke::NONE;
            }
            if list {
                vu.set_clip_rect(val_r.expand(1.0).intersect(ui.clip_rect()));
            }
            let vr = vu.add(dv);
            let fr = if list { val_r } else { vr.rect.union(val_r) };
            let edge = if !ui.is_enabled() {
                th::EDGE
            } else if vr.hovered() || vr.dragged() {
                th::TEXT_DIM
            } else {
                th::FIELD_EDGE
            };
            ui.painter().set(bg, egui::epaint::RectShape::new(fr, 5.0 * k, th::FIELD, Stroke::new(1.0, edge), egui::StrokeKind::Inside));
            // (typing: egui's own test — the response's `has_focus` also wants the window to
            // have the system's focus)
            if ui.memory(|m| m.has_focus(vr.id)) {
                ui.painter().rect_stroke(fr, 5.0 * k, Stroke::new(1.0, th::TEXT), egui::StrokeKind::Inside);
            }
            // (a value wider than its field: the field (in a list, the list's) widens from the
            // next frame)
            if vr.rect.width() > val_w + 0.5 {
                ui.data_mut(|d| d.insert_temp(vw_id, vr.rect.width().max(seen) / k));
                ui.ctx().request_repaint();
            }
            // ((v0.8.165) the field's drag moves the glide's target; a value typed in takes at
            // once and ends the glide)
            if let Some(x) = pending.get() {
                let now = (self.get_set)(None);
                if vr.dragged() {
                    let pos = self.t_of(now).clamp(0.0, 1.0);
                    let g = gl.get_or_insert(SliderGlide { target: pos, pos, vel: 0.0, written: now, by_field: true });
                    g.target = self.t_of(x).clamp(0.0, 1.0);
                    g.by_field = true;
                    ui.ctx().request_repaint();
                } else {
                    if x != now {
                        (self.get_set)(Some(x));
                        resp.mark_changed();
                    }
                    gl = None;
                }
            } else if let Some(g) = gl.as_mut() {
                // (let go of: the field shows the value again)
                g.by_field &= vr.dragged();
            }
            resp = resp.union(vr);
        }
        // the name, the track and the thumb, where the value is now
        let v = (self.get_set)(None);
        if ui.is_rect_visible(rect) {
            if let Some(g) = galley {
                paint_name(ui, name_r, g, name_r.min.x, name_r.center().y, name_col(hov));
            }
            let p = ui.painter();
            let rail = Rect::from_center_size(track_r.center(), Vec2::new(track_r.width(), 4.0 * k));
            p.rect_filled(rail, 2.0 * k, th::TRACK);
            let t = self.t_of(v).clamp(0.0, 1.0) as f32;
            let x = rail.min.x + t * rail.width();
            p.rect_filled(Rect::from_min_max(rail.min, Pos2::new(x, rail.max.y)), 2.0 * k, if ui.is_enabled() { PILL } else { th::TEXT_DIM });
            p.circle_filled(Pos2::new(x, rail.center().y), if hov { 6.0 } else { 5.0 } * k, if ui.is_enabled() { Color32::WHITE } else { th::TEXT_DIM });
        }
        // (the glide kept for the next frame, its value as written)
        if self.glide.is_some() {
            match gl {
                Some(mut g) => {
                    g.written = v;
                    ui.data_mut(|d| d.insert_temp(gid, g));
                }
                None => ui.data_mut(|d| d.remove::<SliderGlide>(gid)),
            }
        }
        // (a name cut short: the whole of it under the pointer)
        if elided {
            resp = resp.on_hover_text(full);
        }
        resp.union(tr)
    }
}

#[cfg(test)]
mod tests {
    use super::{fit_number, step_decimals};

    /// A stepped value shows its step's decimals.
    #[test]
    fn steps_set_the_decimals() {
        assert_eq!(step_decimals(1.0), 0);
        assert_eq!(step_decimals(17.0), 0);
        assert_eq!(step_decimals(0.5), 1);
        assert_eq!(step_decimals(0.25), 2);
        assert_eq!(step_decimals(0.1), 1);
    }

    /// A list's value keeps to its field: decimals go first, the whole number part never.
    #[test]
    fn long_values_lose_decimals_to_fit() {
        assert_eq!(fit_number(0.14, 3..=3, 8), "0.140");
        assert_eq!(fit_number(-12.3456, 2..=3, 5), "-12.3");
        assert_eq!(fit_number(15734.2643, 0..=3, 6), "15734");
        assert_eq!(fit_number(123456.0, 0..=3, 3), "123456");
        assert_eq!(fit_number(2.5, 0..=3, 8), "2.5");
    }

    /// (v0.8.165) A gliding slider (the speed's: logarithmic, 1/1000000 to 1, 70 ms) pressed at
    /// the middle of its track: the value eases there — between where it was and the pointer the
    /// first frame, every frame further, never past it, within 5 % (of the speed) after half a
    /// second and exactly there once the glide ends. Without the glide it is there at the press.
    #[test]
    fn a_gliding_slider_eases_to_the_pointer() {
        use eframe::egui;
        let run = |glide: bool| -> Vec<f64> {
            let ctx = egui::Context::default();
            let mut v = 1.0f64;
            let mut seen = Vec::new();
            let mut rect = egui::Rect::NOTHING;
            for frame in 0..120 {
                let mut raw = egui::RawInput {
                    screen_rect: Some(egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(800.0, 200.0))),
                    time: Some(frame as f64 / 60.0),
                    predicted_dt: 1.0 / 60.0,
                    ..Default::default()
                };
                if frame == 2 {
                    // the middle of the track: (`Slider::ui`) from 6 points in, `slider_width` − 6 long
                    let at = egui::pos2(rect.min.x + 6.0 + 0.5 * (100.0 - 6.0), rect.center().y);
                    raw.events.push(egui::Event::PointerMoved(at));
                    raw.events.push(egui::Event::PointerButton { pos: at, button: egui::PointerButton::Primary, pressed: true, modifiers: Default::default() });
                }
                let _ = ctx.run_ui(raw, |ui| {
                    ui.horizontal(|ui| {
                        let s = super::Slider::new(&mut v, 1e-6..=1.0).logarithmic(true).show_value(false);
                        let s = if glide { s.glide(0.07) } else { s };
                        rect = ui.add(s).rect;
                    });
                });
                seen.push(v);
            }
            seen
        };
        let target = 1e-3;
        let near = |a: f64, b: f64| (a.log10() - b.log10()).abs() < 1e-6;
        let direct = run(false);
        assert!(near(direct[2], target), "without the glide the press sets it: {:?}", &direct[..4]);
        let g = run(true);
        assert!(g[2] < 1.0 && g[2] > 10.0 * target, "the first frame on its way: {:?}", &g[..6]);
        for k in 3..120 {
            assert!(g[k] <= g[k - 1] && g[k] >= target * (1.0 - 1e-9), "frame {k}: {:?}", &g[..k + 1]);
        }
        assert!(g[32] < 1.05 * target, "half a second on: {:.4e}", g[32]);
        let there = g.iter().position(|&x| near(x, target)).expect("it gets there");
        assert!(g[there..].iter().all(|&x| x == direct[2]), "settled where the press puts it");
        eprintln!("glide, a frame at a time: {:?}; exactly there after {} frames", g[2..12].iter().map(|x| format!("{x:.2e}")).collect::<Vec<_>>(), there - 2);
    }

    /// (v0.8.165) The value field's drag glides too: dragged 40 points right over 8 frames, the
    /// value trails the drag and ends where the drag without the glide puts it.
    #[test]
    fn a_gliding_slider_field_drag_eases() {
        use eframe::egui;
        let run = |glide: bool| -> Vec<f64> {
            let ctx = egui::Context::default();
            let mut v = 1e-3f64;
            let mut seen = Vec::new();
            let mut rect = egui::Rect::NOTHING;
            for frame in 0..120 {
                let mut raw = egui::RawInput {
                    screen_rect: Some(egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(800.0, 200.0))),
                    time: Some(frame as f64 / 60.0),
                    predicted_dt: 1.0 / 60.0,
                    ..Default::default()
                };
                // the field: 10 points after the track (6 + 94), at least 74 wide
                let x0 = rect.min.x + 110.0 + 20.0;
                let y = rect.center().y;
                match frame {
                    2 => {
                        raw.events.push(egui::Event::PointerMoved(egui::pos2(x0, y)));
                        raw.events.push(egui::Event::PointerButton { pos: egui::pos2(x0, y), button: egui::PointerButton::Primary, pressed: true, modifiers: Default::default() });
                    }
                    3..=10 => raw.events.push(egui::Event::PointerMoved(egui::pos2(x0 + 5.0 * (frame - 2) as f32, y))),
                    11 => raw.events.push(egui::Event::PointerButton { pos: egui::pos2(x0 + 40.0, y), button: egui::PointerButton::Primary, pressed: false, modifiers: Default::default() }),
                    _ => {}
                }
                let _ = ctx.run_ui(raw, |ui| {
                    ui.horizontal(|ui| {
                        let s = super::Slider::new(&mut v, 1e-6..=1.0).logarithmic(true);
                        let s = if glide { s.glide(0.07) } else { s };
                        rect = ui.add(s).rect;
                    });
                });
                seen.push(v);
            }
            seen
        };
        let (direct, g) = (run(false), run(true));
        let end = direct[119];
        assert!(end > 2e-3, "the drag raised it: {:?}", &direct[..14]);
        assert!(g[10] < direct[10], "it trails the drag: {:.3e} against {:.3e}", g[10], direct[10]);
        assert!((g[119] / end - 1.0).abs() < 1e-9, "it ends where the drag put it: {:.6e} against {end:.6e}", g[119]);
        eprintln!("field drag: without the glide {:?}; with {:?}", direct[2..14].iter().map(|x| format!("{x:.2e}")).collect::<Vec<_>>(), g[2..14].iter().map(|x| format!("{x:.2e}")).collect::<Vec<_>>());
    }
}
