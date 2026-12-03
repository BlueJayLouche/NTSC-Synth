//! (v0.8.150, DECISIONS 422; v0.8.151, DECISIONS 423) The top bar, as the owner chose it from
//! five rounds of mock-ups (the branches `mock-topbar` … `mock-topbar5`): the logo; the preset
//! buttons; the starting standard and the speed, centred on the bar; the message, the readouts
//! and the view buttons at its right end — every group in its own recessed well. Its words are
//! Inter, the module titles' face: the buttons and what shows a state (the standard, the speed's
//! value, the readouts' numbers) SemiBold, the labels Regular.
//!
//! (v0.8.151) Smaller (42 points tall at the default window size, 50 before) and scaled with the
//! window: every size here is the default window's (1880 × 1040 points) times `scale` — the
//! window's size over that one's (the smaller of its width's and its height's), 60 % … 160 %,
//! in steps of 5 %. The readouts are words and coloured numbers on one line (no captions).

use super::*;
use crate::patch_ui::theme as th;
use eframe::egui::text::{LayoutJob, TextFormat, TextWrapping};
use eframe::egui::{Align, FontFamily, FontId, Layout, Painter, Pos2, Rect, Sense, Stroke, StrokeKind, UiBuilder};
use std::sync::Arc;

/// The default window (points): the bar's sizes below are its at this size.
const BASE_W: f32 = 1880.0;
const BASE_H: f32 = 1040.0;
/// The bar's row (its panel adds `MARGIN_Y` above and below), the panel's side margins.
const ROW_H: f32 = 36.0;
const MARGIN_X: f32 = 12.0;
const MARGIN_Y: f32 = 3.0;
/// A well: its inside's height (every well's: they line up), its margins, its corners, its fill.
const WELL_IN_H: f32 = 26.0;
const WELL_MX: f32 = 4.0;
const WELL_MY: f32 = 3.0;
const WELL_R: f32 = 9.0;
const WELL: Color32 = Color32::from_rgb(10, 10, 12);
/// A button: its height, its corners, its padding; an icon's box.
const BTN_H: f32 = 22.0;
const BTN_R: f32 = 4.5;
const BTN_PAD: f32 = 7.0;
const ICON: f32 = 14.0;
/// The words' sizes: buttons, labels and readouts; the speed's value field; the message; the
/// logo's box height.
const WORDS: f32 = 12.5;
const FIELD: f32 = 11.5;
const MESSAGE: f32 = 12.0;
const LOGO_H: f32 = 20.0;
/// Room between the groups.
const GAP: f32 = 10.0;
/// (v0.8.165) The speed slider's length (points, at the bar's scale): its track (this less 6)
/// takes the CRT app's Tube speed slider's rate along it — egui's logarithmic slider, 1/5000 to
/// 1 over its 100-point width less its thumb's 7.2 on each side: 85.6 points for ln 5000, the
/// speed × 1.104 a point — over this one's 1/1000000 to 1 (139 points; before, 94: × 1.158 a
/// point, half the speed in 4.7 points).
const SPEED_LEN: f32 = 145.0;
/// The speed slider's value: 1 / (1 / speed), the divisor with three figures (1/1.43×,
/// 1/14.3×, 1/143×), so it moves as smoothly as the speed does (before, a whole divisor: 1/1×,
/// 1/2×, 1/3× — the speed seemed to halve at a time).
fn speed_text(v: f64) -> String {
    if v >= 0.999 {
        return "1× real time".to_string();
    }
    let d = 1.0 / v.max(1e-9);
    match d {
        d if d < 9.995 => format!("1/{d:.2}×"),
        d if d < 99.95 => format!("1/{d:.1}×"),
        _ => format!("1/{d:.0}×"),
    }
}
/// A button's words at rest; a button under the pointer (or open), pressed, on.
const LABEL: Color32 = Color32::from_rgb(198, 200, 206);
const HOVER: Color32 = Color32::from_rgb(34, 35, 39);
const PRESS: Color32 = Color32::from_rgb(44, 46, 51);
const RAISED: Color32 = Color32::from_rgb(48, 50, 56);
/// The short upright line between the standard and the speed.
const HAIR: Color32 = Color32::from_rgb(48, 50, 55);
/// The readouts' colours: fine, near the limit, past it.
const OK: Color32 = Color32::from_rgb(92, 196, 124);
const WARN: Color32 = Color32::from_rgb(232, 182, 72);
const BAD: Color32 = Color32::from_rgb(236, 88, 78);

/// The bar's scale: the window's size over the default window's (the smaller of the width's and
/// the height's ratios), 0.6 … 1.6, in steps of 0.05 (a window being resized does not lay out the
/// bar's words at every size it passes: each step's sizes are drawn once).
pub fn scale(ctx: &egui::Context) -> f32 {
    let r = ctx.content_rect();
    let k = (r.width() / BASE_W).min(r.height() / BASE_H);
    (k.clamp(0.6, 1.6) * 20.0).round() / 20.0
}

/// The bar's panel: the program's panel fill, its margins scaled.
pub fn frame(style: &egui::Style, k: f32) -> egui::Frame {
    egui::Frame::side_top_panel(style).inner_margin(egui::Margin::symmetric((MARGIN_X * k).round() as i8, (MARGIN_Y * k).round() as i8))
}

/// Inter at `size` points, SemiBold when `bold` (the families `install_fonts` adds for the
/// module titles).
fn inter(size: f32, bold: bool) -> FontId {
    FontId::new(size, FontFamily::Name(Arc::from(if bold { "title_name" } else { "title_desc" })))
}

/// Words laid out without a colour (the painter gives it).
fn galley(ui: &egui::Ui, text: &str, font: &FontId) -> Arc<egui::Galley> {
    let job = LayoutJob::single_section(text.to_string(), TextFormat { font_id: font.clone(), color: Color32::PLACEHOLDER, ..Default::default() });
    ui.painter().layout_job(job)
}

/// A point on the screen's pixels (crisp words).
fn snap(ui: &egui::Ui, p: Pos2) -> Pos2 {
    let ppp = ui.ctx().pixels_per_point();
    Pos2::new((p.x * ppp).round() / ppp, (p.y * ppp).round() / ppp)
}

/// Words (no click; under the pointer for a hover text).
fn words(ui: &mut egui::Ui, text: &str, font: &FontId, col: Color32) -> egui::Response {
    let g = galley(ui, text, font);
    let (r, resp) = ui.allocate_exact_size(g.size(), Sense::hover());
    let at = snap(ui, r.min);
    ui.painter().galley(at, g, col);
    resp
}

/// A number in the width of `widest` (a wider number takes its own): the row does not move as
/// it changes. `right`: against the width's right end.
fn number(ui: &mut egui::Ui, text: &str, widest: &str, font: &FontId, col: Color32, right: bool) -> egui::Response {
    let g = galley(ui, text, font);
    // ((v0.8.154) each digit the widest digit's room — Inter's digits are not all as wide: a
    // number past `widest` (a CPU load over 999 %, a count past 99) changed its width, and the
    // bar's layout with it, nearly every time it changed; now only when it gains a digit)
    let dw = ('0'..='9').map(|c| galley(ui, &c.to_string(), font).size().x).fold(0.0, f32::max);
    let digits = text.chars().filter(|c| c.is_ascii_digit()).count() as f32;
    let rest: String = text.chars().filter(|c| !c.is_ascii_digit()).collect();
    let fixed = digits * dw + if rest.is_empty() { 0.0 } else { galley(ui, &rest, font).size().x };
    let w = galley(ui, widest, font).size().x.max(fixed).max(g.size().x);
    let (r, resp) = ui.allocate_exact_size(Vec2::new(w, g.size().y), Sense::hover());
    let at = snap(ui, Pos2::new(if right { r.right() - g.size().x } else { r.left() }, r.top()));
    ui.painter().galley(at, g, col);
    resp
}

/// The view buttons' icons.
#[derive(Clone, Copy)]
enum Icon {
    /// the module browser: a window with its side panel (filled while it shows)
    Modules,
    /// Patch settings: three sliders
    Settings,
}

/// An icon in an `ICON × k` box around `c`, its lines 1.4 × k wide (drawn on a 16-unit grid).
fn draw_icon(p: &Painter, ic: Icon, c: Pos2, col: Color32, on: bool, k: f32) {
    let u = ICON / 16.0 * k;
    let st = Stroke::new(1.4 * k, col);
    let v = |x: f32, y: f32| c + Vec2::new(x, y) * u;
    match ic {
        Icon::Modules => {
            p.rect_stroke(Rect::from_min_max(v(-7.0, -5.5), v(7.0, 5.5)), 1.5 * u, st, StrokeKind::Middle);
            p.line_segment([v(-2.0, -5.5), v(-2.0, 5.5)], st);
            if on {
                let r = (2.0 * u).round() as u8;
                p.rect_filled(Rect::from_min_max(v(-7.0, -5.5), v(-2.0, 5.5)), egui::CornerRadius { nw: r, sw: r, ne: 0, se: 0 }, col);
            }
        }
        Icon::Settings => {
            for (y, x) in [(-4.0f32, -2.5f32), (0.0, 2.5), (4.0, -0.5)] {
                p.line_segment([v(-7.0, y), v(7.0, y)], st);
                p.rect_filled(Rect::from_center_size(v(x, y), Vec2::new(3.0, 4.6) * u), u, col);
            }
        }
    }
}

/// How a bar button shows this frame.
#[derive(Clone, Copy, Default)]
struct Look {
    /// on (the module browser showing): a raised fill
    on: bool,
    /// its menu or list open: the fill it has under the pointer
    open: bool,
    /// a drop-down: a chevron after its words (pointing up while open)
    chevron: bool,
}

/// A bar button: its words (SemiBold) and / or an icon; a fill under the pointer, while pressed,
/// open or on; its words white then, light grey at rest. `k`: the bar's scale.
fn button(ui: &mut egui::Ui, icon: Option<Icon>, label: &str, look: Look, k: f32) -> egui::Response {
    let font = inter(WORDS * k, true);
    let g = galley(ui, label, &font);
    let has_text = !label.is_empty();
    let icon_w = if icon.is_some() { ICON * k } else { 0.0 };
    let gap = if icon.is_some() && has_text { 5.0 * k } else { 0.0 };
    let chev = if look.chevron { 12.0 * k } else { 0.0 };
    let pad = if has_text { BTN_PAD * k } else { 5.0 * k };
    let w = pad * 2.0 + icon_w + gap + if has_text { g.size().x } else { 0.0 } + chev;
    let (rect, resp) = ui.allocate_exact_size(Vec2::new(w, BTN_H * k), Sense::click());
    let hov = resp.hovered();
    let fill = if resp.is_pointer_button_down_on() {
        PRESS
    } else if hov || look.open {
        HOVER
    } else if look.on {
        RAISED
    } else {
        Color32::TRANSPARENT
    };
    let col = if hov || look.open || look.on { th::TEXT } else { LABEL };
    if fill != Color32::TRANSPARENT {
        ui.painter().rect_filled(rect, BTN_R * k, fill);
    }
    let mut x = rect.left() + pad;
    if let Some(ic) = icon {
        draw_icon(ui.painter(), ic, Pos2::new(x + icon_w / 2.0, rect.center().y), col, look.on, k);
        x += icon_w + gap;
    }
    if has_text {
        let tw = g.size().x;
        let at = snap(ui, Pos2::new(x, rect.center().y - g.size().y / 2.0));
        ui.painter().galley(at, g, col);
        x += tw;
    }
    if look.chevron {
        // (the program's drop-down mark: pointing up while open)
        let c = Pos2::new(x + 6.5 * k, rect.center().y + 0.5 * k);
        let d = if look.open { -1.0 } else { 1.0 };
        let cc = if hov || look.open { th::TEXT } else { th::TEXT_DIM };
        let pts = vec![c + Vec2::new(-3.0, -1.5 * d) * k, c + Vec2::new(0.0, 1.5 * d) * k, c + Vec2::new(3.0, -1.5 * d) * k];
        ui.painter().add(egui::Shape::line(pts, Stroke::new(1.3 * k, cc)));
    }
    resp
}

/// A short upright line between two parts of a group.
fn hairline(ui: &mut egui::Ui, k: f32) {
    let (r, _) = ui.allocate_exact_size(Vec2::new(13.0 * k, 14.0 * k), Sense::hover());
    let ppp = ui.ctx().pixels_per_point();
    let x = ((r.center().x * ppp).floor() + 0.5) / ppp;
    ui.painter().vline(x, r.y_range(), Stroke::new(1.0, HAIR));
}

/// A recessed well holding a group. (egui puts a frame at the top of the room left, not centred
/// on its row: the well is allocated as one block — centred as the buttons are — and its group
/// laid in it; its room is the group's width as the frame before measured it, (v0.8.155) the
/// well itself painted once the group is laid out, as wide as the group is now.)
fn well<R>(ui: &mut egui::Ui, key: &str, k: f32, add: impl FnOnce(&mut egui::Ui) -> R) -> R {
    let id = well_id(key);
    let (mx, my) = (WELL_MX * k, WELL_MY * k);
    let w_in = ui.data(|d| d.get_temp::<f32>(id)).unwrap_or(100.0);
    let (rect, _) = ui.allocate_exact_size(Vec2::new(w_in + 2.0 * mx, (WELL_IN_H + 2.0 * WELL_MY) * k), Sense::hover());
    let bg = ui.painter().add(egui::Shape::Noop);
    let inner = rect.shrink2(Vec2::new(mx, my));
    let mut child = ui.new_child(UiBuilder::new().max_rect(inner).layout(Layout::left_to_right(Align::Center)));
    child.spacing_mut().item_spacing.x = 2.0 * k;
    let r = add(&mut child);
    let used = child.min_rect().width();
    let painted = Rect::from_min_size(rect.min, Vec2::new(used + 2.0 * mx, rect.height()));
    ui.painter().set(bg, egui::epaint::RectShape::filled(painted, WELL_R * k, WELL));
    if (used - w_in).abs() > 0.5 {
        ui.data_mut(|d| d.insert_temp(id, used));
        ui.ctx().request_repaint();
    }
    r
}

/// Where a well keeps its group's width.
fn well_id(key: &str) -> egui::Id {
    egui::Id::unique(("topbar well", key))
}

/// A well's width as its group was just measured (its margins included).
fn well_w(ui: &egui::Ui, key: &str, k: f32) -> f32 {
    ui.data(|d| d.get_temp::<f32>(well_id(key))).unwrap_or(100.0) + 2.0 * WELL_MX * k
}

/// Where the next shape painted on `ui`'s layer goes (for `shift_since`).
fn next_shape(ui: &egui::Ui) -> egui::layers::ShapeIdx {
    let layer = ui.layer_id();
    ui.ctx().graphics(|g| g.get(layer).map_or(egui::layers::ShapeIdx(0), |l| l.next_idx()))
}

/// (v0.8.155) Moves what was painted on `ui`'s layer since `first` by `dx`, before anything is
/// drawn: a group laid out where its width the frame before put it, moved to where its width now
/// puts it. What it is cut short at stays where it was; its places to click follow from the next
/// frame, which lays it out there.
fn shift_since(ui: &egui::Ui, first: egui::layers::ShapeIdx, dx: f32) {
    if dx == 0.0 {
        return;
    }
    let layer = ui.layer_id();
    ui.ctx().graphics_mut(|g| {
        let list = g.entry(layer);
        for i in first.0..list.next_idx().0 {
            list.mutate_shape(egui::layers::ShapeIdx(i), |c| c.shape.translate(Vec2::new(dx, 0.0)));
        }
    });
}

/// The CPU readouts' colour: by the peak (as the Status tab's).
fn level_col(peak: f32) -> Color32 {
    if peak < 70.0 {
        OK
    } else if peak < 90.0 {
        WARN
    } else {
        BAD
    }
}

/// The message with a file's name in place of its path ("Loaded …", "Saved …"; the whole message
/// is under the pointer).
fn short_message(m: &str) -> String {
    for pre in ["Loaded ", "Saved "] {
        if let Some(rest) = m.strip_prefix(pre) {
            let (path, tail) = match rest.split_once(" — ") {
                Some((a, b)) => (a, Some(b)),
                None => (rest, None),
            };
            let name = std::path::Path::new(path).file_name().map(|n| n.to_string_lossy().to_string()).unwrap_or_else(|| path.to_string());
            return match tail {
                Some(t) => format!("{pre}{name} — {t}"),
                None => format!("{pre}{name}"),
            };
        }
    }
    m.to_string()
}

impl App {
    /// The top bar at the bar's scale `k` (its panel's frame: `frame`). The view buttons stay at
    /// the bar's right end and the readouts before them; the centre group is centred on the bar
    /// unless the groups beside it would cover it, then moved between them. With no room for it
    /// there the centre group follows the presets and the readouts follow it, cut short before
    /// the view buttons (which stay reachable) rather than drawn over them; the message is then
    /// left out.
    pub(crate) fn top_bar(&mut self, ui: &mut egui::Ui, k: f32) {
        ui.allocate_ui_with_layout(Vec2::new(ui.available_width(), ROW_H * k), Layout::left_to_right(Align::Center), |ui| {
            ui.set_min_height(ROW_H * k);
            ui.spacing_mut().item_spacing.x = 2.0 * k;
            let row = ui.max_rect();
            // left: the logo, its version under the pointer; the preset buttons
            self.lockup.ui(ui, LOGO_H * k).on_hover_text(format!("NTSC Synth {}", option_env!("NTSC_SYNTH_VERSION").unwrap_or(env!("CARGO_PKG_VERSION"))));
            ui.add_space(14.0 * k);
            well(ui, "presets", k, |ui| self.preset_buttons(ui, k));
            let left_end = ui.min_rect().right();
            // ((v0.8.155) while a press that began on the centre group is held — its slider
            // dragged —, the group keeps the controls it had: below real time the slow-motion
            // controls appear, and the group, centred by its width, moved its track under the
            // pointer, which changed the speed back and the width again — two layouts, frame after
            // frame, as long as the button was down (v0.8.154 held the group's place instead: off
            // centre and cut short until released). Its width kept, it stays centred and still;
            // the controls follow the speed once released.)
            let rect_id = egui::Id::unique("topbar centre rect");
            let slowed_id = egui::Id::unique("topbar centre slowed");
            let last_rect = ui.data(|d| d.get_temp::<Rect>(rect_id));
            let held = ui.input(|i| i.pointer.any_down() && i.pointer.press_origin().is_some_and(|p| last_rect.is_some_and(|r| r.contains(p))));
            let slowed = match held {
                true => ui.data(|d| d.get_temp::<bool>(slowed_id)).unwrap_or(self.ctl.speed < 1.0),
                false => self.ctl.speed < 1.0,
            };
            ui.data_mut(|d| d.insert_temp(slowed_id, slowed));
            // the centre group's, the readouts' and the view buttons' widths as the frame before
            // measured them
            let mem = egui::Id::unique("topbar group widths");
            let (cw, rdw, vw) = ui.data(|d| d.get_temp::<(f32, f32, f32)>(mem)).unwrap_or((380.0 * k, 260.0 * k, 60.0 * k));
            let gap = GAP * k;
            // a group in its own place on the row, cut short at `clip_x`
            let place = |ui: &mut egui::Ui, x: f32, clip_x: f32| {
                let mut child = ui.new_child(UiBuilder::new().max_rect(Rect::from_min_max(Pos2::new(x, row.top()), Pos2::new(x.max(row.right()) + 400.0, row.bottom()))).layout(Layout::left_to_right(Align::Center)));
                child.spacing_mut().item_spacing.x = 2.0 * k;
                let clip = child.clip_rect().intersect(Rect::from_min_max(Pos2::new(row.left(), row.top() - 20.0), Pos2::new(clip_x, row.bottom() + 20.0)));
                child.set_clip_rect(clip);
                child
            };
            // (places on whole pixels: a group moved by the difference of two places lands on the
            // pixels the next frame lays it out on)
            let ppp = ui.ctx().pixels_per_point();
            let px = |x: f32| (x * ppp).round() / ppp;
            // right end: the view buttons
            let view_x = row.right() - vw;
            let mut vu = place(ui, view_x, row.right() + 20.0);
            well(&mut vu, "view", k, |ui| self.view_buttons(ui, k));
            let vw_now = well_w(ui, "view", k);
            // the readouts' place at the right end; the centre group's
            let cut = view_x - 5.0 * k;
            let right_x = px(cut - rdw);
            let (lo, hi) = (left_end + gap, right_x - gap);
            // the centre group's place for its width `w`: centred on the bar, or after the
            // presets when the room between them and the readouts is too short
            let centre_x = |w: f32| -> (bool, f32) {
                let fits = hi - lo >= w;
                (fits, px(if fits { (row.center().x - w / 2.0).clamp(lo, hi - w) } else { lo }))
            };
            let (_, cx0) = centre_x(cw);
            // centre: the starting standard and the speed
            let first = next_shape(ui);
            let mut cu = place(ui, cx0, cut);
            well(&mut cu, "centre", k, |ui| self.standard_and_speed(ui, k, slowed));
            let cw_now = well_w(ui, "centre", k);
            // ((v0.8.155) its controls changed this frame — the slow-motion ones shown or hidden,
            // the phosphor fade's time, the standard's name —: laid out where its width before
            // put it, it is moved before anything is drawn to where its width now puts it —
            // centred in every frame shown, not one frame off centre by half the controls added or
            // taken away (as the slow-motion controls came in once a press on the slider let go))
            let (fits, cx) = centre_x(cw_now);
            shift_since(ui, first, cx - cx0);
            let crect = Rect::from_min_size(Pos2::new(cx, cu.min_rect().top()), Vec2::new(cw_now, cu.min_rect().height()));
            ui.data_mut(|d| d.insert_temp(rect_id, crect));
            let centre_end = cx + cw_now;
            // the readouts: before the view buttons — or after the centre group when there is no
            // room. ((v0.8.155) Before the view buttons, by their width now, as the centre group:
            // a count a digit longer is not cut short for a frame, one a digit shorter not short
            // of the view buttons.)
            let rx = if fits { right_x } else { centre_end + gap };
            let first = next_shape(ui);
            let mut ru = place(ui, rx, cut);
            well(&mut ru, "readouts", k, |ui| self.readouts(ui, k));
            let rdw_now = well_w(ui, "readouts", k);
            let right_now = px(cut - rdw_now);
            if fits {
                shift_since(ui, first, right_now - right_x);
            }
            // the message: before the readouts, cut short to the room between them and the
            // centre group
            if fits {
                if let Some(m) = &self.msg {
                    self.message(ui, m.clone(), centre_end + gap, right_now - 8.0 * k, row, k);
                }
            }
            let now = (cw_now, rdw_now, vw_now);
            if (now.0 - cw).abs() > 0.5 || (now.1 - rdw).abs() > 0.5 || (now.2 - vw).abs() > 0.5 {
                ui.data_mut(|d| d.insert_temp(mem, now));
                ui.ctx().request_repaint();
            }
        });
    }

    /// The message (a preset loaded or saved, an error) between `x0` and `x1` on the bar's row,
    /// against the readouts; cut short with "…" to that room, the whole message under the
    /// pointer; none in less than 40 points.
    fn message(&self, ui: &mut egui::Ui, m: String, x0: f32, x1: f32, row: Rect, k: f32) {
        let room = x1 - x0;
        if room < 40.0 * k {
            return;
        }
        let short = short_message(&m);
        let mut job = LayoutJob::single_section(short, TextFormat { font_id: inter(MESSAGE * k, false), color: th::TEXT_DIM, ..Default::default() });
        job.wrap = TextWrapping { max_width: room, max_rows: 1, break_anywhere: true, overflow_character: Some('…') };
        let g = ui.painter().layout_job(job);
        let rect = Rect::from_min_size(Pos2::new(x1 - g.size().x, row.center().y - g.size().y / 2.0), g.size());
        let at = snap(ui, rect.min);
        ui.painter().galley(at, g, th::TEXT_DIM);
        ui.interact(rect, egui::Id::unique("topbar message"), Sense::hover()).on_hover_text(m);
    }

    /// Save preset, Load preset, New patch.
    fn preset_buttons(&mut self, ui: &mut egui::Ui, k: f32) {
        if button(ui, None, "Save preset", Look::default(), k).clicked() {
            self.save_preset();
        }
        if button(ui, None, "Load preset", Look::default(), k).clicked() {
            self.load_preset();
        }
        if button(ui, None, "New patch", Look::default(), k).on_hover_text("Source -> Encoder -> TV").clicked() {
            self.ctl.patch = ntsc_core::patch::default_patch(&Standard::new(self.ctl.system));
            self.pb.sel = None;
            self.pb.patch_replaced();
        }
    }

    /// The starting standard (a drop-down) and the speed (its slider; `slowed`: Real time, the
    /// phosphor fade, the beam's place — (v0.8.155) as they were when a press on the group began,
    /// while it is held).
    fn standard_and_speed(&mut self, ui: &mut egui::Ui, k: f32, slowed: bool) {
        let label = inter(WORDS * k, false);
        ui.add_space(5.0 * k);
        words(ui, "Start", &label, th::TEXT_DIM).on_hover_text("Starting standard: modules run in it unless a Standards converter before them changes it");
        // the drop-down: a click on it again closes its list (Popup::menu toggles)
        let open_id = egui::Id::unique("topbar standard open");
        let open = ui.data(|d| d.get_temp::<bool>(open_id)).unwrap_or(false);
        let r = button(ui, None, self.ctl.system.label(), Look { open, chevron: true, ..Default::default() }, k)
            .on_hover_text("Starting standard: modules run in it unless a Standards converter before them changes it");
        let mut sys = self.ctl.system;
        let shown = egui::Popup::menu(&r).show(|ui| {
            for s in System::ALL {
                ui.selectable_value(&mut sys, s, s.label());
            }
        });
        ui.data_mut(|d| d.insert_temp(open_id, shown.is_some()));
        self.ctl.system = sys;
        hairline(ui, k);
        // simulation speed (slow motion: watch the beam draw)
        words(ui, "Speed", &label, th::TEXT_DIM).on_hover_text("Slows the whole simulation down. Below real time the picture is drawn as the beam scans it: line by line around 1/1000, pixel by pixel around 1/100000. Sound is muted while slowed.");
        ui.add_space(4.0 * k);
        ui.scope(|ui| {
            // (the value fields SemiBold (they show a state), the switch's words Regular, Inter as
            // the bar's; the beam's place keeps the program's monospace, its digits in columns —
            // all at the bar's scale, with the fields' and the track's sizes)
            let s = ui.style_mut();
            let mono = s.text_styles[&egui::TextStyle::Monospace].clone();
            s.text_styles.insert(egui::TextStyle::Button, inter(FIELD * k, true));
            s.text_styles.insert(egui::TextStyle::Body, inter(FIELD * k, false));
            s.text_styles.insert(egui::TextStyle::Monospace, FontId::new(mono.size * k, mono.family));
            s.spacing.interact_size.y *= k;
            s.spacing.button_padding *= k;
            s.spacing.slider_width = SPEED_LEN * k;
            s.spacing.item_spacing.x = 4.0 * k;
            let mut sp = self.ctl.speed;
            ui.add(
                crate::ui_kit::Slider::new(&mut sp, 1e-6..=1.0)
                    .scale(k)
                    .logarithmic(true)
                    // ((v0.8.165) it glides after the hand as the patch bay's knobs, by their
                    // Knob glide setting: the speed eases to where the pointer puts it)
                    .glide(self.pb.knob_smooth / 1000.0)
                    .show_value(true)
                    .custom_formatter(|v, _| speed_text(v))
                    // ((v0.8.155) its field as wide as its widest values from the start: it does
                    // not widen the group — moving it under the pointer — when first dragged to
                    // the slowest)
                    .widest(&["1× real time", "1/1000000×"])
                    .custom_parser(|t| {
                        let t = t.trim().trim_end_matches('×').trim_end_matches('x');
                        match t.split_once('/') {
                            Some((a, b)) => Some(a.trim().parse::<f64>().ok()? / b.trim().parse::<f64>().ok()?),
                            None => t.parse::<f64>().ok(),
                        }
                    }),
            );
            self.ctl.speed = if sp >= 0.999 { 1.0 } else { sp.clamp(1e-6, 1.0) };
            if slowed && button(ui, None, "Real time", Look::default(), k).clicked() {
                self.ctl.speed = 1.0;
            }
            // (the 2D screen's slow-motion beam; CRTX draws its own)
            if slowed && !self.crtx.on {
                ui.add_space(4.0 * k);
                crate::ui_kit::toggle_k(ui, &mut self.scan.fade, "Phosphor fade", k).on_hover_text("Each line fades after the beam passes (as a high-speed camera sees a CRT), so the line being drawn stands out. Off: the picture stays and is overwritten line by line.");
                if self.scan.fade {
                    let mut ms = self.scan.tau * 1e3;
                    // ((v0.8.155) as wide as its widest value: dragged, it does not widen the group)
                    let fw = galley(ui, "50.00 ms", &inter(FIELD * k, true)).size().x + 2.0 * ui.spacing().button_padding.x;
                    ui.add(egui::DragValue::new(&mut ms).range(0.05..=50.0).speed(0.05).suffix(" ms").max_decimals(2).min_size(Vec2::new(fw, 0.0)))
                        .on_hover_text("Phosphor time constant, in signal time");
                    self.scan.tau = ms * 1e-3;
                }
                ui.add_space(4.0 * k);
                // ((v0.8.154) the beam's place in one width whatever it says — a line's row and
                // pixel, or the vertical interval (a character longer): the centre group, laid out
                // by the width the frame before measured, flashed between two places and widths
                // each time the beam crossed the vertical interval)
                let text = match self.scan.beam {
                    Some((r, x)) => format!("line {:>3} · row {:>3} · px {:>3}", self.scan.line, r, x),
                    None => format!("line {:>3} · vertical interval", self.scan.line),
                };
                let font = ui.style().text_styles[&egui::TextStyle::Monospace].clone();
                let w = ["line 000 · row 000 · px 000", "line 000 · vertical interval"].iter().map(|t| galley(ui, t, &font).size().x).fold(0.0, f32::max);
                let g = galley(ui, &text, &font);
                let (r, _) = ui.allocate_exact_size(Vec2::new(w, g.size().y), Sense::hover());
                let col = ui.visuals().text_color();
                ui.painter().galley(snap(ui, r.min), g, col);
            }
        });
        ui.add_space(4.0 * k);
    }

    /// The readouts on one line: words, then coloured numbers — the CPU's average and peak
    /// (green, amber past 70 %, red past 90 % of the peak), the pictures lost (red when any)
    /// and repeated (amber when any). Each number keeps the width of its widest ("100%", two
    /// digits): the row does not move as the numbers change.
    fn readouts(&self, ui: &mut egui::Ui, k: f32) {
        let (load, peak) = {
            let o = self.shared.output.lock().unwrap();
            (o.stats.load_avg, o.stats.load_peak)
        };
        let (lost, rep) = ntsc_core::lost::totals();
        let lf = inter(WORDS * k, false);
        let vf = inter(WORDS * k, true);
        let lc = level_col(peak);
        let cpu_tip = "CPU budget used: the slower of the patch and receiver threads, as a share of the time they have (100 % = the picture starts to be late). CPU: the average over the last 2 s; peak: the worst in that time — what matters for smoothness.";
        // (the lost and repeated pictures: the places on hover, as the Status tab's table)
        let places = |ui: &mut egui::Ui| {
            ui.label("Pictures of the programme lost (never shown) or shown twice on their way from the Source to the screen, since start or the Status tab's Reset:");
            lost_table(ui);
            ui.weak(format!("Log: {}", ntsc_core::lost::log_path().display()));
        };
        let (s, gap, group) = (4.0 * k, 10.0 * k, 16.0 * k);
        ui.add_space(8.0 * k);
        words(ui, "CPU", &lf, th::TEXT_DIM).on_hover_text(cpu_tip);
        ui.add_space(s);
        number(ui, &format!("{load:.0}%"), "100%", &vf, lc, true).on_hover_text(cpu_tip);
        ui.add_space(gap);
        words(ui, "peak", &lf, th::TEXT_DIM).on_hover_text(cpu_tip);
        ui.add_space(s);
        number(ui, &format!("{peak:.0}%"), "100%", &vf, lc, true).on_hover_text(cpu_tip);
        ui.add_space(group);
        words(ui, "Lost", &lf, th::TEXT_DIM).on_hover_ui(places);
        ui.add_space(s);
        number(ui, &lost.to_string(), "00", &vf, if lost > 0 { BAD } else { OK }, false).on_hover_ui(places);
        ui.add_space(gap);
        words(ui, "repeated", &lf, th::TEXT_DIM).on_hover_ui(places);
        ui.add_space(s);
        number(ui, &rep.to_string(), "00", &vf, if rep > 0 { WARN } else { OK }, false).on_hover_ui(places);
        ui.add_space(8.0 * k);
    }

    /// The module browser (on: raised) and Patch settings (its menu; a fill while open).
    fn view_buttons(&mut self, ui: &mut egui::Ui, k: f32) {
        let on = self.pb.show_browser;
        if button(ui, Some(Icon::Modules), "", Look { on, ..Default::default() }, k).on_hover_text("Module browser").clicked() {
            self.pb.show_browser = !on;
        }
        let open_id = egui::Id::unique("topbar settings open");
        let open = ui.data(|d| d.get_temp::<bool>(open_id)).unwrap_or(false);
        let r = button(ui, Some(Icon::Settings), "", Look { open, ..Default::default() }, k).on_hover_text("Patch settings");
        // ((v0.8.146) a click inside leaves the menu open: egui's menus close on any click, which
        // shut it at every switch and before a drop-down could open)
        let shown = egui::Popup::menu(&r).close_behavior(egui::PopupCloseBehavior::CloseOnClickOutside).show(|ui| self.patch_settings_menu(ui));
        ui.data_mut(|d| d.insert_temp(open_id, shown.is_some()));
    }

    /// Patch settings: the patch, the knobs, the text.
    fn patch_settings_menu(&mut self, ui: &mut egui::Ui) {
        let c = &mut self.ctl;
        // ((v0.8.146) the menu as a settings list: its rows one width, in groups)
        ui.set_max_width(460.0);
        let w = crate::ui_kit::list_width(ui);
        crate::ui_kit::group_heading(ui, "Patch");
        crate::ui_kit::switch_row(ui, &mut self.pb.grid, "Snap modules to the grid", w);
        ui.add(crate::ui_kit::Slider::new(&mut self.pb.grid_size, 4.0..=68.0).step_by(1.0).text("Grid size"))
            .on_hover_text("Default 17 = the spacing of the jacks, so ports of snapped modules line up");
        let rates: Vec<(u8, String)> = ntsc_core::patch::MOD_RATES.iter().enumerate().map(|(i, (l, _))| (i as u8, l.to_string())).collect();
        crate::ui_kit::choice_row(ui, w, "mod_rate", "Modulation rate", &mut c.patch.mod_rate, &rates).on_hover_text(
            "How often modulated knobs read their modulation signal (saved with the patch). Every sample is exact; \
             coarser rates hold the value in between (steps, like a sample-and-hold on the control voltage) and \
             cost less CPU — most for the Graphical EQ, whose filters are recomputed at this rate. \
             Only modulated knobs are affected.",
        );
        crate::ui_kit::switch_row(ui, &mut c.patch.ram_load, "Load video files into RAM", w)
            .on_hover_text("Off (default): each Source streams its file from ffmpeg, framing every picture as it plays. On: a file is decoded once, in the background, into memory already framed on the raster (needs about 0.5 MB per picture: a 4-minute 30 fps file ≈ 4 GB); playing it then costs almost nothing, a framing change loads it again. Saved with the patch.");
        crate::ui_kit::switch_row(ui, &mut self.pb.cable_route, "Route signal cables around modules", w)
            .on_hover_text("Signal cables find a path around modules (they go over a module only when no path exists). Modulation cables to knobs always go straight.");
        crate::ui_kit::group_heading(ui, "Knobs");
        ui.add(crate::ui_kit::Slider::new(&mut self.pb.knob_px, 100.0..=1500.0).text("Knob: pixels per full turn"));
        ui.add(crate::ui_kit::Slider::new(&mut self.pb.knob_fine, 2.0..=100.0).logarithmic(true).text("Shift: times finer"));
        ui.add(crate::ui_kit::Slider::new(&mut self.pb.knob_smooth, 0.0..=300.0).text("Knob glide (ms; 0 = no smoothing)"))
            .on_hover_text("Knobs follow the mouse with this lag, easing in and out, instead of jumping with every mouse movement.");
        // ((v0.8.145) the text's font; (v0.8.146) all the program's text)
        crate::ui_kit::group_heading(ui, "Text");
        let names: Vec<(usize, String)> = patch_ui::font_names().iter().enumerate().map(|(i, n)| (i, n.to_string())).collect();
        crate::ui_kit::choice_row(ui, w, "font", "Font", &mut self.pb.font, &names).on_hover_text("The font of all the program's text: the patch bay's, the panels', the menus'.");
        crate::ui_kit::switch_row(ui, &mut self.pb.font_hint, "Glyph hinting", w)
            .on_hover_text("Snaps the letters' stems to the screen's pixels: sharper, slightly less true to the font's shapes. Applies to all text.");
        crate::ui_kit::switch_row(ui, &mut self.pb.font_subpx, "Sub-pixel letter positions", w)
            .on_hover_text("Places each letter at a quarter pixel: even spacing, slightly softer letters. Off: each letter on a whole pixel, crisper, spacing a pixel uneven. Applies to all text.");
    }
}

#[cfg(test)]
mod tests {
    /// (v0.8.165) The speed's value: the divisor with three figures, whole from 100; real time
    /// from 0.999.
    #[test]
    fn the_speed_reads_in_three_figures() {
        let t = super::speed_text;
        assert_eq!(t(1.0), "1× real time");
        assert_eq!(t(0.9995), "1× real time");
        assert_eq!(t(0.7), "1/1.43×");
        assert_eq!(t(0.5), "1/2.00×");
        assert_eq!(t(0.07), "1/14.3×");
        assert_eq!(t(0.007), "1/143×");
        assert_eq!(t(1e-6), "1/1000000×");
        // (the field's widest stays "1/1000000×", given to `Slider::widest`)
        for v in [0.9, 0.1001, 0.01001, 0.5e-3, 1e-6] {
            assert!(t(v).chars().count() <= "1/1000000×".chars().count(), "{v}: {}", t(v));
        }
    }
}
