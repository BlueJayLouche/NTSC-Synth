//! (v0.8.152, DECISIONS 424) The module browser (the left strip), as the owner chose it from two
//! rounds of mock-ups (the branches `mock-browser` and `mock-browser2`; the second round's 2): the
//! Digital / Analog tabs as a switch in a recessed well; the hint; the categories as headings in
//! their colour (a click on one folds it); each module on one line — its name in Inter SemiBold,
//! then what its parenthesis says, dim (arrows typeset), cut short with "…" (the whole on hover).
//! ((v0.8.156) No mastered dot before the name any more: owner, "you can remove the green blips
//! from the "mastered" modules".) A click adds the module at the view's centre; a drag carries it
//! onto the patch (its name follows the pointer).

use super::*;
use eframe::egui::text::{LayoutJob, TextFormat, TextWrapping};
use eframe::egui::FontFamily;
use std::sync::Arc;

/// The strip's starting width (points).
pub const WIDTH: f32 = 250.0;

/// The tabs' well; a row's words at rest; a row under the pointer, pressed; the tab shown.
const WELL: Color32 = Color32::from_rgb(10, 10, 12);
const LABEL: Color32 = Color32::from_rgb(198, 200, 206);
const HOVER: Color32 = Color32::from_rgb(34, 35, 39);
const PRESS: Color32 = Color32::from_rgb(44, 46, 51);
const RAISED: Color32 = Color32::from_rgb(48, 50, 56);
/// A module's row: its height, the room before its name (its heading's words start about there;
/// the mastered dot's room until v0.8.156).
const ROW_H: f32 = 28.0;
const NAME_X: f32 = 18.0;

/// Inter at `size` points, SemiBold when `bold` (the module titles' families).
fn inter(size: f32, bold: bool) -> FontId {
    FontId::new(size, FontFamily::Name(Arc::from(if bold { "title_name" } else { "title_desc" })))
}

/// One line of words, cut short with "…" at `max_w` (the galley says whether it was).
fn line(ui: &egui::Ui, text: &str, font: FontId, max_w: f32) -> Arc<egui::Galley> {
    let mut job = LayoutJob::single_section(text.to_string(), TextFormat { font_id: font, color: Color32::PLACEHOLDER, ..Default::default() });
    job.wrap = TextWrapping { max_width: max_w.max(10.0), max_rows: 1, break_anywhere: true, overflow_character: Some('…') };
    ui.painter().layout_job(job)
}

/// A galley drawn from `x`, centred on `cy`, on the screen's pixels.
fn put(ui: &egui::Ui, g: Arc<egui::Galley>, x: f32, cy: f32, col: Color32) {
    let ppp = ui.ctx().pixels_per_point();
    let at = Pos2::new((x * ppp).round() / ppp, ((cy - g.size().y / 2.0) * ppp).round() / ppp);
    ui.painter().galley(at, g, col);
}

/// A module's name split into its own name and what its parenthesis says ("VCR", "record → tape →
/// playback"), arrows typeset.
fn split(name: &str) -> (String, Option<String>) {
    let n = name.replace("->", "→");
    match n.split_once(" (") {
        Some((a, b)) => (a.to_string(), Some(b.trim_end_matches(')').to_string())),
        None => (n, None),
    }
}

/// The program's drop-down mark: pointing down (open) or right (folded).
fn chevron(ui: &egui::Ui, c: Pos2, open: bool, col: Color32) {
    let pts = if open {
        vec![c + Vec2::new(-3.0, -1.5), c + Vec2::new(0.0, 1.5), c + Vec2::new(3.0, -1.5)]
    } else {
        vec![c + Vec2::new(-1.5, -3.0), c + Vec2::new(1.5, 0.0), c + Vec2::new(-1.5, 3.0)]
    };
    ui.painter().add(egui::Shape::line(pts, Stroke::new(1.3, col)));
}

/// A category's heading, `w` wide: its name in its colour after the chevron; a click folds or
/// opens it (each tab's own). Whether it is open.
fn heading(ui: &mut egui::Ui, cat: Category, analog: bool, w: f32) -> bool {
    let id = egui::Id::unique(("browser folded", cat.label(), analog));
    let folded = ui.data(|d| d.get_temp::<bool>(id)).unwrap_or(false);
    let (rect, resp) = ui.allocate_exact_size(Vec2::new(w, 26.0), Sense::click());
    if resp.hovered() {
        ui.painter().rect_filled(rect, 5.0, HOVER);
    }
    let cy = rect.center().y;
    chevron(ui, Pos2::new(rect.left() + 7.0, cy), !folded, theme::TEXT_DIM);
    put(ui, line(ui, cat.label(), inter(12.5, true), w - 24.0), rect.left() + 16.0, cy, theme::cat(cat));
    if resp.clicked() {
        ui.data_mut(|d| d.insert_temp(id, !folded));
    }
    !folded
}

impl PatchUi {
    /// Module browser (left strip): two tabs, Digital and Analog — a module is under the one its
    /// outputs belong to, under both when it has both (`modules::domains`, v0.8.138) — each in
    /// the usual sections. Drag onto the canvas, or click to add.
    pub fn browser(&mut self, ui: &mut egui::Ui, patch: &mut Patch) {
        let w0 = ui.available_width();
        ui.add_space(2.0);
        self.browser_tabs(ui, w0);
        ui.add_space(6.0);
        let g = line(ui, "Drag onto the patch, or click.", inter(11.0, false), w0);
        let (r, _) = ui.allocate_exact_size(Vec2::new(w0, g.size().y + 4.0), Sense::hover());
        put(ui, g, r.left() + 2.0, r.center().y, theme::TEXT_DIM);
        // the tab's modules (the descriptions are cached)
        let analog = self.browser_analog;
        // ((v0.8.159) the list kept from frame to frame for its tab, built again when the tab
        // changes: it depends on nothing else — `menu_list` is fixed, a description once made
        // is kept (`desc`) and `domains` reads only it. Kept only when every module had its
        // description: one that could not be made is tried again every frame, as before.)
        let (mine, keep): (Vec<(&'static str, &'static str, Category)>, bool) = match self.browser_mine.take() {
            Some((a, v)) if a == analog => (v, true),
            _ => {
                let mut whole = true;
                let v = modules::menu_list()
                    .into_iter()
                    .filter(|m| match self.desc(m.0) {
                        Some(d) => {
                            let (dg, an) = modules::domains(m.0, d);
                            if analog {
                                an
                            } else {
                                dg
                            }
                        }
                        None => {
                            whole = false;
                            false
                        }
                    })
                    .collect();
                (v, whole)
            }
        };
        egui::ScrollArea::vertical().auto_shrink([false, false]).show(ui, |ui| {
            ui.spacing_mut().item_spacing.y = 2.0;
            let w = crate::ui_kit::row_width(ui);
            for cat in Category::ALL {
                if !mine.iter().any(|m| m.2 == cat) {
                    continue;
                }
                ui.add_space(4.0);
                if !heading(ui, cat, analog, w) {
                    continue;
                }
                for (id, name, _) in mine.iter().filter(|m| m.2 == cat) {
                    let r = Self::browser_row(ui, name, w);
                    self.browser_act(ui, r, id, name, patch);
                }
            }
            ui.add_space(8.0);
        });
        if keep {
            self.browser_mine = Some((analog, mine));
        }
    }

    /// The tabs as a switch in a well, the tab shown raised.
    fn browser_tabs(&mut self, ui: &mut egui::Ui, w: f32) {
        let h = 28.0;
        let (rect, _) = ui.allocate_exact_size(Vec2::new(w, h), Sense::hover());
        ui.painter().rect_filled(rect, 9.0, WELL);
        let half = (w - 6.0) / 2.0;
        let tabs = [
            ("Digital", false, "Modules with a digital output: the picture side's R, G, B (frame stores, picture effects, the Source, the Decoder) — whatever goes in."),
            ("Analog", true, "Modules with an analog output: composite, component, sound, control voltages, radio bands — whatever goes in."),
        ];
        for (i, (label, analog, tip)) in tabs.into_iter().enumerate() {
            let r = Rect::from_min_size(rect.min + Vec2::new(3.0 + i as f32 * half, 3.0), Vec2::new(half, h - 6.0));
            let resp = ui.interact(r, egui::Id::unique(("browser tab", i)), Sense::click()).on_hover_text(tip);
            let on = self.browser_analog == analog;
            if on {
                ui.painter().rect_filled(r, 6.5, RAISED);
            } else if resp.hovered() {
                ui.painter().rect_filled(r, 6.5, HOVER);
            }
            let g = line(ui, label, inter(12.5, true), half);
            let gw = g.size().x;
            put(ui, g, r.center().x - gw / 2.0, r.center().y, if on { theme::TEXT } else { LABEL });
            if resp.clicked() {
                self.browser_analog = analog;
            }
        }
    }

    /// A module's row, `w` wide: its name in bold, what its parenthesis says after it, dim —
    /// both cut short to the row, the whole on hover; a fill under the pointer, while pressed or
    /// dragged.
    fn browser_row(ui: &mut egui::Ui, name: &str, w: f32) -> egui::Response {
        let (rect, r) = ui.allocate_exact_size(Vec2::new(w, ROW_H), Sense::click_and_drag());
        // (v0.8.159) a row out of view (and not under the pointer, pressed or dragged: a drag
        // whose row scrolled away goes on) is only allocated: its words, all clipped, not laid
        // out. Its response — what `browser_act` reads — is the same: the words only add a
        // tooltip, which needs the pointer on the row.
        // (off: `settings_ui::SKIP_OUT_OF_VIEW`)
        if crate::settings_ui::SKIP_OUT_OF_VIEW && !ui.is_rect_visible(rect.expand(ROW_H)) && !r.hovered() && !r.dragged() && !r.is_pointer_button_down_on() {
            return r;
        }
        let (n, sub) = split(name);
        if r.hovered() || r.dragged() {
            ui.painter().rect_filled(rect, 5.0, if r.is_pointer_button_down_on() { PRESS } else { HOVER });
        }
        let (x, cy) = (rect.left() + NAME_X, rect.center().y);
        let room = rect.right() - x - 6.0;
        let g = line(ui, &n, inter(12.5, true), room);
        let (gw, mut cut) = (g.size().x, g.elided);
        put(ui, g, x, cy, if r.hovered() { theme::TEXT } else { LABEL });
        if let Some(s) = &sub {
            // (what the parenthesis says, when 30 points are left for it)
            if room - gw > 30.0 {
                let gs = line(ui, s, inter(11.0, false), room - gw - 6.0);
                cut |= gs.elided;
                put(ui, gs, x + gw + 6.0, cy + 0.5, theme::TEXT_DIM);
            } else {
                cut = true;
            }
        }
        // the whole name when it was cut short
        if cut {
            r.on_hover_text(name.replace("->", "→"))
        } else {
            r
        }
    }

    /// What a row does: a drag carries the module (its name follows the pointer) as a
    /// drag-and-drop payload to the canvas; a click adds it at the view's centre.
    fn browser_act(&mut self, ui: &egui::Ui, r: egui::Response, id: &str, name: &str, patch: &mut Patch) {
        if r.drag_started() {
            egui::DragAndDrop::set_payload(ui.ctx(), id.to_string());
        }
        if r.dragged() {
            ui.ctx().set_cursor_icon(egui::CursorIcon::Grabbing);
            if let Some(p) = ui.ctx().pointer_latest_pos() {
                let painter = ui.ctx().layer_painter(egui::LayerId::new(egui::Order::Tooltip, ui.make_persistent_id("dnd_label")));
                painter.text(p + Vec2::new(12.0, 4.0), egui::Align2::LEFT_CENTER, name.replace("->", "→"), inter(14.0, true), Color32::WHITE);
            }
        } else if r.hovered() {
            ui.ctx().set_cursor_icon(egui::CursorIcon::Grab);
        }
        if r.clicked() {
            let c = self.view_center();
            let n = patch.nodes.len() as f32;
            if let Some(nid) = patch.add(id, [c.x - W * 0.5 + (n % 5.0) * 12.0, c.y - 80.0 + (n % 5.0) * 12.0], &self.std) {
                self.sel = Some(nid);
            }
        }
    }
}
