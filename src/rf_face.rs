//! (P6) The RF field's face: the scene editor and its overlays (design E1; owner I.8: every
//! edit is made on the face, which is large and resizable — the handle at its lower right
//! corner, the size saved with the patch). A child module of `patch_ui` (it uses the patch
//! bay's state: the wheel over faces, the heatmap texture, the module's load).
//!
//! Layout: a tool bar (11 tools, undo / redo, scenes, fit) over the map (metres north up, grid,
//! scale bar, wheel zoom about the pointer, right / middle drag or a drag on empty ground pans,
//! the heatmap under the scene with its colour bar, hover readout) and a side panel (the
//! selected object's settings, or the scene's: world, example scenes, presets) with |H(f)| and
//! the power-delay profile of the selected (TX, probe) pair; status chips and the tool's hint
//! at the bottom. The editing itself is `ntsc_core::rf::editor` (unit-tested without egui).

use super::*;
use ntsc_core::rf::editor::{self as ed, Editor, Kind, Mods, Sel, Tool, P};
use ntsc_core::rf::module::{vals as vk, FACE_MAX, FACE_MIN};
use ntsc_core::rf::scene_json::{examples, AntJ, Data, MatJ, SceneJ};
use ntsc_core::rf::worker::{Overlay, PairViz, OV_H};
use serde_json::Value;

/// The face's state per RF node (the view, tool, selection and undo; not saved).
pub(super) struct RfEd {
    ed: Editor,
    /// the node data the editor holds ((v0.8.159) the text itself, compared: until v0.8.158 its
    /// hash, the whole JSON hashed every frame — equal texts, equal hashes; a change, as good
    /// as surely, another hash: the same reloads)
    src: String,
    /// 1 = the scene's bounds fit the map
    zoom: f64,
    /// the view's centre (world m; None = the bounds' centre)
    centre: Option<P>,
    /// a primary drag on empty ground pans the map
    pan: bool,
    /// the (TX, probe) pair of the overlays (antenna ids)
    pair: (Option<u32>, Option<u32>),
    panel_scroll: f32,
    preset_name: String,
    last_size: Option<usize>,
    /// a resize in progress: the size at its start and the drag so far
    resize: Option<([f32; 2], Vec2)>,
    /// a number field of the panel is being dragged (quality while dragging)
    field_drag: bool,
    /// (P8) the side panel shows the built-in modulators (the tool bar's Modulators)
    mods: bool,
}

impl RfEd {
    fn new(data: &str) -> RfEd {
        let mut st = RfEd { ed: Editor::new(Data::parse(data).0), src: data.to_string(), zoom: 1.0, centre: None, pan: false, pair: (None, None), panel_scroll: 0.0, preset_name: String::new(), last_size: None, resize: None, field_drag: false, mods: false };
        // (screenshots, diagnostics: `RF_FACE_OPEN=tx` opens a new face with its first TX
        // selected, `=mods` with the Modulators list)
        match std::env::var("RF_FACE_OPEN").as_deref() {
            Ok("tx") => st.ed.sel = st.ed.scene().ants.iter().position(|a| a.is_tx()).map(|i| Sel { kind: Kind::Ant, i }),
            Ok("mods") => st.mods = true,
            _ => {}
        }
        st
    }
}

/// Colour of a wall / block material.
fn mat_color(m: &str) -> Color32 {
    match m {
        "metal" => Color32::from_rgb(150, 190, 230),
        "glass" => Color32::from_rgb(120, 220, 230),
        "brick" => Color32::from_rgb(190, 100, 70),
        "wood" | "plywood" | "chipboard" | "floorboard" => Color32::from_rgb(170, 130, 80),
        "plasterboard" | "ceiling_board" => Color32::from_gray(200),
        "marble" => Color32::from_rgb(220, 210, 200),
        "water_fresh" | "water_sea" => Color32::from_rgb(60, 110, 200),
        "concrete" => Color32::from_gray(150),
        // custom materials
        _ => Color32::from_rgb(200, 150, 210),
    }
}

fn mat_label(k: &str) -> String {
    match k {
        "ceiling_board" => "Ceiling board".into(),
        "water_fresh" => "Water (fresh)".into(),
        "water_sea" => "Water (sea)".into(),
        _ => {
            let mut c = k.chars();
            c.next().map_or(String::new(), |f| f.to_uppercase().collect::<String>() + c.as_str())
        }
    }
}

/// The Phase view's hue wheel (as `heatmap`'s).
fn hue(t: f32) -> [u8; 3] {
    let h6 = t.rem_euclid(1.0) * 6.0;
    let i = h6.floor() as i32;
    let f = h6 - i as f32;
    let (q, u) = (1.0 - f, f);
    let (r, g, b) = match i {
        0 => (1.0, u, 0.0),
        1 => (q, 1.0, 0.0),
        2 => (0.0, 1.0, u),
        3 => (0.0, q, 1.0),
        4 => (u, 0.0, 1.0),
        _ => (1.0, 0.0, q),
    };
    [(r * 255.0) as u8, (g * 255.0) as u8, (b * 255.0) as u8]
}

/// A path's colour by its power t (0 weakest shown … 1 strongest): blue → cyan → yellow → white.
fn path_col(t: f32) -> Color32 {
    let t = t.clamp(0.0, 1.0);
    let (r, g, b) = if t < 0.4 {
        let u = t / 0.4;
        (40.0 + 20.0 * u, 80.0 + 140.0 * u, 200.0 + 40.0 * u)
    } else if t < 0.8 {
        let u = (t - 0.4) / 0.4;
        (60.0 + 195.0 * u, 220.0 + 10.0 * u, 240.0 - 180.0 * u)
    } else {
        let u = (t - 0.8) / 0.2;
        (255.0, 230.0 + 25.0 * u, 60.0 + 195.0 * u)
    };
    Color32::from_rgba_unmultiplied(r as u8, g as u8, b as u8, (110.0 + 145.0 * t) as u8)
}

/// The tools' icons (drawn: the UI font has few symbols).
fn tool_icon(p: &egui::Painter, r: Rect, t: Tool, col: Color32) {
    let c = r.center();
    let s = r.width() * 0.32;
    let st = Stroke::new(1.6, col);
    match t {
        Tool::Select => {
            let pts = vec![c + Vec2::new(-s * 0.7, -s), c + Vec2::new(s * 0.8, s * 0.15), c + Vec2::new(0.0, s * 0.25), c + Vec2::new(-s * 0.35, s)];
            p.add(Shape::convex_polygon(pts, col, Stroke::NONE));
        }
        Tool::Wall => {
            p.line_segment([c + Vec2::new(-s, s * 0.7), c + Vec2::new(-s * 0.1, -s * 0.6)], Stroke::new(2.2, col));
            p.line_segment([c + Vec2::new(-s * 0.1, -s * 0.6), c + Vec2::new(s, s * 0.2)], Stroke::new(2.2, col));
        }
        Tool::Building => {
            p.rect_stroke(Rect::from_center_size(c, Vec2::splat(2.0 * s)), 0.0, Stroke::new(2.0, col), egui::StrokeKind::Middle);
        }
        Tool::Block => {
            p.rect_filled(Rect::from_center_size(c, Vec2::new(1.9 * s, 1.5 * s)), 1.0, col);
        }
        Tool::Region => {
            for (dx, dy, rr) in [(-0.45, 0.2, 0.55), (0.35, 0.25, 0.6), (0.0, -0.35, 0.6)] {
                p.circle_filled(c + Vec2::new(dx * s, dy * s), rr * s, Color32::from_rgb(80, 170, 90));
            }
        }
        Tool::Tx => {
            p.add(Shape::convex_polygon(vec![c + Vec2::new(0.0, -s), c + Vec2::new(s * 0.85, s * 0.7), c + Vec2::new(-s * 0.85, s * 0.7)], Color32::from_rgb(250, 90, 80), Stroke::NONE));
        }
        Tool::Probe => {
            p.circle_stroke(c, s * 0.75, Stroke::new(2.0, Color32::from_rgb(90, 220, 240)));
        }
        Tool::Parabola | Tool::Arc => {
            let n = 10;
            let pts: Vec<Pos2> = (0..=n)
                .map(|i| {
                    let y = (i as f32 / n as f32 - 0.5) * 2.0;
                    let x = if t == Tool::Parabola { y * y * 0.9 - 0.5 } else { 1.0 - (1.6 - y * y).max(0.0).sqrt() * 0.9 - 0.3 };
                    c + Vec2::new(x * s, y * s)
                })
                .collect();
            p.add(Shape::line(pts, st));
            if t == Tool::Parabola {
                p.circle_filled(c + Vec2::new(s * 0.45, 0.0), 1.6, col);
            }
        }
        Tool::Measure => {
            p.line_segment([c + Vec2::new(-s, s * 0.5), c + Vec2::new(s, -s * 0.5)], st);
            for k in 0..=3 {
                let f = k as f32 / 3.0;
                let q = c + Vec2::new(-s + 2.0 * s * f, s * 0.5 - s * f);
                p.line_segment([q, q + Vec2::new(-s * 0.18, -s * 0.36)], Stroke::new(1.0, col));
            }
        }
        Tool::Delete => {
            p.line_segment([c + Vec2::new(-s * 0.7, -s * 0.7), c + Vec2::new(s * 0.7, s * 0.7)], Stroke::new(2.2, Color32::from_rgb(240, 110, 100)));
            p.line_segment([c + Vec2::new(s * 0.7, -s * 0.7), c + Vec2::new(-s * 0.7, s * 0.7)], Stroke::new(2.2, Color32::from_rgb(240, 110, 100)));
        }
    }
}

/// The view: world ↔ face coordinates (north up).
#[derive(Clone, Copy)]
struct View {
    /// the screen point of the world point `c` (the centre of the area the world is fitted
    /// into: the map less the colour bar's strip)
    o: Pos2,
    c: P,
    s: f64,
}

impl View {
    fn to(&self, q: P) -> Pos2 {
        Pos2::new(self.o.x + ((q[0] - self.c[0]) * self.s) as f32, self.o.y - ((q[1] - self.c[1]) * self.s) as f32)
    }
    fn from(&self, p: Pos2) -> P {
        [self.c[0] + (p.x - self.o.x) as f64 / self.s, self.c[1] - (p.y - self.o.y) as f64 / self.s]
    }
    fn tof(&self, q: [f32; 2]) -> Pos2 {
        self.to([q[0] as f64, q[1] as f64])
    }
}

/// A filled polygon (concave too: ear clipping). ((v0.8.159) `slot`: the face, the kind and the
/// index of the polygon, for `TRIS`)
fn fill_poly(p: &egui::Painter, pts: &[Pos2], col: Color32, slot: (u32, u8, usize)) {
    let mut mesh = egui::Mesh::default();
    for q in pts {
        mesh.colored_vertex(*q, col);
    }
    // ((v0.8.159) the triangles kept per polygon while its screen points are the same to the
    // bit — the ear clipping depends on nothing else —: until v0.8.158 every polygon was cut up
    // again every frame)
    TRIS.with(|m| {
        let mut m = m.borrow_mut();
        let e = m.entry(slot).or_default();
        let same = e.0.len() == pts.len() * 2 && e.0.chunks_exact(2).zip(pts).all(|(b, q)| b[0] == q.x.to_bits() && b[1] == q.y.to_bits());
        if !same {
            let w: Vec<P> = pts.iter().map(|q| [q.x as f64, q.y as f64]).collect();
            e.0 = pts.iter().flat_map(|q| [q.x.to_bits(), q.y.to_bits()]).collect();
            e.1 = ed::triangulate(&w);
        }
        for &[a, b, c] in &e.1 {
            mesh.add_triangle(a as u32, b as u32, c as u32);
        }
    });
    p.add(Shape::mesh(mesh));
}

/// (v0.8.159) `fill_poly`'s triangles: per (face, kind, index) the screen points' bits they were
/// cut from, and the triangles.
type TriCache = std::collections::HashMap<(u32, u8, usize), (Vec<u32>, Vec<[usize; 3]>)>;
thread_local! {
    static TRIS: std::cell::RefCell<TriCache> = std::cell::RefCell::new(std::collections::HashMap::new());
}

/// A text chip (rounded background) at `at` (left-top); returns its rect.
fn chip(p: &egui::Painter, at: Pos2, text: &str, col: Color32, bg: Color32, font: &FontId) -> Rect {
    let g = p.layout_no_wrap(text.to_string(), font.clone(), col);
    let r = Rect::from_min_size(at, g.size() + Vec2::new(8.0, 3.0));
    p.rect_filled(r, 3.0, bg);
    p.galley(r.min + Vec2::new(4.0, 1.5), g, col);
    r
}

/// One labelled number field of the panel.
fn num(ui: &mut egui::Ui, label: &str, v: &mut f64, range: std::ops::RangeInclusive<f64>, speed: f64, suffix: &str, dec: usize, drag: &mut bool) -> bool {
    ui.horizontal(|ui| {
        ui.add_sized([86.0, 16.0], egui::Label::new(egui::RichText::new(label).color(Color32::from_gray(175))).truncate());
        let r = ui.add(egui::DragValue::new(v).range(range).clamp_existing_to_range(false).speed(speed).suffix(suffix).max_decimals(dec));
        *drag |= r.dragged();
        r.changed()
    })
    .inner
}

/// A number in an antenna's type settings (`p` map; missing = the type's default).
fn pnum(ui: &mut egui::Ui, a: &mut AntJ, key: &str, label: &str, def: f64, range: std::ops::RangeInclusive<f64>, speed: f64, suffix: &str, drag: &mut bool) -> bool {
    let mut v = a.p.get(key).and_then(|x| x.as_f64()).unwrap_or(def);
    let ch = num(ui, label, &mut v, range, speed, suffix, 3, drag);
    if ch {
        a.p.insert(key.into(), serde_json::json!(v));
    }
    ch
}

/// A choice line of the panel (a combo box with labels).
fn pick_str(ui: &mut egui::Ui, id: impl std::hash::Hash + std::fmt::Debug, label: &str, cur: &mut String, opts: &[(String, String)]) -> bool {
    let mut ch = false;
    ui.horizontal(|ui| {
        ui.add_sized([86.0, 16.0], egui::Label::new(egui::RichText::new(label).color(Color32::from_gray(175))).truncate());
        let shown = opts.iter().find(|o| o.0 == *cur).map_or(cur.clone(), |o| o.1.clone());
        // (P8: fits the panel: the label, the spacing, the combo's arrow and margins)
        let w = (ui.available_width() - 34.0).clamp(60.0, 120.0);
        egui::ComboBox::from_id_salt(id).icon(crate::ui_kit::chevron).selected_text(shown).width(w).show_ui(ui, |ui| {
            for (k, l) in opts {
                if ui.selectable_label(*cur == *k, l).clicked() && *cur != *k {
                    *cur = k.clone();
                    ch = true;
                }
            }
        });
    });
    ch
}

/// Material choice: the presets, the scene's custom materials, "custom" (makes one: ε_r, σ).
fn material_ui(ui: &mut egui::Ui, id: impl std::hash::Hash + std::fmt::Debug, sc_mats: &mut Vec<MatJ>, mat: &mut String, obj_id: u32, drag: &mut bool) -> bool {
    use ntsc_core::rf::physics::Material;
    let mut opts: Vec<(String, String)> = Material::PRESETS.iter().map(|m| (m.key().to_string(), mat_label(m.key()))).collect();
    for m in sc_mats.iter() {
        opts.push((m.name.clone(), format!("{} (custom)", m.name)));
    }
    let custom_new = format!("custom {obj_id}");
    if !opts.iter().any(|o| o.0 == custom_new) {
        opts.push((custom_new.clone(), "Custom ε_r / σ…".into()));
    }
    let mut ch = pick_str(ui, id, "Material", mat, &opts);
    if ch && *mat == custom_new && !sc_mats.iter().any(|m| m.name == custom_new) {
        // a new custom material, starting from concrete's VHF values
        sc_mats.push(MatJ { name: custom_new.clone(), eps_r: 5.24, sigma: 0.01, extra: Default::default() });
    }
    if let Some(m) = sc_mats.iter_mut().find(|m| m.name == *mat) {
        ch |= num(ui, "ε_r", &mut m.eps_r, 1.0..=100.0, 0.05, "", 2, drag);
        ch |= num(ui, "σ", &mut m.sigma, 0.0..=1e7, 0.001, " S/m", 4, drag);
    } else if Material::from_key(mat).is_none() {
        ui.colored_label(Color32::from_rgb(240, 190, 90), format!("unknown material \"{mat}\": concrete"));
    }
    ch
}

// ------------------------------------------------------------------------------------------------
// (P8) the built-in modulators on the face (owner I.8: everything on the face; their settings are
// the module's own params — `v{i}_*` / `a{j}_*`, the inspector's — shown and edited here)

/// The band the modulators' carriers sit in (MHz): its start (the `start` param) and width.
#[derive(Clone, Copy)]
struct BandMhz {
    start: f64,
    width: f64,
}

impl BandMhz {
    /// A carrier's absolute frequency from its in-band offset (the param), clamped into the band.
    fn abs(&self, off: f64) -> f64 {
        self.start + off.clamp(0.0, self.width)
    }
}

/// Feed f (0–3 video, 4–7 sound): its param prefix and number ("v", 1).
fn mod_of(f: usize) -> (&'static str, usize) {
    if f < 4 { ("v", f + 1) } else { ("a", f - 3) }
}

/// A modulator's name ("Video 1").
fn mod_name(f: usize) -> String {
    let (p, k) = mod_of(f);
    format!("{} {k}", if p == "v" { "Video" } else { "Audio" })
}

/// A modulator's carrier (absolute MHz, clamped into the band).
fn mod_carrier(params: &ParamSet, f: usize, b: BandMhz) -> f64 {
    let (p, k) = mod_of(f);
    b.abs(params.get(&format!("{p}{k}_f")) as f64)
}

/// A param's value clamped to [lo, hi] when set from the face.
fn pset(params: &mut ParamSet, key: &str, v: f64, lo: f64, hi: f64) {
    params.set(key, v.clamp(lo, hi) as f32);
}

/// A choice param as a combo box (its labels; `w` its width).
fn pchoice(ui: &mut egui::Ui, salt: impl std::hash::Hash + std::fmt::Debug, params: &mut ParamSet, key: &str, labels: &[&str], w: f32) -> bool {
    let cur = params.idx(key).min(labels.len().saturating_sub(1));
    let mut ch = false;
    egui::ComboBox::from_id_salt(salt).icon(crate::ui_kit::chevron).selected_text(labels.get(cur).copied().unwrap_or("?")).width(w).show_ui(ui, |ui| {
        for (i, l) in labels.iter().enumerate() {
            if ui.selectable_label(i == cur, *l).clicked() && i != cur {
                params.set(key, i as f32);
                ch = true;
            }
        }
    });
    ch
}

/// A float param as a drag value (clamped to [lo, hi]).
#[allow(clippy::too_many_arguments)]
fn pdrag(ui: &mut egui::Ui, params: &mut ParamSet, key: &str, lo: f64, hi: f64, speed: f64, suffix: &str, dec: usize, drag: &mut bool) -> bool {
    let mut v = params.get(key) as f64;
    let r = ui.add(egui::DragValue::new(&mut v).range(lo..=hi).speed(speed).suffix(suffix).max_decimals(dec));
    *drag |= r.dragged();
    if r.changed() {
        pset(params, key, v, lo, hi);
    }
    r.changed()
}

/// One built-in modulator's settings (feed f), bound to the module's params; only what applies
/// to its modulation is shown (FM deviation for FM video; deviation and pre-emphasis for WFM /
/// NFM, the depth for AM sound; the sound carrier of a video TX and its level). The carrier is
/// shown and edited as an absolute frequency (band start + the param's offset), clamped to the
/// band, its range beside it. `compact`: the Modulators list (mode and carrier on one line, the
/// rest on the next, short labels; the band's range once above the list).
/// Changes only the feed: the module re-traces nothing for it (the channel's paths are kept).
fn modulator_ui(ui: &mut egui::Ui, salt: (u32, usize), params: &mut ParamSet, f: usize, b: BandMhz, compact: bool, drag: &mut bool) -> bool {
    use ntsc_core::patch::modules::sdr::{EMPH, TX_A_MODES, TX_V_MODES, TX_V_SHORT};
    let (p, k) = mod_of(f);
    let key = |n: &str| format!("{p}{k}_{n}");
    let mut ch = false;
    let dim = |t: &str| egui::RichText::new(t).color(Color32::from_gray(175));
    // (the button shows the short name, the list the full ones: the panel is narrow)
    let (modes, short): (&[&str], &[&str]) = if p == "v" { (TX_V_MODES, TX_V_SHORT) } else { (TX_A_MODES, TX_A_MODES) };
    let mode_combo = |ui: &mut egui::Ui, params: &mut ParamSet, w: f32| -> bool {
        let km = key("mod");
        let cur = params.idx(&km).min(modes.len() - 1);
        let mut c = false;
        egui::ComboBox::from_id_salt(("rf_mod", salt.0, salt.1, f)).icon(crate::ui_kit::chevron).selected_text(short[cur]).width(w).show_ui(ui, |ui| {
            for (i, l) in modes.iter().enumerate() {
                if ui.selectable_label(i == cur, *l).clicked() && i != cur {
                    params.set(&km, i as f32);
                    c = true;
                }
            }
        })
        .response
        .on_hover_text(modes[cur]);
        c
    };
    let carrier = |ui: &mut egui::Ui, params: &mut ParamSet, drag: &mut bool| -> bool {
        let off = params.get(&key("f")) as f64;
        let mut abs = b.abs(off);
        let r = ui.add(egui::DragValue::new(&mut abs).range(b.start..=b.start + b.width).speed(0.01).suffix(" MHz").max_decimals(3)).on_hover_text(format!("{} carrier, absolute (the band: {:.2} – {:.2} MHz)", if p == "v" { "vision" } else { "sound" }, b.start, b.start + b.width));
        *drag |= r.dragged();
        if r.changed() {
            // (the param is the offset in the band; its own range is 0–72 MHz: the widest band)
            pset(params, &key("f"), abs - b.start, 0.0, b.width.min(72.0));
        }
        r.changed()
    };
    let m = params.idx(&key("mod"));
    if compact {
        ui.horizontal(|ui| {
            ch |= mode_combo(ui, params, 62.0);
            ch |= carrier(ui, params, drag);
        });
        ui.horizontal_wrapped(|ui| {
            ui.label(dim("lvl"));
            ch |= pdrag(ui, params, &key("db"), -120.0, 0.0, 0.1, " dB", 1, drag);
            if p == "v" {
                if m == 2 {
                    ui.label(dim("dev"));
                    ch |= pdrag(ui, params, &key("dev"), 0.5, 12.0, 0.01, " MHz", 2, drag);
                }
                ui.label(dim("snd"));
                ch |= pchoice(ui, ("rf_snd", salt.0, salt.1, f), params, &key("snd"), ntsc_core::rf::module::SND, 62.0);
                if params.idx(&key("snd")) > 0 {
                    ch |= pdrag(ui, params, &key("snd_db"), -40.0, 0.0, 0.1, " dB", 1, drag);
                }
            } else if m <= 1 {
                ui.label(dim("dev"));
                ch |= pdrag(ui, params, &key("dev"), 0.5, 150.0, 0.1, " kHz", 1, drag);
                ch |= pchoice(ui, ("rf_emph", salt.0, salt.1, f), params, &key("emph"), EMPH, 52.0);
            } else if m == 2 {
                ui.label(dim("depth"));
                ch |= pdrag(ui, params, &key("depth"), 0.0, 1.0, 0.005, "", 3, drag);
            }
        });
        return ch;
    }
    let label = |ui: &mut egui::Ui, t: &str| {
        ui.add_sized([86.0, 16.0], egui::Label::new(dim(t)).truncate());
    };
    // (the label, the spacing and the combo's own arrow and margins fit the panel)
    let combo_w = (ui.available_width() - 86.0 - 34.0).clamp(60.0, 170.0);
    ui.horizontal(|ui| {
        label(ui, "Modulation");
        ch |= mode_combo(ui, params, combo_w);
    });
    ui.horizontal(|ui| {
        label(ui, if p == "v" { "Vision carrier" } else { "Carrier" });
        ch |= carrier(ui, params, drag);
    });
    ui.label(egui::RichText::new(format!("  band {:.2} – {:.2} MHz", b.start, b.start + b.width)).small().color(Color32::from_gray(140)));
    ui.horizontal(|ui| {
        label(ui, "Level");
        ch |= pdrag(ui, params, &key("db"), -120.0, 0.0, 0.1, " dB", 1, drag);
        ui.label(egui::RichText::new("re TX power").small().color(Color32::from_gray(140)));
    });
    if p == "v" {
        if m == 2 {
            ui.horizontal(|ui| {
                label(ui, "FM deviation");
                ch |= pdrag(ui, params, &key("dev"), 0.5, 12.0, 0.01, " MHz", 2, drag);
            });
        }
        ui.horizontal(|ui| {
            label(ui, "Sound from");
            ch |= pchoice(ui, ("rf_snd", salt.0, salt.1, f), params, &key("snd"), ntsc_core::rf::module::SND, combo_w.min(80.0));
        });
        if params.idx(&key("snd")) > 0 {
            ui.horizontal(|ui| {
                label(ui, "Sound level");
                ch |= pdrag(ui, params, &key("snd_db"), -40.0, 0.0, 0.1, " dB", 1, drag);
            });
        }
    } else {
        if m <= 1 {
            ui.horizontal(|ui| {
                label(ui, "Deviation");
                ch |= pdrag(ui, params, &key("dev"), 0.5, 150.0, 0.1, " kHz", 1, drag);
            });
            ui.horizontal(|ui| {
                label(ui, "Pre-emphasis");
                ch |= pchoice(ui, ("rf_emph", salt.0, salt.1, f), params, &key("emph"), EMPH, combo_w.min(70.0));
            });
        }
        if m == 2 {
            ui.horizontal(|ui| {
                label(ui, "AM depth");
                ch |= pdrag(ui, params, &key("depth"), 0.0, 1.0, 0.005, "", 3, drag);
            });
        }
    }
    ch
}

/// The TX antennas a modulator feeds (scene ids).
fn fed_txs(sc: &SceneJ, f: usize) -> Vec<u32> {
    sc.ants.iter().filter(|a| a.is_tx() && a.feed_index() == Some(f)).map(|a| a.id).collect()
}

/// (P8) The Modulators section: all eight built-in modulators, each with its modulation and
/// carrier (and what applies), marked with the TX it feeds and whether its input is patched.
fn modulators_ui(ui: &mut egui::Ui, id: u32, params: &mut ParamSet, sc: &SceneJ, b: BandMhz, feeds_on: u32, drag: &mut bool) {
    ui.label(egui::RichText::new("Modulators").strong().color(Color32::from_gray(235)));
    ui.label(egui::RichText::new(format!("the module's built-in transmitters (shared by every TX on the feed); carriers in the band {:.2} – {:.2} MHz", b.start, b.start + b.width)).small().color(Color32::from_gray(150)));
    for f in 0..8 {
        ui.add_space(3.0);
        let txs = fed_txs(sc, f);
        let on = feeds_on & (1 << f) != 0;
        let (txt, col) = match (txs.is_empty(), on) {
            (true, _) => ("not fed to a TX".to_string(), Color32::from_gray(130)),
            (false, true) => (format!("feeds TX {}", txs.iter().map(|i| i.to_string()).collect::<Vec<_>>().join(", ")), Color32::from_rgb(120, 220, 140)),
            (false, false) => (format!("feeds TX {} (input not patched)", txs.iter().map(|i| i.to_string()).collect::<Vec<_>>().join(", ")), Color32::from_rgb(240, 190, 90)),
        };
        ui.horizontal_wrapped(|ui| {
            ui.label(egui::RichText::new(mod_name(f)).strong().color(if txs.is_empty() { Color32::from_gray(190) } else { Color32::WHITE }));
            ui.label(egui::RichText::new(txt).small().color(col));
        });
        modulator_ui(ui, (id, 1), params, f, b, true, drag);
    }
}

/// |H(f)| or the power-delay profile of a pair (dB values, x from x0 to x1 in `unit`).
#[allow(clippy::too_many_arguments)]
fn plot(p: &egui::Painter, r: Rect, title: &str, ys: &[f32], x0: f64, x1: f64, unit: &str, mark: Option<f64>, stems: &[(f64, f32)], range_db: f32, font: &FontId, ticks: &[(f64, String)]) {
    p.rect_filled(r, 2.0, Color32::from_rgb(10, 12, 16));
    p.rect_stroke(r, 2.0, Stroke::new(1.0, Color32::from_gray(55)), egui::StrokeKind::Inside);
    let top = ys.iter().copied().chain(stems.iter().map(|s| s.1)).filter(|v| v.is_finite()).fold(f32::MIN, f32::max);
    p.text(r.min + Vec2::new(4.0, 2.0), Align2::LEFT_TOP, title, font.clone(), Color32::from_gray(210));
    if top == f32::MIN || ys.is_empty() {
        p.text(r.center(), Align2::CENTER_CENTER, "—", font.clone(), Color32::from_gray(120));
        return;
    }
    let hi = (top / 10.0).ceil() * 10.0;
    let lo = hi - range_db;
    let g = Rect::from_min_max(r.min + Vec2::new(30.0, 15.0), r.max - Vec2::new(4.0, 13.0));
    let yof = |v: f32| g.max.y - ((v - lo) / (hi - lo)).clamp(0.0, 1.0) * g.height();
    let xof = |x: f64| g.min.x + (((x - x0) / (x1 - x0).max(1e-12)) as f32).clamp(0.0, 1.0) * g.width();
    for k in 0..=2 {
        let v = hi - range_db * k as f32 / 2.0;
        let y = yof(v);
        p.line_segment([Pos2::new(g.min.x, y), Pos2::new(g.max.x, y)], Stroke::new(1.0, Color32::from_gray(34)));
        p.text(Pos2::new(g.min.x - 2.0, y), Align2::RIGHT_CENTER, format!("{v:.0}"), font.clone(), Color32::from_gray(140));
    }
    p.text(Pos2::new(g.min.x, r.max.y - 1.0), Align2::LEFT_BOTTOM, format!("{x0:.1}"), font.clone(), Color32::from_gray(140));
    p.text(Pos2::new(g.max.x, r.max.y - 1.0), Align2::RIGHT_BOTTOM, format!("{x1:.1} {unit}"), font.clone(), Color32::from_gray(140));
    if let Some(m) = mark {
        let x = xof(m);
        p.line_segment([Pos2::new(x, g.min.y), Pos2::new(x, g.max.y)], Stroke::new(1.0, Color32::from_rgb(200, 120, 60)));
    }
    // (P8) the fed modulators' carriers: ticks on the frequency axis, labels where they fit
    let mut last_lab = f32::MIN;
    let mut ts: Vec<&(f64, String)> = ticks.iter().filter(|t| t.0 >= x0 && t.0 <= x1).collect();
    ts.sort_by(|a, b| a.0.total_cmp(&b.0));
    for (x, lab) in ts {
        let xx = xof(*x);
        p.line_segment([Pos2::new(xx, g.max.y - 5.0), Pos2::new(xx, g.max.y + 3.0)], Stroke::new(1.5, Color32::from_rgb(255, 170, 80)));
        if xx - last_lab > 13.0 {
            p.text(Pos2::new(xx, g.max.y - 6.0), Align2::CENTER_BOTTOM, lab, font.clone(), Color32::from_rgb(255, 190, 110));
            last_lab = xx;
        }
    }
    for &(x, v) in stems {
        let xx = xof(x);
        p.line_segment([Pos2::new(xx, g.max.y), Pos2::new(xx, yof(v))], Stroke::new(1.0, Color32::from_rgba_unmultiplied(255, 220, 120, 150)));
    }
    let n = ys.len().max(2);
    let pts: Vec<Pos2> = ys.iter().enumerate().map(|(i, &v)| Pos2::new(g.min.x + i as f32 / (n - 1) as f32 * g.width(), yof(v))).collect();
    p.add(Shape::line(pts, Stroke::new(1.3, Color32::from_rgb(120, 220, 240))));
}

impl PatchUi {
    /// The RF field's face (`r`: its whole area on the module).
    pub(super) fn rf_face(&mut self, ui: &mut egui::Ui, painter: &egui::Painter, id: u32, node: &mut Node, r: Rect) {
        let heat = self.rf_heat_tex(ui, id);
        // ((v0.8.159) the live values borrowed, not copied: nothing here changes them)
        let (vals, ov): (Option<&[f32]>, Option<std::sync::Arc<Overlay>>) = match self.viz.get(&id) {
            Some(VizState::Rf { vals, ov, .. }) => (Some(vals.as_slice()), ov.clone()),
            Some(VizState::Values(v)) => (Some(v.as_slice()), None),
            _ => (None, None),
        };
        let vals = vals.filter(|v| v.len() >= vk::LEN);
        let wheel = self.eq_scroll;
        let engine_pct = self.perf.get(&id).map(|p| p.0);
        let to_screen = ui.ctx().layer_transform_to_global(ui.layer_id());
        let scr = |q: Rect| to_screen.map_or(q, |t| t * q);
        let now = ui.input(|i| i.time);
        let st = self.rf_ed.entry(id).or_insert_with(|| RfEd::new(&node.data));
        // the node data changed elsewhere (inspector JSON, patch load): reload, undo kept
        // ((v0.8.159) compared as text: the length, then the bytes)
        if node.data != st.src {
            st.ed.reload(Data::parse(&node.data).0);
            st.src.clone_from(&node.data);
        }
        // the Display size choice changed: back to its size (the handle's size dropped)
        let size_idx = node.params.idx("size");
        if st.last_size.is_some_and(|s| s != size_idx) {
            node.params.set("face_w", 0.0);
            node.params.set("face_h", 0.0);
        }
        st.last_size = Some(size_idx);
        let f_top = vals.as_ref().filter(|v| v[vk::F_TOP_MHZ] > 0.0).map_or(ntsc_core::rf::scene_json::DEFAULT_F_TOP, |v| v[vk::F_TOP_MHZ] as f64 * 1e6);
        st.ed.f_top = f_top;
        let font = super::theme::face(10.0);
        let small = super::theme::face(9.0);
        painter.rect_filled(r, 3.0, Color32::from_rgb(14, 18, 22));
        // ---- layout
        let tb_h = 22.0;
        let status_h = 30.0;
        let panel_w = (r.width() * 0.30).clamp(200.0, 330.0);
        let tb = Rect::from_min_size(r.min + Vec2::new(2.0, 2.0), Vec2::new(r.width() - 4.0, tb_h));
        let map = Rect::from_min_max(Pos2::new(r.min.x + 2.0, tb.max.y + 3.0), Pos2::new(r.max.x - panel_w - 6.0, r.max.y - status_h));
        let panel = Rect::from_min_max(Pos2::new(map.max.x + 4.0, tb.max.y + 3.0), Pos2::new(r.max.x - 2.0, r.max.y - status_h));
        let clip_all = painter.clip_rect().intersect(r);
        let pr = painter.with_clip_rect(clip_all);
        // ---- tool bar
        let mut new_tool = None;
        let mut x = tb.min.x;
        for t in Tool::ALL {
            let br = Rect::from_min_size(Pos2::new(x, tb.min.y), Vec2::splat(tb_h));
            let resp = ui.interact(br, ui.make_persistent_id(("rf_tool", id, t as u8)), Sense::click());
            let on = st.ed.tool == t;
            pr.rect_filled(br, 3.0, if on { Color32::from_rgb(0, 92, 128) } else if resp.hovered() { Color32::from_gray(62) } else { Color32::from_gray(38) });
            tool_icon(&pr, br, t, if on { Color32::WHITE } else { Color32::from_gray(210) });
            if resp.clicked() {
                new_tool = Some(t);
            }
            // ((v0.8.159) the words made only when shown, `hover_with`)
            super::hover_with(resp, || format!("{} ({})\n{}", t.name(), t.key(), t.hint()));
            x += tb_h + 2.0;
        }
        x += 6.0;
        let text_btn = |ui: &mut egui::Ui, x: &mut f32, label: &str, tip: &str, on: bool, salt: &str| -> bool {
            let g = pr.layout_no_wrap(label.to_string(), font.clone(), Color32::WHITE);
            let br = Rect::from_min_size(Pos2::new(*x, tb.min.y), Vec2::new(g.size().x + 12.0, tb_h));
            *x += br.width() + 2.0;
            if br.max.x > tb.max.x {
                return false;
            }
            let resp = ui.interact(br, ui.make_persistent_id(("rf_tb", id, salt)), if on { Sense::click() } else { Sense::hover() });
            pr.rect_filled(br, 3.0, if !on { Color32::from_gray(28) } else if resp.hovered() { Color32::from_gray(62) } else { Color32::from_gray(38) });
            pr.galley(br.center() - g.size() * 0.5, g, if on { Color32::from_gray(230) } else { Color32::from_gray(100) });
            let c = resp.clicked();
            resp.on_hover_text(tip);
            c
        };
        let (cu, cr) = (st.ed.hist.can_undo(), st.ed.hist.can_redo());
        let undo = text_btn(ui, &mut x, "Undo", "Undo (Ctrl+Z)", cu, "undo");
        let redo = text_btn(ui, &mut x, "Redo", "Redo (Ctrl+Y / Ctrl+Shift+Z)", cr, "redo");
        let scenes = text_btn(ui, &mut x, "Scene…", "The scene's settings: world size, example scenes, presets (deselects)", true, "scenes");
        let x_mods = x;
        let mods_b = text_btn(ui, &mut x, "Modulators", "The built-in modulators (Video 1–4, Audio 1–4): modulation, carrier, level, and the TX each feeds", true, "mods");
        if st.mods && x - 2.0 <= tb.max.x {
            // (shown: the selected tools' colour round it)
            pr.rect_stroke(Rect::from_min_max(Pos2::new(x_mods, tb.min.y), Pos2::new(x - 2.0, tb.max.y)), 3.0, Stroke::new(1.5, Color32::from_rgb(0, 140, 190)), egui::StrokeKind::Inside);
        }
        let fit = text_btn(ui, &mut x, "Fit", "Zoom to fit the world (F)", true, "fit");
        if let Some(t) = new_tool {
            st.ed.set_tool(t);
        }
        if undo {
            st.ed.key(ed::Key::Undo);
        }
        if redo {
            st.ed.key(ed::Key::Redo);
        }
        if scenes {
            st.ed.sel = None;
            st.ed.set_tool(Tool::Select);
            st.panel_scroll = 0.0;
            st.mods = false;
        }
        if mods_b {
            st.mods = !st.mods;
            st.panel_scroll = 0.0;
        }
        // (a new selection on the map shows its settings again)
        let sel_before = st.ed.sel;
        // ---- the view (the world fitted into the map less the colour bar's strip)
        let hm_on = vals.as_ref().is_some_and(|v| v[vk::HM] >= 0.5);
        let fit_r = Rect::from_min_max(map.min + Vec2::new(0.0, if hm_on { 16.0 } else { 0.0 }), map.max - Vec2::new(if hm_on { 44.0 } else { 0.0 }, 0.0));
        let b = st.ed.scene().bounds();
        let (bw, bh) = ((b[2] - b[0]).max(1.0), (b[3] - b[1]).max(1.0));
        let s_fit = (fit_r.width() as f64 / bw).min(fit_r.height() as f64 / bh) * 0.96;
        if fit {
            st.zoom = 1.0;
            st.centre = None;
        }
        let mut view = View { o: fit_r.center(), c: st.centre.unwrap_or([(b[0] + b[2]) * 0.5, (b[1] + b[3]) * 0.5]), s: s_fit * st.zoom };
        // pixel sizes in metres: hit tolerance 6 px, azimuth handle 26 px, grid ≥ 28 px
        st.ed.tol = 6.0 / view.s;
        st.ed.az_len = 26.0 / view.s;
        let grid = ed::nice_step(28.0 / view.s);
        st.ed.grid = grid;
        // ---- map input
        let resp = ui.interact(map, ui.make_persistent_id(("rf_map", id)), Sense::click_and_drag());
        let (mods, origin) = ui.input(|i| (Mods { shift: i.modifiers.shift, ctrl: i.modifiers.command || i.modifiers.ctrl }, i.pointer.press_origin()));
        let origin = origin.map(|o| to_screen.map_or(o, |t| t.inverse() * o));
        let hover_w = resp.hover_pos().map(|q| view.from(q));
        if resp.drag_started_by(egui::PointerButton::Primary) {
            let o = origin.filter(|o| map.contains(*o)).or(resp.interact_pointer_pos()).unwrap_or(map.center());
            st.ed.press(view.from(o), mods);
            st.pan = st.ed.tool == Tool::Select && !st.ed.has_drag();
        }
        if resp.dragged_by(egui::PointerButton::Primary) {
            if st.pan {
                let d = resp.drag_delta();
                view.c = [view.c[0] - d.x as f64 / view.s, view.c[1] + d.y as f64 / view.s];
                st.centre = Some(view.c);
            } else if let Some(q) = resp.interact_pointer_pos() {
                st.ed.drag(view.from(q), mods);
            }
        }
        if resp.drag_stopped_by(egui::PointerButton::Primary) {
            if !st.pan {
                if let Some(q) = resp.interact_pointer_pos() {
                    st.ed.release(view.from(q), mods);
                }
            }
            st.pan = false;
        }
        if let Some(q) = resp.interact_pointer_pos() {
            if resp.double_clicked() {
                st.ed.double_click(view.from(q), mods);
            } else if resp.clicked() {
                st.ed.click(view.from(q), mods);
            }
        }
        if resp.clicked_by(egui::PointerButton::Secondary) {
            st.ed.right_click();
        }
        if resp.dragged_by(egui::PointerButton::Secondary) || resp.dragged_by(egui::PointerButton::Middle) {
            let d = resp.drag_delta();
            view.c = [view.c[0] - d.x as f64 / view.s, view.c[1] + d.y as f64 / view.s];
            st.centre = Some(view.c);
        }
        // wheel: zoom about the pointer (the canvas does not zoom over the map); over the panel:
        // scroll it
        let hover_screen = ui.ctx().pointer_hover_pos();
        if wheel != 0.0 {
            if let Some(hp) = resp.hover_pos() {
                let w = view.from(hp);
                let z = (st.zoom * (wheel as f64 * 0.003).exp()).clamp(0.2, 400.0);
                st.zoom = z;
                view.s = s_fit * z;
                view.c = [w[0] - (hp.x - view.o.x) as f64 / view.s, w[1] + (hp.y - view.o.y) as f64 / view.s];
                st.centre = Some(view.c);
            } else if hover_screen.is_some_and(|p| scr(panel).contains(p)) {
                st.panel_scroll = (st.panel_scroll - wheel).max(0.0);
            }
        }
        // keys (the pointer over the face, no text field focused)
        // (the canvas is a transformed layer: the pointer back into its coordinates)
        let over_face = ui.ctx().pointer_hover_pos().map(|p| to_screen.map_or(p, |t| t.inverse() * p)).is_some_and(|p| r.contains(p) && painter.clip_rect().contains(p));
        if over_face && !ui.ctx().text_edit_focused() {
            use egui::{Key as K, Modifiers as M};
            let keys = ui.input_mut(|i| {
                let mut v = Vec::new();
                if i.consume_key(M::COMMAND | M::SHIFT, K::Z) || i.consume_key(M::COMMAND, K::Y) {
                    v.push(ed::Key::Redo);
                }
                if i.consume_key(M::COMMAND, K::Z) {
                    v.push(ed::Key::Undo);
                }
                for (k, e) in [(K::Enter, ed::Key::Enter), (K::Escape, ed::Key::Escape), (K::Backspace, ed::Key::Backspace), (K::Delete, ed::Key::Delete)] {
                    if i.consume_key(M::NONE, k) || i.consume_key(M::SHIFT, k) {
                        v.push(e);
                    }
                }
                v
            });
            for k in keys {
                st.ed.key(k);
            }
            let letter = ui.input_mut(|i| {
                let mut t = None;
                for tool in Tool::ALL {
                    let key = egui::Key::from_name(&tool.key().to_string());
                    if let Some(k) = key {
                        if i.consume_key(M::NONE, k) {
                            t = Some(tool);
                        }
                    }
                }
                if i.consume_key(M::NONE, K::F) {
                    t = Some(Tool::Select);
                    st.zoom = 1.0;
                    st.centre = None;
                }
                t
            });
            if let Some(t) = letter {
                st.ed.set_tool(t);
            }
        }
        if st.ed.sel.is_some() && st.ed.sel != sel_before {
            st.mods = false;
        }
        // ---- draw the map
        let pc = painter.with_clip_rect(map.intersect(painter.clip_rect()));
        pc.rect_filled(map, 2.0, Color32::from_rgb(10, 13, 16));
        let sc = st.ed.scene().clone();
        let world = Rect::from_two_pos(view.to([0.0, 0.0]), view.to([sc.world.w.max(1.0), sc.world.h.max(1.0)]));
        pc.rect_filled(world, 0.0, Color32::from_rgb(20, 26, 30));
        // grid over the visible area (minor every `grid`, major every 5)
        {
            let w0 = view.from(map.left_bottom());
            let w1 = view.from(map.right_top());
            let (gx0, gx1) = ((w0[0] / grid).floor() as i64, (w1[0] / grid).ceil() as i64);
            let (gy0, gy1) = ((w0[1] / grid).floor() as i64, (w1[1] / grid).ceil() as i64);
            if (gx1 - gx0) < 400 && (gy1 - gy0) < 400 {
                for k in gx0..=gx1 {
                    let col = if k % 5 == 0 { Color32::from_rgb(38, 48, 56) } else { Color32::from_rgb(27, 34, 40) };
                    let xx = view.to([k as f64 * grid, 0.0]).x;
                    pc.line_segment([Pos2::new(xx, map.min.y), Pos2::new(xx, map.max.y)], Stroke::new(1.0, col));
                }
                for k in gy0..=gy1 {
                    let col = if k % 5 == 0 { Color32::from_rgb(38, 48, 56) } else { Color32::from_rgb(27, 34, 40) };
                    let yy = view.to([0.0, k as f64 * grid]).y;
                    pc.line_segment([Pos2::new(map.min.x, yy), Pos2::new(map.max.x, yy)], Stroke::new(1.0, col));
                }
            }
        }
        // the heatmap (under the scene)
        let heat = heat.filter(|_| hm_on);
        if let Some((tex, img)) = &heat {
            let ir = Rect::from_two_pos(view.to([img.rect[0], img.rect[1]]), view.to([img.rect[2], img.rect[3]]));
            let a = (node.params.get("hm_alpha").clamp(0.0, 1.0) * 255.0).round() as u8;
            pc.image(*tex, ir, Rect::from_min_max(Pos2::ZERO, Pos2::new(1.0, 1.0)), Color32::from_white_alpha(a));
        }
        let sel = st.ed.sel;
        let is_sel = |k: Kind, i: usize| sel == Some(Sel { kind: k, i });
        let halo = Color32::from_rgba_unmultiplied(255, 255, 255, 200);
        for (i, g) in sc.regions.iter().enumerate() {
            let pts: Vec<Pos2> = g.poly.iter().map(|&q| view.to(q)).collect();
            if pts.len() >= 3 {
                fill_poly(&pc, &pts, Color32::from_rgba_unmultiplied(60, 150, 70, 60), (id, 0, i));
                pc.add(Shape::closed_line(pts, Stroke::new(if is_sel(Kind::Region, i) { 2.5 } else { 1.0 }, if is_sel(Kind::Region, i) { halo } else { Color32::from_rgb(80, 170, 90) })));
            }
        }
        for (i, bl) in sc.blocks.iter().enumerate() {
            let pts: Vec<Pos2> = bl.poly.iter().map(|&q| view.to(q)).collect();
            if pts.len() >= 3 {
                let c = mat_color(&bl.mat);
                fill_poly(&pc, &pts, c.gamma_multiply(0.45), (id, 1, i));
                pc.add(Shape::closed_line(pts, Stroke::new(if is_sel(Kind::Block, i) { 2.5 } else { 1.5 }, if is_sel(Kind::Block, i) { halo } else { c })));
            }
        }
        for (i, w) in sc.walls.iter().enumerate() {
            let wpx = (w.t * view.s) as f32;
            if is_sel(Kind::Wall, i) {
                pc.line_segment([view.to(w.a), view.to(w.b)], Stroke::new(wpx.max(1.5) + 4.0, halo));
            }
            pc.line_segment([view.to(w.a), view.to(w.b)], Stroke::new(wpx.max(1.5) + 2.0, Color32::from_rgba_unmultiplied(0, 0, 0, 160)));
            pc.line_segment([view.to(w.a), view.to(w.b)], Stroke::new(wpx.max(1.5), mat_color(&w.mat)));
        }
        // reflectors: the facets the tracer uses (λ/16 at the band's top), joints dotted
        for (i, c) in sc.chains.iter().enumerate() {
            let pts: Vec<Pos2> = ed::chain_pts(c, f_top).iter().map(|&q| view.to(q)).collect();
            let col = mat_color(&c.mat);
            if pts.len() >= 2 {
                if is_sel(Kind::Chain, i) {
                    pc.add(Shape::line(pts.clone(), Stroke::new(((c.t * view.s) as f32).max(2.0) + 4.0, halo)));
                }
                pc.add(Shape::line(pts.clone(), Stroke::new(((c.t * view.s) as f32).max(2.0), col)));
                for q in &pts[1..pts.len() - 1] {
                    pc.circle_filled(*q, 1.6, col.gamma_multiply(0.6));
                }
            }
        }
        // overlays: paths to the selected probe (coloured by power, delays of the strongest)
        let ov_ref = ov.as_deref();
        let probe_ids: Vec<u32> = sc.ants.iter().filter(|a| !a.is_tx()).map(|a| a.id).collect();
        let tx_ids: Vec<u32> = sc.ants.iter().filter(|a| a.is_tx()).map(|a| a.id).collect();
        if let Some(s) = sel.filter(|s| s.kind == Kind::Ant && s.i < sc.ants.len()) {
            let a = &sc.ants[s.i];
            if a.is_tx() {
                st.pair.0 = Some(a.id);
            } else {
                st.pair.1 = Some(a.id);
            }
        }
        let sel_rx = st.pair.1.filter(|i| probe_ids.contains(i)).or(probe_ids.first().copied());
        let sel_tx = st.pair.0.filter(|i| tx_ids.contains(i)).or(tx_ids.first().copied());
        // ((v0.8.136) a debug view, off by default: `dbg_paths`)
        if node.params.get("dbg_paths") >= 0.5 {
            if let (Some(o), Some(rx)) = (ov_ref, sel_rx) {
                let pairs: Vec<&PairViz> = o.pairs.iter().filter(|p| p.rx_id == rx).collect();
                let top = pairs.iter().flat_map(|p| p.paths.iter()).map(|q| q.dbm).fold(f32::MIN, f32::max);
                // (path, of the selected TX, in dBm: a modulator's; a band feed's in dB re its cable)
                let mut all: Vec<(&ntsc_core::rf::worker::PathViz, bool, bool)> = pairs.iter().flat_map(|p| p.paths.iter().map(move |q| (q, Some(p.tx_id) == sel_tx, p.dbm))).collect();
                // within 40 dB of the strongest, weakest first (strong ones on top); 200 at most
                all.retain(|q| q.0.dbm >= top - 40.0);
                all.sort_by(|a, b| a.0.dbm.total_cmp(&b.0.dbm));
                let skip = all.len().saturating_sub(200);
                for (q, _, _) in &all[skip..] {
                    let t = (q.dbm - (top - 40.0)) / 40.0;
                    let pts: Vec<Pos2> = q.pts.iter().map(|&p| view.tof(p)).collect();
                    pc.add(Shape::line(pts, Stroke::new(0.8 + 1.6 * t.clamp(0.0, 1.0), path_col(t))));
                }
                // delay labels of the strongest (one where it does not cover another label or a
                // probe's chip)
                let mut placed: Vec<Rect> = sc.ants.iter().filter(|a| !a.is_tx()).map(|a| Rect::from_min_size(view.to(a.pos) + Vec2::new(-100.0, -20.0), Vec2::new(200.0, 16.0))).collect();
                let n_chips = placed.len();
                for (q, _, in_dbm) in all.iter().rev().take(12) {
                    if placed.len() >= n_chips + 6 {
                        break;
                    }
                    let at = if q.pts.len() > 2 { view.tof(q.pts[1]) } else { view.tof(q.pts[0]).lerp(view.tof(q.pts[q.pts.len() - 1]), 0.5) };
                    let lab = format!("{:.0} ns {:.0} {}", q.ns, q.dbm, if *in_dbm { "dBm" } else { "dB" });
                    // (left of the point near the colour bar's strip)
                    let g = pc.layout_no_wrap(lab.clone(), small.clone(), Color32::WHITE).size() + Vec2::new(8.0, 3.0);
                    let at = if at.x + 3.0 + g.x > fit_r.max.x { at + Vec2::new(-3.0 - g.x, 2.0) } else { at + Vec2::new(3.0, 2.0) };
                    let rr = Rect::from_min_size(at, g);
                    if placed.iter().any(|p| p.expand(1.0).intersects(rr)) {
                        continue;
                    }
                    placed.push(rr);
                    chip(&pc, at, &lab, Color32::from_rgb(255, 230, 160), Color32::from_rgba_unmultiplied(10, 12, 16, 170), &small);
                }
            }
        }
        // antennas, with per-probe level chips: the carriers received from the TX whose feed has
        // a signal (each at its own carrier frequency, power-summed)
        let hm_f = vals.as_ref().map_or(0.0, |v| v[vk::HM_F_MHZ] as f64);
        let feeds_on = vals.as_ref().map_or(0u32, |v| v[vk::FEEDS_ON] as u32);
        let fed = |a: &AntJ| a.feed_index().is_some_and(|f| feeds_on & (1 << f) != 0);
        for (i, a) in sc.ants.iter().enumerate() {
            let c = view.to(a.pos);
            let d = ed::dir(a.az);
            let dv = Vec2::new(d[0] as f32, -d[1] as f32);
            let directional = ed::directional(&a.kind);
            let col = if a.is_tx() { if fed(a) { Color32::from_rgb(250, 90, 80) } else { Color32::from_rgb(150, 90, 86) } } else { Color32::from_rgb(90, 220, 240) };
            if is_sel(Kind::Ant, i) {
                pc.circle_stroke(c, 9.0, Stroke::new(1.5, halo));
            }
            if a.is_tx() {
                pc.add(Shape::convex_polygon(vec![c + Vec2::new(0.0, -6.0), c + Vec2::new(5.0, 4.0), c + Vec2::new(-5.0, 4.0)], col, Stroke::NONE));
                let mut name = if a.name.is_empty() { a.feed.to_uppercase() } else { format!("{} {}", a.name, a.feed.to_uppercase()) };
                if vals.is_some() && !fed(a) {
                    name.push_str(" (no input)");
                }
                pc.text(c + Vec2::new(7.0, -7.0), Align2::LEFT_BOTTOM, name, font.clone(), col);
            } else {
                pc.circle_stroke(c, 4.5, Stroke::new(2.0, col));
                let fed_tx = |id: u32| sc.ants.iter().find(|t| t.id == id).is_some_and(|t| fed(t));
                let lvl = ov_ref.map(|o| {
                    let p: f64 = o.pairs.iter().filter(|p| p.rx_id == a.id && p.dbm && !p.h_db.is_empty() && fed_tx(p.tx_id)).map(|p| {
                        let k = (((p.f_hz - o.f_lo) / o.fs) * p.h_db.len() as f64).round().clamp(0.0, (p.h_db.len() - 1) as f64) as usize;
                        10f64.powf(p.h_db[k] as f64 / 10.0)
                    }).sum();
                    p
                });
                // (v0.8.136) what the band-fed TXs bring (their cables' power spectra through each
                // pair's |H(f)|², mean power): before, a probe reached by band-fed TXs alone read
                // "no TX signal"
                let band_lvl = ov_ref.zip(vals.as_ref()).map(|(o, v)| {
                    let p: f64 = o
                        .pairs
                        .iter()
                        .filter(|p| p.rx_id == a.id && !p.dbm && p.h_db.len() == OV_H && fed_tx(p.tx_id))
                        .filter_map(|p| {
                            let f = sc.ants.iter().find(|t| t.id == p.tx_id)?.feed_index().filter(|&f| f >= 8)?;
                            let s = v.get(vk::BAND_SPEC + (f - 8) * OV_H..vk::BAND_SPEC + (f - 7) * OV_H)?;
                            Some(s.iter().zip(&p.h_db).map(|(s, h)| *s as f64 * 10f64.powf(*h as f64 / 10.0)).sum::<f64>())
                        })
                        .sum();
                    p
                });
                let mut t = if a.name.is_empty() { format!("P{}", a.out) } else { format!("{} P{}", a.name, a.out) };
                let mod_p = lvl.unwrap_or(0.0);
                let band_p = band_lvl.unwrap_or(0.0);
                if mod_p > 0.0 {
                    t.push_str(&format!(" {:.1} dBm", 10.0 * mod_p.log10()));
                }
                if band_p > 0.0 {
                    t.push_str(&format!(" · band {:.1} dBm", 10.0 * band_p.log10()));
                }
                if mod_p <= 0.0 && band_p <= 0.0 && lvl.is_some() && vals.is_some() {
                    t.push_str(" · no TX signal");
                }
                let w = pc.layout_no_wrap(t.clone(), font.clone(), col).size().x + 8.0;
                let at = if c.x + 7.0 + w > fit_r.max.x { c + Vec2::new(-7.0 - w, -18.0) } else { c + Vec2::new(7.0, -18.0) };
                chip(&pc, at, &t, col, Color32::from_rgba_unmultiplied(8, 12, 16, 190), &font);
            }
            if directional {
                pc.line_segment([c, c + dv * 14.0], Stroke::new(1.5, col));
            }
        }
        // the selection's handles (and a selected parabola's focus: an editor aid drawn from the
        // generator's focal length — the solver knows no focus)
        if let Some(s) = sel.filter(|s| ed::valid(&sc, *s)) {
            if s.kind == Kind::Chain && sc.chains[s.i].shape == "parabola" && sc.chains[s.i].focal > 0.0 {
                let c = &sc.chains[s.i];
                let f = view.to([c.pos[0] + c.focal * ed::dir(c.az)[0], c.pos[1] + c.focal * ed::dir(c.az)[1]]);
                let fc = Color32::from_rgb(255, 200, 120);
                pc.circle_filled(f, 6.0, Color32::from_rgba_unmultiplied(10, 12, 16, 170));
                pc.line_segment([f - Vec2::new(5.0, 0.0), f + Vec2::new(5.0, 0.0)], Stroke::new(1.2, fc));
                pc.line_segment([f - Vec2::new(0.0, 5.0), f + Vec2::new(0.0, 5.0)], Stroke::new(1.2, fc));
                chip(&pc, f + Vec2::new(5.0, -17.0), "F", fc, Color32::from_rgba_unmultiplied(10, 12, 16, 170), &small);
            }
            for v in ed::vertices(&sc, s) {
                let q = view.to(v);
                pc.rect(Rect::from_center_size(q, Vec2::splat(7.0)), 1.0, Color32::from_rgb(255, 220, 120), Stroke::new(1.0, Color32::BLACK), egui::StrokeKind::Middle);
            }
            let show_az = match s.kind {
                Kind::Ant => ed::directional(&sc.ants[s.i].kind),
                Kind::Chain => !matches!(sc.chains[s.i].shape.as_str(), "poly" | "polyline"),
                _ => false,
            };
            if show_az {
                if let Some(h) = ed::az_handle(&sc, s, st.ed.az_len) {
                    let o = view.to(ed::vertices(&sc, s)[0]);
                    pc.line_segment([o, view.to(h)], Stroke::new(1.0, Color32::from_rgb(255, 220, 120)));
                    pc.circle(view.to(h), 4.5, Color32::from_rgb(255, 160, 60), Stroke::new(1.0, Color32::BLACK));
                }
            }
        }
        // drawing in progress: the points, the rubber band to the pointer with its length
        let preview = hover_w.map(|w| st.ed.place(w, mods));
        let draft: Vec<P> = if st.ed.tool == Tool::Measure { st.ed.meas.clone() } else { st.ed.draft.clone() };
        let live = !(st.ed.tool == Tool::Measure && st.ed.meas_done);
        if !draft.is_empty() || st.ed.corner.is_some() {
            let dcol = if st.ed.tool == Tool::Measure { Color32::from_rgb(255, 210, 90) } else { Color32::from_rgb(230, 230, 240) };
            let mut pts: Vec<Pos2> = draft.iter().map(|&q| view.to(q)).collect();
            if let (Some(p), true) = (preview, live) {
                if let Some(a) = st.ed.corner {
                    let (pa, pb) = (view.to(a), view.to(p));
                    pc.rect_stroke(Rect::from_two_pos(pa, pb), 0.0, Stroke::new(1.5, dcol), egui::StrokeKind::Middle);
                    pc.text(pb + Vec2::new(6.0, 6.0), Align2::LEFT_TOP, format!("{:.1} × {:.1} m", (p[0] - a[0]).abs(), (p[1] - a[1]).abs()), font.clone(), dcol);
                } else if let Some(&l) = draft.last() {
                    pts.push(view.to(p));
                    pc.text(view.to(p) + Vec2::new(8.0, 8.0), Align2::LEFT_TOP, format!("{:.2} m · {:.0}°", ed::dist(l, p), ed::az_of(l, p)), font.clone(), dcol);
                }
            }
            if matches!(st.ed.tool, Tool::Block | Tool::Region) && pts.len() >= 3 {
                pc.add(Shape::closed_line(pts.clone(), Stroke::new(1.0, dcol.gamma_multiply(0.4))));
            }
            pc.add(Shape::line(pts.clone(), Stroke::new(1.5, dcol)));
            for q in &pts {
                pc.circle_filled(*q, 2.5, dcol);
            }
        }
        if let Some(s) = st.ed.snapped.filter(|_| mods.ctrl) {
            pc.circle_stroke(view.to(s), 6.0, Stroke::new(1.5, Color32::from_rgb(120, 255, 140)));
        }
        // the measurement's readout
        let meas_pts: Vec<P> = if live && st.ed.tool == Tool::Measure { st.ed.meas.iter().copied().chain(preview.filter(|_| !st.ed.meas.is_empty())).collect() } else { st.ed.meas.clone() };
        if st.ed.tool == Tool::Measure {
            if let Some(m) = ed::measure(&meas_pts, hm_f.max(1.0) * 1e6) {
                let mut t = format!("{:.2} m · {:.1} ns · {:.2} λ at {:.2} MHz", m.len, m.ns, m.lam, hm_f);
                if meas_pts.len() >= 3 {
                    t.push_str(&format!("\nexcess over the straight line {:.2} m · {:.1} ns · {:.2} λ", m.excess, m.excess_ns, m.excess_lam));
                }
                let g = pc.layout(t, font.clone(), Color32::from_rgb(255, 220, 120), map.width() - 12.0);
                let rr = Rect::from_min_size(Pos2::new(map.min.x + 4.0, map.max.y - g.size().y - 34.0), g.size() + Vec2::new(8.0, 4.0));
                pc.rect_filled(rr, 3.0, Color32::from_rgba_unmultiplied(10, 12, 16, 200));
                pc.galley(rr.min + Vec2::new(4.0, 2.0), g, Color32::WHITE);
            }
        }
        // the heatmap's label, colour bar and the level under the pointer
        if let Some((_, img)) = &heat {
            heat_overlay(&pc, map, &sc, img, hover_w, &font);
        } else if hm_on {
            pc.text(map.min + Vec2::new(6.0, 4.0), Align2::LEFT_TOP, "heatmap: tracing…", font.clone(), Color32::from_gray(170));
        }
        // the pointer's position and what is under it
        if let Some(w) = hover_w {
            let under = ed::pick(&sc, w, st.ed.tol, f_top, None, st.ed.az_len).map(|h| match h.sel.kind {
                Kind::Wall => format!(" · wall {} ({}, {:.2} m)", sc.walls[h.sel.i].id, mat_label(&sc.walls[h.sel.i].mat), sc.walls[h.sel.i].t),
                Kind::Block => format!(" · block {} ({})", sc.blocks[h.sel.i].id, mat_label(&sc.blocks[h.sel.i].mat)),
                Kind::Region => format!(" · lossy region {} ({:.3} dB/m)", sc.regions[h.sel.i].id, sc.regions[h.sel.i].db_m),
                Kind::Ant => format!(" · {} {} ({})", if sc.ants[h.sel.i].is_tx() { "TX" } else { "probe" }, sc.ants[h.sel.i].id, sc.ants[h.sel.i].kind),
                Kind::Chain => format!(" · reflector {} ({})", sc.chains[h.sel.i].id, sc.chains[h.sel.i].shape),
            });
            let t = format!("({:.1}, {:.1}) m{}", w[0], w[1], under.unwrap_or_default());
            let g = pc.layout_no_wrap(t, font.clone(), Color32::from_gray(210));
            let rr = Align2::RIGHT_BOTTOM.anchor_size(Pos2::new(map.max.x - 3.0, map.max.y - 3.0), g.size() + Vec2::new(6.0, 2.0));
            pc.rect_filled(rr, 2.0, Color32::from_rgba_unmultiplied(10, 12, 16, 180));
            pc.galley(rr.min + Vec2::new(3.0, 1.0), g, Color32::from_gray(210));
        }
        // scale bar
        {
            let bar = ed::nice_step(80.0 / view.s);
            let bl = (bar * view.s) as f32;
            let b0 = Pos2::new(map.min.x + 6.0, map.max.y - 8.0);
            let lab = pc.layout_no_wrap(if bar >= 1.0 { format!("{bar:.0} m") } else { format!("{bar} m") }, font.clone(), Color32::from_gray(210));
            let glab = pc.layout_no_wrap(format!("grid {grid} m · north up"), small.clone(), Color32::from_gray(150));
            let right = (b0.x + bl + 4.0 + lab.size().x).max(b0.x + glab.size().x) + 4.0;
            pc.rect_filled(Rect::from_min_max(Pos2::new(map.min.x + 2.0, map.max.y - 25.0), Pos2::new(right, map.max.y - 2.0)), 2.0, Color32::from_rgba_unmultiplied(10, 12, 16, 170));
            pc.line_segment([b0, b0 + Vec2::new(bl, 0.0)], Stroke::new(2.0, Color32::from_gray(210)));
            pc.line_segment([b0 - Vec2::new(0.0, 3.0), b0 + Vec2::new(0.0, 3.0)], Stroke::new(1.0, Color32::from_gray(210)));
            pc.line_segment([b0 + Vec2::new(bl, -3.0), b0 + Vec2::new(bl, 3.0)], Stroke::new(1.0, Color32::from_gray(210)));
            pc.galley(b0 + Vec2::new(bl + 4.0, -lab.size().y * 0.5), lab, Color32::from_gray(210));
            pc.galley(Pos2::new(map.min.x + 6.0, map.max.y - 14.0 - glab.size().y), glab, Color32::from_gray(150));
        }
        pc.rect_stroke(map, 2.0, Stroke::new(1.0, Color32::from_gray(48)), egui::StrokeKind::Inside);
        // ---- the panel: the selection's settings (or the scene's), then the pair's plots
        pr.rect_filled(panel, 2.0, Color32::from_rgb(20, 23, 28));
        // (the settings keep ≥ 220 px: two plots on a tall panel, |H| alone on a Medium face)
        let room = panel.height() - 220.0;
        let n_plots = if room >= 2.0 * 90.0 { 2 } else if room >= 60.0 { 1 } else { 0 };
        let plot_h = if n_plots == 2 { (room / 2.0 - 4.0).min(130.0) } else { (room - 4.0).min(110.0) };
        let props = Rect::from_min_max(panel.min + Vec2::new(4.0, 3.0), Pos2::new(panel.max.x - 4.0, panel.max.y - n_plots as f32 * (plot_h + 4.0) - 2.0));
        // (P8) the band the modulators' carriers sit in, the fed carriers (ticks on |H(f)|)
        let bm = {
            let start = node.params.get("start") as f64;
            let top = vals.as_ref().map_or(0.0, |v| v[vk::F_TOP_MHZ] as f64);
            let width = if top > start { top - start } else { 3.0 * 14.318_181_8 };
            BandMhz { start, width }
        };
        let feeds_on = vals.as_ref().map_or(0, |v| v[vk::FEEDS_ON] as u32);
        let ticks: Vec<(f64, String)> = (0..8).filter(|&f| !fed_txs(&sc, f).is_empty()).map(|f| (mod_carrier(&node.params, f, bm), { let (p, k) = mod_of(f); format!("{}{k}", p.to_uppercase()) })).collect();
        // ((v0.8.159) the scene before the panel: `sc`, the copy made for the map — nothing
        // between changed it (only `place`, which sets `snapped`); until v0.8.158 a second copy)
        let before = &sc;
        let mut tag: u64 = 0;
        let mut field_drag = false;
        let mut action: Option<PanelAction> = None;
        {
            let clip = props.intersect(painter.clip_rect());
            let inner = Rect::from_min_size(props.min - Vec2::new(0.0, st.panel_scroll), Vec2::new(props.width(), 4000.0));
            let mut cu = ui.new_child(egui::UiBuilder::new().max_rect(inner).layout(egui::Layout::top_down(egui::Align::Min)).id_salt(("rf_panel", id)));
            cu.set_clip_rect(clip);
            {
                let s = cu.style_mut();
                s.spacing.item_spacing = Vec2::new(4.0, 2.0);
                s.spacing.interact_size.y = 16.0;
                for (ts, f) in s.text_styles.iter_mut() {
                    if matches!(ts, egui::TextStyle::Body | egui::TextStyle::Button | egui::TextStyle::Monospace) {
                        f.size = 11.0;
                    }
                }
            }
            if st.mods {
                modulators_ui(&mut cu, id, &mut node.params, &sc, bm, feeds_on, &mut field_drag);
            } else {
                let band_dbm: [f32; 4] = std::array::from_fn(|k| vals.as_ref().map_or(-999.0, |v| v[vk::BAND_DBM + k]));
                panel_ui(&mut cu, id, st, &mut tag, &mut field_drag, &mut action, f_top, &mut node.params, bm, band_dbm, feeds_on);
            }
            let used = cu.min_rect().height();
            st.panel_scroll = st.panel_scroll.min((used - props.height() + 8.0).max(0.0));
            if used > props.height() + 1.0 {
                // more below / above: a fade at the cut edges, and a scroll bar (the wheel scrolls)
                let bg = Color32::from_rgb(20, 23, 28);
                for k in 0..8 {
                    let a = (k as f32 + 1.0) / 8.0;
                    let c = Color32::from_rgba_unmultiplied(bg.r(), bg.g(), bg.b(), (a * 235.0) as u8);
                    if st.panel_scroll + props.height() < used - 1.0 {
                        pr.rect_filled(Rect::from_min_size(Pos2::new(props.min.x, props.max.y - 16.0 + 2.0 * k as f32), Vec2::new(props.width(), 2.0)), 0.0, c);
                    }
                    if st.panel_scroll > 0.5 {
                        pr.rect_filled(Rect::from_min_size(Pos2::new(props.min.x, props.min.y + 14.0 - 2.0 * k as f32), Vec2::new(props.width(), 2.0)), 0.0, c);
                    }
                }
                let frac = props.height() / used;
                let y0 = props.min.y + st.panel_scroll / used * props.height();
                pr.rect_filled(Rect::from_min_size(Pos2::new(props.max.x + 1.0, y0), Vec2::new(2.0, props.height() * frac)), 1.0, Color32::from_gray(90));
            }
        }
        st.field_drag = field_drag;
        if let Some(a) = action {
            match a {
                PanelAction::Example(k) => {
                    st.ed.load_example(k);
                    st.zoom = 1.0;
                    st.centre = None;
                }
                PanelAction::Preset(k) => {
                    st.ed.load_preset(k);
                    st.zoom = 1.0;
                    st.centre = None;
                }
                PanelAction::SavePreset => {
                    let n = std::mem::take(&mut st.preset_name);
                    st.ed.save_preset(&n);
                }
                PanelAction::DeletePreset(k) => st.ed.delete_preset(k),
                PanelAction::Delete => st.ed.key(ed::Key::Delete),
            }
        }
        if tag != 0 {
            let k = {
                use std::hash::{Hash, Hasher};
                let mut hs = std::collections::hash_map::DefaultHasher::new();
                (sel, tag).hash(&mut hs);
                hs.finish()
            };
            st.ed.edited(k, before, now);
        }
        // plots of the selected pair
        if n_plots > 0 {
            let pv = ov_ref.and_then(|o| o.pairs.iter().find(|p| Some(p.rx_id) == sel_rx && Some(p.tx_id) == sel_tx).or_else(|| o.pairs.iter().find(|p| Some(p.rx_id) == sel_rx)));
            let name = |id: u32| sc.ants.iter().find(|a| a.id == id).map(|a| if a.is_tx() { format!("TX {}{}", a.feed.to_uppercase(), if a.name.is_empty() { String::new() } else { format!(" {}", a.name) }) } else { format!("P{}{}", a.out, if a.name.is_empty() { String::new() } else { format!(" {}", a.name) }) }).unwrap_or_else(|| format!("#{id}"));
            let r1 = Rect::from_min_size(Pos2::new(panel.min.x + 3.0, panel.max.y - n_plots as f32 * (plot_h + 4.0)), Vec2::new(panel.width() - 6.0, plot_h));
            match (pv, ov_ref) {
                (Some(p), Some(o)) => {
                    let unit = if p.dbm { "dBm" } else { "dB" };
                    let f0 = o.f_lo * 1e-6;
                    plot(&pr, r1, &format!("|H(f)| {} to {} ({unit}, CW at the TX power)", name(p.tx_id), name(p.rx_id)), &p.h_db, f0, f0 + o.fs * 1e-6, "MHz", Some(p.f_hz * 1e-6), &[], 50.0, &small, &ticks);
                    if n_plots == 2 {
                        let r2 = r1.translate(Vec2::new(0.0, plot_h + 4.0));
                        // to a little beyond the longest path shown (the window's tail is the
                        // 2D wake and the taper)
                        let dt = 1e6 / o.fs;
                        let t_max = p.paths.iter().map(|q| q.ns as f64 * 1e-3).fold(0.0, f64::max);
                        let t1 = (t_max * 1.25 + 0.2).min(p.pdp_db.len() as f64 * dt).max(0.1);
                        let n = ((t1 / dt).ceil() as usize + 1).min(p.pdp_db.len());
                        let stems: Vec<(f64, f32)> = p.paths.iter().map(|q| (q.ns as f64 * 1e-3, q.dbm)).collect();
                        plot(&pr, r2, &format!("power-delay profile ({} of {} paths)", p.paths.len(), p.n_paths), &p.pdp_db[..n], 0.0, (n.max(2) - 1) as f64 * dt, "µs", None, &stems, 60.0, &small, &[]);
                    }
                }
                _ => {
                    pr.rect_filled(r1, 2.0, Color32::from_rgb(10, 12, 16));
                    pr.text(r1.center(), Align2::CENTER_CENTER, if sel_rx.is_none() || sel_tx.is_none() { "place a TX and a probe" } else { "no channel yet (patch a probe output)" }, small.clone(), Color32::from_gray(140));
                }
            }
        }
        // ---- status chips and the hint
        let pst = painter.with_clip_rect(Rect::from_min_max(Pos2::new(r.min.x + 2.0, r.max.y - status_h), r.max - Vec2::new(16.0, 0.0)).intersect(painter.clip_rect()));
        let mut cx = r.min.x + 4.0;
        let cy = r.max.y - status_h + 2.0;
        let mut add_chip = |t: &str, col: Color32, bg: Color32| {
            let rr = chip(&pst, Pos2::new(cx, cy), t, col, bg, &font);
            cx = rr.max.x + 4.0;
        };
        let dim = Color32::from_gray(200);
        let bgc = Color32::from_gray(34);
        match &vals {
            Some(v) if v[vk::STATE] >= 0.5 => {
                add_chip(&format!("{}{}", ntsc_core::rf::gpu::Backend::from_code(v[vk::BACKEND]).label(), if v[vk::FALLBACK] >= 0.5 { " (fallback)" } else { "" }), dim, bgc);
                add_chip(&format!("update {:.0} ms", v[vk::MS_TRACE] + v[vk::MS_CHANNEL]), dim, bgc);
                add_chip(&format!("{} paths", v[vk::PATHS] as usize), dim, bgc);
                // (P7) the measured RF share of the machine (every RF module: tracers + engine
                // side) against the budget's cap; the GPU's duty when a GPU works
                let (rf, cap) = (v[vk::RF_PCT], v[vk::CAP_PCT]);
                let over = rf > cap + 2.0;
                add_chip(
                    &format!("RF CPU {rf:.0} % of the machine (cap {cap:.0} %) · this module's frame {}", engine_pct.map_or("–".to_string(), |p| format!("{p:.1} %"))),
                    if over { Color32::from_rgb(20, 20, 20) } else { dim },
                    if over { Color32::from_rgb(240, 150, 90) } else { bgc },
                );
                if v[vk::GPU_PCT] >= 0.5 {
                    add_chip(&format!("GPU {:.0} % (cap 30 %)", v[vk::GPU_PCT]), dim, bgc);
                }
                if v[vk::GOV] >= 0.5 || v[vk::HM_GOV] >= 0.5 {
                    add_chip(&format!("quality reduced (budget{})", if v[vk::GOV] >= 0.5 { "" } else { ": heatmap" }), Color32::from_rgb(20, 20, 20), Color32::from_rgb(240, 200, 90));
                }
                if v[vk::REDUCED] >= 0.5 || v[vk::DRAGGING] >= 0.5 {
                    add_chip("quality reduced (dragging)", Color32::from_rgb(20, 20, 20), Color32::from_rgb(240, 200, 90));
                }
                if v[vk::CONV_GPU] >= 0.5 {
                    add_chip("convolution on the GPU (one frame later)", dim, bgc);
                }
                if v[vk::BUSY] >= 0.5 || v[vk::HM_BUSY] >= 0.5 {
                    add_chip("updating…", Color32::from_rgb(170, 220, 255), bgc);
                }
                if v[vk::DROPPED] >= 0.5 {
                    add_chip(&format!("{} paths beyond the delay spread", v[vk::DROPPED] as usize), Color32::from_rgb(240, 190, 90), bgc);
                }
                if v[vk::WARNINGS] >= 0.5 {
                    add_chip(&format!("{} warnings (inspector)", v[vk::WARNINGS] as usize), Color32::from_rgb(240, 190, 90), bgc);
                }
            }
            Some(_) => add_chip("tracing the scene…", dim, bgc),
            None => add_chip("not running (patch a probe output)", dim, bgc),
        }
        // (P8) a job failed or the watchdog abandoned one (and replaced its worker) within the
        // last minute: the details are in logs/rf_log.txt beside the program and the inspector
        if let Some(f) = vals.as_ref().map(|v| v[vk::FAULT]).filter(|&f| f >= 0.5) {
            add_chip(if f >= 1.5 { "a job hung: abandoned by the watchdog, restarted (logs/rf_log.txt)" } else { "a job failed (logs/rf_log.txt)" }, Color32::from_rgb(20, 20, 20), Color32::from_rgb(240, 120, 100));
        }
        if vals.as_ref().is_some_and(|v| v[vk::GPU_STARTING] >= 0.5) {
            add_chip("GPU starting", Color32::from_rgb(20, 20, 20), Color32::from_rgb(140, 200, 255));
        }
        if let Some(v) = &vals {
            let mut parts = Vec::new();
            for o in 0..4 {
                let lv = v[vk::OUT_DBM + o];
                if lv > -998.0 {
                    let nz = v[vk::NOISE_DBM + o];
                    parts.push(if nz > -998.0 { format!("out {} {:.1} dBm (noise {:.1})", o + 1, lv, nz) } else { format!("out {} {:.1} dBm", o + 1, lv) });
                }
            }
            if !parts.is_empty() {
                add_chip(&parts.join(" · "), Color32::from_rgb(120, 220, 240), bgc);
            }
        }
        pst.text(Pos2::new(r.min.x + 6.0, r.max.y - 2.0), Align2::LEFT_BOTTOM, format!("{} — {}", st.ed.tool.name(), st.ed.hint()), small.clone(), Color32::from_gray(160));
        // ---- resize handle (lower right corner; the size is saved with the patch)
        let hr = Rect::from_min_max(r.max - Vec2::splat(14.0), r.max);
        let hresp = ui.interact(hr, ui.make_persistent_id(("rf_resize", id)), Sense::drag());
        let hcol = if hresp.hovered() || hresp.dragged() { Color32::from_gray(220) } else { Color32::from_gray(120) };
        for k in 0..3 {
            let o = 3.0 + k as f32 * 4.0;
            pr.line_segment([Pos2::new(r.max.x - o, r.max.y - 2.0), Pos2::new(r.max.x - 2.0, r.max.y - o)], Stroke::new(1.2, hcol));
        }
        if hresp.drag_started() {
            st.resize = Some((ntsc_core::rf::module::face_size_of(&node.params), Vec2::ZERO));
        }
        if let Some((s0, acc)) = st.resize.as_mut() {
            if hresp.dragged() {
                *acc += hresp.drag_delta();
                let w = (s0[0] + acc.x).clamp(FACE_MIN[0], FACE_MAX[0]).round();
                let h = (s0[1] + acc.y).clamp(FACE_MIN[1], FACE_MAX[1]).round();
                node.params.set("face_w", w);
                node.params.set("face_h", h);
            }
        }
        if hresp.drag_stopped() {
            st.resize = None;
        }
        let hresp = hresp.on_hover_text("Drag: resize the face (saved with the patch; Display size in the inspector goes back to a preset size)");
        if hresp.hovered() || hresp.dragged() {
            ui.ctx().set_cursor_icon(egui::CursorIcon::ResizeNwSe);
        }
        // ---- write the scene back (the module re-traces; while dragging it is marked, so the
        // module traces at its reduced quality until 0.3 s after the last drag edit, design C7)
        let dragging = st.ed.dragging() || st.field_drag;
        if st.ed.dirty {
            st.ed.dirty = false;
            st.ed.data.drag_t = if dragging { ed::now_unix() } else { 0.0 };
            node.data = st.ed.data.to_json();
            st.src.clone_from(&node.data);
        }
        if dragging {
            ui.ctx().request_repaint_after(std::time::Duration::from_millis(50));
        }
        // the map and the panel own the wheel; the face owns the keys while the pointer is on it
        self.eq_rects.push(scr(map));
        self.eq_rects.push(scr(panel));
        if over_face {
            self.rf_hover = true;
        }
    }
}

/// What a panel button asks for (applied after the panel).
enum PanelAction {
    Example(usize),
    Preset(usize),
    SavePreset,
    DeletePreset(usize),
    Delete,
}

/// The side panel: the selected object's settings, or the scene's (world, examples, presets).
#[allow(clippy::too_many_arguments)]
fn panel_ui(ui: &mut egui::Ui, id: u32, st: &mut RfEd, tag: &mut u64, drag: &mut bool, action: &mut Option<PanelAction>, f_top: f64, params: &mut ParamSet, bm: BandMhz, band_dbm: [f32; 4], feeds_on: u32) {
    let head = |ui: &mut egui::Ui, t: &str| {
        ui.label(egui::RichText::new(t).strong().color(Color32::from_gray(235)));
    };
    let warn_col = Color32::from_rgb(240, 190, 90);
    let sel = st.ed.sel.filter(|s| ed::valid(st.ed.scene(), *s));
    let eid = |s: &'static str| ("rf_panel_w", id, s);
    let Some(s) = sel else {
        // ---- the scene
        let sc = &mut st.ed.data.scene;
        head(ui, "Scene");
        let pl = |n: usize, one: &str, many: &str| format!("{n} {}", if n == 1 { one } else { many });
        let ntx = sc.ants.iter().filter(|a| a.is_tx()).count();
        ui.label(egui::RichText::new([pl(sc.walls.len(), "wall", "walls"), pl(sc.blocks.len(), "block", "blocks"), pl(sc.regions.len(), "lossy region", "lossy regions"), pl(sc.chains.len(), "reflector", "reflectors"), pl(ntx, "TX", "TX"), pl(sc.ants.len() - ntx, "probe", "probes")].join(" · ")).color(Color32::from_gray(170)));
        if num(ui, "World width", &mut sc.world.w, ed::WORLD_MIN..=ed::WORLD_MAX, 1.0, " m", 1, drag) {
            *tag = 1;
        }
        if num(ui, "World height", &mut sc.world.h, ed::WORLD_MIN..=ed::WORLD_MAX, 1.0, " m", 1, drag) {
            *tag = 2;
        }
        if crate::ui_kit::toggle(ui, &mut sc.t_junctions, "T-junctions diffract").changed() {
            *tag = 3;
        }
        ui.add_space(4.0);
        head(ui, "Example scenes");
        ui.horizontal_wrapped(|ui| {
            for (k, (name, _)) in examples().into_iter().enumerate() {
                if ui.small_button(name).clicked() {
                    *action = Some(PanelAction::Example(k));
                }
            }
        });
        ui.add_space(4.0);
        head(ui, "Presets (saved with the patch)");
        let names: Vec<String> = st.ed.data.presets.iter().map(|p| p.name.clone()).collect();
        let cur = st.ed.data.cur;
        for (k, n) in names.iter().enumerate() {
            ui.horizontal(|ui| {
                if ui.small_button("Load").clicked() {
                    *action = Some(PanelAction::Preset(k));
                }
                if ui.small_button("×").on_hover_text("Delete this preset").clicked() {
                    *action = Some(PanelAction::DeletePreset(k));
                }
                ui.label(egui::RichText::new(n).color(if k == cur { Color32::WHITE } else { Color32::from_gray(190) }));
            });
        }
        ui.horizontal(|ui| {
            ui.add(egui::TextEdit::singleline(&mut st.preset_name).hint_text("name").desired_width(110.0));
            if ui.small_button("Save scene").on_hover_text("Save the scene as a preset (a preset of the same name is replaced)").clicked() {
                *action = Some(PanelAction::SavePreset);
            }
        });
        return;
    };
    let sc = &mut st.ed.data.scene;
    match s.kind {
        Kind::Wall => {
            let wid = sc.walls[s.i].id;
            head(ui, &format!("Wall {wid}"));
            let mut mat = sc.walls[s.i].mat.clone();
            if material_ui(ui, eid("wmat"), &mut sc.mats, &mut mat, wid, drag) {
                sc.walls[s.i].mat = mat;
                *tag = 10;
            }
            let w = &mut sc.walls[s.i];
            if num(ui, "Thickness", &mut w.t, 0.001..=5.0, 0.005, " m", 3, drag) {
                *tag = 11;
            }
            for (k, (lab, p)) in [("End A", &mut w.a), ("End B", &mut w.b)].into_iter().enumerate() {
                ui.horizontal(|ui| {
                    ui.add_sized([86.0, 16.0], egui::Label::new(egui::RichText::new(lab).color(Color32::from_gray(175))));
                    for c in 0..2 {
                        let r = ui.add(egui::DragValue::new(&mut p[c]).speed(0.1).max_decimals(2).prefix(if c == 0 { "x " } else { "y " }));
                        *drag |= r.dragged();
                        if r.changed() {
                            *tag = 12 + k as u64;
                        }
                    }
                });
            }
            ui.label(egui::RichText::new(format!("length {:.2} m", ed::dist(w.a, w.b))).color(Color32::from_gray(160)));
        }
        Kind::Block => {
            let bid = sc.blocks[s.i].id;
            head(ui, &format!("Block {bid} (solid: reflects, no transmission)"));
            let mut mat = sc.blocks[s.i].mat.clone();
            if material_ui(ui, eid("bmat"), &mut sc.mats, &mut mat, bid, drag) {
                sc.blocks[s.i].mat = mat;
                *tag = 20;
            }
            let poly = &sc.blocks[s.i].poly;
            let n = poly.len();
            let area = (0..n).map(|k| poly[k][0] * poly[(k + 1) % n][1] - poly[(k + 1) % n][0] * poly[k][1]).sum::<f64>().abs() * 0.5;
            ui.label(egui::RichText::new(format!("{n} corners · {area:.1} m² (drag the corners on the map)")).color(Color32::from_gray(160)));
        }
        Kind::Region => {
            let g = &mut sc.regions[s.i];
            head(ui, &format!("Lossy region {}", g.id));
            if num(ui, "Loss", &mut g.db_m, 0.0..=5.0, 0.002, " dB/m", 3, drag) {
                *tag = 30;
            }
            ui.label(egui::RichText::new("vegetation at VHF ≈ 0.02–0.1 dB/m (ITU-R P.833); no reflection").color(Color32::from_gray(150)));
        }
        Kind::Ant => {
            // (a TX turned into a probe takes the first free output)
            let fj = ed::free_jack(sc);
            let a = &mut sc.ants[s.i];
            let tx = a.is_tx();
            head(ui, &format!("{} {}", if tx { "TX antenna" } else { "Probe (RX antenna)" }, a.id));
            ui.horizontal(|ui| {
                ui.add_sized([86.0, 16.0], egui::Label::new(egui::RichText::new("Name").color(Color32::from_gray(175))));
                if ui.add(egui::TextEdit::singleline(&mut a.name).desired_width(120.0)).changed() {
                    *tag = 40;
                }
            });
            ui.horizontal(|ui| {
                ui.add_sized([86.0, 16.0], egui::Label::new(egui::RichText::new("Role").color(Color32::from_gray(175))));
                if ui.selectable_label(tx, "TX").clicked() && !tx {
                    a.role = "tx".into();
                    *tag = 41;
                }
                if ui.selectable_label(!tx, "Probe").clicked() && tx {
                    a.role = "rx".into();
                    a.out = fj;
                    *tag = 41;
                }
            });
            // (P8) the feed (and a TX's modulator), the output first: what the owner looks for
            if tx {
                let feeds: Vec<(String, String)> = ed::FEEDS.iter().map(|(k, l)| (k.to_string(), l.to_string())).collect();
                if pick_str(ui, eid("feed"), "Feed", &mut a.feed, &feeds) {
                    *tag = 47;
                }
                if a.feed.starts_with('b') {
                    if num(ui, "Amplifier", &mut a.amp_db, -60.0..=60.0, 0.1, " dB", 1, drag) {
                        *tag = 48;
                    }
                    // (v0.8.136) the cable's power and what the TX radiates (a band cable carries
                    // its sender's real power: an SDR's Band out, its −20 dBFS transmitter at
                    // −10 dBm full scale, is −30 dBm; the amplifier is the power amplifier)
                    let k = a.feed_index().map_or(0, |f| f.saturating_sub(8)).min(3);
                    let txt = match band_dbm[k] {
                        _ if feeds_on & (1 << (8 + k)) == 0 => format!("  the band cable's power × this (Band in {} unpatched)", k + 1),
                        p if p > vk::BAND_SILENT => format!("  Band in {}: {p:.1} dBm; radiated {:.1} dBm", k + 1, p as f64 + a.amp_db),
                        p if p == vk::BAND_SILENT => format!("  Band in {}: silent", k + 1),
                        _ => "  the band cable's power × this".to_string(),
                    };
                    ui.label(egui::RichText::new(txt).color(Color32::from_gray(150)));
                } else if num(ui, "Power", &mut a.dbm, -60.0..=90.0, 0.1, " dBm", 1, drag) {
                    *tag = 48;
                }
                if num(ui, "Phase", &mut a.ph, -360.0..=360.0, 1.0, "°", 1, drag) {
                    *tag = 49;
                }
                // (P8) the built-in modulator of its feed (the module's params: shared by every TX
                // on that feed; not a scene edit, so not in the scene's undo)
                if let Some(f) = a.feed_index().filter(|&f| f < 8) {
                    ui.add_space(3.0);
                    ui.label(egui::RichText::new(format!("{} modulator", mod_name(f))).strong().color(Color32::from_gray(235)));
                    modulator_ui(ui, (id, 0), params, f, bm, false, drag);
                }
            } else {
                let outs: Vec<(String, String)> = (1..=4).map(|k| (k.to_string(), format!("Probe {k}"))).collect();
                let mut o = a.out.to_string();
                if pick_str(ui, eid("out"), "Output", &mut o, &outs) {
                    a.out = o.parse().unwrap_or(1);
                    *tag = 50;
                }
                if num(ui, "Gain (LNA)", &mut a.gain, -40.0..=60.0, 0.1, " dB", 1, drag) {
                    *tag = 51;
                }
            }
            let tl = |t: &str| match t {
                "lpda" => "LPDA (log-periodic)".to_string(),
                "corner" => "Corner / panel".to_string(),
                "array" => "Phased array".to_string(),
                "horn" => "Horn (H-plane)".to_string(),
                "custom" => "Custom table".to_string(),
                "isotropic" => "Isotropic (field probe)".to_string(),
                _ => mat_label(t),
            };
            let types: Vec<(String, String)> = ed::ANT_TYPES.iter().map(|t| (t.to_string(), tl(t))).collect();
            if pick_str(ui, eid("atype"), "Type", &mut a.kind, &types) {
                *tag = 42;
            }
            if num(ui, "Azimuth", &mut a.az, -360.0..=360.0, 0.5, "°", 1, drag) {
                a.az = (a.az + 180.0).rem_euclid(360.0) - 180.0;
                *tag = 43;
            }
            if a.kind != "isotropic" && a.kind != "custom" && a.kind != "horn" {
                if num(ui, "Design freq.", &mut a.f0, 0.0..=3000.0, 0.1, " MHz", 2, drag) {
                    *tag = 44;
                }
                if a.f0 <= 0.0 {
                    ui.label(egui::RichText::new(if tx { "  0 = auto: its feed's carrier" } else { "  0 = auto: the band centre" }).color(Color32::from_gray(150)));
                }
            }
            let mut ch = false;
            match a.kind.as_str() {
                "yagi" => {
                    ch |= pnum(ui, a, "n", "Elements", 4.0, 2.0..=30.0, 0.05, "", drag);
                    ch |= pnum(ui, a, "spacing", "Spacing", 0.2, 0.05..=1.0, 0.002, " λ", drag);
                    ch |= pnum(ui, a, "f_refl", "Reflector f", 0.95, 0.7..=1.2, 0.002, " ×f0", drag);
                    ch |= pnum(ui, a, "f_dir", "Director f", 1.05, 0.8..=1.4, 0.002, " ×f0", drag);
                }
                "lpda" => {
                    ch |= pnum(ui, a, "f_lo", "Lowest f", 54.0, 1.0..=3000.0, 0.2, " MHz", drag);
                    ch |= pnum(ui, a, "f_hi", "Highest f", 108.0, 1.0..=3000.0, 0.2, " MHz", drag);
                    ch |= pnum(ui, a, "tau", "τ", 0.93, 0.7..=0.98, 0.001, "", drag);
                    ch |= pnum(ui, a, "sigma", "σ", 0.12, 0.03..=0.25, 0.001, "", drag);
                    ch |= pnum(ui, a, "z_feed", "Feeder", 150.0, 25.0..=400.0, 0.5, " Ω", drag);
                }
                "corner" => {
                    ch |= pnum(ui, a, "angle_deg", "Corner angle", 90.0, 30.0..=180.0, 0.5, "°", drag);
                    ch |= pnum(ui, a, "s", "Dipole at", 0.35, 0.05..=2.0, 0.002, " λ", drag);
                    ch |= pnum(ui, a, "side", "Side", 1.0, 0.1..=5.0, 0.005, " λ", drag);
                    ch |= pnum(ui, a, "gap", "Rod spacing", 0.1, 0.01..=0.5, 0.001, " λ", drag);
                }
                "array" => {
                    ch |= pnum(ui, a, "n", "Elements", 2.0, 1.0..=64.0, 0.05, "", drag);
                    ch |= pnum(ui, a, "spacing", "Spacing", 0.5, 0.05..=4.0, 0.002, " λ", drag);
                    ch |= pnum(ui, a, "steer_deg", "Steer", 0.0, -90.0..=90.0, 0.5, "°", drag);
                }
                "horn" => {
                    ch |= pnum(ui, a, "aperture", "Aperture", 6.0, 0.1..=100.0, 0.05, " m", drag);
                    ch |= pnum(ui, a, "flare", "Flare length", 6.0, 0.1..=100.0, 0.05, " m", drag);
                    ch |= pnum(ui, a, "throat", "Throat", 3.0, 0.1..=50.0, 0.02, " m", drag);
                }
                "custom" => {
                    let mut csv = a.p.get("csv").and_then(|v| v.as_str()).unwrap_or("").to_string();
                    ui.label(egui::RichText::new("pattern table (CSV lines: [MHz,] angle °, gain dBi2D[, phase °])").color(Color32::from_gray(170)));
                    if ui.add(egui::TextEdit::multiline(&mut csv).desired_rows(3).desired_width(ui.available_width())).changed() {
                        a.p.insert("csv".into(), Value::String(csv));
                        ch = true;
                    }
                }
                _ => {}
            }
            if ch {
                *tag = 45;
            }
            ui.horizontal(|ui| {
                ui.add_sized([86.0, 16.0], egui::Label::new(egui::RichText::new("Position").color(Color32::from_gray(175))));
                for c in 0..2 {
                    let r = ui.add(egui::DragValue::new(&mut a.pos[c]).speed(0.1).max_decimals(2).prefix(if c == 0 { "x " } else { "y " }));
                    *drag |= r.dragged();
                    if r.changed() {
                        *tag = 46;
                    }
                }
            });
            if let Err(e) = a.antenna(80e6) {
                ui.colored_label(warn_col, e);
            }
            st.pair = if tx { (Some(sc.ants[s.i].id), st.pair.1) } else { (st.pair.0, Some(sc.ants[s.i].id)) };
        }
        Kind::Chain => {
            let cid = sc.chains[s.i].id;
            let poly = matches!(sc.chains[s.i].shape.as_str(), "poly" | "polyline");
            head(ui, &format!("Reflector {cid}"));
            if !poly {
                let shapes = vec![("parabola".to_string(), "Parabola".to_string()), ("arc".to_string(), "Circular arc".to_string())];
                let c = &mut sc.chains[s.i];
                if pick_str(ui, eid("shape"), "Shape", &mut c.shape, &shapes) {
                    if c.shape == "arc" && c.radius <= 0.0 {
                        c.radius = (2.0 * c.focal).max(0.5 * c.aperture + 0.1);
                    }
                    if c.shape == "parabola" && c.focal <= 0.0 {
                        c.focal = (0.5 * c.radius).max(0.1);
                    }
                    *tag = 60;
                }
                if num(ui, "Aperture", &mut c.aperture, 0.1..=2000.0, 0.05, " m", 2, drag) {
                    *tag = 61;
                }
                if c.shape == "arc" {
                    if num(ui, "Radius", &mut c.radius, 0.05..=10000.0, 0.05, " m", 2, drag) {
                        *tag = 62;
                    }
                } else {
                    if num(ui, "Focal length", &mut c.focal, 0.05..=5000.0, 0.02, " m", 2, drag) {
                        *tag = 62;
                    }
                    ui.label(egui::RichText::new(format!("  f/D {:.2} (F on the map)", c.focal / c.aperture.max(1e-9))).color(Color32::from_gray(150)));
                }
                let mut f = c.facets as f64;
                if num(ui, "Facets", &mut f, 0.0..=4096.0, 0.1, "", 0, drag) {
                    c.facets = f.round().clamp(0.0, 4096.0) as u32;
                    *tag = 63;
                }
                ui.horizontal(|ui| {
                    ui.add_sized([86.0, 16.0], egui::Label::new(egui::RichText::new("Vertex").color(Color32::from_gray(175))));
                    for k in 0..2 {
                        let r = ui.add(egui::DragValue::new(&mut c.pos[k]).speed(0.1).max_decimals(2).prefix(if k == 0 { "x " } else { "y " }));
                        *drag |= r.dragged();
                        if r.changed() {
                            *tag = 64;
                        }
                    }
                });
                if num(ui, "Axis (az)", &mut c.az, -360.0..=360.0, 0.5, "°", 1, drag) {
                    c.az = (c.az + 180.0).rem_euclid(360.0) - 180.0;
                    *tag = 65;
                }
            } else {
                ui.label(egui::RichText::new(format!("polyline of {} points (drag them on the map)", sc.chains[s.i].pts.len())).color(Color32::from_gray(160)));
            }
            let mut mat = sc.chains[s.i].mat.clone();
            if material_ui(ui, eid("cmat"), &mut sc.mats, &mut mat, cid, drag) {
                sc.chains[s.i].mat = mat;
                *tag = 66;
            }
            let c = &mut sc.chains[s.i];
            if num(ui, "Thickness", &mut c.t, 0.0005..=2.0, 0.001, " m", 4, drag) {
                *tag = 67;
            }
            // the facets the tracer uses at this band, and the λ/16 rule's warning (shapes.rs)
            let mut warn = Vec::new();
            let pts = c.points(f_top, &mut warn);
            let lam16 = ntsc_core::rf::shapes::sag_limit(f_top);
            let n = pts.len().saturating_sub(1);
            let auto = c.facets == 0;
            ui.label(egui::RichText::new(format!("{} {n} facets · sag ≤ λ/16 = {:.3} m at {:.1} MHz (the band's top)", if auto { "auto:" } else { "set:" }, lam16, f_top * 1e-6)).color(Color32::from_gray(160)));
            for w in warn {
                ui.colored_label(warn_col, w);
            }
        }
    }
    ui.add_space(4.0);
    if ui.small_button("Delete (Del)").clicked() {
        *action = Some(PanelAction::Delete);
    }
}

/// The heatmap's label (what, frequency, backend, size, update time), colour bar and the level
/// under the pointer (as P5's, on the editor's view).
fn heat_overlay(p: &egui::Painter, map: Rect, sc: &SceneJ, img: &ntsc_core::rf::heatmap::RfImage, hover: Option<P>, font: &FontId) {
    use ntsc_core::rf::heatmap::{grad_lut, HM_Q, HM_SRC};
    let st = img.set;
    let txt = Color32::from_gray(225);
    let back = Color32::from_rgba_unmultiplied(10, 14, 18, 170);
    let mut l = format!("{} · {} · {:.3} MHz · {} {}×{}{} · {:.0} ms", HM_Q[st.q.min(HM_Q.len() - 1)], HM_SRC[st.src.min(HM_SRC.len() - 1)], img.f_hz * 1e-6, img.backend.label(), img.w, img.h, if img.fixed { " (fixed point)" } else { "" }, img.ms_field);
    if img.fallback {
        l.push_str(" · fallback (inspector)");
    }
    let mut feeds: Vec<&str> = sc.ants.iter().filter(|a| a.is_tx()).map(|a| a.feed.as_str()).collect();
    feeds.sort();
    feeds.dedup();
    if feeds.len() > 1 && st.src < 2 && st.q >= 2 {
        l.push_str(" · feeds drawn as locked carriers");
    }
    let g = p.layout(l, font.clone(), txt, map.width() - 40.0);
    let lr = Rect::from_min_size(map.min + Vec2::new(4.0, 3.0), g.size() + Vec2::new(6.0, 2.0));
    p.rect_filled(lr, 2.0, back);
    p.galley(lr.min + Vec2::new(3.0, 1.0), g, txt);
    let bh = (map.height() * 0.45).clamp(40.0, 160.0);
    let br = Rect::from_min_size(Pos2::new(map.max.x - 14.0, lr.max.y + 6.0), Vec2::new(9.0, bh));
    let lut = grad_lut(st.grad);
    let n = 48;
    for k in 0..n {
        let t = k as f32 / (n - 1) as f32;
        let c = if st.q == 2 {
            let [r, g, b] = hue(t);
            Color32::from_rgb(r, g, b)
        } else {
            let [r, g, b] = lut[(t * 255.0) as usize];
            Color32::from_rgb(r, g, b)
        };
        let y = br.max.y - t * bh;
        p.rect_filled(Rect::from_min_max(Pos2::new(br.min.x, y - bh / n as f32 - 0.5), Pos2::new(br.max.x, y)), 0.0, c);
    }
    let (top, bot) = match st.q {
        1 => (format!("{:.2e}", 10f64.powf(st.db_hi / 20.0)), "0 √mW".to_string()),
        2 => ("+180°".to_string(), "−180°".to_string()),
        3 => ("+".to_string(), "−".to_string()),
        _ => (format!("{:.0}", st.db_hi), format!("{:.0} dBm", st.db_lo)),
    };
    for (at, al, t) in [(br.left_top(), Align2::RIGHT_TOP, top), (br.left_bottom(), Align2::RIGHT_BOTTOM, bot)] {
        let g = p.layout_no_wrap(t, font.clone(), txt);
        let rr = al.anchor_size(at + Vec2::new(-3.0, 0.0), g.size() + Vec2::new(4.0, 0.0));
        p.rect_filled(rr, 2.0, back);
        p.galley(rr.min + Vec2::new(2.0, 0.0), g, txt);
    }
    if let Some([wx, wy]) = hover {
        let cell = (img.rect[2] - img.rect[0]) / img.w as f64;
        let i = ((wx - img.rect[0]) / cell).floor();
        let j = ((img.rect[3] - wy) / cell).floor();
        if i >= 0.0 && j >= 0.0 && (i as usize) < img.w && (j as usize) < img.h {
            let d = img.db[j as usize * img.w + i as usize];
            let t = if d > -998.0 { format!("{d:.1} dBm") } else { "no field".to_string() };
            let g = p.layout_no_wrap(t, font.clone(), txt);
            let rr = Rect::from_min_size(Pos2::new(map.max.x - 4.0 - g.size().x - 6.0, map.max.y - 34.0), g.size() + Vec2::new(6.0, 2.0));
            p.rect_filled(rr, 2.0, back);
            p.galley(rr.min + Vec2::new(3.0, 1.0), g, txt);
        }
    }
}
