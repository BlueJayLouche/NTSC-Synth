//! Module faces drawn on the patch bay for the TV (Show picture button),
//! the spectrum bands and pitch follower (meters), the envelope follower
//! (meters, tempo, beat lights, a Tap button), the corner pin (draggable
//! corners) and the quad square fader (XY pad). Each face edits its node's
//! parameters directly; `vals` = the module's live values (`Viz::Values`,
//! modulation applied), when it has sent any.

use eframe::egui::{self, Align2, Color32, FontId, Pos2, Rect, Sense, Shape, Stroke, Vec2};
use ntsc_core::patch::modules::{cornerpin, envf, quadfade, spectrum};
use ntsc_core::patch::Node;

fn temp<T: Clone + Send + Sync + 'static>(ui: &egui::Ui, key: egui::Id) -> Option<T> {
    ui.data(|d| d.get_temp::<T>(key))
}
fn set_temp<T: Clone + Send + Sync + 'static>(ui: &egui::Ui, key: egui::Id, v: T) {
    ui.data_mut(|d| d.insert_temp(key, v));
}

// ---------------------------------------------------------------------------
// TV
// ---------------------------------------------------------------------------

/// Face height of the TV.
pub const TV_H: f32 = 24.0;

/// The TV's Show picture button (off: no picture, the screen not decoded;
/// its Composite out still works).
pub fn tv_face(ui: &mut egui::Ui, p: &egui::Painter, id: u32, node: &mut Node, r: Rect) {
    let on = node.params.on("show");
    let resp = ui.interact(r, ui.make_persistent_id(("tv_show", id)), Sense::click());
    // ((v0.8.144) a pill: green with dark capitals and a pause mark while the picture is on; a
    // dark one with a play mark when it is off)
    let r = r.shrink2(Vec2::new(2.0, 1.0));
    let (bg, fg) = if on { (Color32::from_rgb(46, 214, 104), super::theme::HEAD_TEXT) } else { (Color32::from_rgb(44, 30, 32), Color32::from_rgb(214, 160, 160)) };
    p.rect_filled(r, 0.5 * r.height(), if resp.hovered() { bg.gamma_multiply(1.12) } else { bg });
    let text = if on { "PICTURE ON" } else { "PICTURE OFF" };
    let g = p.layout_no_wrap(text.to_string(), super::theme::mono(10.0), fg);
    let w = g.size().x + 14.0;
    let x0 = r.center().x - 0.5 * w;
    let mc = Pos2::new(x0 + 4.0, r.center().y);
    if on {
        for dx in [-2.0, 2.0] {
            p.rect_filled(Rect::from_center_size(mc + Vec2::new(dx, 0.0), Vec2::new(2.2, 8.0)), 0.5, fg);
        }
    } else {
        p.add(Shape::convex_polygon(vec![mc + Vec2::new(-3.0, -4.5), mc + Vec2::new(4.0, 0.0), mc + Vec2::new(-3.0, 4.5)], fg, Stroke::NONE));
    }
    p.galley(Pos2::new(x0 + 14.0, r.center().y - 0.5 * g.size().y), g, fg);
    if resp.clicked() {
        node.params.set("show", if on { 0.0 } else { 1.0 });
    }
}

// ---------------------------------------------------------------------------
// Spectrum bands / pitch follower
// ---------------------------------------------------------------------------

/// Face height of the spectrum bands and the pitch follower.
pub const SPECTRUM_H: f32 = 64.0;

/// Eight band meters (low → high, red → blue), the loudest band marked,
/// the centroid as a tick under them.
pub fn spectrum_face(p: &egui::Painter, r: Rect, vals: Option<&[f32]>) {
    let nb = spectrum::NB;
    p.rect_filled(r, 3.0, Color32::from_rgb(14, 16, 20));
    let z = [0.0f32; spectrum::NB + 2];
    let v = vals.filter(|v| v.len() >= nb + 2).unwrap_or(&z);
    let inner = r.shrink2(Vec2::new(6.0, 6.0));
    let mh = inner.height() - 8.0;
    let bw = inner.width() / nb as f32;
    let top = (v[nb] * (nb - 1) as f32).round() as usize;
    for b in 0..nb {
        let x0 = inner.min.x + b as f32 * bw;
        let bar = Rect::from_min_size(Pos2::new(x0 + 1.0, inner.min.y), Vec2::new(bw - 2.0, mh));
        p.rect_filled(bar, 1.0, Color32::from_gray(30));
        let t = b as f32 / (nb - 1) as f32;
        let col = Color32::from_rgb((230.0 - 130.0 * t) as u8, (110.0 + 90.0 * (1.0 - (2.0 * t - 1.0).abs())) as u8, (90.0 + 150.0 * t) as u8);
        let lv = v[b].clamp(0.0, 1.0);
        p.rect_filled(Rect::from_min_max(Pos2::new(bar.min.x, bar.max.y - lv * mh), bar.max), 1.0, col);
        if b == top && lv > 0.02 {
            p.rect_stroke(bar, 1.0, Stroke::new(1.0, Color32::WHITE), egui::StrokeKind::Outside);
        }
    }
    let cx = inner.min.x + bw * (0.5 + v[nb + 1].clamp(0.0, 1.0) * (nb - 1) as f32);
    let y = inner.max.y - 3.0;
    p.line_segment([Pos2::new(cx, y - 3.0), Pos2::new(cx, y + 3.0)], Stroke::new(2.0, Color32::from_gray(220)));
}

/// The note (name + octave, green while voiced) and how far off it the
/// pitch is (cents meter), and the confidence bar.
pub fn pitch_face(p: &egui::Painter, r: Rect, vals: Option<&[f32]>) {
    use spectrum::pviz as V;
    p.rect_filled(r, 3.0, Color32::from_rgb(14, 16, 20));
    let z = [-1.0f32, 0.0, 0.0, -1.0, 0.0];
    let v = vals.filter(|v| v.len() >= V::N).unwrap_or(&z);
    let m = v[V::MIDI];
    let name = if m >= 0.0 {
        let n = m.round() as i32;
        format!("{}{}", spectrum::NOTE_NAMES[n.rem_euclid(12) as usize], n.div_euclid(12) - 1)
    } else {
        "–".to_string()
    };
    let on = v[V::GATE] > 0.5;
    let col = if on { Color32::from_rgb(120, 220, 140) } else { Color32::from_gray(120) };
    p.text(Pos2::new(r.min.x + 10.0, r.center().y - 4.0), Align2::LEFT_CENTER, name, super::theme::face(22.0), col);
    // cents meter: −50 … +50 around the nearest note
    let mx = Rect::from_min_size(Pos2::new(r.min.x + 70.0, r.min.y + 10.0), Vec2::new(r.width() - 80.0, 10.0));
    p.rect_filled(mx, 2.0, Color32::from_gray(30));
    p.line_segment([Pos2::new(mx.center().x, mx.min.y - 2.0), Pos2::new(mx.center().x, mx.max.y + 2.0)], Stroke::new(1.0, Color32::from_gray(140)));
    if m >= 0.0 {
        let c = (m - m.round()).clamp(-0.5, 0.5);
        let x = mx.center().x + c * mx.width();
        p.circle_filled(Pos2::new(x, mx.center().y), 4.0, col);
    }
    // confidence
    let cb = Rect::from_min_size(Pos2::new(mx.min.x, mx.max.y + 10.0), Vec2::new(mx.width(), 6.0));
    p.rect_filled(cb, 2.0, Color32::from_gray(30));
    p.rect_filled(Rect::from_min_size(cb.min, Vec2::new(cb.width() * v[V::CONF].clamp(0.0, 1.0), cb.height())), 2.0, Color32::from_rgb(110, 170, 240));
    p.text(Pos2::new(cb.min.x, cb.max.y + 8.0), Align2::LEFT_CENTER, "confidence", super::theme::face(9.0), Color32::from_gray(150));
}

// ---------------------------------------------------------------------------
// Envelope follower
// ---------------------------------------------------------------------------

/// Face height of the envelope follower.
pub const ENVF_H: f32 = 100.0;

/// Meters (Env with its gate threshold, Low, Mid, High), the tempo with
/// its confidence and beat-in-bar dots, Onset / Beat / Bar lights (they
/// glow a moment after each pulse), ADSR and beat-ramp bars, a Tap button.
pub fn envf_face(ui: &mut egui::Ui, p: &egui::Painter, id: u32, node: &mut Node, r: Rect, vals: Option<&[f32]>) {
    use envf::viz as V;
    p.rect_filled(r, 3.0, Color32::from_rgb(14, 16, 20));
    let z = [0.0f32; V::N];
    let v = vals.filter(|v| v.len() >= V::N).unwrap_or(&z);
    let now = ui.input(|i| i.time);
    // meters
    let mw = 10.0;
    let mh = r.height() - 22.0;
    let labels = ["Env", "Lo", "Mid", "Hi"];
    for (k, &ix) in [V::ENV, V::LOW, V::MID, V::HIGH].iter().enumerate() {
        let x = r.min.x + 6.0 + k as f32 * (mw + 6.0);
        let bar = Rect::from_min_size(Pos2::new(x, r.min.y + 6.0), Vec2::new(mw, mh));
        p.rect_filled(bar, 1.0, Color32::from_gray(30));
        let lv = v[ix].clamp(0.0, 1.0);
        let col = match k {
            0 => Color32::from_rgb(120, 220, 140),
            1 => Color32::from_rgb(230, 120, 90),
            2 => Color32::from_rgb(230, 200, 90),
            _ => Color32::from_rgb(110, 170, 240),
        };
        p.rect_filled(Rect::from_min_max(Pos2::new(bar.min.x, bar.max.y - lv * mh), bar.max), 1.0, col);
        if k == 0 {
            // the gate threshold
            let ty = bar.max.y - v[V::THRESH].clamp(0.0, 1.0) * mh;
            p.line_segment([Pos2::new(bar.min.x - 2.0, ty), Pos2::new(bar.max.x + 2.0, ty)], Stroke::new(1.0, Color32::WHITE));
        }
        p.text(Pos2::new(bar.center().x, r.max.y - 8.0), Align2::CENTER_CENTER, labels[k], super::theme::face(9.0), Color32::from_gray(170));
    }
    // lights: gate (held), onset / beat / bar (glow ~150 ms after a pulse)
    let lx = r.min.x + 6.0 + 4.0 * (mw + 6.0) + 2.0;
    let names = ["Gate", "Onset", "Beat", "Bar"];
    for (k, name) in names.iter().enumerate() {
        let c = Pos2::new(lx + 6.0, r.min.y + 12.0 + k as f32 * 18.0);
        let on = if k == 0 {
            v[V::GATE] > 0.5
        } else {
            // the module counts its pulses: a new count lights the lamp (a
            // paused stream keeps its count: nothing stays lit)
            let key = ui.make_persistent_id(("envf_flash", id, k));
            let ckey = ui.make_persistent_id(("envf_count", id, k));
            let count = v[[V::ONSET, V::BEAT, V::BAR][k - 1]];
            if temp::<f32>(ui, ckey).is_some_and(|c| c != count) {
                set_temp(ui, key, now);
            }
            set_temp(ui, ckey, count);
            temp::<f64>(ui, key).is_some_and(|t| now - t < 0.15)
        };
        let col = [Color32::from_rgb(120, 220, 140), Color32::from_rgb(240, 200, 80), Color32::from_rgb(255, 90, 90), Color32::from_rgb(140, 160, 255)][k];
        p.circle(c, 5.0, if on { col } else { Color32::from_gray(45) }, Stroke::new(1.0, Color32::from_gray(90)));
        p.text(c + Vec2::new(8.0, 0.0), Align2::LEFT_CENTER, *name, super::theme::face(9.5), Color32::from_gray(200));
    }
    // tempo
    let tx = lx + 50.0;
    let tw = r.max.x - tx - 4.0;
    let mode = node.params.idx("tempo").min(envf::TEMPO_MODES.len() - 1);
    let conf = v[V::CONF];
    let bpm_txt = if conf < 0.0 { "---".to_string() } else { format!("{:.1}", v[V::BPM]) };
    p.text(Pos2::new(tx, r.min.y + 4.0), Align2::LEFT_TOP, bpm_txt, FontId::monospace(20.0), Color32::from_gray(235));
    p.text(Pos2::new(tx, r.min.y + 28.0), Align2::LEFT_TOP, format!("BPM · {}", envf::TEMPO_MODES[mode]), super::theme::face(10.0), Color32::from_gray(160));
    // confidence (detect mode)
    if mode == 0 {
        let cb = Rect::from_min_size(Pos2::new(tx, r.min.y + 42.0), Vec2::new(tw, 4.0));
        p.rect_filled(cb, 1.0, Color32::from_gray(40));
        p.rect_filled(Rect::from_min_size(cb.min, Vec2::new(tw * conf.clamp(0.0, 1.0), 4.0)), 1.0, Color32::from_rgb(120, 200, 230));
    }
    // beat within the bar
    let bars = node.params.get("bar").round().clamp(1.0, 16.0) as usize;
    let bi = v[V::BEAT_IN_BAR] as usize;
    let dw = tw / bars as f32;
    for k in 0..bars {
        let c = Pos2::new(tx + dw * (k as f32 + 0.5), r.min.y + 54.0);
        p.circle_filled(c, (dw * 0.3).min(3.5), if k == bi { Color32::from_rgb(255, 120, 120) } else { Color32::from_gray(70) });
    }
    // ADSR and the beat ramp
    for (k, (ix, name)) in [(V::ADSR, "ADSR"), (V::RAMP, "Ramp")].into_iter().enumerate() {
        let y = r.min.y + 62.0 + k as f32 * 10.0;
        let bw = tw - 30.0;
        let b = Rect::from_min_size(Pos2::new(tx + 30.0, y), Vec2::new(bw, 6.0));
        p.text(Pos2::new(tx, y + 3.0), Align2::LEFT_CENTER, name, super::theme::face(9.0), Color32::from_gray(160));
        p.rect_filled(b, 1.0, Color32::from_gray(40));
        p.rect_filled(Rect::from_min_size(b.min, Vec2::new(bw * v[ix].clamp(0.0, 1.0), 6.0)), 1.0, Color32::from_rgb(200, 170, 255));
    }
    // Tap (tap tempo in Tap mode; else puts the beat and bar here)
    let tr = Rect::from_min_size(Pos2::new(r.max.x - 44.0, r.max.y - 20.0), Vec2::new(40.0, 16.0));
    let resp = ui.interact(tr, ui.make_persistent_id(("envf_tap", id)), Sense::click());
    p.rect(tr, 3.0, if resp.is_pointer_button_down_on() { Color32::from_rgb(200, 80, 80) } else if resp.hovered() { Color32::from_gray(75) } else { Color32::from_gray(55) }, Stroke::new(1.0, Color32::from_gray(140)), egui::StrokeKind::Inside);
    p.text(tr.center(), Align2::CENTER_CENTER, "TAP", super::theme::face(11.0), Color32::WHITE);
    // (on the press, not the release: tap timing)
    if resp.hovered() && ui.input(|i| i.pointer.primary_pressed()) {
        let n = node.data.strip_prefix("tap:").and_then(|s| s.parse::<u64>().ok()).unwrap_or(0);
        node.data = format!("tap:{}", n + 1);
    }
    resp.on_hover_text("Tap tempo (Tempo: Tap); in the other modes a tap puts the beat and the bar's first beat here");
}

// ---------------------------------------------------------------------------
// Corner pin
// ---------------------------------------------------------------------------

/// The view shows the frame (0…1) with this margin around it, so corners
/// a little outside can still be grabbed.
const CP_M: f32 = 0.2;

/// Face height of the corner pin for face width `w` (a 4:3 frame plus the
/// margins).
pub fn cornerpin_h(w: f32) -> f32 {
    w * 0.75
}

fn cp_corners(node: &Node) -> [(f32, f32); 4] {
    std::array::from_fn(|k| (node.params.get(cornerpin::CORNER_KEYS[k].0), node.params.get(cornerpin::CORNER_KEYS[k].1)))
}

/// Draggable corners over the frame: a corner moves itself, an edge its two
/// corners, inside the shape all four (Shift: fine); double-click a corner
/// to snap it to the frame's corner. The live shape (modulation applied)
/// is outlined in orange when it differs from the knobs'.
pub fn cornerpin_face(ui: &mut egui::Ui, p: &egui::Painter, id: u32, node: &mut Node, r: Rect, vals: Option<&[f32]>) {
    let span = 1.0 + 2.0 * CP_M;
    let to_s = |x: f32, y: f32| Pos2::new(r.min.x + (x + CP_M) / span * r.width(), r.min.y + (y + CP_M) / span * r.height());
    let from_s = |q: Pos2| ((q.x - r.min.x) / r.width() * span - CP_M, (q.y - r.min.y) / r.height() * span - CP_M);
    p.rect_filled(r, 2.0, Color32::from_rgb(12, 12, 14));
    let fr = Rect::from_min_max(to_s(0.0, 0.0), to_s(1.0, 1.0));
    p.rect_filled(fr, 0.0, Color32::from_rgb(28, 30, 34));
    p.rect_stroke(fr, 0.0, Stroke::new(1.0, Color32::from_gray(90)), egui::StrokeKind::Middle);
    let c = cp_corners(node);
    let bilinear = node.params.idx("mapping") == 1;
    let n_grid = node.params.get("grid_n").round().clamp(1.0, 32.0) as usize;
    // the shape and its grid (perspective-correct, or bilinear)
    let at = |c: &[(f32, f32); 4], s: f64, t: f64| -> Option<Pos2> {
        if bilinear {
            let x = c[0].0 as f64 * (1.0 - s) * (1.0 - t) + c[1].0 as f64 * s * (1.0 - t) + c[2].0 as f64 * s * t + c[3].0 as f64 * (1.0 - s) * t;
            let y = c[0].1 as f64 * (1.0 - s) * (1.0 - t) + c[1].1 as f64 * s * (1.0 - t) + c[2].1 as f64 * s * t + c[3].1 as f64 * (1.0 - s) * t;
            Some(to_s(x as f32, y as f32))
        } else {
            let q = c.map(|(x, y)| (x as f64, y as f64));
            let h = cornerpin::Homography::square_to_quad(&q)?;
            let (x, y) = h.forward(s, t);
            (x.is_finite() && y.is_finite()).then(|| to_s(x as f32, y as f32))
        }
    };
    let poly: Vec<Pos2> = c.iter().map(|&(x, y)| to_s(x, y)).collect();
    // handles stay inside the view (a corner beyond it: at the edge)
    let handle: Vec<Pos2> = poly.iter().map(|q| Pos2::new(q.x.clamp(r.min.x + 4.0, r.max.x - 4.0), q.y.clamp(r.min.y + 4.0, r.max.y - 4.0))).collect();
    let clip = p.with_clip_rect(r);
    clip.add(Shape::convex_polygon(poly.clone(), Color32::from_rgba_unmultiplied(80, 140, 220, 40), Stroke::NONE));
    let gl = Stroke::new(1.0, Color32::from_rgba_unmultiplied(140, 190, 255, 90));
    for k in 1..n_grid {
        let f = k as f64 / n_grid as f64;
        let line = |a: Option<Pos2>, b: Option<Pos2>| {
            if let (Some(a), Some(b)) = (a, b) {
                clip.line_segment([a, b], gl);
            }
        };
        // (several segments: a bilinear patch's lines are straight too,
        // but this keeps both mappings on one path)
        for s in 0..4 {
            let (t0, t1) = (s as f64 / 4.0, (s + 1) as f64 / 4.0);
            line(at(&c, f, t0), at(&c, f, t1));
            line(at(&c, t0, f), at(&c, t1, f));
        }
    }
    clip.add(Shape::closed_line(poly.clone(), Stroke::new(1.5, Color32::from_rgb(140, 190, 255))));
    // the live shape
    if let Some(v) = vals.filter(|v| v.len() >= 8) {
        let live: [(f32, f32); 4] = std::array::from_fn(|k| (v[2 * k], v[2 * k + 1]));
        if live.iter().zip(&c).any(|(a, b)| (a.0 - b.0).abs() > 1e-4 || (a.1 - b.1).abs() > 1e-4) {
            let lp: Vec<Pos2> = live.iter().map(|&(x, y)| to_s(x, y)).collect();
            clip.add(Shape::closed_line(lp, Stroke::new(1.5, Color32::from_rgb(255, 160, 60))));
        }
    }
    // dragging: 0–3 a corner, 4–7 the edge from corner k − 4, 8 the shape
    let resp = ui.interact(r, ui.make_persistent_id(("cornerpin", id)), Sense::click_and_drag());
    let key = ui.make_persistent_id(("cornerpin_grab", id));
    let pick = |q: Pos2| -> Option<usize> {
        let near = (0..4).map(|k| (k, handle[k].distance(q))).min_by(|a, b| a.1.total_cmp(&b.1))?;
        if near.1 < 12.0 {
            return Some(near.0);
        }
        for k in 0..4 {
            let (a, b) = (poly[k], poly[(k + 1) % 4]);
            let ab = b - a;
            let t = ((q - a).dot(ab) / ab.length_sq().max(1e-6)).clamp(0.0, 1.0);
            if (a + ab * t).distance(q) < 6.0 {
                return Some(4 + k);
            }
        }
        // inside (even-odd)
        let mut inside = false;
        for k in 0..4 {
            let (a, b) = (poly[k], poly[(k + 1) % 4]);
            if (a.y > q.y) != (b.y > q.y) && q.x < a.x + (q.y - a.y) / (b.y - a.y) * (b.x - a.x) {
                inside = !inside;
            }
        }
        inside.then_some(8)
    };
    let hover = resp.hover_pos().and_then(pick);
    // what the drag holds: picked where the button went down (the press
    // frame; when a slow frame folds the press and the first move together:
    // where the pointer was before that move). (Positions from the
    // response: the canvas is a zoomed layer.)
    let down = resp.is_pointer_button_down_on() || resp.dragged();
    if down && temp::<Option<usize>>(ui, key).is_none() {
        let at = resp.interact_pointer_pos().map(|q| if resp.dragged() { q - resp.drag_delta() } else { q });
        set_temp(ui, key, at.and_then(pick));
    }
    let grab: Option<usize> = if resp.dragged() { temp::<Option<usize>>(ui, key).flatten() } else { None };
    if !down {
        ui.data_mut(|d| d.remove::<Option<usize>>(key));
    }
    if let Some(g) = grab {
        let fine = ui.input(|i| i.modifiers.shift);
        let d = resp.drag_delta() * if fine { 0.2 } else { 1.0 };
        let (dx, dy) = (d.x / r.width() * span, d.y / r.height() * span);
        let ks: Vec<usize> = match g {
            0..=3 => vec![g],
            4..=7 => vec![g - 4, (g - 3) % 4],
            _ => vec![0, 1, 2, 3],
        };
        // one move for all the corners held, limited so none leaves the
        // view (a corner already beyond it — set by its knob, range −1…2 —
        // is only kept within that range): the shape never distorts
        let lim = |v: f32| if (-CP_M..=1.0 + CP_M).contains(&v) { (-CP_M, 1.0 + CP_M) } else { (-1.0, 2.0) };
        let (mut x0, mut x1, mut y0, mut y1) = (f32::MIN, f32::MAX, f32::MIN, f32::MAX);
        for &k in &ks {
            let (kx, ky) = cornerpin::CORNER_KEYS[k];
            let (x, y) = (node.params.get(kx), node.params.get(ky));
            let ((lx, hx), (ly, hy)) = (lim(x), lim(y));
            x0 = x0.max(lx - x);
            x1 = x1.min(hx - x);
            y0 = y0.max(ly - y);
            y1 = y1.min(hy - y);
        }
        let dx = if x0 <= x1 { dx.clamp(x0, x1) } else { 0.0 };
        let dy = if y0 <= y1 { dy.clamp(y0, y1) } else { 0.0 };
        for k in ks {
            let (kx, ky) = cornerpin::CORNER_KEYS[k];
            node.params.set(kx, node.params.get(kx) + dx);
            node.params.set(ky, node.params.get(ky) + dy);
        }
    }
    if resp.double_clicked() {
        if let Some(k @ 0..=3) = resp.interact_pointer_pos().and_then(pick) {
            let (fx, fy) = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)][k];
            node.params.set(cornerpin::CORNER_KEYS[k].0, fx);
            node.params.set(cornerpin::CORNER_KEYS[k].1, fy);
        }
    }
    // handles
    let names = ["TL", "TR", "BR", "BL"];
    for k in 0..4 {
        let q = handle[k];
        let hot = grab == Some(k) || (grab.is_none() && hover == Some(k));
        p.circle(q, if hot { 6.0 } else { 4.5 }, if hot { Color32::from_rgb(255, 220, 120) } else { Color32::from_rgb(220, 230, 255) }, Stroke::new(1.0, Color32::BLACK));
        let (x, y) = from_s(q);
        let out = Vec2::new(if x < 0.5 { -10.0 } else { 10.0 }, if y < 0.5 { -8.0 } else { 8.0 });
        clip.text(q + out, Align2::CENTER_CENTER, names[k], super::theme::face(9.0), Color32::from_gray(200));
    }
    if let Some(e @ 4..=7) = grab.or(hover) {
        let (a, b) = (poly[e - 4], poly[(e - 3) % 4]);
        clip.line_segment([a, b], Stroke::new(3.0, Color32::from_rgb(255, 220, 120)));
    }
}

// ---------------------------------------------------------------------------
// Quad square fader
// ---------------------------------------------------------------------------

/// Face height of the quad fader (its pad is square).
pub const QUAD_H: f32 = 190.0;

/// The XY pad: drag the point (Shift: fine; double-click: the middle). The
/// corner (or diamond point) labels grow with their weight; the hollow ring
/// is the knobs' position, the dot where the mix is (modulation, glide and
/// motion applied).
pub fn quadfade_face(ui: &mut egui::Ui, p: &egui::Painter, id: u32, node: &mut Node, r: Rect, vals: Option<&[f32]>) {
    let s = r.height().min(r.width());
    let pad = Rect::from_center_size(r.center(), Vec2::splat(s - 30.0));
    p.rect_filled(r, 2.0, Color32::from_rgb(12, 12, 14));
    let diamond = node.params.idx("layout") == 1;
    let to_s = |x: f32, y: f32| Pos2::new(pad.min.x + x * pad.width(), pad.max.y - y * pad.height());
    // the area, its axes and the four inputs' places
    p.rect_filled(pad, 2.0, Color32::from_rgb(26, 28, 34));
    let pts = if diamond { [(0.0, 0.5), (0.5, 1.0), (1.0, 0.5), (0.5, 0.0)] } else { [(0.0, 1.0), (1.0, 1.0), (0.0, 0.0), (1.0, 0.0)] };
    if diamond {
        let d: Vec<Pos2> = [pts[0], pts[1], pts[2], pts[3]].iter().map(|&(x, y)| to_s(x, y)).collect();
        p.add(Shape::closed_line(d, Stroke::new(1.0, Color32::from_gray(90))));
    }
    p.rect_stroke(pad, 2.0, Stroke::new(1.0, Color32::from_gray(90)), egui::StrokeKind::Middle);
    let grid = Stroke::new(1.0, Color32::from_gray(42));
    for k in 1..4 {
        let f = k as f32 / 4.0;
        p.line_segment([to_s(f, 0.0), to_s(f, 1.0)], grid);
        p.line_segment([to_s(0.0, f), to_s(1.0, f)], grid);
    }
    let (kx, ky) = (node.params.get("x"), node.params.get("y"));
    let (lx, ly) = vals.filter(|v| v.len() >= 2).map_or((kx, ky), |v| (v[0], v[1]));
    let w = quadfade::weights(lx, ly, node.params.idx("layout"), node.params.idx("law"), node.params.get("sharp"));
    let cols = [Color32::from_rgb(255, 110, 110), Color32::from_rgb(110, 220, 120), Color32::from_rgb(110, 160, 255), Color32::from_rgb(240, 210, 90)];
    for k in 0..4 {
        let c = to_s(pts[k].0, pts[k].1);
        let rad = 6.0 + 8.0 * w[k].clamp(0.0, 1.0);
        p.circle(c, rad, cols[k].gamma_multiply(0.35 + 0.65 * w[k].clamp(0.0, 1.0)), Stroke::new(1.0, Color32::BLACK));
        p.text(c, Align2::CENTER_CENTER, ["A", "B", "C", "D"][k], super::theme::face(11.0), Color32::BLACK);
    }
    // dragging
    let resp = ui.interact(pad.expand(6.0), ui.make_persistent_id(("quadfade", id)), Sense::click_and_drag());
    if resp.dragged() || resp.clicked() {
        let fine = ui.input(|i| i.modifiers.shift);
        if fine && resp.dragged() {
            let d = resp.drag_delta() * 0.2;
            node.params.set("x", (kx + d.x / pad.width()).clamp(0.0, 1.0));
            node.params.set("y", (ky - d.y / pad.height()).clamp(0.0, 1.0));
        } else if let Some(q) = resp.interact_pointer_pos() {
            node.params.set("x", ((q.x - pad.min.x) / pad.width()).clamp(0.0, 1.0));
            node.params.set("y", ((pad.max.y - q.y) / pad.height()).clamp(0.0, 1.0));
        }
    }
    if resp.double_clicked() {
        node.params.set("x", 0.5);
        node.params.set("y", 0.5);
    }
    let (kx, ky) = (node.params.get("x"), node.params.get("y"));
    let kp = to_s(kx, ky);
    p.line_segment([Pos2::new(pad.min.x, kp.y), Pos2::new(pad.max.x, kp.y)], Stroke::new(1.0, Color32::from_gray(70)));
    p.line_segment([Pos2::new(kp.x, pad.min.y), Pos2::new(kp.x, pad.max.y)], Stroke::new(1.0, Color32::from_gray(70)));
    p.circle_stroke(kp, 7.0, Stroke::new(1.5, Color32::WHITE));
    p.circle_filled(to_s(lx, ly), 4.0, Color32::from_rgb(255, 230, 140));
    p.text(Pos2::new(r.center().x, r.max.y - 1.0), Align2::CENTER_BOTTOM, format!("X {:.2}  Y {:.2}", lx, ly), FontId::monospace(9.0), Color32::from_gray(160));
}
