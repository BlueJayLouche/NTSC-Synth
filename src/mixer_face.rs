//! (v0.8.133) The vision mixer's face: every setting on the module, in one tight grid.
//!
//! As the time-base corrector's (owner, v0.8.131: "keep the UI small, tight,
//! square/rectangle, do not section this ui"): no blocks, titles or dividers — eleven choice /
//! switch lines in two columns (the effect and its take, the wipe's pattern and direction, the
//! key's invert and mask, the switching, source B's timing, the colour framing), then five rows
//! of six knobs: the T-bar and B's timing; the wipe's edge, border and rotation; its position,
//! aspect, multiples and modulation; the modulation's waves and the key mask's box; the keys.
//! Controls only: the figures — what is on air, the inputs' bursts against the reference and
//! the colour framing's turns, B's timing, the key's coverage and what it is aimed by — are in
//! the inspector's Module tab (`figures_text`). The knobs and lines are the patch editor's own
//! (`layout` places them).

use eframe::egui::{self, Color32, Pos2, Rect, Vec2};
use ntsc_core::stage::ParamSet;
use ntsc_core::stages::switcher::{live, PATTERNS};
use ntsc_core::standard::{ColorSystem, Standard};

const M: f32 = 10.0;
const CELL_W: f32 = 57.0;
const CELL_H: f32 = 64.0;
const LINE_H: f32 = 22.0;
/// Six knob columns; the lines in two columns of three knobs' width each.
const IW: f32 = 6.0 * CELL_W;
const LINES: f32 = 6.0;
const KNOB_ROWS: f32 = 5.0;
pub const FACE_W: f32 = 2.0 * M + IW;
pub const FACE_H: f32 = 6.0 + LINES * LINE_H + 6.0 + KNOB_ROWS * CELL_H + 4.0;

#[derive(Clone, Copy)]
enum At {
    /// (row, column 0 / 1)
    Line(u8, u8),
    /// (row, column)
    Knob(u8, u8),
}

/// Lines in pairs (effect · take, pattern · direction, key invert · key mask, switch timing ·
/// sync, data lines · B's timing, colour framing); knobs row by row, each row one thing: the
/// T-bar, the take's time and B's timing; the wipe's edge, border and rotation; its position,
/// aspect, multiples and modulation; the modulation's waves and the key mask's box; the luma and
/// chroma keys.
const PLACES: &[(&str, At)] = &[
    ("mode", At::Line(0, 0)),
    ("auto", At::Line(0, 1)),
    ("pattern", At::Line(1, 0)),
    ("reverse", At::Line(1, 1)),
    ("key_invert", At::Line(2, 0)),
    ("mask", At::Line(2, 1)),
    ("cut_type", At::Line(3, 0)),
    ("sync_mode", At::Line(3, 1)),
    ("vbi_mode", At::Line(4, 0)),
    ("b_timing", At::Line(4, 1)),
    ("cframe", At::Line(5, 0)),
    ("tbar", At::Knob(0, 0)),
    ("dur", At::Knob(0, 1)),
    ("h_phase", At::Knob(0, 2)),
    ("v_phase", At::Knob(0, 3)),
    ("drift", At::Knob(0, 4)),
    ("sc_err", At::Knob(0, 5)),
    ("soft", At::Knob(1, 0)),
    ("border", At::Knob(1, 1)),
    ("border_luma", At::Knob(1, 2)),
    ("border_hue", At::Knob(1, 3)),
    ("border_sat", At::Knob(1, 4)),
    ("rotation", At::Knob(1, 5)),
    ("pos_x", At::Knob(2, 0)),
    ("pos_y", At::Knob(2, 1)),
    ("aspect", At::Knob(2, 2)),
    ("mult_h", At::Knob(2, 3)),
    ("mult_v", At::Knob(2, 4)),
    ("mod_amp", At::Knob(2, 5)),
    ("mod_freq", At::Knob(3, 0)),
    ("mask_l", At::Knob(3, 1)),
    ("mask_r", At::Knob(3, 2)),
    ("mask_t", At::Knob(3, 3)),
    ("mask_b", At::Knob(3, 4)),
    ("mask_soft", At::Knob(3, 5)),
    ("key_clip", At::Knob(4, 0)),
    ("key_gain", At::Knob(4, 1)),
    ("ck_hue", At::Knob(4, 2)),
    ("ck_accept", At::Knob(4, 3)),
    ("ck_clip", At::Knob(4, 4)),
    ("ck_gain", At::Knob(4, 5)),
];

/// The settings' cells on a face at `face`: (param index, cell, jack, knob?), every setting
/// placed (`places_cover_every_setting`).
pub fn layout(face: Rect, p: &ParamSet) -> Vec<(usize, Rect, Pos2, bool)> {
    let (x0, y0) = (face.min.x + M, face.min.y + 6.0);
    let lw = 0.5 * IW;
    let ky = y0 + LINES * LINE_H + 6.0;
    let mut out = Vec::with_capacity(PLACES.len());
    for &(key, at) in PLACES {
        let Some(i) = p.0.iter().position(|q| q.key == key) else { continue };
        match at {
            At::Line(r, c) => {
                let cell = Rect::from_min_size(Pos2::new(x0 + c as f32 * lw + 2.0, y0 + r as f32 * LINE_H), Vec2::new(lw - 4.0, LINE_H));
                out.push((i, cell, Pos2::new(cell.min.x + 7.0, cell.center().y), false));
            }
            At::Knob(r, c) => {
                let cell = Rect::from_min_size(Pos2::new(x0 + c as f32 * CELL_W, ky + r as f32 * CELL_H), Vec2::new(CELL_W, CELL_H));
                out.push((i, cell, cell.min + Vec2::new(7.0, 7.0), true));
            }
        }
    }
    out
}

/// Captions on the face (the settings list keeps the long names).
pub fn short_label(key: &str) -> Option<&'static str> {
    Some(match key {
        "mode" => "Effect",
        "auto" => "Auto take",
        "pattern" => "Pattern",
        "reverse" => "Direction",
        "key_invert" => "Key invert",
        "mask" => "Mask",
        "cut_type" => "Switch",
        "sync_mode" => "Sync",
        "vbi_mode" => "VBI data",
        "b_timing" => "B timing",
        "cframe" => "Colour framing",
        "tbar" => "T-bar",
        "dur" => "Auto time",
        "h_phase" => "B H timing",
        "v_phase" => "B V offset",
        "drift" => "B drift",
        "sc_err" => "B SC phase",
        "soft" => "Soft",
        "border" => "Border",
        "border_luma" => "Border Y",
        "border_hue" => "Border hue",
        "border_sat" => "Border sat",
        "rotation" => "Rotation",
        "pos_x" => "Position H",
        "pos_y" => "Position V",
        "aspect" => "Aspect",
        "mult_h" => "H repeats",
        "mult_v" => "V repeats",
        "mod_amp" => "Modulation",
        "mod_freq" => "Mod. waves",
        "key_clip" => "Luma clip",
        "key_gain" => "Luma gain",
        "ck_hue" => "CK hue",
        "ck_accept" => "CK accept",
        "ck_clip" => "CK clip",
        "ck_gain" => "CK gain",
        "mask_l" => "Mask left",
        "mask_r" => "Mask right",
        "mask_t" => "Mask upper",
        "mask_b" => "Mask lower",
        "mask_soft" => "Mask soft",
        _ => return None,
    })
}

/// A knob's value in words where the number alone would mislead: the T-bar's is the
/// transition's position in effect (`vals`' live T: after a take the lever may be elsewhere —
/// the hardware's position LEDs), a key's on and off; `mode` the effect set.
pub fn value_text(key: &str, v: f32, mode: usize, vals: Option<&[f32]>) -> Option<String> {
    let pct = |v: f32| format!("{:.0} %", 100.0 * v);
    match key {
        "tbar" => {
            let t = lv(vals, live::T).unwrap_or(v);
            let keys = matches!(mode, 7 | 8);
            Some(match t {
                _ if t <= 0.0 && keys => "key off".into(),
                _ if t >= 1.0 && keys => "key on".into(),
                _ if t <= 0.0 => "A".into(),
                _ if t >= 1.0 => "B".into(),
                _ => pct(t),
            })
        }
        "dur" if v <= 0.0 => Some("cut".into()),
        "dur" => Some(format!("{v:.1} s")),
        "soft" | "border" if v <= 0.0 => Some("off".into()),
        "soft" | "border" => Some(format!("{:.1} %", 100.0 * v)),
        // (levels as shares of black … white, of the chroma's full swing, of the key's range)
        "border_luma" | "border_sat" | "key_clip" | "ck_clip" => Some(pct(v)),
        "v_phase" => Some(format!("{:.0} lines", v.round())),
        "mult_h" | "mult_v" => Some(format!("× {:.0}", v.round())),
        "mod_amp" if v <= 0.0 => Some("off".into()),
        "mod_freq" => Some(format!("{v:.1}")),
        // (the default 0.003 Hz read 0.00 at two places)
        "drift" => Some(format!("{v:.3} Hz")),
        _ => None,
    }
}

/// A choice field's text, shorter than the list's where the face's line is narrow (every
/// option named: one added later falls back to the list's own words).
pub fn choice_text(key: &str, idx: usize) -> Option<String> {
    let short_pattern = ["Horizontal", "Vertical", "Box", "Circle", "Diagonal", "Diamond", "Barn door |", "Barn door —", "Cross", "Corner", "Clock"];
    if key == "pattern" && PATTERNS.len() == short_pattern.len() {
        return short_pattern.get(idx).map(|s| s.to_string());
    }
    Some(
        match (key, idx) {
            ("mode", 0) => "A",
            ("mode", 1) => "B",
            ("mode", 2) => "Cut",
            ("mode", 3) => "Mix",
            ("mode", 4) => "Additive mix",
            ("mode", 5) => "Non-additive mix",
            ("mode", 6) => "Wipe",
            ("mode", 7) => "Luma key",
            ("mode", 8) => "Chroma key",
            ("reverse", 0) => "normal",
            ("reverse", 1) => "reverse",
            ("reverse", 2) => "flip-flop",
            ("reverse", 3) => "flip-flop rev.",
            ("mask", 0) => "off",
            ("mask", 1) => "inhibit inside",
            ("mask", 2) => "inhibit outside",
            ("mask", 3) => "force inside",
            ("mask", 4) => "force outside",
            ("cut_type", 0) => "vertical interval",
            ("cut_type", 1) => "hot cut",
            ("sync_mode", 0) => "studio (ref.)",
            ("sync_mode", 1) => "pass-through",
            ("vbi_mode", 0) => "programme's",
            ("vbi_mode", 1) => "blanked",
            ("b_timing", 0) => "genlocked",
            ("b_timing", 1) => "unlocked",
            ("b_timing", 2) => "line-locked",
            ("cframe", 0) => "off",
            ("cframe", 1) => "auto SC match",
            ("cframe", 2) => "genlock",
            _ => return None,
        }
        .into(),
    )
}

/// The settings with nothing to act on (drawn dimmed by `dim`; they still work): all but the
/// effect with no picture on B (A passes) or with *A (bypass)*; the T-bar's and the take's
/// with B selected, the take's time in Cut (it cuts at once); the wipe's outside a wipe (the
/// border's colour with no border, its hue and saturation under SECAM; the position where the
/// pattern has no centre to move, the aspect where it stretches nothing, the rotation of a
/// round circle, the repeats along an edge's own direction, the modulation's waves with no
/// modulation); the keys' outside their effect (and the chroma key's whole effect under SECAM:
/// no hue to key on), the mask's box with no mask; the data lines' setting with the sync
/// passed through; source B's vertical offset while it is genlocked, its drift unless it runs
/// free; the colour framing and the SC phase under SECAM — unless a cable modulates the setting
/// that decides.
fn inactive(prm: &ParamSet, s: &Standard, modulated: &[&str], b_in: bool) -> Vec<&'static str> {
    let fixed = |k: &str| !modulated.contains(&k);
    let secam = s.color == ColorSystem::Secam;
    let mode = prm.idx("mode");
    let everything_but_mode = || -> Vec<&'static str> { prm.0.iter().map(|q| q.key).filter(|k| *k != "mode").collect() };
    if !b_in || (fixed("mode") && mode == 0) {
        return everything_but_mode();
    }
    let mut v = Vec::new();
    if fixed("mode") {
        if mode == 1 {
            v.extend(["tbar", "dur", "auto"]);
        }
        if mode == 2 {
            v.push("dur");
        }
        if mode != 6 {
            v.extend(["pattern", "reverse", "soft", "border", "border_luma", "border_hue", "border_sat", "rotation", "pos_x", "pos_y", "aspect", "mult_h", "mult_v", "mod_amp", "mod_freq"]);
        }
        if mode != 7 {
            v.extend(["key_clip", "key_gain"]);
        }
        if mode != 8 {
            v.extend(["ck_hue", "ck_accept", "ck_clip", "ck_gain"]);
        }
        if mode != 7 && mode != 8 {
            v.extend(["key_invert", "mask", "mask_l", "mask_r", "mask_t", "mask_b", "mask_soft"]);
        }
        if mode == 8 && secam {
            v.extend(["tbar", "dur", "auto", "key_invert", "mask", "mask_l", "mask_r", "mask_t", "mask_b", "mask_soft"]);
        }
    }
    if fixed("border") && prm.get("border") <= 0.0 {
        v.extend(["border_luma", "border_hue", "border_sat"]);
    }
    if fixed("pattern") {
        let pat = prm.idx("pattern");
        // (a straight edge's ramp has no centre to move; the aspect stretches no straight or
        // barn-door edge)
        if matches!(pat, 0 | 1 | 4) {
            v.extend(["pos_x", "pos_y"]);
        }
        if matches!(pat, 0 | 1 | 6 | 7) {
            v.push("aspect");
        }
        if pat == 3 && fixed("aspect") && prm.get("aspect") == 1.0 {
            v.push("rotation");
        }
        // (unturned, repeats along an edge's own direction change nothing)
        if fixed("rotation") && prm.get("rotation") == 0.0 {
            match pat {
                0 | 6 => v.push("mult_v"),
                1 | 7 => v.push("mult_h"),
                _ => {}
            }
        }
    }
    if fixed("mod_amp") && prm.get("mod_amp") <= 0.0 {
        v.push("mod_freq");
    }
    if fixed("mask") && prm.idx("mask") == 0 {
        v.extend(["mask_l", "mask_r", "mask_t", "mask_b", "mask_soft"]);
    }
    if fixed("sync_mode") && prm.idx("sync_mode") == 1 {
        v.push("vbi_mode");
    }
    if fixed("b_timing") {
        match prm.idx("b_timing") {
            0 => v.extend(["v_phase", "drift"]),
            2 => v.push("drift"),
            _ => {}
        }
    }
    if secam {
        v.extend(["ck_hue", "ck_accept", "ck_clip", "ck_gain", "border_hue", "border_sat", "cframe", "sc_err"]);
    }
    v
}

/// Dims the settings with nothing to act on (after the knobs are drawn); `b_in`: a cable on B's
/// jack.
pub fn dim(p: &egui::Painter, prm: &ParamSet, s: &Standard, modulated: &[&str], cells: &[(usize, Rect, Pos2, bool)], b_in: bool) {
    let off = inactive(prm, s, modulated, b_in);
    for &(pi, cell, _, _) in cells {
        if prm.0.get(pi).is_some_and(|q| off.contains(&q.key)) {
            p.rect_filled(cell.shrink(1.0), 3.0, Color32::from_rgba_unmultiplied(18, 19, 21, 175));
        }
    }
}

/// Draws the face behind the settings: its ground alone (no blocks, no titles).
pub fn draw(p: &egui::Painter, vr: Rect) {
    // ((v0.8.144) the module's own body colour: the patch bay's theme)
    p.rect_filled(vr, 4.0, super::theme::BODY);
}

/// A live value (`switcher::live`), when the module runs and has it.
fn lv(vals: Option<&[f32]>, k: usize) -> Option<f32> {
    vals.and_then(|x| x.get(k)).copied().filter(|v| v.is_finite())
}

/// An angle in degrees, −180 … 180, without a "−0".
fn deg(a: f32) -> String {
    let a = (a + 180.0).rem_euclid(360.0) - 180.0;
    let a = if a.abs() < 0.05 { 0.0 } else { a };
    format!("{a:+.1}°")
}

/// The inspector's Module tab: (heading?, text, warning?) lines — what is on air, the reference
/// and the inputs' timing and colour, the wipe, what the keys are aimed by.
pub fn figures_text(prm: &ParamSet, s: &Standard, vals: Option<&[f32]>) -> Vec<(bool, String, bool)> {
    let mut o = Vec::new();
    let secam = s.color == ColorSystem::Secam;
    let pal = s.color == ColorSystem::Pal;
    // (the effect in use: a cable's modulation taken)
    let mode = lv(vals, live::MODE).map_or(prm.idx("mode"), |m| m as usize);
    let effect = choice_text("mode", mode).unwrap_or_default().to_lowercase();
    let t = lv(vals, live::T);
    o.push((true, "Programme".to_string(), false));
    if lv(vals, live::B_IN) == Some(0.0) {
        o.push((false, "no picture on B's jack: A passes as it is".into(), true));
    }
    let on_air = match (lv(vals, live::ON_AIR).map(|v| v as i32), mode) {
        (None, _) => "—".to_string(),
        (Some(0), 0) => "A (bypass): A passes untouched".into(),
        (Some(0), 8) if secam => "A (SECAM: no chroma key — FM chroma has no hue phase to key on)".into(),
        (Some(0), _) => "A".into(),
        (Some(1), _) => "B".into(),
        (Some(_), 7 | 8) => format!("B keyed over A, the key {} on", t.map_or("—".into(), |t| format!("{:.0} %", 100.0 * t))),
        (Some(_), _) => format!("A and B: {effect} at {:.0} %", 100.0 * t.unwrap_or(0.0)),
    };
    o.push((false, format!("on air: {on_air}"), false));
    match lv(vals, live::AUTO) {
        Some(1.0) => o.push((false, format!("auto transition running ({:.1} s)", prm.get("dur")), false)),
        Some(2.0) => o.push((false, "auto transition held: the next take goes on".into(), false)),
        _ => {}
    }
    if lv(vals, live::LEVER) == Some(0.0) {
        o.push((false, format!("the lever is detached: it takes over where it meets {:.0} %", 100.0 * t.unwrap_or(0.0)), false));
    }
    if let Some(k) = lv(vals, live::KEY) {
        o.push((false, format!("the key puts B through on {k:.1} % of the picture"), k < 0.5 && t.unwrap_or(0.0) > 0.0));
    }
    if mode == 7 {
        if let (Some(lo), Some(hi)) = (lv(vals, live::B_LO), lv(vals, live::B_HI)) {
            let clip = if prm.on("key_invert") { 100.0 * (1.0 - prm.get("key_clip")) } else { 100.0 * prm.get("key_clip") };
            o.push((false, format!("B's luma {lo:.0} … {hi:.0} %; the key from {clip:.0} %{}", if prm.on("key_invert") { " down" } else { " up" }), false));
        }
    }
    if mode == 8 && !secam {
        match lv(vals, live::B_HUE) {
            Some(h) => o.push((false, format!("B's strongest hue {h:.0}°; the key's {:.0}°", prm.get("ck_hue")), false)),
            None if vals.is_some() => o.push((false, "B has no colour to key on".into(), true)),
            None => {}
        }
    }
    o.push((true, "Reference".to_string(), false));
    if prm.idx("sync_mode") == 1 {
        o.push((false, "pass-through: the inputs' own sync and burst go out with them".into(), false));
    } else {
        o.push((false, "the mixer's own sync, blanking and burst (the station's)".into(), false));
    }
    let framing = prm.idx("cframe");
    let inputs: [(&str, usize, usize, usize, bool); 2] = [("A", live::A_SC, live::A_VFLIP, live::A_TURN, true), ("B", live::B_SC, live::B_VFLIP, live::B_TURN, false)];
    for (name, sc, vf, turn, is_a) in inputs {
        o.push((true, format!("Source {name}"), false));
        if !is_a {
            let timing = match prm.idx("b_timing") {
                0 => "genlocked to the reference",
                1 => "unlocked: its own time base",
                _ => "line-locked: its lines locked, its picture held off",
            };
            o.push((false, timing.to_string(), prm.idx("b_timing") == 1));
            if let Some(d) = lv(vals, live::B_SHIFT) {
                let what = if d.abs() < 0.995 { format!("{:.2} µs", d * 1e6 / s.fh as f32) } else { format!("{:.2} lines", d.abs()) };
                let way = if d < 0.0 { "early" } else { "late" };
                o.push((false, format!("its picture {what} {way}: re-timed into the mixer"), false));
            }
        }
        if secam {
            continue;
        }
        match lv(vals, sc) {
            Some(b) => o.push((false, format!("its burst {} from the reference's", deg(b)), false)),
            None if !is_a && prm.idx("b_timing") == 1 => o.push((false, "its subcarrier runs free: its colours beat against the reference".into(), true)),
            None if vals.is_some() && lv(vals, live::B_IN) == Some(1.0) => o.push((false, "no burst found (black and white)".into(), false)),
            None => {}
        }
        if pal && lv(vals, vf) == Some(1.0) {
            let fixed = framing != 0;
            o.push((false, format!("its V-switch opposite the reference's{}", if fixed { ": put right by the colour framing" } else { ": its colours decode wrong (framing off)" }), !fixed));
        }
        if let Some(c) = lv(vals, turn) {
            let what = match (framing, is_a) {
                (_, false) if prm.idx("b_timing") == 1 => "the SC phase error",
                (0, _) => "the SC phase error",
                (1, _) => "the auto SC match",
                _ => "the colour framing",
            };
            o.push((false, format!("{what} turns its chroma {}", deg(c)), false));
        }
    }
    if mode == 6 {
        o.push((true, "Wipe".to_string(), false));
        let pat = PATTERNS.get(prm.idx("pattern")).copied().unwrap_or("");
        o.push((false, format!("{pat}, the edge at {:.0} % of its travel", 100.0 * t.unwrap_or(prm.get("tbar"))), false));
    }
    o
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Every setting has its place on the face, once, with a caption; the face is a small
    /// upright rectangle.
    #[test]
    fn places_cover_every_setting() {
        let std = Standard::new(ntsc_core::standard::System::NtscM);
        let st = ntsc_core::stages::make("switcher", &std).unwrap();
        let p = st.params();
        let face = Rect::from_min_size(Pos2::ZERO, Vec2::new(FACE_W, FACE_H));
        let cells = layout(face, p);
        let mut idx: Vec<usize> = cells.iter().map(|c| c.0).collect();
        idx.sort();
        assert_eq!(idx, (0..p.0.len()).collect::<Vec<_>>(), "every setting once");
        for (i, c, _, _) in &cells {
            assert!(face.contains_rect(*c), "{} outside the face", p.0[*i].key);
            assert!(short_label(p.0[*i].key).is_some_and(|l| l.chars().count() <= 11 || !matches!(p.0[*i].kind, ntsc_core::stage::ParamKind::Float { .. })), "{} without a short caption", p.0[*i].key);
        }
        for (k, (i, a, _, _)) in cells.iter().enumerate() {
            for (j, b, _, _) in cells.iter().skip(k + 1) {
                assert!(!a.shrink(1.0).intersects(b.shrink(1.0)), "{} overlaps {}", p.0[*i].key, p.0[*j].key);
            }
        }
        // (the settings list follows the face: lines, then the knobs row by row)
        let order: Vec<&str> = PLACES.iter().map(|x| x.0).collect();
        let keys: Vec<&str> = p.0.iter().map(|q| q.key).collect();
        assert_eq!(order, keys);
        assert!(FACE_W < 400.0 && FACE_H < 1.35 * FACE_W, "{FACE_W} × {FACE_H}");
        // every choice has its face text
        for q in &p.0 {
            if let ntsc_core::stage::ParamKind::Choice(opts) = &q.kind {
                for i in 0..opts.len() {
                    assert!(choice_text(q.key, i).is_some(), "{} option {i}", q.key);
                }
            }
        }
    }

    /// The dimmed settings: all but the effect with nothing on B or in bypass; the rules on the
    /// wipe's modifiers; a cable on the deciding setting lights its dependents.
    #[test]
    fn dims_follow_what_acts() {
        let std = Standard::new(ntsc_core::standard::System::NtscM);
        let st = ntsc_core::stages::make("switcher", &std).unwrap();
        let mut p = st.params().clone();
        p.set("mode", 6.0);
        assert_eq!(inactive(&p, &std, &[], false).len(), p.0.len() - 1, "no B: all but the effect");
        let off = inactive(&p, &std, &[], true);
        for k in ["pos_x", "pos_y", "aspect", "mult_v", "mod_freq"] {
            assert!(off.contains(&k), "horizontal wipe: {k} dimmed");
        }
        for k in ["rotation", "mult_h", "mod_amp", "pattern", "reverse"] {
            assert!(!off.contains(&k), "horizontal wipe: {k} lit");
        }
        p.set("pattern", 3.0);
        assert!(inactive(&p, &std, &[], true).contains(&"rotation"), "a round circle: rotation dimmed");
        assert!(!inactive(&p, &std, &["aspect"], true).contains(&"rotation"), "its aspect on a cable: lit");
        p.set("mode", 0.0);
        assert_eq!(inactive(&p, &std, &[], true).len(), p.0.len() - 1, "bypass: all but the effect");
    }
}
