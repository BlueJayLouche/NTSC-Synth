//! (v0.8.131) The time-base corrector's face: every setting on the module, in one tight grid.
//!
//! Owner, v0.8.131: "keep the UI small, tight, square/rectangle, do not section this ui" — no
//! blocks, titles or dividers: thirteen choice / switch lines in two columns, in the order of
//! the signal (input and reference, the converter, the colour path, the dropouts and the
//! advanced sync, freeze), then three rows of six knobs (timing, the proc amp, noise reduction /
//! the dropout level / the strobe). Controls only: the figures — the reference measured, the
//! store's delay, the converter's clock and codes — are in the inspector's Module tab
//! (`figures_text`). The knobs and lines are the patch editor's own (`layout` places them).

use eframe::egui::{self, Color32, Pos2, Rect, Vec2};
use ntsc_core::stage::ParamSet;
use ntsc_core::stages::tbc::{self, live};
use ntsc_core::standard::{ColorSystem, Standard};

const M: f32 = 10.0;
const CELL_W: f32 = 57.0;
const CELL_H: f32 = 64.0;
const LINE_H: f32 = 22.0;
/// Six knob columns; the lines in two columns of three knobs' width each.
const IW: f32 = 6.0 * CELL_W;
const LINES: f32 = 7.0;
const KNOB_ROWS: f32 = 3.0;
pub const FACE_W: f32 = 2.0 * M + IW;
pub const FACE_H: f32 = 6.0 + LINES * LINE_H + 6.0 + KNOB_ROWS * CELL_H + 4.0;

#[derive(Clone, Copy)]
enum At {
    /// (row, column 0 / 1)
    Line(u8, u8),
    /// (row, column)
    Knob(u8, u8),
}

/// Lines in pairs (input · genlock, clock · word length, colour correction · ACC, the chroma's
/// vertical delay · VBI lines, dropout compensation · detection, pulse delay · advanced sync,
/// freeze); knobs: timing (and the chroma's horizontal delay), the proc amp, noise reduction /
/// the dropout level / the strobe.
const PLACES: &[(&str, At)] = &[
    ("input", At::Line(0, 0)),
    ("genlock", At::Line(0, 1)),
    ("adc_clk", At::Line(1, 0)),
    ("adc_bits", At::Line(1, 1)),
    ("chroma", At::Line(2, 0)),
    ("acc", At::Line(2, 1)),
    ("yc_v", At::Line(3, 0)),
    ("vbi", At::Line(3, 1)),
    ("doc", At::Line(4, 0)),
    ("do_src", At::Line(4, 1)),
    ("do_delay", At::Line(5, 0)),
    ("adv", At::Line(5, 1)),
    ("freeze", At::Line(6, 0)),
    ("h_timing", At::Knob(0, 0)),
    ("sc_phase", At::Knob(0, 1)),
    ("h_pos", At::Knob(0, 2)),
    ("window", At::Knob(0, 3)),
    ("delay", At::Knob(0, 4)),
    ("yc_h", At::Knob(0, 5)),
    ("v_level", At::Knob(1, 0)),
    ("black", At::Knob(1, 1)),
    ("c_level", At::Knob(1, 2)),
    ("hue", At::Knob(1, 3)),
    ("bal_r", At::Knob(1, 4)),
    ("bal_b", At::Knob(1, 5)),
    ("nr_y", At::Knob(2, 0)),
    ("nr_c", At::Knob(2, 1)),
    ("nr_thr", At::Knob(2, 2)),
    ("do_level", At::Knob(2, 3)),
    ("strobe", At::Knob(2, 4)),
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
        "input" => "Input",
        "genlock" => "Genlock",
        "adc_clk" => "Clock",
        "adc_bits" => "Word length",
        "chroma" => "Colour correction",
        "acc" => "ACC",
        "yc_v" => "Y/C vert.",
        "freeze" => "Freeze",
        "doc" => "Dropout comp.",
        "do_src" => "DO from",
        "do_delay" => "DO pulse delay",
        "vbi" => "VBI lines",
        "h_timing" => "H timing",
        "sc_phase" => "SC phase",
        "h_pos" => "H position",
        "window" => "Window",
        "delay" => "Extra delay",
        "yc_h" => "Y/C horiz.",
        "adv" => "Adv. sync",
        "v_level" => "Video",
        "black" => "Black",
        "c_level" => "Chroma",
        "hue" => "Hue",
        "bal_r" => "R−Y",
        "bal_b" => "B−Y",
        "nr_y" => "NR luma",
        "nr_c" => "NR chroma",
        "nr_thr" => "NR motion",
        "do_level" => "DO level",
        "strobe" => "Strobe",
        _ => return None,
    })
}

/// A knob's value in words where the number alone would mislead.
pub fn value_text(key: &str, v: f32) -> Option<String> {
    match key {
        "nr_y" | "nr_c" if v <= 0.0 => Some("off".into()),
        "delay" => Some(if v < 0.5 { "none".into() } else { format!("+{v:.0} fr") }),
        "strobe" => Some(format!("{v:.0} fr")),
        _ => None,
    }
}

/// A choice field's text, shorter than the list's where the face's line is narrow (every
/// option named: one added later falls back to the list's own words); Auto's input names the
/// jacks it takes, from the live values.
pub fn choice_text(key: &str, idx: usize, vals: Option<&[f32]>) -> Option<String> {
    if (key, idx) == ("input", 0) {
        return Some(
            match lv(vals, live::INPUT).map(|v| v as i32) {
                Some(1) => "auto: S-Video",
                Some(2) => "auto: component",
                Some(_) => "auto: composite",
                None => "Auto",
            }
            .into(),
        );
    }
    Some(
        match (key, idx) {
            ("freeze", 0) => "off",
            ("freeze", 1) => "frame",
            ("freeze", 2) => "field 1",
            ("freeze", 3) => "field 2",
            ("freeze", 4) => "strobe",
            ("freeze", 5) => "film 3:2",
            ("doc", 0) => "off",
            ("doc", 1) => "line",
            ("doc", 2) => "frame",
            ("do_src", 0) => "level",
            ("do_src", 1) => "RF dropout in",
            ("do_src", 2) => "level + RF",
            ("do_delay", 0) => "0 H",
            ("do_delay", 1) => "1 H (late)",
            ("adv", 0) => "32 lines",
            ("adv", 1) => "0 lines",
            _ => return None,
        }
        .into(),
    )
}

/// The settings with nothing to act on (drawn dimmed by `dim`; they still work): the strobe
/// rate outside the strobe; the colour path's controls with colour correction off, and under
/// SECAM (its FM chroma passes as it came: colour correction, ACC, hue, the balance, chroma
/// noise reduction, the Y/C delays, the SC phase); the motion threshold with no noise reduction
/// acting; the dropout settings with the compensator off, the level with only the pulse taken,
/// the pulse's delay with only the level detector or nothing on the RF dropout jack; the
/// advanced sync's lines with nothing on its jack — unless a cable modulates the setting that
/// decides.
fn inactive(prm: &ParamSet, s: &Standard, modulated: &[&str], pulse_in: bool, adv_out: bool) -> Vec<&'static str> {
    let fixed = |k: &str| !modulated.contains(&k);
    let mut v = Vec::new();
    if fixed("freeze") && prm.idx("freeze") != 4 {
        v.push("strobe");
    }
    let secam = s.color == ColorSystem::Secam;
    let colour = !(secam || fixed("chroma") && !prm.on("chroma"));
    if !colour {
        v.extend(["hue", "bal_r", "bal_b", "acc", "nr_c", "yc_v", "yc_h", "sc_phase"]);
    }
    if secam {
        v.push("chroma");
    }
    let nr_c = colour && (prm.get("nr_c") > 0.0 || !fixed("nr_c"));
    if fixed("nr_y") && prm.get("nr_y") <= 0.0 && !nr_c {
        v.push("nr_thr");
    }
    if fixed("doc") && prm.idx("doc") == 0 {
        v.extend(["do_src", "do_level", "do_delay"]);
    } else if fixed("do_src") {
        match prm.idx("do_src") {
            0 => v.push("do_delay"),
            1 => v.push("do_level"),
            _ => {}
        }
    }
    if !pulse_in {
        v.push("do_delay");
    }
    if !adv_out {
        v.push("adv");
    }
    v
}

/// Dims the settings with nothing to act on (after the knobs are drawn); `pulse_in` / `adv_out`:
/// a cable on the RF dropout input / from the advanced sync output.
pub fn dim(p: &egui::Painter, prm: &ParamSet, s: &Standard, modulated: &[&str], cells: &[(usize, Rect, Pos2, bool)], pulse_in: bool, adv_out: bool) {
    let off = inactive(prm, s, modulated, pulse_in, adv_out);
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

/// A live value (`tbc::live`), when the module runs and has it.
fn lv(vals: Option<&[f32]>, k: usize) -> Option<f32> {
    vals.and_then(|x| x.get(k)).copied().filter(|v| v.is_finite())
}

/// The inspector's Module tab: (heading?, text, warning?) lines — what the corrector is locked
/// to and how late its picture is, the colour path, the converter's clock and codes.
pub fn figures_text(prm: &ParamSet, s: &Standard, vals: Option<&[f32]>) -> Vec<(bool, String, bool)> {
    let mut o = Vec::new();
    let ire = s.v_white / 100.0;
    let secam = s.color == ColorSystem::Secam;
    o.push((true, "Reference".to_string(), false));
    let (v, h, sc) = (lv(vals, live::REF_V), lv(vals, live::REF_H), lv(vals, live::REF_SC));
    let ht = prm.get("h_timing");
    match lv(vals, live::GENLOCK) {
        Some(g) if g == 1.0 || g == 2.0 => {
            if g == 1.0 {
                o.push((false, "genlocked to the Ref input".into(), false));
            } else if v.is_some() {
                o.push((false, "the reference lost: running on from its timing".into(), true));
            } else {
                o.push((false, "no reference on the Ref input: the TBC's own timing".into(), true));
            }
            if let (Some(v), Some(h)) = (v, h) {
                o.push((false, format!("the reference: {v:.0} lines {h:+.2} µs after the TBC's own timing"), false));
                if !secam {
                    match sc {
                        Some(sc) => o.push((false, format!("its subcarrier: {sc:+.0}° from the internal one"), false)),
                        None => o.push((false, "no burst on it: the subcarrier runs on as it was".into(), false)),
                    }
                }
                o.push((false, format!("the output: {v:.0} lines {:+.2} µs after the TBC's own timing", h + ht), false));
            }
        }
        Some(_) => {
            o.push((false, "the TBC's own timing (internal)".into(), false));
            if ht != 0.0 {
                o.push((false, format!("the output: {ht:+.2} µs from it"), false));
            }
        }
        None => o.push((false, "not running".into(), false)),
    }
    o.push((true, "Store".to_string(), false));
    let input = match lv(vals, live::INPUT).map(|v| v as i32) {
        Some(1) => "S-Video",
        Some(2) => "component",
        Some(_) => "composite",
        None => "—",
    };
    o.push((false, format!("input: {input}"), false));
    if let Some(d) = lv(vals, live::DELAY) {
        o.push((false, format!("delay through the store: {d:.1} lines ({:.1} ms)", d as f64 / s.fh * 1e3), false));
    }
    if let Some(sl) = lv(vals, live::SLIPS).filter(|&v| v > 0.0) {
        o.push((false, format!("frames repeated / dropped since the start: {sl:.0}"), false));
    }
    if let Some(n) = lv(vals, live::DOC_LINES).filter(|&v| v > 0.0) {
        o.push((false, format!("lines patched by the dropout compensator: {n:.0} a frame"), false));
    }
    if prm.idx("freeze") != 0 && prm.idx("doc") == 2 {
        o.push((false, "held picture: dropouts patched from the line above (the frame before is gone)".into(), false));
    }
    o.push((true, "Colour".to_string(), false));
    o.push((
        false,
        match lv(vals, live::COLOUR).map(|v| v as i32) {
            Some(2) => "decoded against the burst (3-line adaptive comb), put on the output's subcarrier".into(),
            Some(1) if secam => "SECAM: the FM chroma passes with the time base corrected (no burst to lock to)".into(),
            Some(1) => "passed as it came, with its own burst (colour correction off)".into(),
            Some(_) => "no colour found (black and white): the luma at full band".into(),
            None => "—".into(),
        },
        false,
    ));
    o.push((true, "Converter".to_string(), false));
    let a = tbc::adc_figures(s, prm);
    let bits = tbc::ADC_BITS.get(prm.idx("adc_bits")).copied().unwrap_or("");
    o.push((
        false,
        format!("{:.3} MHz, {:.1} samples a line{}", a.clock_hz / 1e6, a.per_line, if a.on_grid { "" } else { " (resampled to the store's grid)" }),
        false,
    ));
    o.push((false, format!("{bits} {}: 1 code = {:.2} IRE ({:.2} mV)", if a.c422 { "Rec. 601 luma" } else { "composite" }, a.lsb / ire, a.lsb * 1e3), false));
    o.push((false, format!("clips below {:.0} and above {:.0} IRE", a.range.0 / ire, a.range.1 / ire), false));
    if a.c422 {
        o.push((false, "the composite output coded as composite (its own range)".into(), false));
    }
    o.push((false, format!("anti-alias filter −6 dB at {:.2} MHz", a.aa_hz / 1e6), false));
    o
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Every setting has its place on the face, once; the face is near-square and small.
    #[test]
    fn places_cover_every_setting() {
        let std = Standard::new(ntsc_core::standard::System::NtscM);
        let st = ntsc_core::stages::make("tbc", &std).unwrap();
        let p = st.params();
        let face = Rect::from_min_size(Pos2::ZERO, Vec2::new(FACE_W, FACE_H));
        let cells = layout(face, p);
        let mut idx: Vec<usize> = cells.iter().map(|c| c.0).collect();
        idx.sort();
        assert_eq!(idx, (0..p.0.len()).collect::<Vec<_>>(), "every setting once");
        for (i, c, _, _) in &cells {
            assert!(face.contains_rect(*c), "{} outside the face", p.0[*i].key);
            assert!(short_label(p.0[*i].key).is_some(), "{} without a caption", p.0[*i].key);
        }
        for (k, (i, a, _, _)) in cells.iter().enumerate() {
            for (j, b, _, _) in cells.iter().skip(k + 1) {
                assert!(!a.shrink(1.0).intersects(b.shrink(1.0)), "{} overlaps {}", p.0[*i].key, p.0[*j].key);
            }
        }
        let aspect = FACE_W.max(FACE_H) / FACE_W.min(FACE_H);
        assert!(aspect < 1.25 && FACE_W < 400.0, "{FACE_W} × {FACE_H}");
    }
}
