//! (v0.8.135) The coax cable's face: every setting on the module, small and tight.
//!
//! As the other mastered faces (owner: "keep all the options available on the UI but keep it
//! small and tight"): no blocks or titles — the cable on a line of its own, the two ends side
//! by side in the signal's direction (source left, load right), the mains under them, then
//! three knobs (length, the equaliser's setting, the ground loop's current). Controls only: the
//! figures — the response at the load, the travel time, the echoes, the hum — are in the
//! inspector's Module tab (`figures_text`).

use eframe::egui::{self, Color32, Pos2, Rect, Vec2};
use ntsc_core::stage::ParamSet;
use ntsc_core::stages::cable::{coax_ends, coax_live, CABLES, COAX_SHORT, COAX_TYPES, C_LIGHT, EQ_OFF_M, HUM_OFF_MA};
use ntsc_core::standard::Standard;

const M: f32 = 10.0;
const IW: f32 = 4.0 * 57.0;
const LINE_H: f32 = 22.0;
const CELL_H: f32 = 64.0;
const LINES: f32 = 3.0;
pub const FACE_W: f32 = 2.0 * M + IW;
pub const FACE_H: f32 = 6.0 + LINES * LINE_H + 6.0 + CELL_H + 4.0;

#[derive(Clone, Copy)]
enum At {
    /// (row, column of `cols`, columns)
    Line(u8, u8, u8),
    /// (column of three)
    Knob(u8),
}

/// The cable; the two ends (source left, load right: the signal's way); the mains (the ground
/// loop's); the knobs: length, equaliser, ground loop.
const PLACES: &[(&str, At)] = &[
    ("type", At::Line(0, 0, 1)),
    ("length", At::Knob(0)),
    ("eq_m", At::Knob(1)),
    ("source", At::Line(1, 0, 2)),
    ("term", At::Line(1, 1, 2)),
    ("hum_ma", At::Knob(2)),
    ("mains", At::Line(2, 0, 1)),
];

/// The settings' cells on a face at `face`: (param index, cell, jack, knob?).
pub fn layout(face: Rect, p: &ParamSet) -> Vec<(usize, Rect, Pos2, bool)> {
    let (x0, y0) = (face.min.x + M, face.min.y + 6.0);
    let ky = y0 + LINES * LINE_H + 6.0;
    let kw = IW / 3.0;
    let mut out = Vec::with_capacity(PLACES.len());
    for &(key, at) in PLACES {
        let Some(i) = p.0.iter().position(|q| q.key == key) else { continue };
        match at {
            At::Line(r, c, n) => {
                let w = IW / n as f32;
                let cell = Rect::from_min_size(Pos2::new(x0 + c as f32 * w + 2.0, y0 + r as f32 * LINE_H), Vec2::new(w - 4.0, LINE_H));
                out.push((i, cell, Pos2::new(cell.min.x + 7.0, cell.center().y), false));
            }
            At::Knob(c) => {
                let cell = Rect::from_min_size(Pos2::new(x0 + c as f32 * kw, ky), Vec2::new(kw, CELL_H));
                out.push((i, cell, cell.min + Vec2::new(7.0, 7.0), true));
            }
        }
    }
    out
}

/// Captions on the face (the settings list keeps the long names).
pub fn short_label(key: &str) -> Option<&'static str> {
    Some(match key {
        "type" => "Cable",
        "length" => "Length",
        "eq_m" => "EQ set for",
        "source" => "Source",
        "term" => "Load",
        "hum_ma" => "Ground loop",
        "mains" => "Mains",
        _ => return None,
    })
}

/// A knob's value in words where it is not a number: the equaliser and the ground loop "off"
/// at their bottom (the numbers are the knobs' own: Shift shows their decimals).
pub fn value_text(key: &str, v: f32) -> Option<String> {
    match key {
        "eq_m" if v <= EQ_OFF_M => Some("off".into()),
        "hum_ma" if v <= HUM_OFF_MA => Some("off".into()),
        _ => None,
    }
}

/// A choice field's text, shorter than the list's (every option named): the cable's face
/// names (`COAX_SHORT`), the back-matched sources by their kind (studio, home — consumer —
/// gear: both 75 Ω, the list says so), the mains' auto with the frequency it takes (the live values; the
/// standard's when the module is not running).
pub fn choice_text(key: &str, idx: usize, vals: Option<&[f32]>, s: &Standard) -> Option<String> {
    if key == "type" {
        return COAX_SHORT.get(idx).map(|s| s.to_string());
    }
    if (key, idx) == ("mains", 0) {
        let hz = lv(vals, coax_live::MAINS).filter(|&v| v > 0.0).unwrap_or(if s.lines == 525 { 60.0 } else { 50.0 });
        return Some(format!("auto: {hz:.0} Hz"));
    }
    Some(
        match (key, idx) {
            ("source", 0) => "studio",
            ("source", 1) => "home",
            ("source", 2) => "10 Ω",
            ("term", 0) => "75 Ω",
            ("term", 1) => "open",
            ("term", 2) => "2 × 75",
            ("mains", 1) => "60 Hz",
            ("mains", 2) => "50 Hz",
            _ => return None,
        }
        .into(),
    )
}

/// The settings with nothing to act on: the mains without a ground loop — unless a cable
/// modulates the current.
fn inactive(prm: &ParamSet, modulated: &[&str]) -> Vec<&'static str> {
    let mut v = Vec::new();
    if !modulated.contains(&"hum_ma") && prm.get("hum_ma") <= HUM_OFF_MA {
        v.push("mains");
    }
    v
}

/// Dims the settings with nothing to act on (after the knobs are drawn).
pub fn dim(p: &egui::Painter, prm: &ParamSet, modulated: &[&str], cells: &[(usize, Rect, Pos2, bool)]) {
    let off = inactive(prm, modulated);
    for &(pi, cell, _, _) in cells {
        if prm.0.get(pi).is_some_and(|q| off.contains(&q.key)) {
            p.rect_filled(cell.shrink(1.0), 3.0, Color32::from_rgba_unmultiplied(18, 19, 21, 175));
        }
    }
}

/// Draws the face behind the settings: its ground alone.
pub fn draw(p: &egui::Painter, vr: Rect) {
    // ((v0.8.144) the module's own body colour: the patch bay's theme)
    p.rect_filled(vr, 4.0, super::theme::BODY);
}

/// A live value (`coax_live`), when the module runs and has it.
fn lv(vals: Option<&[f32]>, k: usize) -> Option<f32> {
    vals.and_then(|x| x.get(k)).copied().filter(|v| v.is_finite())
}

/// Decibels with their sign, no "−0.0".
fn db(v: f32) -> String {
    let v = if v.abs() < 0.05 { 0.0 } else { v };
    format!("{v:+.1} dB")
}

/// Metres as the Length knob shows them (a decimal under ten).
fn metres(v: f32) -> String {
    if v < 9.95 {
        format!("{v:.1} m")
    } else {
        format!("{v:.0} m")
    }
}

/// The inspector's Module tab: (heading?, text, warning?) lines — the cable, the response at
/// the load, the equaliser, the ends, the echoes, the hum.
pub fn figures_text(prm: &ParamSet, s: &Standard, vals: Option<&[f32]>) -> Vec<(bool, String, bool)> {
    let mut o = Vec::new();
    let ti = prm.idx("type").min(CABLES.len() - 1);
    let ct = &CABLES[ti];
    let len = prm.get("length");
    o.push((true, "Cable".to_string(), false));
    o.push((false, format!("{}: signals at {:.0} % of the speed of light", COAX_TYPES[ti], 100.0 * ct.vf), false));
    o.push((false, format!("{}: the picture arrives {:.3} µs later ({:.1} ns a metre)", metres(len), len as f64 / (ct.vf * C_LIGHT) * 1e6, 1e9 / (ct.vf * C_LIGHT)), false));
    if let Some(l) = lv(vals, coax_live::LOSS5) {
        o.push((false, format!("its loss at 5 MHz: {l:.1} dB (between 75 Ω ends)"), false));
    }
    o.push((true, "At the load (0 dB: 1 V as sent)".to_string(), false));
    let Some(dc) = lv(vals, coax_live::DC) else {
        o.push((false, "not running".into(), false));
        return o;
    };
    if let (Some(a), Some(b), Some(c)) = (lv(vals, coax_live::F1), lv(vals, coax_live::FSC), lv(vals, coax_live::F5)) {
        o.push((false, format!("level (DC) {}; 1 MHz {}; {:.2} MHz (colour) {}; 5 MHz {}", db(dc), db(a), s.fsc / 1e6, db(b), db(c)), dc.abs() > 2.0 || b < -6.0 || c < -6.0));
    }
    // the equaliser: judged at 5 MHz, where it makes up most
    let eq = prm.get("eq_m");
    if eq > EQ_OFF_M {
        if let (Some(b5), Some(l5)) = (lv(vals, coax_live::EQ5), lv(vals, coax_live::LOSS5)) {
            let r = b5 - l5;
            let lim = lv(vals, coax_live::EQ_LIMIT).is_some_and(|f| f > 0.0 && f <= 5.0);
            let short = if lim { ": at its 40 dB limit" } else { ": its roll-off" };
            let how = if r.abs() < 0.5 {
                "matched".to_string()
            } else if (eq - len).abs() <= 0.02 * len {
                // (set for the run: what it lacks is its limit's, or its roll-off's)
                format!("set for the run, {r:+.1} dB at 5 MHz{}", if r < 0.0 { short } else { "" })
            } else if eq > len {
                format!("over-equalised by {} ({r:+.1} dB at 5 MHz): the edges peak and ring", metres(eq - len))
            } else {
                format!("under-equalised by {} ({r:+.1} dB at 5 MHz){}", metres(len - eq), if lim { ", at its 40 dB limit" } else { "" })
            };
            o.push((false, format!("the equaliser set for {}: +{b5:.1} dB at 5 MHz ({how})", metres(eq)), r > 3.0 || r < -6.0));
        }
        if let Some(pk) = lv(vals, coax_live::PEAK).filter(|&v| v > 1.5) {
            o.push((false, format!("its amplifier clips: {pk:.1} V would pass its ±2 V rails"), true));
        }
    }
    // the ends: the level they set (the source's EMF into the load, the cable aside)
    let (zs, zl, e) = coax_ends(prm, 1);
    let k = 100.0 * e * zl / (zs + zl);
    let src = prm.idx("source");
    match prm.idx("term") {
        1 => o.push((false, format!("the far end open: the picture and its sync at {k:.0} % of their size{}", if src == 2 { ", and nothing absorbs the echoes: the run rings" } else { "" }), true)),
        2 => o.push((false, format!("terminated twice: the picture and its sync at {k:.0} %"), true)),
        _ => {}
    }
    let rho = lv(vals, coax_live::RHO).unwrap_or(0.0);
    if src != 0 {
        let what = if src == 1 { "the consumer output (its return loss 20 dB)" } else { "the 10 Ω source (not back-matched)" };
        o.push((false, if rho != 0.0 { format!("{what}: what the far end reflects comes back again") } else { format!("{what}: harmless while the far end is terminated") }, false));
    }
    if let (true, Some(t)) = (rho != 0.0, lv(vals, coax_live::ECHO_US)) {
        let e1 = lv(vals, coax_live::ECHO1).unwrap_or(rho);
        let inv = if rho < 0.0 { " (inverted)" } else { "" };
        o.push((false, format!("an echo every {t:.3} µs: {:+.1} % before the cable's loss ({:+.1} % at 1 MHz){inv}", 100.0 * rho, 100.0 * e1), rho.abs() > 0.1));
        if rho.abs() > 0.1 {
            o.push((false, format!("the response is a comb: peaks every {:.2} MHz", 1.0 / t), true));
        }
    }
    if let Some(h) = lv(vals, coax_live::HUM_MV).filter(|&h| h > 0.0) {
        let hz = lv(vals, coax_live::MAINS).unwrap_or(0.0);
        o.push((false, format!("ground loop: {h:.1} mV ({:.1} IRE) peak to peak of {hz:.0} Hz buzz at the load ({:.0} mA through the shield)", h / (1000.0 / 140.0), prm.get("hum_ma")), h > 10.0));
    }
    o
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Every setting has its place on the face, once, with a caption; every choice its words;
    /// the face is small.
    #[test]
    fn places_cover_every_setting() {
        let std = Standard::new(ntsc_core::standard::System::NtscM);
        let st = ntsc_core::stages::make("coax", &std).unwrap();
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
        for q in &p.0 {
            if let ntsc_core::stage::ParamKind::Choice(opts) = &q.kind {
                for i in 0..opts.len() {
                    assert!(choice_text(q.key, i, None, &std).is_some(), "{} option {i}", q.key);
                }
            }
        }
        assert!(FACE_W < 260.0 && FACE_H < 160.0, "{FACE_W} × {FACE_H}");
    }

    /// The Module tab's ends say the level the ends set (a 10 Ω source into an open cable: its
    /// own 1 V, not twice), and that it rings.
    #[test]
    fn module_tab_follows_the_ends() {
        let std = Standard::new(ntsc_core::standard::System::NtscM);
        let mut st = ntsc_core::stages::make("coax", &std).unwrap();
        st.params_mut().set("source", 2.0);
        st.params_mut().set("term", 1.0);
        let mut b = ntsc_core::stage::Block { video: vec![0.0; std.samples_per_frame()], ..ntsc_core::stage::Block::new() };
        st.process(&ntsc_core::stage::Ctx { std: &std, frame: 0, abs_start: 0 }, &mut b);
        let vals = st.readout();
        let lines = figures_text(st.params(), &std, vals.as_deref());
        let t = lines.iter().map(|l| l.1.clone()).collect::<Vec<_>>().join("\n");
        assert!(t.contains("at 100 % of their size, and nothing absorbs the echoes"), "{t}");
        assert!(!t.contains("not running"));
        let none = figures_text(st.params(), &std, None);
        assert!(none.iter().any(|l| l.1 == "not running"));
    }
}
