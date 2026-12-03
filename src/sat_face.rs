//! (v0.8.130) The satellite FM link's face: every setting on the module, along the link.
//!
//! UPLINK (the sound subcarriers, the video's emphasis and deviation, the energy dispersal) →
//! SATELLITE (the transponder: its IMUX, the TWTA, the interfering carrier) → DOWNLINK (the
//! C/N, the path's fades, the interference at the receiving site) → DISH & LNB (the band, the
//! dish's sway, the LNB's phase noise, offset and drift) → RECEIVER (IF filter, video polarity,
//! the simulation's oversampling, clamp, mute).
//!
//! Controls only (owner, v0.8.130: "be cautious of UI space … don't add stuff that really don't
//! need to be there like debug values or visuals"), near-square (owner: "stop making these … so
//! wide, prioritize making them square/rectangle shaped"): the link snakes — UPLINK → SATELLITE
//! on top, DOWNLINK → DISH & LNB under them right to left, RECEIVER across the bottom. The
//! figures — the C/N in the receiver's IF, the threshold margin, the receiver's own C/N estimate
//! — are in the inspector's Module tab (`figures_text`). The knobs and lines are the patch
//! editor's own (`layout` places them).

use super::catv_face::{arrow, panel};
use eframe::egui::{self, Color32, Pos2, Rect, Shape, Stroke, Vec2};
use ntsc_core::stage::ParamSet;
use ntsc_core::stages::satellite::{self as sat, live};
use ntsc_core::standard::Standard;

const M: f32 = 14.0;
const GAP: f32 = 18.0;
const TITLE: f32 = 16.0;
const CELL_W: f32 = 57.0;
const CELL_H: f32 = 64.0;
const LINE_H: f32 = 22.0;
const LINE_IN: f32 = 4.0;
/// The face's inner width: eight knob columns and a gap.
const IW: f32 = 8.0 * CELL_W + GAP;
/// Knob rows below a block's title: under two lines (top row), under one (middle row).
const ROW_A: f32 = 2.0 * LINE_H + 6.0;
const ROW_1A: f32 = LINE_H + 6.0;
const ROW_1B: f32 = ROW_1A + CELL_H;
/// The rows' heights: two lines and a row of knobs; a line and two rows of knobs; three lines.
const H1: f32 = TITLE + ROW_A + CELL_H + 6.0;
const H2: f32 = TITLE + ROW_1B + CELL_H + 6.0;
const H3: f32 = TITLE + 2.0 + 3.0 * LINE_H + 4.0;
pub const FACE_W: f32 = 2.0 * M + IW;
pub const FACE_H: f32 = 6.0 + H1 + GAP + H2 + GAP + H3 + 6.0;

const C_UP: Color32 = Color32::from_rgb(140, 190, 255);
const C_SAT: Color32 = Color32::from_rgb(255, 205, 110);
const C_DN: Color32 = Color32::from_rgb(170, 160, 255);
const C_LNB: Color32 = Color32::from_rgb(120, 215, 160);
const C_RX: Color32 = Color32::from_rgb(255, 135, 135);
const C_FLOW: Color32 = Color32::from_rgb(200, 205, 215);

/// The five blocks: 0 uplink (5 columns), 1 satellite (3), on top; 2 downlink (4, right) and 3
/// dish & LNB (4, left) under them; 4 receiver (the whole width) at the bottom.
fn blocks(f: Rect) -> [Rect; 5] {
    let (x0, y0) = (f.min.x + M, f.min.y + 6.0);
    let r = |x: f32, y: f32, w: f32, h: f32| Rect::from_min_size(Pos2::new(x0 + x, y0 + y), Vec2::new(w, h));
    let (y2, y3) = (H1 + GAP, H1 + GAP + H2 + GAP);
    [
        r(0.0, 0.0, 5.0 * CELL_W, H1),
        r(5.0 * CELL_W + GAP, 0.0, 3.0 * CELL_W, H1),
        r(4.0 * CELL_W + GAP, y2, 4.0 * CELL_W, H2),
        r(0.0, y2, 4.0 * CELL_W, H2),
        r(0.0, y3, IW, H3),
    ]
}

#[derive(Clone, Copy)]
enum At {
    /// (block, top below the title, column; the receiver's from its right edge)
    Knob(u8, f32, u8),
    /// (block, line, span)
    Line(u8, f32, Span),
}

#[derive(Clone, Copy, PartialEq)]
enum Span {
    Whole,
    Left,
    Right,
    /// the receiver's lines: left of its two knobs
    BesideKnobs,
}

/// (block: 0 uplink, 1 satellite, 2 downlink, 3 dish & LNB, 4 receiver)
const PLACES: &[(&str, At)] = &[
    ("audio_mode", At::Line(0, 0.0, Span::Whole)),
    ("preemph", At::Line(0, 1.0, Span::Left)),
    ("audio_emph", At::Line(0, 1.0, Span::Right)),
    ("dev_mhz", At::Knob(0, ROW_A, 0)),
    ("disp_mhz", At::Knob(0, ROW_A, 1)),
    ("sub_mhz", At::Knob(0, ROW_A, 2)),
    ("sub_dev_khz", At::Knob(0, ROW_A, 3)),
    ("aud_drive_db", At::Knob(0, ROW_A, 4)),
    ("tp_bw", At::Line(1, 0.0, Span::Whole)),
    ("twta_ampm", At::Knob(1, ROW_A, 0)),
    ("intf_db", At::Knob(1, ROW_A, 1)),
    ("intf_mhz", At::Knob(1, ROW_A, 2)),
    ("cnr27_db", At::Knob(2, ROW_1A, 0)),
    ("rain_db", At::Knob(2, ROW_1A, 1)),
    ("rain_s", At::Knob(2, ROW_1A, 2)),
    ("scint_db", At::Knob(2, ROW_1A, 3)),
    ("ti_db", At::Knob(2, ROW_1B, 0)),
    ("ti_mhz", At::Knob(2, ROW_1B, 1)),
    ("imp_rate", At::Knob(2, ROW_1B, 2)),
    ("imp_db", At::Knob(2, ROW_1B, 3)),
    ("lnb_band", At::Line(3, 0.0, Span::Whole)),
    ("wind_db", At::Knob(3, ROW_1A, 0)),
    ("wind_hz", At::Knob(3, ROW_1A, 1)),
    ("lnb_pn_dbc", At::Knob(3, ROW_1B, 0)),
    ("lnb_off_mhz", At::Knob(3, ROW_1B, 1)),
    ("lnb_drift_mhz", At::Knob(3, ROW_1B, 2)),
    ("rx_bw", At::Line(4, 0.0, Span::BesideKnobs)),
    ("vid_pol", At::Line(4, 1.0, Span::BesideKnobs)),
    ("os", At::Line(4, 2.0, Span::BesideKnobs)),
    ("clamp_lines", At::Knob(4, 2.0, 1)),
    ("mute_db", At::Knob(4, 2.0, 0)),
];

/// The settings' cells on a face at `face`: (param index, cell, jack, knob?), every setting
/// placed (`places_cover_every_setting`).
pub fn layout(face: Rect, p: &ParamSet) -> Vec<(usize, Rect, Pos2, bool)> {
    let b = blocks(face);
    let mut out = Vec::with_capacity(PLACES.len());
    for &(key, at) in PLACES {
        let Some(i) = p.0.iter().position(|q| q.key == key) else { continue };
        match at {
            At::Knob(k, top, c) => {
                let r = b[k as usize];
                // (the receiver's knobs counted from its right edge, beside its lines)
                let x = if k == 4 { r.max.x - (c as f32 + 1.0) * CELL_W } else { r.min.x + c as f32 * CELL_W };
                let cell = Rect::from_min_size(Pos2::new(x, r.min.y + TITLE + top), Vec2::new(CELL_W, CELL_H));
                out.push((i, cell, cell.min + Vec2::new(7.0, 7.0), true));
            }
            At::Line(k, n, span) => {
                let r = b[k as usize];
                let w = r.width() - 2.0 * LINE_IN;
                let (x, w) = match span {
                    Span::Whole => (r.min.x + LINE_IN, w),
                    Span::Left => (r.min.x + LINE_IN, 0.5 * w - 2.0),
                    Span::Right => (r.min.x + LINE_IN + 0.5 * w + 2.0, 0.5 * w - 2.0),
                    Span::BesideKnobs => (r.min.x + LINE_IN, r.width() - 2.0 * CELL_W - 2.0 * LINE_IN - 6.0),
                };
                let cell = Rect::from_min_size(Pos2::new(x, r.min.y + TITLE + 2.0 + n * LINE_H), Vec2::new(w, LINE_H));
                out.push((i, cell, Pos2::new(cell.min.x + 7.0, cell.center().y), false));
            }
        }
    }
    out
}

/// Captions on the face (the settings list keeps the long names).
pub fn short_label(key: &str) -> Option<&'static str> {
    Some(match key {
        "audio_mode" => "Sound",
        "preemph" => "CCIR 405",
        "audio_emph" => "Emph.",
        "dev_mhz" => "Deviation",
        "disp_mhz" => "Dispersal",
        "sub_mhz" => "Injection",
        "sub_dev_khz" => "Sound dev.",
        "aud_drive_db" => "Audio drive",
        "tp_bw" => "Transponder",
        "twta_ampm" => "TWTA",
        "intf_db" => "Interferer",
        "intf_mhz" => "Offset",
        "cnr27_db" => "C/N 27 MHz",
        "rain_db" => "Rain fade",
        "rain_s" => "Rain time",
        "scint_db" => "Scintill.",
        "ti_db" => "Terr. intf.",
        "ti_mhz" => "Offset",
        "imp_rate" => "Impulses",
        "imp_db" => "Imp. level",
        "lnb_band" => "LNB",
        "wind_db" => "Wind sway",
        "wind_hz" => "Sway rate",
        "lnb_pn_dbc" => "PN @10 kHz",
        "lnb_off_mhz" => "LNB offset",
        "lnb_drift_mhz" => "LNB drift",
        "rx_bw" => "IF filter",
        "vid_pol" => "Polarity set for",
        "clamp_lines" => "Clamp",
        "mute_db" => "Mute below",
        "os" => "Oversampling",
        _ => return None,
    })
}

/// A knob's value in words where the number alone would mislead (the "off" ends).
pub fn value_text(key: &str, v: f32) -> Option<String> {
    match key {
        "intf_db" | "ti_db" | "lnb_pn_dbc" if v <= -99.5 => Some("off".into()),
        "twta_ampm" | "disp_mhz" if v <= 0.0 => Some("off".into()),
        "rain_db" | "scint_db" | "wind_db" | "imp_rate" | "lnb_drift_mhz" if v <= 0.0 => Some("none".into()),
        "clamp_lines" => Some(format!("{} H", if v < 10.0 { format!("{v:.1}") } else { format!("{v:.0}") })),
        "lnb_pn_dbc" => Some(format!("{v:.0} dBc/Hz")),
        "intf_mhz" => Some(format!("{v:.2} MHz")),
        _ => None,
    }
}

/// A choice field's text, shorter than the list's where the face's line is narrow (every
/// option named: one added later falls back to the list's own words).
pub fn choice_text(key: &str, idx: usize) -> Option<String> {
    Some(
        match (key, idx) {
            ("audio_mode", 0) => "mono 6.80 MHz",
            ("audio_mode", 1) => "stereo 7.02 / 7.20 MHz",
            ("audio_mode", 2) => "mono 6.20 MHz",
            ("audio_mode", 3) => "mono 6.50 MHz",
            ("audio_mode", 4) => "mono 6.60 MHz",
            ("audio_mode", 5) => "mono 6.65 MHz",
            ("audio_emph", 0) => "75 µs",
            ("audio_emph", 1) => "J.17",
            ("audio_emph", 2) => "50 µs",
            ("tp_bw", 4) => "26 MHz",
            ("lnb_band", 0) => "Ku band",
            ("lnb_band", 1) => "C band (inverts)",
            ("vid_pol", 0) => "Ku band",
            ("vid_pol", 1) => "C band",
            _ => return None,
        }
        .into(),
    )
}

/// The settings with nothing to act on (drawn dimmed by `dim`; they still work): a partner
/// knob at its "off" end — unless a cable modulates that partner (`modulated`: its key).
fn inactive(prm: &ParamSet, modulated: &[&str]) -> Vec<&'static str> {
    let off = |k: &str, at_off: bool| at_off && !modulated.contains(&k);
    let mut v = Vec::new();
    if off("rain_db", prm.get("rain_db") <= 0.0) {
        v.push("rain_s");
    }
    if off("wind_db", prm.get("wind_db") <= 0.0) {
        v.push("wind_hz");
    }
    if off("ti_db", prm.get("ti_db") <= -99.5) {
        v.push("ti_mhz");
    }
    if off("intf_db", prm.get("intf_db") <= -99.5) {
        v.push("intf_mhz");
    }
    if off("imp_rate", prm.get("imp_rate") <= 0.0) {
        v.push("imp_db");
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

/// Draws the face behind the settings: the five blocks and the link's flow through them —
/// Video in → UPLINK → SATELLITE ↓ DOWNLINK → (leftward) DISH & LNB ↓ RECEIVER → Video out.
pub fn draw(p: &egui::Painter, vr: Rect) {
    let b = blocks(vr);
    // ((v0.8.144) the module's own body colour: the patch bay's theme)
    p.rect_filled(vr, 4.0, super::theme::BODY);
    let flow = Stroke::new(2.0, C_FLOW);
    // in: down the left margin into UPLINK beside its first line
    let x_in = vr.min.x + 0.5 * M;
    let yin = b[0].min.y + TITLE + 0.5 * LINE_H + 2.0;
    p.line_segment([Pos2::new(x_in, vr.min.y - 4.0), Pos2::new(x_in, yin)], flow);
    arrow(p, Pos2::new(x_in, yin), Pos2::new(b[0].min.x, yin), C_FLOW, 2.0);
    // UPLINK → SATELLITE
    let y1 = b[0].min.y + TITLE + 0.5 * LINE_H + 2.0;
    arrow(p, Pos2::new(b[0].max.x, y1), Pos2::new(b[1].min.x, y1), C_FLOW, 2.0);
    // SATELLITE ↓ DOWNLINK
    let xs = b[1].center().x;
    arrow(p, Pos2::new(xs, b[1].max.y), Pos2::new(xs, b[2].min.y), C_FLOW, 2.0);
    // DOWNLINK → DISH & LNB (leftward)
    let y2 = b[2].min.y + TITLE + 0.5 * LINE_H + 2.0;
    arrow(p, Pos2::new(b[2].min.x, y2), Pos2::new(b[3].max.x, y2), C_FLOW, 2.0);
    // DISH & LNB ↓ RECEIVER
    let xd = b[3].center().x;
    arrow(p, Pos2::new(xd, b[3].max.y), Pos2::new(xd, b[4].min.y), C_FLOW, 2.0);
    // out: from RECEIVER up the right margin to the Video out jack
    let x_out = vr.max.x - 0.5 * M;
    let yo = b[4].center().y;
    p.line_segment([Pos2::new(b[4].max.x, yo), Pos2::new(x_out, yo)], flow);
    p.line_segment([Pos2::new(x_out, yo), Pos2::new(x_out, vr.min.y - 4.0)], flow);
    p.add(Shape::convex_polygon(
        vec![Pos2::new(x_out, vr.min.y - 6.0), Pos2::new(x_out - 4.0, vr.min.y + 1.0), Pos2::new(x_out + 4.0, vr.min.y + 1.0)],
        C_FLOW,
        Stroke::NONE,
    ));
    panel(p, b[0], C_UP, "UPLINK");
    panel(p, b[1], C_SAT, "SATELLITE");
    panel(p, b[2], C_DN, "DOWNLINK  ·  path, interference");
    panel(p, b[3], C_LNB, "DISH & LNB");
    panel(p, b[4], C_RX, "RECEIVER");
}

/// A live value (`satellite::live`), when the module runs and has it.
fn lv(vals: Option<&[f32]>, k: usize) -> Option<f32> {
    vals.and_then(|x| x.get(k)).copied().filter(|v| v.is_finite())
}

/// "x dB above / below the FM threshold" and its verdict.
fn margin_text(c: f64) -> (String, bool) {
    let m = c - sat::THRESHOLD_DB;
    let side = if m >= 0.0 { format!("{m:.1} dB above") } else { format!("{:.1} dB below", -m) };
    let what = if m >= 3.0 {
        "clean"
    } else if m >= 0.0 {
        "a few sparklies"
    } else if m >= -4.0 {
        "sparklies, streaks"
    } else {
        "streaks, the picture breaking up"
    };
    (format!("{side} the FM threshold ({:.0} dB in the IF): {what}", sat::THRESHOLD_DB), m < 0.0)
}

/// The figures behind the face, for the inspector's Module tab: (heading?, text, warning?)
/// lines along the face's blocks — the carrier's bandwidth against the filters, the C/N in the
/// receiver's IF and its margin over the FM threshold (clear sky, the deepest fade), the
/// receiver's own estimate, the sound, the LNB and the receiver's polarity, the RF rate.
pub fn figures_text(prm: &ParamSet, s: &Standard, vals: Option<&[f32]>) -> Vec<(bool, String, bool)> {
    let fg = sat::figures(prm, s);
    let mut o: Vec<(bool, String, bool)> = Vec::new();
    let head = |o: &mut Vec<(bool, String, bool)>, t: &str| o.push((true, t.to_string(), false));
    // (whole MHz without the ".0")
    let mhz = |f: f64| {
        let t = format!("{:.1}", f / 1e6);
        format!("{} MHz", t.strip_suffix(".0").unwrap_or(&t))
    };
    head(&mut o, "Uplink & satellite");
    o.push((
        false,
        format!(
            "Carson bandwidth ≈ {} ({:.1} deviation + {:.1} dispersal + 2 × {:.1} video)",
            mhz(fg.carson),
            prm.get("dev_mhz"),
            prm.get("disp_mhz"),
            fg.video_bw / 1e6
        ),
        false,
    ));
    let narrow = fg.rx_bw.min(fg.tp_bw);
    let which = if fg.rx_bw <= fg.tp_bw { "IF filter" } else { "transponder" };
    if fg.carson > 1.1 * narrow {
        o.push((false, format!("wider than the {} {which}: truncation (streaks on saturated colours, tearing on edges)", mhz(narrow)), true));
    } else if fg.carson > narrow {
        o.push((false, format!("at the {} {which}'s edge: slight truncation on saturated colours", mhz(narrow)), false));
    } else {
        o.push((false, format!("inside the {} {which}", mhz(narrow)), false));
    }
    head(&mut o, "Downlink");
    o.push((false, format!("C/N {:.1} dB in 27 MHz: {:.1} dB in the {} IF (clear sky)", prm.get("cnr27_db"), fg.cnr_if, mhz(fg.rx_bw)), false));
    let (t, w) = margin_text(fg.cnr_if);
    o.push((false, t, w));
    if let Some(c) = fg.cnr_fade {
        let (t, w) = margin_text(c);
        o.push((false, format!("at the deepest fade ({c:.1} dB in the IF, rain's sky noise counted): {t}"), w));
    }
    if let Some(e) = lv(vals, live::CNR) {
        let muted = lv(vals, live::MUTED) == Some(1.0);
        o.push((false, format!("the receiver's estimate now: {e:.1} dB in its IF{}", if muted { " — sound muted" } else { "" }), muted));
    }
    head(&mut o, "Sound");
    let subs = fg.subs.iter().map(|f| format!("{:.2}", f / 1e6)).collect::<Vec<_>>().join(" / ");
    let dev = prm.get("sub_dev_khz") as f64;
    let mut l = format!("subcarrier{} {subs} MHz, ±{dev:.0} kHz, {} emphasis; the receiver's channel ±70 kHz", if fg.subs.len() > 1 { "s" } else { "" }, fg.emph);
    if prm.get("aud_drive_db") != 0.0 {
        l += &format!(" (driven {:+.1} dB: ±{:.0} kHz)", prm.get("aud_drive_db"), fg.sub_dev_tx / 1e3);
    }
    o.push((false, l, false));
    if fg.sub_dev_tx + 15e3 > 70e3 {
        o.push((false, "the subcarrier swings past the receiver's channel: distortion, crosstalk into its neighbour".to_string(), true));
    }
    head(&mut o, "Dish & LNB, receiver");
    let band = |c: bool| if c { "C band" } else { "Ku band" };
    if fg.cband != fg.rx_cband {
        o.push((false, format!("a {} LNB, the receiver's polarity set for {}: negative picture, no sync", band(fg.cband), band(fg.rx_cband)), true));
    } else {
        o.push((false, format!("a {} LNB{}, the receiver set for it: a positive picture", band(fg.cband), if fg.cband { " (its spectrum inverted)" } else { "" }), false));
    }
    head(&mut o, "Simulation");
    o.push((false, format!("RF rate {} (the discriminator at {}× it)", mhz(fg.rf_rate), sat::DISC_OS), false));
    o
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Every setting of the stage has its place on the face, exactly one each, inside its
    /// block, none overlapping, each with a caption.
    #[test]
    fn places_cover_every_setting() {
        let s = Standard::new(ntsc_core::standard::System::NtscM);
        let st = ntsc_core::stages::make("satellite", &s).unwrap();
        let ps = st.params();
        let face = Rect::from_min_size(Pos2::ZERO, Vec2::new(FACE_W, FACE_H));
        let cells = layout(face, ps);
        let mut ix: Vec<usize> = cells.iter().map(|c| c.0).collect();
        ix.sort_unstable();
        assert_eq!(ix, (0..ps.0.len()).collect::<Vec<_>>(), "settings missing or placed twice");
        let b = blocks(face);
        for (k, a) in cells.iter().enumerate() {
            assert!(face.contains_rect(a.1), "{} off the face", ps.0[a.0].key);
            let inner = if a.3 { a.1 } else { a.1.expand(LINE_IN - 1.0) };
            assert!(b.iter().any(|r| r.contains_rect(inner)), "{} out of its block", ps.0[a.0].key);
            assert!(short_label(ps.0[a.0].key).is_some(), "{}: no caption", ps.0[a.0].key);
            for c in &cells[k + 1..] {
                assert!(!a.1.shrink(1.0).intersects(c.1.shrink(1.0)), "{} and {} overlap", ps.0[a.0].key, ps.0[c.0].key);
            }
        }
        // (owner: near-square, not wide)
        assert!(FACE_W / FACE_H < 1.25 && FACE_H / FACE_W < 1.25, "the face {FACE_W} × {FACE_H}");
        // the blocks apart
        for (i, x) in b.iter().enumerate() {
            for y in &b[i + 1..] {
                assert!(!x.intersects(*y), "blocks overlap");
            }
        }
    }
}
