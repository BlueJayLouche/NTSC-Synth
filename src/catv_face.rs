//! (v0.8.114) The Cable TV plant's face: every setting on the module, along its signal chain.
//!
//! Headend (modulator, scrambler, the sound: BTSC or mono) → trunk / feeder amplifiers (the cascade) → cable and ingress
//! (tilt, micro-reflections, off-air carriers) → set-top converter and the TV's receiver (tuner,
//! descrambler; detector, sound IF, AGC) → out; the amplifiers' distortion (the channel lineup's beats, cross
//! modulation) feeds into the cascade from below. Beside them: the plant's figures against the
//! FCC limits (47 CFR 76.605: the aural carrier 10 to 17 dB under the visual; C/N ≥ 43 dB;
//! coherent disturbances ≥ 51 dB under the carrier, 47 dB on coherent (IRC / HRC) systems for
//! those on the visual carriers; hum ≤ 3 % p-p), the operating window (C/N and the
//! beats over the amplifiers' output level: drag to set the level) and the channel at the
//! subscriber's tap as a spectrum analyser shows it (30 kHz RBW; the picture's sidebands drawn
//! for a typical still picture, the rest from the figures), the set-top's IF curve over it
//! (drag to fine-tune).
//!
//! The knobs and lines are the patch editor's own (`layout` places them; the editor draws
//! them, with their modulation jacks); this file draws the blocks, the chain, the glyphs and
//! the graphs behind them. Everything shown is worked out from the settings
//! (`ntsc_core::stages::catv::figures`, `response`, `envelope`): the same figures the stage
//! uses.

use eframe::egui::{self, Align2, Color32, FontId, Pos2, Rect, Sense, Shape, Stroke, Vec2};
use ntsc_core::patch::Node;
use ntsc_core::stage::ParamSet;
use ntsc_core::stages::catv;
use ntsc_core::standard::Standard;

/// The face (below the module's ports), patch units.
pub const FACE_W: f32 = 760.0;
/// The side margins (the in and out flow lines run down their middles) and the gaps between
/// the blocks (v0.8.115: 8 and 30; the flow lines had 3 px).
const M: f32 = 14.0;
/// A block's width: four knob cells.
const CW: f32 = 228.0;
const GAP: f32 = 24.0;
const TITLE: f32 = 16.0;
const CELL_W: f32 = 57.0;
const CELL_H: f32 = 64.0;
const LINE_H: f32 = 22.0;
/// A choice / toggle line's inset from its block's sides (v0.8.115: the fields ran to the
/// borders).
const LINE_IN: f32 = 4.0;
const H1: f32 = 200.0;
const GAP_Y: f32 = 26.0;
const H2: f32 = 240.0;
const H3: f32 = 172.0;
pub const FACE_H: f32 = 6.0 + H1 + GAP_Y + H2 + 10.0 + H3 + 6.0;

const C_HEAD: Color32 = Color32::from_rgb(255, 170, 70);
const C_AMPS: Color32 = Color32::from_rgb(120, 220, 120);
const C_CABLE: Color32 = Color32::from_rgb(90, 200, 230);
const C_DIST: Color32 = Color32::from_rgb(240, 100, 120);
const C_TOP: Color32 = Color32::from_rgb(150, 165, 255);
const C_METER: Color32 = Color32::from_rgb(215, 215, 215);
const C_FLOW: Color32 = Color32::from_rgb(200, 205, 215);
const OK: Color32 = Color32::from_rgb(110, 225, 120);
const NEAR: Color32 = Color32::from_rgb(240, 200, 80);
const BAD: Color32 = Color32::from_rgb(255, 95, 90);

/// The blocks of the face.
struct Blocks {
    headend: Rect,
    amps: Rect,
    cable: Rect,
    meters: Rect,
    dist: Rect,
    top: Rect,
    window: Rect,
    spectrum: Rect,
}

fn blocks(f: Rect) -> Blocks {
    let (x0, y0) = (f.min.x + M, f.min.y + 6.0);
    let col = |c: f32| x0 + c * (CW + GAP);
    let y2 = y0 + H1 + GAP_Y;
    let y3 = y2 + H2 + 10.0;
    let r = |x: f32, y: f32, w: f32, h: f32| Rect::from_min_size(Pos2::new(x, y), Vec2::new(w, h));
    Blocks {
        headend: r(col(0.0), y0, CW, H1),
        amps: r(col(1.0), y0, CW, H1),
        cable: r(col(2.0), y0, CW, H1),
        meters: r(col(0.0), y2, CW, H2),
        dist: r(col(1.0), y2, CW, H2),
        top: r(col(2.0), y2, CW, H2),
        window: r(col(0.0), y3, CW, H3),
        spectrum: r(col(1.0), y3, 2.0 * CW + GAP, H3),
    }
}

/// Where each setting sits: a knob (block, row, column) or a line (block, line).
#[derive(Clone, Copy)]
enum At {
    Knob(u8, f32, u8),
    Line(u8, f32),
}

/// (block: 0 headend, 1 amplifiers, 2 cable, 4 distortion, 5 set-top; knob rows by their top
/// below the title)
const PLACES: &[(&str, At)] = &[
    ("scramble", At::Line(0, 0.0)),
    ("invert", At::Line(0, 1.0)),
    ("sound", At::Line(0, 2.0)),
    ("depth_pct", At::Knob(0, 120.0, 0)),
    ("snd_db", At::Knob(0, 120.0, 1)),
    ("cnr_he_db", At::Knob(0, 120.0, 2)),
    ("amps", At::Knob(1, 34.0, 0)),
    ("out_dbmv", At::Knob(1, 34.0, 1)),
    ("amp_gain_db", At::Knob(1, 34.0, 2)),
    ("nf_db", At::Knob(1, 34.0, 3)),
    ("hum_pct", At::Knob(1, 98.0, 0)),
    ("tilt_db", At::Knob(2, 2.0, 0)),
    ("rf_mhz", At::Knob(2, 2.0, 1)),
    ("ingress_n", At::Knob(2, 2.0, 2)),
    ("ingress_dbc", At::Knob(2, 2.0, 3)),
    ("refl1_ns", At::Knob(2, 66.0, 0)),
    ("refl1_dbc", At::Knob(2, 66.0, 1)),
    ("refl2_ns", At::Knob(2, 66.0, 2)),
    ("refl2_dbc", At::Knob(2, 66.0, 3)),
    ("plan", At::Line(4, 0.0)),
    ("channels", At::Knob(4, 26.0, 0)),
    ("ctb_ref_dbc", At::Knob(4, 26.0, 1)),
    ("cso_ref_dbc", At::Knob(4, 26.0, 2)),
    ("xmod_ref_db", At::Knob(4, 26.0, 3)),
    ("xmod_drift", At::Knob(4, 90.0, 0)),
    ("beat_drift_hz", At::Knob(4, 90.0, 1)),
    ("detector", At::Line(5, 0.0)),
    ("sound_if", At::Line(5, 1.0)),
    ("agc", At::Line(5, 2.0)),
    ("descrambler", At::Line(5, 3.0)),
    ("tune_khz", At::Knob(5, 92.0, 0)),
    ("pn_deg", At::Knob(5, 92.0, 1)),
    ("pn_bw_khz", At::Knob(5, 92.0, 2)),
    ("desc_skew_ns", At::Knob(5, 92.0, 3)),
    ("agc_attack_ms", At::Knob(5, 156.0, 0)),
    ("agc_release_ms", At::Knob(5, 156.0, 1)),
];

fn block_of(b: &Blocks, k: u8) -> Rect {
    match k {
        0 => b.headend,
        1 => b.amps,
        2 => b.cable,
        4 => b.dist,
        _ => b.top,
    }
}

/// The settings' cells on a face at `face`: (param index, cell, jack, knob?), as the editor's
/// layout gives them. Every setting has its place (a setting the face does not know goes
/// nowhere, so the module's own list stays in step: `places_cover_every_setting`).
pub fn layout(face: Rect, p: &ParamSet) -> Vec<(usize, Rect, Pos2, bool)> {
    let b = blocks(face);
    let mut out = Vec::with_capacity(PLACES.len());
    for &(key, at) in PLACES {
        let Some(i) = p.0.iter().position(|q| q.key == key) else { continue };
        match at {
            At::Knob(k, top, c) => {
                let r = block_of(&b, k);
                let cell = Rect::from_min_size(Pos2::new(r.min.x + c as f32 * CELL_W, r.min.y + TITLE + top), Vec2::new(CELL_W, CELL_H));
                out.push((i, cell, cell.min + Vec2::new(7.0, 7.0), true));
            }
            At::Line(k, n) => {
                let r = block_of(&b, k);
                let cell = Rect::from_min_size(Pos2::new(r.min.x + LINE_IN, r.min.y + TITLE + 2.0 + n * LINE_H), Vec2::new(CW - 2.0 * LINE_IN, LINE_H));
                out.push((i, cell, Pos2::new(cell.min.x + 7.0, cell.center().y), false));
            }
        }
    }
    out
}

/// The knob's caption on the face (the settings list keeps the long names).
pub fn short_label(key: &str) -> Option<&'static str> {
    Some(match key {
        "scramble" => "Scrambling",
        "invert" => "Inversion",
        "sound" => "Sound",
        "depth_pct" => "Mod depth",
        "snd_db" => "Aural/tag",
        "cnr_he_db" => "Mod C/N",
        "amps" => "Amplifiers",
        "out_dbmv" => "Out level",
        "amp_gain_db" => "Span loss",
        "nf_db" => "Noise fig.",
        "hum_pct" => "Hum / amp",
        "tilt_db" => "Tilt",
        "rf_mhz" => "Channel RF",
        "ingress_n" => "Ingress",
        "ingress_dbc" => "Ingr. level",
        "refl1_ns" => "Echo 1 τ",
        "refl1_dbc" => "Echo 1",
        "refl2_ns" => "Echo 2 τ",
        "refl2_dbc" => "Echo 2",
        "plan" => "Plan",
        "channels" => "Channels",
        "ctb_ref_dbc" => "CTB ref",
        "cso_ref_dbc" => "CSO ref",
        "xmod_ref_db" => "XMOD ref",
        "xmod_drift" => "XMOD drift",
        "beat_drift_hz" => "Beat drift",
        "detector" => "Detector",
        "sound_if" => "Sound IF",
        "agc" => "AGC",
        "descrambler" => "Descrambler (authorised)",
        "tune_khz" => "Fine tune",
        "pn_deg" => "LO φ noise",
        "pn_bw_khz" => "φ noise BW",
        "desc_skew_ns" => "Desc. skew",
        "agc_attack_ms" => "AGC attack",
        "agc_release_ms" => "AGC release",
        _ => return None,
    })
}

/// A knob's value as the face writes it, where it differs from the plain number (an echo at
/// its floor is off; the ingress count's zero is none).
pub fn value_text(key: &str, v: f32) -> Option<String> {
    match key {
        "refl1_dbc" | "refl2_dbc" if v <= -79.9 => Some("off".into()),
        "ingress_n" if v < 0.5 => Some("none".into()),
        "hum_pct" if v <= 0.0 => Some("none".into()),
        "amps" | "ingress_n" | "channels" => Some(format!("{}", v.round() as i64)),
        // ((v0.8.144) "L/s": "0.30 lines/s" did not fit its knob's cell)
        "xmod_drift" => Some(super::fmt_val_p(v, "L/s", 0)),
        _ => None,
    }
}

pub(super) fn lin(a: Pos2, b: Pos2, col: Color32, w: f32) -> Shape {
    Shape::line_segment([a, b], Stroke::new(w, col))
}

/// An arrow from a to b with its head at b.
pub(super) fn arrow(p: &egui::Painter, a: Pos2, b: Pos2, col: Color32, w: f32) {
    p.line_segment([a, b], Stroke::new(w, col));
    let d = (b - a).normalized();
    let n = Vec2::new(-d.y, d.x);
    p.add(Shape::convex_polygon(vec![b, b - d * 7.0 + n * 4.0, b - d * 7.0 - n * 4.0], col, Stroke::NONE));
}

pub(super) fn panel(p: &egui::Painter, r: Rect, col: Color32, title: &str) {
    // ((v0.8.144) the patch bay's theme: a dark panel — on the old grey (44,46,52) the knobs'
    // tracks vanished — and no bullet before the title)
    p.rect_filled(r, 5.0, Color32::from_rgb(24, 25, 28));
    p.rect_stroke(r, 5.0, Stroke::new(1.0, col.gamma_multiply(0.55)), egui::StrokeKind::Inside);
    let t = Rect::from_min_size(r.min, Vec2::new(r.width(), TITLE));
    p.rect_filled(t, egui::CornerRadius { nw: 5, ne: 5, sw: 0, se: 0 }, col.gamma_multiply(0.18));
    // (lighter than the accent: thin strokes stay readable on its tint at small zoom)
    let light = |c: u8| c + ((255 - c) as f32 * 0.45) as u8;
    let text = Color32::from_rgb(light(col.r()), light(col.g()), light(col.b()));
    // ((v0.8.144) fitted to the panel: a long title in mono reached its edge)
    super::theme::say(p, t.left_center() + Vec2::new(8.0, 0.0), Align2::LEFT_CENTER, title, 11.0, r.width() - 14.0, text);
}

/// The aural carrier at the tap, dB under the visual: the headend's level and the in-channel
/// tilt at the sound offset (as the stage's sound path takes it).
fn aural_db(prm: &ParamSet, s: &Standard) -> f64 {
    prm.get("snd_db") as f64 + prm.get("tilt_db") as f64 * s.sound_offset / s.channel_width
}

/// Pass / near (within 3 dB) / fail colour for a margin (dB; positive = inside the limit).
fn verdict(margin: f64) -> Color32 {
    if margin >= 3.0 {
        OK
    } else if margin >= 0.0 {
        NEAR
    } else {
        BAD
    }
}

/// The pointer in the canvas's own coordinates (the editor's zoom and pan undone).
pub(super) fn pointer(ui: &egui::Ui) -> Option<Pos2> {
    ui.ctx().pointer_latest_pos().map(|p| match ui.ctx().layer_transform_from_global(ui.layer_id()) {
        Some(t) => t * p,
        None => p,
    })
}

/// Draws the face behind the settings (`vr`: the face, from `layout`'s rect) and runs the
/// graphs' drags (the operating window sets the output level, the spectrum the fine tuning).
pub fn draw(ui: &mut egui::Ui, p: &egui::Painter, id: u32, node: &mut Node, vr: Rect, s: &Standard) {
    let b = blocks(vr);
    let prm = &node.params;
    let fig = catv::figures(prm, s);
    let plan = prm.idx("plan");
    let coherent = plan > 0;
    // (76.605(b)(8): 51 dB under the visual carrier; on coherent (IRC / HRC) systems 47 dB for
    //  the disturbances that fall on the visual carriers: CTB, and CSO on HRC — on IRC it sits
    //  ±1.25 MHz off them; v0.8.115: 47 was applied to every beat and the ingress)
    let lims = Lims { ctb: if coherent { 47.0 } else { 51.0 }, cso: if coherent && catv::cso_offset(s, plan) == 0.0 { 47.0 } else { 51.0 } };
    p.rect_filled(vr, 4.0, super::theme::BODY);

    // ---- the chain: in → headend → amplifiers → cable → set-top → out; distortion into the cascade
    let mid = |r: Rect| r.center().y;
    let flow = Stroke::new(2.0, C_FLOW);
    // (from the Video in jack, down the left margin into the headend)
    let x_in = vr.min.x + 0.5 * M;
    p.line_segment([Pos2::new(x_in, vr.min.y - 4.0), Pos2::new(x_in, mid(b.headend))], flow);
    arrow(p, Pos2::new(x_in, mid(b.headend)), Pos2::new(b.headend.min.x, mid(b.headend)), C_FLOW, 2.0);
    arrow(p, Pos2::new(b.headend.max.x, mid(b.headend)), Pos2::new(b.amps.min.x, mid(b.amps)), C_FLOW, 2.0);
    arrow(p, Pos2::new(b.amps.max.x, mid(b.amps)), Pos2::new(b.cable.min.x, mid(b.cable)), C_FLOW, 2.0);
    arrow(p, Pos2::new(b.cable.center().x, b.cable.max.y), Pos2::new(b.top.center().x, b.top.min.y), C_FLOW, 2.0);
    // (out: up the right margin to the Video out jack)
    let x_out = vr.max.x - 0.5 * M;
    p.line_segment([Pos2::new(b.top.max.x, mid(b.top)), Pos2::new(x_out, mid(b.top))], flow);
    p.line_segment([Pos2::new(x_out, mid(b.top)), Pos2::new(x_out, vr.min.y - 4.0)], flow);
    p.add(Shape::convex_polygon(
        vec![Pos2::new(x_out, vr.min.y - 6.0), Pos2::new(x_out - 4.0, vr.min.y + 1.0), Pos2::new(x_out + 4.0, vr.min.y + 1.0)],
        C_FLOW,
        Stroke::NONE,
    ));
    // (the distortion summed into the cascade: ⊕ on the amplifiers' lower edge)
    let sum = Pos2::new(b.amps.center().x, b.amps.max.y + GAP_Y * 0.5);
    // ((v0.8.144) solid, thin and dim: dashed, it read as a cable)
    p.line_segment([Pos2::new(b.dist.center().x, b.dist.min.y), sum + Vec2::new(0.0, 6.0)], Stroke::new(1.0, C_DIST.gamma_multiply(0.5)));
    p.circle_stroke(sum, 6.0, Stroke::new(1.5, C_DIST));
    p.add(lin(sum - Vec2::new(4.0, 0.0), sum + Vec2::new(4.0, 0.0), C_DIST, 1.5));
    p.add(lin(sum - Vec2::new(0.0, 4.0), sum + Vec2::new(0.0, 4.0), C_DIST, 1.5));
    arrow(p, sum - Vec2::new(0.0, 6.0), Pos2::new(sum.x, b.amps.max.y), C_DIST, 1.5);
    p.text(sum + Vec2::new(10.0, 0.0), Align2::LEFT_CENTER, "beats · XMOD · hum", super::theme::face(9.5), C_DIST.gamma_multiply(0.9));
    // (the meters read the subscriber's channel: a dotted tap from the set-top's input)
    // ((v0.8.144) solid and thin: dashed, it read as a cable)
    p.add(Shape::line(
        vec![
            Pos2::new(b.cable.center().x - 30.0, b.cable.max.y),
            Pos2::new(b.cable.center().x - 30.0, b.cable.max.y + GAP_Y - 5.0),
            Pos2::new(b.meters.center().x, b.cable.max.y + GAP_Y - 5.0),
            Pos2::new(b.meters.center().x, b.meters.min.y),
        ],
        Stroke::new(1.0, C_METER.gamma_multiply(0.5)),
    ));

    // ---- blocks
    panel(p, b.headend, C_HEAD, "HEADEND  ·  modulator, scrambler");
    panel(p, b.amps, C_AMPS, "TRUNK & FEEDER AMPLIFIERS");
    panel(p, b.cable, C_CABLE, "CABLE  ·  tilt, echoes, ingress");
    panel(p, b.meters, C_METER, "AT THE TAP  ·  FCC 76.605");
    panel(p, b.dist, C_DIST, "DISTORTION  ·  channel lineup");
    panel(p, b.top, C_TOP, "SET-TOP & TV RECEIVER");
    panel(p, b.window, C_AMPS, "OPERATING WINDOW  ·  C/N, C/beats");
    panel(p, b.spectrum, C_CABLE, "CHANNEL AT THE TAP  ·  dBc in 30 kHz  ·  MHz from the vision carrier");

    headend_glyph(p, Rect::from_min_size(b.headend.min + Vec2::new(6.0, TITLE + 2.0 + 3.0 * LINE_H + 4.0), Vec2::new(CW - 12.0, 40.0)), prm, s);
    {
        // the cascade's amplifiers
        let r = Rect::from_min_size(b.amps.min + Vec2::new(6.0, TITLE + 2.0), Vec2::new(CW - 12.0, 30.0));
        let n = prm.get("amps").round().max(1.0) as usize;
        let shown: Vec<Option<usize>> = if n <= 7 { (0..n).map(Some).collect() } else { vec![Some(0), Some(1), Some(2), None, Some(n - 3), Some(n - 2), Some(n - 1)] };
        let step = (r.width() - 40.0) / shown.len() as f32;
        let cy = r.center().y - 3.0;
        p.line_segment([Pos2::new(r.min.x, cy), Pos2::new(r.min.x + 12.0 + step * shown.len() as f32, cy)], Stroke::new(1.5, C_AMPS.gamma_multiply(0.5)));
        for (k, a) in shown.iter().enumerate() {
            let x = r.min.x + 14.0 + step * k as f32;
            match a {
                Some(_) => {
                    let h = 9.0f32.min(step * 0.45);
                    p.add(Shape::convex_polygon(vec![Pos2::new(x - h, cy - h), Pos2::new(x + h, cy), Pos2::new(x - h, cy + h)], Color32::from_rgb(40, 70, 44), Stroke::new(1.2, C_AMPS)));
                }
                None => {
                    p.text(Pos2::new(x, cy), Align2::CENTER_CENTER, "···", super::theme::face(12.0), C_AMPS);
                }
            }
        }
        p.text(Pos2::new(r.max.x, cy), Align2::RIGHT_CENTER, format!("×{n}"), super::theme::face(12.0), C_AMPS);
        // ((v0.8.144) fitted to the panel: the monospaced text ran into the next one)
        let each = format!("each: {:.1} dBmV in, {:.1} out, after {:.0} dB of cable", fig.amp_in, prm.get("out_dbmv"), prm.get("amp_gain_db")).replace('-', "−");
        // ((v0.8.145) one size for its longest wording, 54 characters)
        super::theme::say_n(p, Pos2::new(r.min.x, r.max.y + 1.0), Align2::LEFT_BOTTOM, &each, 9.5, 54, b.amps.max.x - 4.0 - r.min.x, Color32::from_gray(185));
        // (beside the hum knob: what the cascade's amplifiers add up to)
        let t = Pos2::new(b.amps.min.x + CELL_W + 6.0, b.amps.min.y + TITLE + 98.0 + 10.0);
        let small = super::theme::face(9.5);
        p.text(t, Align2::LEFT_TOP, format!("cascade C/N  {:.1} dB", fig.cnr_plant), small.clone(), Color32::from_gray(190));
        p.text(t + Vec2::new(0.0, 13.0), Align2::LEFT_TOP, format!("hum, all amps  {:.1} % p-p", fig.hum * 100.0), small.clone(), Color32::from_gray(190));
        p.text(t + Vec2::new(0.0, 26.0), Align2::LEFT_TOP, "power passed with the signal", small, Color32::from_gray(140));
    }
    echo_glyph(p, Rect::from_min_size(b.cable.min + Vec2::new(6.0, TITLE + 2.0 + 2.0 * CELL_H + 2.0), Vec2::new(CW - 12.0, H1 - TITLE - 2.0 * CELL_H - 8.0)), prm);
    meters(p, b.meters, &fig, lims, prm, s);
    {
        // what the plan does to the beats
        let t = Pos2::new(b.dist.min.x + 2.0 * CELL_W + 6.0, b.dist.min.y + TITLE + 90.0 + 6.0);
        let small = super::theme::face(9.5);
        let off = catv::cso_offset(s, plan) / 1e6;
        let lines: [&str; 3] = match plan {
            0 => ["carriers unlocked:", "CTB spread ±30 kHz,", "moving streaks"],
            1 => ["phase-locked comb:", "CTB on the carrier,", "CSO a still pattern"],
            _ => ["raster harmonics:", "CTB and CSO zero-", "beat the carrier"],
        };
        for (k, l) in lines.iter().enumerate() {
            p.text(t + Vec2::new(0.0, 12.0 * k as f32), Align2::LEFT_TOP, *l, small.clone(), Color32::from_gray(185));
        }
        p.text(t + Vec2::new(0.0, 38.0), Align2::LEFT_TOP, if off.abs() > 0.0 { format!("CSO at ±{:.2} MHz", off.abs()) } else { "CSO on the carrier".into() }, small, C_DIST.gamma_multiply(0.9));
        let (x, y) = (b.dist.min.x + 8.0, b.dist.max.y - 22.0);
        p.text(Pos2::new(x, y), Align2::LEFT_TOP, format!("CTB {:.1}    CSO {:.1}    XMOD {:.1} dB", fig.ctb, fig.cso, fig.xmod).replace('-', "−"), super::theme::face(10.0), C_DIST);
    }
    {
        // the set-top's AGC as it works, beside its knobs
        let t = Pos2::new(b.top.min.x + 2.0 * CELL_W + 6.0, b.top.min.y + TITLE + 156.0 + 8.0);
        let (att, rel) = (prm.get("agc_attack_ms"), prm.get("agc_release_ms"));
        let (l1, l2) = match prm.idx("agc") {
            0 => ("on the sync tips:".to_string(), format!("up {att:.2} ms, down {rel:.0} ms")),
            1 => ("on the back porch, a line:".to_string(), format!("τ = √(att·rel) = {:.2} ms", (att * rel).sqrt())),
            _ => ("fixed gain:".to_string(), "the nominal level".to_string()),
        };
        // ((v0.8.144) each line fitted to the panel: the monospaced text ran past its edge)
        let room = b.top.max.x - 4.0 - t.x;
        // ((v0.8.145) the four lines at one size, for the longest of their wordings: 27
        // characters, "FM mono · intercarrier, PLL")
        super::theme::say_n(p, t, Align2::LEFT_TOP, &l1, 9.5, 27, room, Color32::from_gray(185));
        super::theme::say_n(p, t + Vec2::new(0.0, 12.0), Align2::LEFT_TOP, &l2, 9.5, 27, room, Color32::from_gray(185));
        // (the aural carrier's C/N, in the video bandwidth the visual's is quoted in: its sound,
        //  and the scrambler's tag on it; then the sound as the standard and the settings make
        //  it: v0.8.115)
        let aural = fig.cnr + aural_db(prm, s);
        let ac = format!("aural C/N {aural:.0} dB/{:.1} MHz", s.rf_video_bw / 1e6);
        super::theme::say_n(p, t + Vec2::new(0.0, 26.0), Align2::LEFT_TOP, &ac, 9.5, 27, room, C_TOP.gamma_multiply(0.9));
        let snd = if !s.sound_fm {
            "AM sound (no sound IF)".to_string()
        } else {
            let m = if prm.idx("sound") == 0 && matches!(s.system, ntsc_core::standard::System::NtscM | ntsc_core::standard::System::PalM) { "BTSC" } else { "FM mono" };
            let sif = match (prm.idx("sound_if"), prm.idx("detector")) {
                (1, _) => "quasi-split",
                (_, 1) => "intercarrier, PLL",
                _ => "intercarrier",
            };
            format!("{m} · {sif}")
        };
        super::theme::say_n(p, t + Vec2::new(0.0, 39.0), Align2::LEFT_TOP, &snd, 9.5, 27, room, C_TOP.gamma_multiply(0.9));
    }
    window_graph(ui, p, id, node, b.window, s, lims);
    spectrum_graph(ui, p, id, node, b.spectrum, s);
}

/// One line's RF envelope round its H blanking as the headend sends it (the clear one
/// faint behind): the gate's sync suppression, SSAVI's removed sync, the inverted picture.
fn headend_glyph(p: &egui::Painter, r: Rect, prm: &ParamSet, s: &Standard) {
    p.rect_filled(r, 2.0, Color32::from_rgb(13, 14, 16));
    let depth = prm.get("depth_pct") * 0.01;
    let h = 1.0 / s.fh as f32;
    let (t0, t1) = (-0.16 * h, 0.40 * h);
    let gate = (s.active_end as f32 - h, s.active_start as f32);
    let scr = prm.idx("scramble");
    let inv = prm.idx("invert") > 0 || scr == 4;
    let sup = match scr {
        1 => 10f32.powf(-6.0 / 20.0),
        2 | 3 => 10f32.powf(-10.0 / 20.0),
        _ => 1.0,
    };
    let pivot = 0.5 * (s.v_black + s.v_white) as f32;
    // (the video: a grey line before, a staircase after; sync; a burst on the back porch)
    let video = |t: f32, scrambled: bool| -> f32 {
        let (sw, a0, a1) = (s.hsync_w as f32, s.active_start as f32, s.active_end as f32);
        let mut v = if t < a1 - h {
            0.45 * s.v_white as f32
        } else if (0.0..sw).contains(&t) {
            if scrambled && scr == 4 {
                0.0
            } else {
                s.v_sync as f32
            }
        } else if t >= a0 {
            let k = ((t - a0) / (a1 - a0) * 4.0).floor().clamp(0.0, 3.0);
            let v = s.v_black as f32 + (s.v_white - s.v_black) as f32 * (k + 1.0) / 4.0;
            if scrambled && inv {
                2.0 * pivot - v
            } else {
                v
            }
        } else {
            0.0
        };
        let (b0, b1) = (s.burst_start as f32, s.burst_start as f32 + s.burst_cycles as f32 / s.fsc as f32);
        if (b0..b1).contains(&t) {
            v += 0.15 * s.v_white as f32 * (std::f32::consts::TAU * 4.0 * (t - b0) / (b1 - b0)).sin();
        }
        v
    };
    let env = |t: f32, scrambled: bool| -> f32 {
        let e = catv::envelope(s, depth, video(t, scrambled));
        if scrambled && sup < 1.0 && t >= gate.0 && t < gate.1 {
            e * sup
        } else {
            e
        }
    };
    let n = 220;
    // (a strip for the caption on top, the trace under it: 1 = the peak carrier)
    let (ty, th) = (r.min.y + 12.0, r.height() - 14.0);
    let pts = |scrambled: bool| -> Vec<Pos2> {
        (0..=n)
            .map(|k| {
                let t = t0 + (t1 - t0) * k as f32 / n as f32;
                Pos2::new(r.min.x + r.width() * k as f32 / n as f32, ty + th - th * env(t, scrambled).clamp(0.0, 1.05) / 1.05)
            })
            .collect()
    };
    let scrambled = scr > 0 || prm.idx("invert") > 0;
    p.add(Shape::line(pts(false), Stroke::new(1.0, Color32::from_gray(95))));
    if scrambled {
        p.add(Shape::line(pts(true), Stroke::new(1.3, C_HEAD)));
    }
    let what = match (scr, prm.idx("invert")) {
        (0, 0) => "the clear signal",
        (1, _) => "H sync −6 dB in the gate · tag on the sound",
        (2, _) => "H sync −10 dB in the gate · tag on the sound",
        (3, _) => "6 or 10 dB a field · tag on the sound",
        (4, _) => "no H sync · keyed fields inverted",
        (_, 1) => "keyed fields inverted",
        _ => "keyed lines inverted",
    };
    p.text(r.left_top() + Vec2::new(3.0, 1.0), Align2::LEFT_TOP, "RF envelope:", super::theme::face(9.0), Color32::from_gray(150));
    p.text(r.right_top() + Vec2::new(-3.0, 1.0), Align2::RIGHT_TOP, what, super::theme::face(9.0), if scrambled { C_HEAD } else { Color32::from_gray(150) });
}

/// The cable's echoes as an impulse response: the direct signal and each echo at its delay,
/// its height its level (log, −80 … 0 dBc).
fn echo_glyph(p: &egui::Painter, r: Rect, prm: &ParamSet) {
    if r.height() < 10.0 {
        return;
    }
    p.rect_filled(r, 2.0, Color32::from_rgb(13, 14, 16));
    let base = r.max.y - 3.0;
    let x_of = |ns: f32| r.min.x + 8.0 + (r.width() - 16.0) * (ns / 5000.0).clamp(0.0, 1.0);
    let hh = r.height() - 6.0;
    p.line_segment([Pos2::new(r.min.x + 4.0, base), Pos2::new(r.max.x - 4.0, base)], Stroke::new(1.0, Color32::from_gray(80)));
    p.line_segment([Pos2::new(x_of(0.0), base), Pos2::new(x_of(0.0), base - hh)], Stroke::new(2.0, C_CABLE));
    for (k, (ns, db)) in [(prm.get("refl1_ns"), prm.get("refl1_dbc")), (prm.get("refl2_ns"), prm.get("refl2_dbc"))].into_iter().enumerate() {
        if db > -79.9 {
            let x = x_of(ns);
            let h = hh * ((db + 80.0) / 80.0).clamp(0.05, 1.0);
            p.line_segment([Pos2::new(x, base), Pos2::new(x, base - h)], Stroke::new(2.0, C_CABLE.gamma_multiply(0.75)));
            p.text(Pos2::new(x + 3.0, base - h), Align2::LEFT_TOP, format!("{}", k + 1), super::theme::face(8.5), C_CABLE);
        }
    }
    p.text(Pos2::new(r.max.x - 4.0, r.min.y + 1.0), Align2::RIGHT_TOP, "echoes 0 … 5 µs", super::theme::face(8.5), Color32::from_gray(140));
}

/// The FCC limits for the beats on this plan (dB under the visual carrier); ingress and every
/// other disturbance: 51.
#[derive(Clone, Copy)]
struct Lims {
    ctb: f64,
    cso: f64,
}

fn meters(p: &egui::Painter, r: Rect, f: &catv::Figures, lims: Lims, prm: &ParamSet, s: &Standard) {
    let x0 = r.min.x + 8.0;
    let mut y = r.min.y + TITLE + 6.0;
    let big = super::theme::face(13.5);
    let small = super::theme::face(9.5);
    let row = |p: &egui::Painter, y: &mut f32, name: &str, val: String, lim: &str, col: Color32, note: Option<String>| {
        p.text(Pos2::new(x0, *y), Align2::LEFT_TOP, name, super::theme::face(11.0), Color32::from_gray(200));
        p.text(Pos2::new(x0 + 62.0, *y - 1.0), Align2::LEFT_TOP, val.replace('-', "−"), big.clone(), col);
        p.text(Pos2::new(r.max.x - 8.0, *y + 1.0), Align2::RIGHT_TOP, lim, small.clone(), Color32::from_gray(150));
        *y += 16.0;
        if let Some(n) = note {
            // ((v0.8.144) fitted to the panel)
            let n = n.replace('-', "−");
            super::theme::say(p, Pos2::new(x0 + 62.0, *y - 1.0), Align2::LEFT_TOP, &n, 9.5, r.max.x - 6.0 - (x0 + 62.0), Color32::from_gray(150));
            *y += 13.0;
        }
        *y += 3.0;
    };
    // (the ratios to the vision carrier, as the trade quotes them: C/CTB 53 dB is CTB −53 dBc)
    // (the visual-to-aural ratio at the tap: the headend's aural level and the tilt)
    let va = -aural_db(prm, s);
    row(p, &mut y, "V/A", format!("{va:.1} dB"), "10 to 17 dB", verdict((va - 10.0).min(17.0 - va) * 3.0), None);
    row(p, &mut y, "C/N", format!("{:.1} dB", f.cnr), "≥ 43 dB", verdict(f.cnr - 43.0), Some(format!("cascade {:.1} · modulator {:.1}", f.cnr_plant, f.cnr_he)));
    let lim = |l: f64| format!("≥ {l:.0} dB");
    row(p, &mut y, "C/CTB", format!("{:.1} dB", -f.ctb), &lim(lims.ctb), verdict(-f.ctb - lims.ctb), None);
    let ch = prm.get("channels").round() as f64;
    let c075 = catv::cso_075(f, s, prm.idx("plan"), ch).map(|v| format!("at ±0.75 MHz (ch. 5, 6): {:.1} dB", -v));
    row(p, &mut y, "C/CSO", format!("{:.1} dB", -f.cso), &lim(lims.cso), verdict(-f.cso - lims.cso), c075);
    row(p, &mut y, "C/XMOD", format!("{:.1} dB", -f.xmod), "", Color32::from_gray(220), None);
    row(p, &mut y, "Hum", format!("{:.1} %", f.hum * 100.0), "≤ 3 % p-p", verdict((3.0 - f.hum * 100.0) * 3.0), None);
    let ing = prm.get("ingress_n").round() as usize;
    let ing_t = if ing > 0 { format!("{:.0} dB ({ing})", -prm.get("ingress_dbc")) } else { "none".into() };
    let ing_c = if ing > 0 { verdict(-prm.get("ingress_dbc") as f64 - 51.0) } else { Color32::from_gray(220) };
    row(p, &mut y, "C/ingress", ing_t, &lim(51.0), ing_c, None);
    let _ = y;
    // ((v0.8.145) on two lines: at one size it did not fit one)
    let room = r.max.x - 6.0 - x0;
    super::theme::say(p, Pos2::new(x0, r.max.y - 19.0), Align2::LEFT_BOTTOM, "green: room to spare · amber: at the limit", 9.5, room, Color32::from_gray(130));
    super::theme::say(p, Pos2::new(x0, r.max.y - 6.0), Align2::LEFT_BOTTOM, "red: not met", 9.5, room, Color32::from_gray(130));
}

/// C/N and the beats over the amplifiers' output level: noise falls 1 dB a dB, CTB rises 2,
/// CSO 1; where all meet the limits is the window. Drag across it: the output level.
/// (v0.8.159) A Cable TV plant face's curves (the figures over the output levels, the band's
/// levels and the set-top's IF in dB), kept while the module's settings — their exact bits — and
/// the system are those they were worked out from (until v0.8.158 worked out every frame:
/// 61 `figures_at`, 3 × 241 `response`). Each list is made the first time it is asked for under
/// a key: an empty list is one not made yet (none of them is ever empty).
#[derive(Default)]
struct Curves {
    bits: Vec<u32>,
    sys: Option<ntsc_core::standard::System>,
    figs: Vec<(f64, catv::Figures)>,
    top_db: Vec<f64>,
    if_db: Vec<f64>,
}

/// (v0.8.159) Module `id`'s list `pick` for `prm` and `s`: kept, or made by `make` when it was
/// not made for these settings and this system yet.
fn curves<T: Clone>(id: u32, prm: &ParamSet, s: &Standard, pick: impl FnOnce(&mut Curves) -> &mut Vec<T>, make: impl FnOnce() -> Vec<T>) -> Vec<T> {
    thread_local! {
        static CURVES: std::cell::RefCell<std::collections::HashMap<u32, Curves>> = std::cell::RefCell::new(std::collections::HashMap::new());
    }
    CURVES.with(|m| {
        let mut m = m.borrow_mut();
        let c = m.entry(id).or_default();
        let same = c.sys == Some(s.system) && c.bits.len() == prm.0.len() && c.bits.iter().zip(&prm.0).all(|(b, q)| *b == q.value.to_bits());
        if !same {
            *c = Curves { bits: prm.0.iter().map(|q| q.value.to_bits()).collect(), sys: Some(s.system), ..Default::default() };
        }
        let v = pick(c);
        if v.is_empty() {
            *v = make();
        }
        v.clone()
    })
}

fn window_graph(ui: &mut egui::Ui, p: &egui::Painter, id: u32, node: &mut Node, r: Rect, s: &Standard, lims: Lims) {
    let pr = Rect::from_min_max(r.min + Vec2::new(26.0, TITLE + 6.0), r.max - Vec2::new(8.0, 18.0));
    let (lo, hi) = (24.0f64, 54.0f64);
    let (ylo, yhi) = (30.0f64, 90.0f64);
    let x_of = |l: f64| pr.min.x + pr.width() * ((l - lo) / (hi - lo)) as f32;
    let y_of = |d: f64| pr.max.y - pr.height() * ((d - ylo) / (yhi - ylo)) as f32;
    let prm = &node.params;
    let n = 61;
    // ((v0.8.159) the figures over the levels kept per module while its settings (their exact
    // bits) and the system are the same, `Curves`: the same numbers, worked out once)
    let figs: Vec<(f64, catv::Figures)> = curves(id, prm, s, |c| &mut c.figs, || {
        (0..n).map(|k| lo + (hi - lo) * k as f64 / (n - 1) as f64).map(|l| (l, catv::figures_at(prm, s, l))).collect()
    });
    // (the window: every figure inside its limit)
    for w in figs.windows(2) {
        let ok = |f: &catv::Figures| f.cnr >= 43.0 && -f.ctb >= lims.ctb && -f.cso >= lims.cso;
        if ok(&w[0].1) && ok(&w[1].1) {
            p.rect_filled(Rect::from_min_max(Pos2::new(x_of(w[0].0), pr.min.y), Pos2::new(x_of(w[1].0), pr.max.y)), 0.0, Color32::from_rgba_unmultiplied(110, 225, 120, 28));
        }
    }
    for d in [40.0, 50.0, 60.0, 70.0, 80.0] {
        p.line_segment([Pos2::new(pr.min.x, y_of(d)), Pos2::new(pr.max.x, y_of(d))], Stroke::new(0.5, Color32::from_gray(60)));
        p.text(Pos2::new(pr.min.x - 3.0, y_of(d)), Align2::RIGHT_CENTER, format!("{d:.0}"), super::theme::face(8.5), Color32::from_gray(140));
    }
    for l in [30.0, 40.0] {
        p.text(Pos2::new(x_of(l), pr.max.y + 2.0), Align2::CENTER_TOP, format!("{l:.0}"), super::theme::face(8.5), Color32::from_gray(140));
    }
    // ("50" over its own place, the unit after it; v0.8.115: the label ended at 54)
    p.text(Pos2::new(x_of(50.0) - 5.0, pr.max.y + 2.0), Align2::LEFT_TOP, "50 dBmV", super::theme::face(8.5), Color32::from_gray(140));
    p.extend(Shape::dashed_line(&[Pos2::new(pr.min.x, y_of(43.0)), Pos2::new(pr.max.x, y_of(43.0))], Stroke::new(1.0, OK.gamma_multiply(0.6)), 3.0, 3.0));
    p.extend(Shape::dashed_line(&[Pos2::new(pr.min.x, y_of(lims.ctb)), Pos2::new(pr.max.x, y_of(lims.ctb))], Stroke::new(1.0, C_DIST.gamma_multiply(0.6)), 3.0, 3.0));
    if lims.cso != lims.ctb {
        // (IRC: CSO's own limit)
        p.extend(Shape::dashed_line(&[Pos2::new(pr.min.x, y_of(lims.cso)), Pos2::new(pr.max.x, y_of(lims.cso))], Stroke::new(1.0, C_HEAD.gamma_multiply(0.6)), 3.0, 3.0));
    }
    let curve = |sel: &dyn Fn(&catv::Figures) -> f64| -> Vec<Pos2> { figs.iter().map(|(l, f)| Pos2::new(x_of(*l), y_of(sel(f)))).collect() };
    let clip = p.with_clip_rect(pr.expand(1.0));
    clip.add(Shape::line(curve(&|f| f.cnr), Stroke::new(1.6, OK)));
    clip.add(Shape::line(curve(&|f| -f.ctb), Stroke::new(1.6, C_DIST)));
    clip.add(Shape::line(curve(&|f| -f.cso), Stroke::new(1.4, C_HEAD)));
    clip.add(Shape::line(curve(&|f| -f.xmod), Stroke::new(1.0, Color32::from_rgb(190, 130, 255))));
    let last = &figs[n - 1].1;
    clip.text(Pos2::new(pr.max.x - 3.0, y_of(-last.xmod).clamp(pr.min.y + 6.0, pr.max.y - 6.0)), Align2::RIGHT_BOTTOM, "XMOD", super::theme::face(9.0), Color32::from_rgb(190, 130, 255));
    let lab = |t: &str, y: f32, c: Color32| clip.text(Pos2::new(pr.min.x + 3.0, y.clamp(pr.min.y + 5.0, pr.max.y - 5.0)), Align2::LEFT_CENTER, t, super::theme::face(9.0), c);
    let first = &figs[0].1;
    lab("C/N", y_of(first.cnr) - 7.0, OK);
    lab("CTB", y_of(-first.ctb) + 7.0, C_DIST);
    lab("CSO", y_of(-first.cso) - 7.0, C_HEAD);
    // the level in use
    let now = prm.get("out_dbmv") as f64;
    let f = catv::figures_at(prm, s, now);
    let x = x_of(now);
    p.line_segment([Pos2::new(x, pr.min.y), Pos2::new(x, pr.max.y)], Stroke::new(1.2, Color32::WHITE));
    for (v, c) in [(f.cnr, OK), (-f.ctb, C_DIST), (-f.cso, C_HEAD)] {
        if (ylo..=yhi).contains(&v) {
            p.circle_filled(Pos2::new(x, y_of(v)), 3.0, c);
        }
    }
    p.text(Pos2::new(r.max.x - 6.0, r.min.y + TITLE + 2.0), Align2::RIGHT_TOP, format!("{now:.1} dBmV"), FontId::monospace(9.5), Color32::WHITE);
    let resp = ui.interact(pr, ui.make_persistent_id(("catv_window", id)), Sense::click_and_drag());
    if resp.dragged() || resp.clicked() {
        if let Some(q) = pointer(ui) {
            let l = lo + (hi - lo) * ((q.x - pr.min.x) / pr.width()).clamp(0.0, 1.0) as f64;
            node.params.set("out_dbmv", ((l * 10.0).round() / 10.0) as f32);
        }
    }
    resp.on_hover_text("C/N and the beats (dB under the carrier) over the amplifiers' output level.\nShaded: every figure within the FCC limit.\nClick or drag: set the output level.");
}

/// The channel at the subscriber's tap as a spectrum analyser shows it (30 kHz RBW, dBc): the
/// vision carrier, the picture's sidebands through the plant's response (VSB, tilt, echo
/// ripple), the sound carrier, the beats where the plan puts them, ingress, the noise floor;
/// the set-top's IF curve over it at its fine tuning (drag sideways: the fine tuning).
fn spectrum_graph(ui: &mut egui::Ui, p: &egui::Painter, id: u32, node: &mut Node, r: Rect, s: &Standard) {
    let pr = Rect::from_min_max(r.min + Vec2::new(30.0, TITLE + 6.0), r.max - Vec2::new(8.0, 18.0));
    let prm = &node.params;
    let fig = catv::figures(prm, s);
    let (f0, f1) = (-(s.vsb_lower + 0.5e6), s.sound_offset + 0.75e6);
    let (dlo, dhi) = (-90.0f64, 3.0f64);
    let x_of = |f: f64| pr.min.x + pr.width() * ((f - f0) / (f1 - f0)) as f32;
    let y_of = |d: f64| pr.max.y - pr.height() * ((d.clamp(dlo, dhi) - dlo) / (dhi - dlo)) as f32;
    let small = super::theme::face(8.5);
    for d in [-80.0, -60.0, -40.0, -20.0, 0.0] {
        p.line_segment([Pos2::new(pr.min.x, y_of(d)), Pos2::new(pr.max.x, y_of(d))], Stroke::new(0.5, Color32::from_gray(58)));
        p.text(Pos2::new(pr.min.x - 3.0, y_of(d)), Align2::RIGHT_CENTER, format!("{d:.0}"), small.clone(), Color32::from_gray(140));
    }
    let mut m = (f0 / 1e6).ceil() as i32;
    while (m as f64) * 1e6 <= f1 {
        let x = x_of(m as f64 * 1e6);
        p.line_segment([Pos2::new(x, pr.max.y), Pos2::new(x, pr.max.y + 3.0)], Stroke::new(1.0, Color32::from_gray(110)));
        p.text(Pos2::new(x, pr.max.y + 3.0), Align2::CENTER_TOP, format!("{m}"), small.clone(), Color32::from_gray(140));
        m += 1;
    }
    let clip = p.with_clip_rect(pr);
    // the noise floor (C/N is in the video bandwidth; the analyser reads 30 kHz of it)
    let floor = -fig.cnr - 10.0 * (s.rf_video_bw / 30e3).log10();
    // the picture's sidebands (a still scene's: falling with frequency, the colour's around fsc)
    let nb = 240;
    // ((v0.8.159) the levels (dB) along the band kept per module as the window's figures are,
    // `Curves`; the points made from them as before)
    let top_db: Vec<f64> = curves(id, prm, s, |c| &mut c.top_db, || {
        (0..=nb)
            .map(|k| {
                let f = f0 + (f1 - f0) * k as f64 / nb as f64;
                let fm = (f / 1e6).abs();
                let luma = -26.0 - 4.5 * fm;
                let chroma = -24.0 - 30.0 * ((f - s.fsc).abs() / 0.6e6).min(2.0);
                let lvl = 10.0 * (10f64.powf(luma / 10.0) + 10f64.powf(chroma / 10.0) + 10f64.powf(floor / 10.0)).log10();
                let g = catv::response(prm, s, f, false).max(1e-6);
                (lvl + 20.0 * g.log10()).max(floor)
            })
            .collect()
    });
    let mut top = Vec::with_capacity(nb + 1);
    for (k, &d) in top_db.iter().enumerate() {
        let f = f0 + (f1 - f0) * k as f64 / nb as f64;
        top.push(Pos2::new(x_of(f), y_of(d)));
    }
    // (the area under it as a mesh of strips: it is not convex)
    let mut mesh = egui::Mesh::default();
    let fc = Color32::from_rgba_unmultiplied(90, 200, 230, 40);
    for (k, t) in top.iter().enumerate() {
        mesh.colored_vertex(*t, fc);
        mesh.colored_vertex(Pos2::new(t.x, pr.max.y), fc);
        if k > 0 {
            let a = 2 * k as u32;
            mesh.add_triangle(a - 2, a - 1, a);
            mesh.add_triangle(a - 1, a + 1, a);
        }
    }
    clip.add(Shape::mesh(mesh));
    // (drawn for a typical still picture through the plant's response, not measured from the
    //  signal: said on it)
    let k1 = ((1.0e6 - f0) / (f1 - f0) * nb as f64).round() as usize;
    if let Some(t) = top.get(k1.min(nb)) {
        clip.text(*t - Vec2::new(0.0, 3.0), Align2::LEFT_BOTTOM, "typical picture", small.clone(), C_CABLE.gamma_multiply(0.8));
    }
    clip.add(Shape::line(top, Stroke::new(1.0, C_CABLE)));
    let floor_y = y_of(floor);
    clip.extend(Shape::dashed_line(&[Pos2::new(pr.min.x, floor_y), Pos2::new(pr.max.x, floor_y)], Stroke::new(1.0, Color32::from_gray(150)), 4.0, 3.0));
    clip.text(Pos2::new(pr.max.x - 2.0, floor_y - 1.0), Align2::RIGHT_BOTTOM, format!("noise {floor:.0} dBc"), small.clone(), Color32::from_gray(170));
    // carriers
    let spike = |x: f64, d: f64, c: Color32, w: f32| {
        let xx = x_of(x);
        clip.line_segment([Pos2::new(xx, pr.max.y), Pos2::new(xx, y_of(d))], Stroke::new(w, c));
    };
    spike(0.0, 0.0, Color32::WHITE, 2.0);
    clip.text(Pos2::new(x_of(0.0) + 3.0, y_of(0.0)), Align2::LEFT_TOP, "vision", small.clone(), Color32::WHITE);
    let snd = aural_db(prm, s);
    spike(s.sound_offset, snd, Color32::from_gray(220), 1.5);
    clip.text(Pos2::new(x_of(s.sound_offset) + 3.0, y_of(snd)), Align2::LEFT_TOP, "sound", small.clone(), Color32::from_gray(220));
    clip.text(Pos2::new(x_of(s.fsc), pr.max.y - 2.0), Align2::CENTER_BOTTOM, "fsc", small.clone(), Color32::from_gray(150));
    // beats: CTB round the carrier, CSO where the raster and plan put it
    let plan = prm.idx("plan");
    let off = catv::cso_offset(s, plan);
    if fig.ctb > dlo {
        let x = x_of(0.0);
        clip.line_segment([Pos2::new(x - 6.0, y_of(fig.ctb)), Pos2::new(x + 6.0, y_of(fig.ctb))], Stroke::new(2.0, C_DIST));
        clip.text(Pos2::new(x - 8.0, y_of(fig.ctb)), Align2::RIGHT_CENTER, "CTB", small.clone(), C_DIST);
    }
    for sgn in [1.0, -1.0] {
        if fig.cso > dlo && off != 0.0 {
            spike(sgn * off, fig.cso, C_HEAD, 1.5);
        }
    }
    if fig.cso > dlo && off != 0.0 {
        clip.text(Pos2::new(x_of(off) + 3.0, y_of(fig.cso)), Align2::LEFT_CENTER, "CSO", small.clone(), C_HEAD);
    }
    if let Some(l) = catv::cso_075(&fig, s, plan, prm.get("channels").round() as f64) {
        for sgn in [1.0, -1.0] {
            if l > dlo {
                spike(sgn * 0.75e6, l, C_HEAD.gamma_multiply(0.6), 1.0);
            }
        }
    }
    let ing = prm.get("ingress_n").round() as usize;
    if ing > 0 {
        let d = prm.get("ingress_dbc") as f64;
        let (a, b) = (x_of(-0.6e6), x_of(s.rf_video_bw));
        clip.extend(Shape::dashed_line(&[Pos2::new(a, y_of(d)), Pos2::new(b, y_of(d))], Stroke::new(1.0, Color32::from_rgb(190, 130, 255)), 2.0, 4.0));
        clip.text(Pos2::new(b, y_of(d) - 1.0), Align2::RIGHT_BOTTOM, format!("{ing} ingress carrier{} somewhere here", if ing > 1 { "s" } else { "" }), small.clone(), Color32::from_rgb(190, 130, 255));
    }
    // the set-top's IF (0 dB at the top), at its fine tuning
    let tune = prm.get("tune_khz") as f64 * 1e3;
    let if_db: Vec<f64> = curves(id, prm, s, |c| &mut c.if_db, || {
        (0..=nb)
            .map(|k| {
                let f = f0 + (f1 - f0) * k as f64 / nb as f64;
                let g = (catv::response(prm, s, f, true) / catv::response(prm, s, f, false).max(1e-9)).max(1e-6);
                20.0 * g.log10()
            })
            .collect()
    });
    let ifc: Vec<Pos2> = if_db
        .iter()
        .enumerate()
        .map(|(k, &d)| {
            let f = f0 + (f1 - f0) * k as f64 / nb as f64;
            Pos2::new(x_of(f), y_of(d))
        })
        .collect();
    clip.add(Shape::line(ifc, Stroke::new(1.3, C_TOP)));
    clip.text(
        Pos2::new(x_of(-0.75e6 + tune).max(pr.min.x + 2.0), y_of(-30.0)),
        Align2::LEFT_CENTER,
        if tune != 0.0 { format!("set-top IF {:+.0} kHz", tune / 1e3) } else { "set-top IF".into() },
        small,
        C_TOP,
    );
    let resp = ui.interact(pr, ui.make_persistent_id(("catv_spectrum", id)), Sense::drag());
    if resp.dragged() {
        // (screen-space movement: a full width is the whole ±500 kHz range)
        let dx = ui.ctx().input(|i| i.pointer.delta().x);
        let scale = ui.ctx().layer_transform_to_global(ui.layer_id()).map_or(1.0, |t| t.scaling);
        let khz = (prm.get("tune_khz") + dx / (pr.width() * scale) * 1000.0).clamp(-500.0, 500.0);
        node.params.set("tune_khz", khz.round());
    }
    resp.on_hover_text("The channel at the subscriber's tap (30 kHz resolution bandwidth, dB re the vision carrier): the carriers, beats, ingress and noise floor from the plant's figures; the picture's sidebands drawn for a typical still picture through the plant's response.\nBlue: the set-top's IF at its fine tuning. Drag sideways: fine-tune.");
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Every setting of the stage has its place on the face, and no two overlap.
    #[test]
    fn places_cover_every_setting() {
        let s = Standard::new(ntsc_core::standard::System::NtscM);
        let st = ntsc_core::stages::make("catv", &s).unwrap();
        let ps = st.params();
        let face = Rect::from_min_size(Pos2::ZERO, Vec2::new(FACE_W, FACE_H));
        let cells = layout(face, ps);
        assert_eq!(cells.len(), ps.0.len(), "a setting with no place on the face");
        let b = blocks(face);
        let all = [b.headend, b.amps, b.cable, b.meters, b.dist, b.top, b.window, b.spectrum];
        for (k, a) in cells.iter().enumerate() {
            assert!(face.contains_rect(a.1), "{} off the face", ps.0[a.0].key);
            // (inside a block, a line's field clear of its borders: v0.8.115)
            let inner = if a.3 { a.1 } else { a.1.expand(LINE_IN - 1.0) };
            assert!(all.iter().any(|r| r.contains_rect(inner)), "{} out of its block", ps.0[a.0].key);
            assert!(short_label(ps.0[a.0].key).is_some(), "{}: no caption", ps.0[a.0].key);
            for b in &cells[k + 1..] {
                assert!(!a.1.shrink(1.0).intersects(b.1.shrink(1.0)), "{} and {} overlap", ps.0[a.0].key, ps.0[b.0].key);
            }
        }
    }
}
