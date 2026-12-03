//! (v0.8.127) The LaserDisc's face: every setting on the module, along the chain.
//!
//! DISC (format, what was cut on it, the play position) → CONDITION (the disc's noise,
//! crosstalk and defects) → PICKUP & SERVOS (time base, RF equaliser, tracking, tilt) →
//! PLAYER (mode, dropout compensator, frame memory, the sound it puts out, the CX decoder). A
//! status strip on top: the mode, the disc's code where the pickup reads, the sound heard.
//!
//! (v0.8.129, owner: "any debug like this has no place on a UI … Leave that to the settings or
//! module TAB": the blocks' lines of figures and notes, the SOUND block and the disc seen from
//! above went; the sound's two settings to PLAYER. The figures are in the inspector's Module
//! tab: `figures_text`. (v0.8.130) The RF spectrum went too (owner: "Remove this").)
//!
//! The knobs and lines are the patch editor's own (`layout` places them); the status strip
//! reads the stage's live values (`laserdisc::live`: the player's state).

use super::catv_face::{arrow, panel};
use eframe::egui::{self, Color32, Pos2, Rect, Shape, Stroke, Vec2};
use ntsc_core::patch::Node;
use ntsc_core::stage::ParamSet;
use ntsc_core::stages::laserdisc::{self as ld, live, Figures};
use ntsc_core::standard::Standard;

pub const FACE_W: f32 = 1012.0;
const M: f32 = 14.0;
const CW: f32 = 228.0;
const GAP: f32 = 24.0;
const TITLE: f32 = 16.0;
const CELL_W: f32 = 57.0;
const CELL_H: f32 = 64.0;
const LINE_H: f32 = 22.0;
const LINE_IN: f32 = 4.0;
const STATUS_H: f32 = 20.0;
/// The blocks' height: DISC's five lines and its knob, PLAYER's the same.
const H1: f32 = TITLE + POS_TOP + CELL_H + 6.0;
pub const FACE_H: f32 = 6.0 + STATUS_H + H1 + 6.0;

const C_DISC: Color32 = Color32::from_rgb(190, 200, 225);
const C_COND: Color32 = Color32::from_rgb(210, 160, 110);
const C_PICK: Color32 = Color32::from_rgb(255, 110, 110);
const C_PLAY: Color32 = Color32::from_rgb(150, 165, 255);
const C_AUDIO: Color32 = Color32::from_rgb(255, 200, 80);
const C_FLOW: Color32 = Color32::from_rgb(200, 205, 215);
const WARN: Color32 = Color32::from_rgb(255, 170, 60);
const GREY: Color32 = Color32::from_gray(185);

struct Blocks {
    disc: Rect,
    cond: Rect,
    pick: Rect,
    play: Rect,
}

fn blocks(f: Rect) -> Blocks {
    let (x0, y0) = (f.min.x + M, f.min.y + 6.0 + STATUS_H);
    let col = |c: f32| x0 + c * (CW + GAP);
    let r = |x: f32, y: f32, w: f32, h: f32| Rect::from_min_size(Pos2::new(x, y), Vec2::new(w, h));
    Blocks {
        disc: r(col(0.0), y0, CW, H1),
        cond: r(col(1.0), y0, CW, H1),
        pick: r(col(2.0), y0, CW, H1),
        play: r(col(3.0), y0, CW, H1),
    }
}

#[derive(Clone, Copy)]
enum At {
    /// (block, top below the title, column)
    Knob(u8, f32, u8),
    /// (block, line)
    Line(u8, f32),
}

/// Where the position knob sits in the DISC block, the scan knob in the PLAYER's (below the
/// title): under their five lines.
const POS_TOP: f32 = 5.0 * LINE_H + 6.0;
const SCAN_TOP: f32 = POS_TOP;

/// (block: 0 disc, 1 condition, 2 pickup & servos, 3 player)
const PLACES: &[(&str, At)] = &[
    ("format", At::Line(0, 0.0)),
    ("digital", At::Line(0, 1.0)),
    ("cx", At::Line(0, 2.0)),
    ("vbi", At::Line(0, 3.0)),
    ("lookahead", At::Line(0, 4.0)),
    ("position", At::Knob(0, POS_TOP, 0)),
    ("vcnr", At::Knob(1, 4.0, 0)),
    ("crosstalk", At::Knob(1, 4.0, 1)),
    ("dropouts", At::Knob(1, 4.0, 2)),
    ("dropout_len", At::Knob(1, 4.0, 3)),
    ("rot", At::Knob(1, 72.0, 0)),
    ("scratches", At::Knob(1, 72.0, 1)),
    ("scratch_w", At::Knob(1, 72.0, 2)),
    ("tbc", At::Line(2, 0.0)),
    ("eq", At::Line(2, 1.0)),
    ("tracking", At::Knob(2, 52.0, 0)),
    ("tilt", At::Knob(2, 52.0, 1)),
    ("jitter", At::Knob(2, 52.0, 2)),
    ("mode", At::Line(3, 0.0)),
    ("doc", At::Line(3, 1.0)),
    ("memory", At::Line(3, 2.0)),
    ("audio_out", At::Line(3, 3.0)),
    ("cx_dec", At::Line(3, 4.0)),
    ("scan_n", At::Knob(3, SCAN_TOP, 0)),
];

fn block_of(b: &Blocks, k: u8) -> Rect {
    match k {
        0 => b.disc,
        1 => b.cond,
        2 => b.pick,
        _ => b.play,
    }
}

/// The settings' cells on a face at `face`: (param index, cell, jack, knob?), every setting
/// placed (`places_cover_every_setting`).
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

/// Captions on the face (the settings list keeps the long names).
pub fn short_label(key: &str) -> Option<&'static str> {
    Some(match key {
        "format" => "Format",
        "digital" => "Digital sound (EFM) on the disc",
        "cx" => "CX on the analog sound",
        "vbi" => "Picture numbers / codes (VBI)",
        "lookahead" => "True outer neighbour (+1 turn late)",
        "position" => "Position",
        "vcnr" => "RF C/N",
        "crosstalk" => "Crosstalk",
        "dropouts" => "Dropouts",
        "dropout_len" => "Length",
        "rot" => "Laser rot",
        "scratches" => "Scratches",
        "scratch_w" => "Width",
        "tbc" => "Time base",
        "eq" => "RF equaliser",
        "tracking" => "Tracking",
        "tilt" => "Tilt",
        "jitter" => "Jitter",
        "mode" => "Mode",
        "doc" => "Dropout compensator",
        "memory" => "Digital frame memory",
        "scan_n" => "Scan jump",
        "audio_out" => "Sound out",
        "cx_dec" => "CX decoder",
        _ => return None,
    })
}

/// A knob's value in words where the number alone would mislead.
pub fn value_text(key: &str, v: f32) -> Option<String> {
    match key {
        "dropouts" | "rot" | "scratches" if v <= 0.0 => Some("none".into()),
        "position" => Some(format!("r {:.0} mm", 1000.0 * (0.055 + 0.090 * v.clamp(0.0, 1.0)))),
        "scratches" => Some(format!("{}", v.round() as i64)),
        "scan_n" => Some(format!("{} tracks", v.round() as i64)),
        "dropouts" => Some(format!("{:.0} /s", v)),
        "dropout_len" => Some(format!("{:.1} µs", v)),
        "scratch_w" => Some(format!("{:.0} µm", v)),
        _ => None,
    }
}

/// A choice field's text, shorter than the list's where the face's line is narrow.
pub fn choice_text(key: &str, idx: usize) -> Option<String> {
    Some(
        match (key, idx) {
            ("format", 0) => "CAV (1 frame a turn)",
            ("format", _) => "CLV (constant velocity)",
            ("tbc", 0) => "mirror / CCD servo",
            ("tbc", _) => "digital TBC",
            ("audio_out", 0) => "analog FM tracks",
            ("audio_out", 1) => "digital (EFM)",
            ("audio_out", _) => "auto (digital if on disc)",
            ("cx_dec", 0) => "auto (the disc's code)",
            ("cx_dec", 1) => "on",
            ("cx_dec", _) => "off",
            _ => return None,
        }
        .into(),
    )
}

/// A live value (`laserdisc::live`), when the module runs and has it.
fn lv(vals: Option<&[f32]>, k: usize) -> Option<f32> {
    vals.and_then(|x| x.get(k)).copied().filter(|v| v.is_finite())
}

/// The CX decoder's state the settings give: on?
fn cx_decoding(prm: &ParamSet) -> bool {
    match prm.idx("cx_dec") {
        1 => true,
        2 => false,
        _ => prm.on("cx"),
    }
}

/// The settings the player's state does not use (drawn dimmed by `dim`; they still work).
fn inactive(prm: &ParamSet, fg: &Figures, vals: Option<&[f32]>) -> Vec<&'static str> {
    let mut v = Vec::new();
    if prm.idx("mode") != 2 {
        v.push("scan_n");
    }
    // (look-ahead delays the programme in play only)
    if prm.idx("mode") != 0 {
        v.push("lookahead");
    }
    if prm.idx("tbc") != 0 {
        v.push("jitter");
    }
    // (a CAV still is a track jump: no memory needed)
    if fg.cav || prm.idx("mode") != 1 {
        v.push("memory");
    }
    // (no choice without both: a disc with no EFM plays its analog tracks, a PAL disc with EFM
    // has none)
    if !fg.digital || !fg.analog_audio {
        v.push("audio_out");
    }
    // the analog sound not heard: digital out, or a disc with no analog tracks
    let analog = match lv(vals, live::HEARD) {
        Some(h) => h == 1.0,
        None => fg.analog_audio && !(fg.digital && prm.idx("audio_out") == 1),
    };
    if !analog {
        v.push("cx_dec");
    }
    if !fg.analog_audio {
        v.push("cx");
    }
    if prm.get("dropouts") <= 0.0 {
        v.push("dropout_len");
    }
    if prm.idx("scratches") == 0 {
        v.push("scratch_w");
    }
    v
}

/// Dims the settings the player's state does not use (after the knobs are drawn).
pub fn dim(p: &egui::Painter, _vr: Rect, prm: &ParamSet, s: &Standard, vals: Option<&[f32]>, cells: &[(usize, Rect, Pos2, bool)]) {
    let fg = ld::figures(prm, s);
    let off = inactive(prm, &fg, vals);
    for &(pi, cell, _, _) in cells {
        if prm.0.get(pi).is_some_and(|q| off.contains(&q.key)) {
            p.rect_filled(cell.shrink(1.0), 3.0, Color32::from_rgba_unmultiplied(18, 19, 21, 175));
        }
    }
}

fn hms(s: f64) -> String {
    let s = s.max(0.0) as u64;
    format!("{}:{:02}:{:02}", s / 3600, (s / 60) % 60, s % 60)
}

/// The status strip: what the player does now (its live values; the settings alone when it is
/// not running).
fn status(p: &egui::Painter, r: Rect, prm: &ParamSet, fg: &Figures, vals: Option<&[f32]>, std: &Standard) {
    p.rect_filled(r, 3.0, Color32::from_rgb(14, 18, 16));
    let font = super::theme::face(10.5);
    let mut segs: Vec<(String, Color32)> = Vec::new();
    let scan = format!("SCAN ({} tracks a jump)", prm.idx("scan_n"));
    segs.push(match lv(vals, live::MODE).map(|m| m as i32) {
        Some(1) => ("STILL (a track jump back each turn)".to_string(), C_FLOW),
        Some(2) => ("PAUSED: a CLV disc, no frame memory — black screen".to_string(), WARN),
        Some(3) => ("STILL from the frame memory — the disc plays on".to_string(), C_FLOW),
        Some(5) => ("STILL: the frame memory is empty — nothing played yet".to_string(), WARN),
        Some(4) => (scan, C_FLOW),
        Some(_) => ("PLAY".to_string(), C_FLOW),
        None => (["PLAY", "STILL", "SCAN"][prm.idx("mode").min(2)].to_string(), C_FLOW),
    });
    if let Some(f) = lv(vals, live::FRAME) {
        let f = f as f64;
        // (the disc's own count: CAV picture numbers, CLV time in seconds of 30 / 25 frames)
        let code = if !prm.on("vbi") {
            "no codes on the disc".to_string()
        } else if fg.cav {
            format!("picture {}", ld::picture_number(f as u64))
        } else {
            let (h, m, s, fr) = ld::clv_time(std, f as u64);
            format!("time {h}:{m:02}:{s:02}.{fr:02}")
        };
        segs.push((code, GREY));
    }
    segs.push(match lv(vals, live::HEARD).map(|h| h as i32) {
        Some(0) => ("sound muted".to_string(), GREY),
        Some(3) => ("sound: nothing takes it".to_string(), GREY),
        Some(2) => ("sound: digital (EFM, 16-bit PCM)".to_string(), C_AUDIO),
        Some(1) if lv(vals, live::CX) == Some(1.0) => ("sound: analog FM, CX".to_string(), C_AUDIO),
        Some(1) => ("sound: analog FM".to_string(), C_AUDIO),
        _ => ("not running".to_string(), GREY),
    });
    let y = r.center().y;
    let mut x = r.min.x + 8.0;
    for (k, (t, c)) in segs.into_iter().enumerate() {
        let sep = if k > 0 { Some(p.layout_no_wrap("  ·  ".into(), font.clone(), GREY)) } else { None };
        let g = p.layout_no_wrap(t, font.clone(), c);
        if x + sep.as_ref().map_or(0.0, |s| s.size().x) + g.size().x > r.max.x - 6.0 {
            break;
        }
        if let Some(s) = sep {
            let w = s.size().x;
            p.galley(Pos2::new(x, y - 0.5 * s.size().y), s, GREY);
            x += w;
        }
        let w = g.size().x;
        p.galley(Pos2::new(x, y - 0.5 * g.size().y), g, c);
        x += w;
    }
}

/// Draws the face behind the settings.
pub fn draw(_ui: &mut egui::Ui, p: &egui::Painter, _id: u32, node: &mut Node, vr: Rect, s: &Standard, vals: Option<&[f32]>) {
    let b = blocks(vr);
    let prm = node.params.clone();
    let fg = ld::figures(&prm, s);
    // ((v0.8.144) the module's own body colour: the patch bay's theme)
    p.rect_filled(vr, 4.0, super::theme::BODY);
    status(p, Rect::from_min_max(Pos2::new(vr.min.x + M + 4.0, vr.min.y + 4.0), Pos2::new(vr.max.x - M - 4.0, vr.min.y + 2.0 + STATUS_H)), &prm, &fg, vals, s);

    // ---- the chain: Video in → disc → condition → pickup → player → Video out
    let mid = |r: Rect| r.min.y + TITLE + 3.0 * LINE_H;
    let flow = Stroke::new(2.0, C_FLOW);
    let x_in = vr.min.x + 0.5 * M;
    let yin = mid(b.disc);
    p.line_segment([Pos2::new(x_in, vr.min.y - 4.0), Pos2::new(x_in, yin)], flow);
    arrow(p, Pos2::new(x_in, yin), Pos2::new(b.disc.min.x, yin), C_FLOW, 2.0);
    for (a, c) in [(b.disc, b.cond), (b.cond, b.pick), (b.pick, b.play)] {
        arrow(p, Pos2::new(a.max.x, mid(a)), Pos2::new(c.min.x, mid(c)), C_FLOW, 2.0);
    }
    let x_out = vr.max.x - 0.5 * M;
    p.line_segment([Pos2::new(b.play.max.x, mid(b.play)), Pos2::new(x_out, mid(b.play))], flow);
    p.line_segment([Pos2::new(x_out, mid(b.play)), Pos2::new(x_out, vr.min.y - 4.0)], flow);
    p.add(Shape::convex_polygon(
        vec![Pos2::new(x_out, vr.min.y - 6.0), Pos2::new(x_out - 4.0, vr.min.y + 1.0), Pos2::new(x_out + 4.0, vr.min.y + 1.0)],
        C_FLOW,
        Stroke::NONE,
    ));

    panel(p, b.disc, C_DISC, "DISC  ·  what was cut on it");
    panel(p, b.cond, C_COND, "CONDITION  ·  noise, defects");
    panel(p, b.pick, C_PICK, "PICKUP & SERVOS");
    panel(p, b.play, C_PLAY, "PLAYER");
}

/// (v0.8.129) The figures the face showed, for the inspector's Module tab: (heading?, text,
/// warning?) lines — the disc's speed and carriers, the C/N and the RF losses here, the optics
/// and the RF channel, the dropout compensator, the sound on the disc and what plays.
pub fn figures_text(prm: &ParamSet, s: &Standard, vals: Option<&[f32]>) -> Vec<(bool, String, bool)> {
    let fg = ld::figures(prm, s);
    let mut o: Vec<(bool, String, bool)> = Vec::new();
    let head = |o: &mut Vec<(bool, String, bool)>, t: &str| o.push((true, t.to_string(), false));
    let mhz = |f: f64| format!("{:.2}", f / 1e6);
    head(&mut o, "Disc");
    let side = if fg.cav { format!("{} a side, a frame a turn", hms(fg.side_s)) } else { format!("{} a side", hms(fg.side_s)) };
    o.push((false, format!("r {:.0} mm · {:.0} rpm · {:.2} frames a turn · {:.1} m/s along the track · {side}", 1000.0 * fg.radius, fg.rpm, fg.frames_rev, fg.v_lin), false));
    o.push((false, format!("video FM {} / {} / {} MHz (sync tip / blanking / peak white) · pitch 1.67 µm, 55 … 145 mm", mhz(fg.f_sync), mhz(fg.f_blank), mhz(fg.f_white)), false));
    head(&mut o, "Condition");
    let mut l = format!("C/N here {:.1} dB (30 kHz, at blanking)", fg.cnr_here);
    if let Some(d) = lv(vals, live::DROPS) {
        l += &format!(" · RF losses the dropout compensator sees: {:.0}/s", d);
    }
    o.push((false, l, false));
    head(&mut o, "Pickup & servos");
    o.push((false, format!("optical cut-off {:.1} MHz here · MTF: carrier {:.0} %, chroma sideband {:.0} %", fg.f_cut / 1e6, 100.0 * fg.mtf_blank, 100.0 * fg.mtf_chroma), false));
    o.push((false, format!("RF channel {:.1} … {:.1} MHz, video {:.1} MHz", fg.rf_lo / 1e6, fg.rf_hi / 1e6, fg.video_bw / 1e6), false));
    o.push((false, if prm.idx("tbc") == 0 { "analog servo: a little hue / position wander left".to_string() } else { "digital TBC: re-clocked, no wander".to_string() }, false));
    if !prm.on("eq") {
        o.push((false, "no RF equaliser: the upper sidebands weak".to_string(), true));
    }
    head(&mut o, "Player");
    let doc = if s.color == ntsc_core::standard::ColorSystem::Pal { "dropout compensator: the line 2H above, chroma inverted" } else { "dropout compensator: the line 2H above (hue kept)" };
    o.push((false, format!("{doc}; reacts to an RF loss of 0.3 µs on"), false));
    if let Some(d) = lv(vals, live::DROPS).filter(|&d| d > 0.0) {
        o.push((false, if prm.on("doc") { format!("concealing {:.0} RF losses a second", d) } else { format!("dropout compensator off: {:.0} RF losses a second seen", d) }, !prm.on("doc")));
    }
    head(&mut o, "Sound");
    let heard = lv(vals, live::HEARD);
    if fg.analog_audio {
        let cx = if prm.on("cx") { "CX on the disc (14 dB less hiss decoded)" } else { "no CX on the disc" };
        o.push((false, format!("analog: FM {:.3} / {:.3} MHz ±{:.0} kHz, 75 µs emphasis, {cx}", fg.f_audio[0] / 1e6, fg.f_audio[1] / 1e6, fg.audio_dev / 1e3), false));
    } else {
        o.push((false, "analog tracks: none (the EFM took their place)".to_string(), false));
    }
    o.push((false, if fg.digital { "digital: EFM 0–1.75 MHz, 16 bits, 20 kHz".to_string() } else { "no digital sound on the disc".to_string() }, false));
    let out = match heard {
        Some(0.0) => "out: muted (still / scan / pause)".to_string(),
        Some(3.0) => "out: nothing takes the sound (receiver at rest)".to_string(),
        Some(2.0) => "out: the digital sound".to_string(),
        Some(_) if lv(vals, live::CX) == Some(1.0) => "out: the analog tracks, CX-expanded".to_string(),
        Some(_) => "out: the analog tracks".to_string(),
        None => "out: (not running)".to_string(),
    };
    o.push((false, out, false));
    if fg.analog_audio && heard != Some(2.0) && prm.on("cx") != cx_decoding(prm) {
        o.push((false, if prm.on("cx") { "CX disc not decoded: compressed sound" } else { "decoding a disc without CX: pumping" }.to_string(), true));
    }
    o
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Every setting of the stage has its place on the face, inside its block, none
    /// overlapping, each with a caption.
    #[test]
    fn places_cover_every_setting() {
        let s = Standard::new(ntsc_core::standard::System::NtscM);
        let st = ntsc_core::stages::make("laserdisc", &s).unwrap();
        let ps = st.params();
        let face = Rect::from_min_size(Pos2::ZERO, Vec2::new(FACE_W, FACE_H));
        let cells = layout(face, ps);
        assert_eq!(cells.len(), ps.0.len(), "a setting with no place on the face");
        let b = blocks(face);
        let all = [b.disc, b.cond, b.pick, b.play];
        for (k, a) in cells.iter().enumerate() {
            assert!(face.contains_rect(a.1), "{} off the face", ps.0[a.0].key);
            let inner = if a.3 { a.1 } else { a.1.expand(LINE_IN - 1.0) };
            assert!(all.iter().any(|r| r.contains_rect(inner)), "{} out of its block", ps.0[a.0].key);
            assert!(short_label(ps.0[a.0].key).is_some(), "{}: no caption", ps.0[a.0].key);
            for c in &cells[k + 1..] {
                assert!(!a.1.shrink(1.0).intersects(c.1.shrink(1.0)), "{} and {} overlap", ps.0[a.0].key, ps.0[c.0].key);
            }
        }
    }
}
