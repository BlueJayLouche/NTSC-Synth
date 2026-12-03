//! (v0.8.116) The VCR's face: every setting on the module, along the signal chain.
//!
//! RECORD (format, speeds, record deck) → TAPE (its condition) → HEADS & TRACKING → PLAYBACK
//! (deck, chroma, picture); under them the tape's history and edits, the servos and time
//! base, the RF envelope off the heads down two fields (drag it sideways: the tracking
//! control, as on a deck) and the transport; at the bottom the sound and the recorded
//! spectrum (the colour-under and the FM luminance band against the playback RF channel).
//! (v0.8.117: the tape path and track drawings above the chain were removed, owner: "they
//! are useless and take up too much space".)
//!
//! The knobs and lines are the patch editor's own (`layout` places them). What is drawn comes
//! from the stage's own figures (`ntsc_core::stages::vcr::{figures, rf_envelope}`).

use super::catv_face::{arrow, panel};
use eframe::egui::{self, Align2, Color32, Pos2, Rect, Sense, Shape, Stroke, Vec2};
use ntsc_core::patch::Node;
use ntsc_core::stage::ParamSet;
use ntsc_core::stages::vcr;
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
// ((v0.8.124) a line taller: the decks' TV systems)
const H1: f32 = 304.0;
const H2: f32 = 236.0;
const H3: f32 = 216.0;
const GAP_Y: f32 = 22.0;
/// (v0.8.120) The status strip above the blocks: what the deck is doing now.
const STATUS_H: f32 = 20.0;
pub const FACE_H: f32 = 6.0 + STATUS_H + H1 + GAP_Y + H2 + GAP_Y + H3 + 6.0;

const C_REC: Color32 = Color32::from_rgb(255, 120, 110);
const C_TAPE: Color32 = Color32::from_rgb(210, 160, 110);
const C_HEAD: Color32 = Color32::from_rgb(120, 200, 255);
const C_PLAY: Color32 = Color32::from_rgb(150, 165, 255);
const C_TIME: Color32 = Color32::from_rgb(120, 220, 120);
const C_HIST: Color32 = Color32::from_rgb(200, 150, 255);
const C_AUDIO: Color32 = Color32::from_rgb(255, 200, 80);
const C_FLOW: Color32 = Color32::from_rgb(200, 205, 215);
const WARN: Color32 = Color32::from_rgb(255, 170, 60);
const BAD: Color32 = Color32::from_rgb(255, 95, 90);

struct Blocks {
    record: Rect,
    tape: Rect,
    heads: Rect,
    play: Rect,
    history: Rect,
    servo: Rect,
    rf: Rect,
    transport: Rect,
    audio: Rect,
    spectrum: Rect,
}

fn blocks(f: Rect) -> Blocks {
    let (x0, y0) = (f.min.x + M, f.min.y + 6.0 + STATUS_H);
    let col = |c: f32| x0 + c * (CW + GAP);
    let (y1, y2) = (y0, y0 + H1 + GAP_Y);
    let y3 = y2 + H2 + GAP_Y;
    let r = |x: f32, y: f32, w: f32, h: f32| Rect::from_min_size(Pos2::new(x, y), Vec2::new(w, h));
    let wide = 3.0 * CW + 2.0 * GAP;
    Blocks {
        record: r(col(0.0), y1, CW, H1),
        tape: r(col(1.0), y1, CW, H1),
        heads: r(col(2.0), y1, CW, H1),
        play: r(col(3.0), y1, CW, H1),
        history: r(col(0.0), y2, CW, H2),
        servo: r(col(1.0), y2, CW, H2),
        rf: r(col(2.0), y2, CW, H2),
        transport: r(col(3.0), y2, CW, H2),
        // (v0.8.119: the sound got two columns, the spectrum keeps two)
        audio: r(col(0.0), y3, 2.0 * CW + GAP, H3),
        spectrum: r(col(2.0), y3, wide - CW - GAP, H3),
    }
}

#[derive(Clone, Copy)]
enum At {
    /// (block, top below the title, column)
    Knob(u8, f32, u8),
    /// (block, line)
    Line(u8, f32),
    /// The same in a two-column block's second column.
    Knob2(u8, f32, u8),
    Line2(u8, f32),
}

/// (block: 0 record, 1 tape, 2 heads, 3 playback, 4 history, 5 servo / time base, 6 transport,
/// 7 audio)
const PLACES: &[(&str, At)] = &[
    // (v0.8.120: the record speed here, the playback speed and the heads under PLAYBACK)
    ("format", At::Line(0, 0.0)),
    ("rec_spd", At::Line(0, 1.0)),
    ("rec_deck", At::Line(0, 2.0)),
    ("rec_agc", At::Line(0, 3.0)),
    ("tape_colour", At::Line(0, 4.0)),
    ("fm_os", At::Line(0, 5.0)),
    // (v0.8.121) what it records from: composite, S-Video, component, RGB
    ("rec_input", At::Line(0, 6.0)),
    // (v0.8.124) the TV system each deck is built for
    ("rec_sys", At::Line(0, 7.0)),
    ("generations", At::Knob(0, 180.0, 0)),
    ("crease_pos", At::Line(1, 0.0)),
    ("cond_var", At::Line(1, 1.0)),
    ("wear", At::Knob(1, 50.0, 0)),
    ("crease", At::Knob(1, 50.0, 1)),
    ("crinkle", At::Knob(1, 50.0, 2)),
    ("mould", At::Knob(1, 50.0, 3)),
    ("age", At::Knob(1, 114.0, 0)),
    ("dropouts", At::Knob(1, 114.0, 1)),
    ("noise", At::Knob(1, 114.0, 2)),
    ("clog", At::Line(2, 0.0)),
    ("auto_track", At::Line(2, 1.0)),
    ("doc", At::Line(2, 2.0)),
    ("head_wear", At::Knob(2, 72.0, 0)),
    ("clog_rate", At::Knob(2, 72.0, 1)),
    ("tracking", At::Knob(2, 72.0, 2)),
    ("track_skew", At::Knob(2, 72.0, 3)),
    ("interchange", At::Knob(2, 136.0, 0)),
    ("path_res", At::Knob(2, 136.0, 1)),
    ("play_deck", At::Line(3, 0.0)),
    ("play_spd", At::Line(3, 1.0)),
    ("heads", At::Line(3, 2.0)),
    ("comb", At::Line(3, 3.0)),
    // (v0.8.121) the noise canceller every deck has; (v0.8.122) the line NR (the deck's own
    // HQ, off, manual), its amount and limiter (knobs)
    ("nc", At::Line(3, 4.0)),
    ("nr_mode", At::Line(3, 5.0)),
    ("play_sys", At::Line(3, 6.0)),
    ("sharp", At::Knob(3, 158.0, 0)),
    ("nr", At::Knob(3, 158.0, 1)),
    ("nr_thr", At::Knob(3, 158.0, 2)),
    ("apc_bw", At::Knob(3, 158.0, 3)),
    ("yc_delay", At::Knob(3, 222.0, 0)),
    ("edits", At::Line(4, 0.0)),
    ("erase", At::Knob(4, 28.0, 0)),
    ("reel_pos", At::Knob(4, 28.0, 1)),
    ("print_video", At::Knob(4, 28.0, 2)),
    ("print_frags", At::Knob(4, 28.0, 3)),
    ("edit_every", At::Knob(4, 92.0, 0)),
    ("blank_prob", At::Knob(4, 92.0, 1)),
    ("leader", At::Knob(4, 92.0, 2)),
    ("lockup", At::Line(5, 0.0)),
    ("lock_scale", At::Knob(5, 28.0, 0)),
    ("ctl_damage", At::Knob(5, 28.0, 1)),
    ("snag_rate", At::Knob(5, 28.0, 2)),
    ("snag_depth", At::Knob(5, 28.0, 3)),
    ("jitter", At::Knob(5, 92.0, 0)),
    ("wow", At::Knob(5, 92.0, 1)),
    ("skew", At::Knob(5, 92.0, 2)),
    ("switch", At::Knob(5, 92.0, 3)),
    ("flag", At::Knob(5, 156.0, 0)),
    ("tb_flutter", At::Knob(5, 156.0, 1)),
    ("mode", At::Line(6, 0.0)),
    ("search_speed", At::Knob(6, 28.0, 0)),
    ("pause_bar", At::Knob(6, 28.0, 1)),
    ("slow", At::Knob(6, 28.0, 2)),
    ("shuttle", At::Knob(6, 28.0, 3)),
    ("advance", At::Knob(6, 92.0, 0)),
    // (v0.8.119) the sound: output select, record level / ALC and the Hi-Fi channel on the
    // left; the linear track's transport, damage and print-through on the right (v0.8.120:
    // wow & flutter there too: a linear-track figure)
    ("audio", At::Line(7, 0.0)),
    ("audio_alc", At::Line(7, 1.0)),
    ("audio_level", At::Knob(7, 48.0, 0)),
    ("audio_noise", At::Knob(7, 48.0, 1)),
    ("hifi_sw", At::Knob(7, 48.0, 2)),
    ("audio_az", At::Knob2(7, 0.0, 0)),
    ("audio_clog", At::Knob2(7, 0.0, 1)),
    ("audio_drops", At::Knob2(7, 0.0, 2)),
    ("print", At::Knob2(7, 64.0, 0)),
    ("print_asym", At::Knob2(7, 64.0, 1)),
    ("audio_wf", At::Knob2(7, 64.0, 2)),
    ("print_store", At::Line2(7, 6.0)),
    ("print_pre", At::Line2(7, 7.0)),
];

fn block_of(b: &Blocks, k: u8) -> Rect {
    match k {
        0 => b.record,
        1 => b.tape,
        2 => b.heads,
        3 => b.play,
        4 => b.history,
        5 => b.servo,
        6 => b.transport,
        _ => b.audio,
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
            At::Knob(k, top, c) | At::Knob2(k, top, c) => {
                let r = block_of(&b, k);
                let x0 = r.min.x + if matches!(at, At::Knob2(..)) { CW + GAP } else { 0.0 };
                let cell = Rect::from_min_size(Pos2::new(x0 + c as f32 * CELL_W, r.min.y + TITLE + top), Vec2::new(CELL_W, CELL_H));
                out.push((i, cell, cell.min + Vec2::new(7.0, 7.0), true));
            }
            At::Line(k, n) | At::Line2(k, n) => {
                let r = block_of(&b, k);
                let x0 = r.min.x + if matches!(at, At::Line2(..)) { CW + GAP } else { 0.0 };
                let cell = Rect::from_min_size(Pos2::new(x0 + LINE_IN, r.min.y + TITLE + 2.0 + n * LINE_H), Vec2::new(CW - 2.0 * LINE_IN, LINE_H));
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
        "rec_spd" => "Rec speed",
        "play_spd" => "Play speed",
        "heads" => "Heads",
        "rec_deck" => "Rec deck",
        "rec_agc" => "Rec AGC",
        "rec_input" => "Input",
        "rec_sys" => "Deck's TV",
        "play_sys" => "Deck's TV",
        "tape_colour" => "Tape colour",
        "generations" => "Generations",
        "crease_pos" => "Crease at",
        "cond_var" => "Condition varies along the tape",
        "wear" => "Shedding",
        "crease" => "Crease",
        "crinkle" => "Crinkle",
        "mould" => "Mould",
        "age" => "Age",
        "dropouts" => "Dropouts",
        "noise" => "Noise",
        "clog" => "Clogged",
        "auto_track" => "Auto tracking",
        "doc" => "Dropout compensator (1H)",
        "head_wear" => "Head wear",
        "clog_rate" => "Clogs",
        "tracking" => "Tracking",
        "track_skew" => "Linearity",
        "interchange" => "Interchange",
        "path_res" => "Path err.",
        "play_deck" => "Play deck",
        "comb" => "Chroma comb (crosstalk)",
        "fm_os" => "FM oversampling",
        "sharp" => "Sharpness",
        "nc" => "Noise canceller (luma)",
        "nr_mode" => "Line NR",
        "nr" => "NR amount",
        "nr_thr" => "NR limiter",
        "apc_bw" => "APC loop",
        "yc_delay" => "Y/C delay",
        "edits" => "Edits",
        "erase" => "Old left",
        "reel_pos" => "Reel pos.",
        "print_video" => "Pic. ghost",
        "print_frags" => "Fragments",
        "edit_every" => "Edit every",
        "blank_prob" => "Blank gaps",
        "leader" => "Leader",
        "lockup" => "Servo lock-up at play start",
        "lock_scale" => "Lock-up",
        "ctl_damage" => "CTL drops",
        "snag_rate" => "Snags",
        "snag_depth" => "Snag depth",
        "jitter" => "Jitter",
        "wow" => "Wow",
        "skew" => "A/B skew",
        "switch" => "Head switch",
        "flag" => "Flagging",
        "tb_flutter" => "Flutter",
        "mode" => "Transport",
        "search_speed" => "Search ×",
        "pause_bar" => "Still bar",
        "slow" => "Slow",
        "shuttle" => "Shuttle",
        "advance" => "Advance",
        "audio" => "Sound out",
        "audio_alc" => "Record ALC (automatic level)",
        "audio_level" => "Rec level",
        "hifi_sw" => "Sw. point",
        "print_store" => "Stored",
        "print_pre" => "Pre-echo (output a reel turn late)",
        "audio_wf" => "Wow&flutter",
        "audio_noise" => "Hiss",
        "audio_az" => "Azimuth",
        "audio_clog" => "Head clog",
        "audio_drops" => "Drop-outs",
        "print" => "Print echo",
        "print_asym" => "Louder by",
        _ => return None,
    })
}

/// A knob's value in words where the number alone would mislead (off settings).
pub fn value_text(key: &str, v: f32) -> Option<String> {
    match key {
        "print" | "print_video" if v <= -79.9 => Some("off".into()),
        "erase" | "wear" | "crease" | "crinkle" | "mould" | "age" | "head_wear" | "audio_clog" if v <= 0.0 => Some("none".into()),
        // (v0.8.119) the record and playback decks' own difference still applies
        "hifi_sw" if v <= 0.0 => Some("decks".into()),
        "dropouts" | "clog_rate" | "ctl_damage" | "snag_rate" | "audio_drops" if v <= 0.0 => Some("none".into()),
        "nr" if v <= 0.0 => Some("off".into()),
        // (v0.8.122) the limiter in millivolts, as the circuits' figures
        "nr_thr" => Some(format!("{:.0} mV", 1000.0 * v)),
        // (v0.8.117) the knob's centre: the deck's own enhancement
        "sharp" if v.abs() < 0.005 => Some("deck".into()),
        "generations" | "print_frags" | "search_speed" => Some(format!("{}", v.round() as i64)),
        _ => None,
    }
}

/// (v0.8.120) A choice field's text where the list's own words would mislead: the speeds by
/// the format's names (VHS / S-VHS SP · LP · EP, Betamax Beta I · II · III, Video8 SP · LP,
/// U-matic one speed); a speed the format lacks shows the one it plays ("LP (no EP)").
/// (v0.8.122) `vals`: the stage's live values — Auto's input says which jacks it records from.
pub fn choice_text(key: &str, idx: usize, prm: &ParamSet, vals: Option<&[f32]>) -> Option<String> {
    let names: &[&str] = match prm.idx("format") {
        2 => &["Beta I", "Beta II", "Beta III"],
        3 => &["one speed"],
        4 => &["SP", "LP"],
        _ => &["SP", "LP", "EP"],
    };
    let name = |k: usize| match names.get(k) {
        Some(n) => n.to_string(),
        // (the UI font has no arrow)
        None => format!("{} (no {})", names[names.len() - 1], ["SP", "LP", "EP"][k.min(2)]),
    };
    match key {
        // (the list's first entry, shorter on the face)
        "tape_colour" if idx == 0 => Some("as the standard".into()),
        "rec_input" if idx == 0 => Some(match vals.and_then(|v| v.get(vcr::live::INPUT)).copied() {
            Some(i) => format!("auto: {}", ["composite", "S-Video", "component", "RGB"][(i.max(0.0) as usize).min(3)]),
            None => "auto (the jacks patched)".into(),
        }),
        // (v0.8.122) the line NR: what the deck's own is on this format
        "nr_mode" => Some(match idx {
            0 if prm.idx("format") <= 1 => "deck's own (HQ)".into(),
            0 => "deck's own (none)".into(),
            1 => "off (Edit switch)".into(),
            _ => "manual".into(),
        }),
        // (shorter than the list's: the face's line is narrow)
        "crease_pos" => Some(["bottom edge (CTL)", "top edge (audio)"][idx.min(1)].into()),
        "rec_spd" => Some(name(idx)),
        // (v0.8.124) the decks' TV systems, short
        "rec_sys" | "play_sys" => Some(
            match idx {
                0 if key == "rec_sys" => "as the signal",
                0 => "as the record deck",
                k => ["NTSC 525/60", "PAL 625/50", "SECAM 625/50", "PAL-M 525/60", "PAL-N 625/50"][(k - 1).min(4)],
            }
            .into(),
        ),
        "play_spd" if idx == 0 => Some("as recorded".into()),
        "play_spd" => Some(name(idx - 1)),
        _ => None,
    }
}

/// (v0.8.120) The settings the deck's current state does not use (drawn dimmed, `dim`):
/// the transport knobs of the other modes, the still bar on a 4-head deck, the linear track's
/// settings while Hi-Fi plays (or none), the Hi-Fi's while it does not, the whole sound when
/// none is made, "Old left" with no old recording patched in.
fn inactive(prm: &ParamSet, fg: &vcr::Figures, vals: Option<&[f32]>) -> Vec<&'static str> {
    let mut v = Vec::new();
    let mode = prm.idx("mode");
    if !matches!(mode, 2 | 3) {
        v.push("search_speed");
    }
    if !matches!(mode, 1 | 5) || fg.heads4 {
        v.push("pause_bar");
    }
    if mode != 4 {
        v.push("slow");
    }
    if mode != 6 {
        v.push("shuttle");
    }
    if mode != 5 {
        v.push("advance");
    }
    let live = |k: usize| vals.and_then(|x| x.get(k)).copied();
    let heard = live(vcr::live::HEARD);
    if heard == Some(-1.0) {
        v.extend(["audio", "audio_alc", "audio_level", "audio_noise", "hifi_sw", "audio_wf", "audio_az", "audio_clog", "audio_drops", "print", "print_asym"]);
    } else {
        let lin = match heard {
            Some(h) => h == 1.0 || h == 3.0,
            None => fg.lin_tracks > 0 && (!fg.hifi || prm.idx("audio") == 3),
        };
        let hifi = match heard {
            Some(h) => h >= 2.0,
            None => fg.hifi,
        };
        if !lin {
            v.extend(["audio_wf", "audio_az", "audio_clog", "audio_drops", "print", "print_asym"]);
        }
        if !hifi {
            v.push("hifi_sw");
        }
    }
    // the print-through store / pre-echo: for the sound's echo and the picture's ghost
    let echo = v.contains(&"print") || prm.get("print") <= -79.9;
    if echo && prm.get("print_video") <= -79.9 {
        v.extend(["print_store", "print_pre"]);
    }
    if live(vcr::live::OLD_IN) == Some(0.0) {
        v.push("erase");
    }
    // (v0.8.122) the line NR's amount unless set by hand; its limiter with no NR in effect
    if prm.idx("nr_mode") != 2 {
        v.push("nr");
    }
    if fg.nr <= 0.0 {
        v.push("nr_thr");
    }
    // the chroma comb on a tape whose colour has none (MESECAM, SECAM ÷4, NTSC-4.43, U-matic)
    if !fg.comb {
        v.push("comb");
    }
    // the sound settings while nothing is heard (search, still: muted)
    if heard == Some(0.0) {
        v.extend(["audio", "audio_alc", "audio_level", "audio_noise", "hifi_sw"]);
    }
    v
}

/// (v0.8.120) Dims the settings the deck's state does not use (after the knobs are drawn; they
/// still work).
pub fn dim(p: &egui::Painter, _vr: Rect, prm: &ParamSet, s: &Standard, vals: Option<&[f32]>, cells: &[(usize, Rect, Pos2, bool)]) {
    let fg = vcr::figures(prm, s);
    let off = inactive(prm, &fg, vals);
    for &(pi, cell, _, _) in cells {
        if prm.0.get(pi).is_some_and(|q| off.contains(&q.key)) {
            p.rect_filled(cell.shrink(1.0), 3.0, Color32::from_rgba_unmultiplied(18, 19, 21, 175));
        }
    }
}

/// (v0.8.120) The status strip: what the deck does now (the stage's live values; the
/// settings alone when it is not running).
fn status(p: &egui::Painter, r: Rect, prm: &ParamSet, fg: &vcr::Figures, vals: Option<&[f32]>, std: &Standard) {
    p.rect_filled(r, 3.0, Color32::from_rgb(14, 18, 16));
    let font = super::theme::face(10.5);
    let (grey, ok) = (Color32::from_gray(150), Color32::from_rgb(120, 230, 140));
    let names = ["SP", "LP", "EP"];
    let mut segs: Vec<(String, Color32)> = Vec::new();
    let tr = match prm.idx("mode") {
        1 => "STILL".to_string(),
        2 => format!("SEARCH ×{}", prm.get("search_speed").round()),
        3 => format!("REVERSE ×{}", prm.get("search_speed").round()),
        4 => format!("SLOW {:.2}×", prm.get("slow")),
        5 => "FRAME ADVANCE".to_string(),
        6 => format!("SHUTTLE {:+.1}×", prm.get("shuttle")),
        _ if fg.speed != fg.rec_speed => format!("PLAY at {} (recorded {})", names[fg.speed.min(2)], names[fg.rec_speed.min(2)]),
        _ => "PLAY".to_string(),
    };
    segs.push((tr, C_FLOW));
    // (v0.8.124) a deck built for another TV system than the signal's / the tape's: what that
    // does (DECISIONS 338), right after the transport
    let sys = vcr::Systems::new(prm.idx("rec_sys"), prm.idx("play_sys"), std);
    let name = |k: usize| ["NTSC", "PAL", "SECAM", "PAL-M", "PAL-N"][(k.max(1) - 1).min(4)];
    if !sys.rec_lock {
        segs.push((format!("{} record deck: its drum cannot lock to this signal, no colour", name(prm.idx("rec_sys"))), WARN));
    } else if !sys.rec_colour {
        segs.push((format!("{} record deck: another colour system, no colour", name(prm.idx("rec_sys"))), WARN));
    }
    if sys.r != 1.0 {
        segs.push((format!("{} playback deck: the tape plays {:.2}× fast, no colour", name(prm.idx("play_sys")), sys.r), WARN));
    } else if !sys.play_colour {
        segs.push((format!("{} playback deck: another colour system, no colour", name(prm.idx("play_sys"))), WARN));
    }
    // (v0.8.121) what it records from; (v0.8.122) its jacks first when they are wrong (the
    // strip drops what does not fit at its end), and what a real deck of the format had
    if let Some(i) = vals.and_then(|x| x.get(vcr::live::INPUT)).copied() {
        let i = (i.max(0.0) as usize).min(3);
        let name = ["composite in", "S-Video in", "component in", "RGB in"][i];
        let bad = match vals.and_then(|x| x.get(vcr::live::IN_STATE)).copied().unwrap_or(0.0) as i32 {
            1 => Some(["", "S-Video in: nothing patched — it records black", "component in: nothing patched — it records black", "RGB in: nothing patched — it records black"][i]),
            2 => Some(["", "S-Video in: C not patched — black and white", "component in: Pb / Pr not all patched", "RGB in: R / B not both patched"][i]),
            3 => Some(["", "", "component in: no sync on Y", "RGB in: no sync on G (the deck needs it)"][i]),
            _ => None,
        };
        match bad {
            Some(t) => segs.insert(0, (t.into(), Color32::from_rgb(255, 110, 90))),
            None => segs.push((name.into(), grey)),
        }
        // (the jack a deck of this format had: S-Video on S-VHS; component / RGB on none of
        // these formats' decks — the deck's transcoder stands in)
        let note = match (i, fg.format) {
            (1, f) if f != 1 => Some("S jack: S-VHS decks had one, this format's did not"),
            (2 | 3, _) => Some("no deck of this format records component / RGB: transcoded"),
            _ => None,
        };
        if let Some(t) = note {
            segs.push((t.into(), grey));
        }
    }
    segs.push((if fg.heads4 { "4 heads" } else { "2 heads" }.into(), grey));
    let live = |k: usize| vals.and_then(|x| x.get(k)).copied();
    match vals {
        None => segs.push(("not running".into(), grey)),
        Some(_) => {
            if live(vcr::live::LOCKED) == Some(1.0) {
                segs.push(("servos locked".into(), ok));
            } else {
                segs.push(("servos locking".into(), WARN));
            }
            let snd = match live(vcr::live::HEARD).unwrap_or(0.0) as i32 {
                -1 => ("no sound made: nothing takes Audio out".to_string(), grey),
                1 => (format!("sound: linear track{}", if fg.lin_tracks == 2 { "s" } else { "" }), C_AUDIO),
                2 => (if fg.lin_tracks == 0 { "sound: AFM" } else { "sound: Hi-Fi" }.to_string(), C_AUDIO),
                3 => ("sound: Hi-Fi + linear".to_string(), C_AUDIO),
                _ => ("sound: none (muted / no carrier)".to_string(), grey),
            };
            segs.push(snd);
            if prm.get("erase") > 0.0 {
                if live(vcr::live::OLD_IN) == Some(1.0) {
                    segs.push(("old recording under it".into(), grey));
                } else {
                    segs.push(("Old left: no old recording patched in".into(), WARN));
                }
            }
            if let Some(l) = live(vcr::live::LOOP).filter(|&l| l >= 0.0) {
                segs.push((format!("tape loop {:.0} %", 100.0 * l), grey));
            }
        }
    }
    let y = r.center().y;
    let mut x = r.min.x + 8.0;
    for (k, (t, c)) in segs.into_iter().enumerate() {
        // ((v0.8.122) the separator only with an item that fits after it)
        let sep = if k > 0 { Some(p.layout_no_wrap("  ·  ".into(), font.clone(), grey)) } else { None };
        let g = p.layout_no_wrap(t, font.clone(), c);
        if x + sep.as_ref().map_or(0.0, |s| s.size().x) + g.size().x > r.max.x - 6.0 {
            break;
        }
        if let Some(s) = sep {
            let w = s.size().x;
            p.galley(Pos2::new(x, y - 0.5 * s.size().y), s, grey);
            x += w;
        }
        let w = g.size().x;
        p.galley(Pos2::new(x, y - 0.5 * g.size().y), g, c);
        x += w;
    }
}

/// The transport's tape speed in words (the tape path's caption).
fn transport_text(prm: &ParamSet, fg: &vcr::Figures) -> String {
    match prm.idx("mode") {
        1 => "Still: tape stopped, the drum spinning".into(),
        2 => format!("Search: tape at {}×", prm.get("search_speed").round()),
        3 => format!("Reverse search: tape at −{}×", prm.get("search_speed").round()),
        4 => format!("Slow motion: tape at {:.2}×", prm.get("slow")),
        5 => format!("Frame advance every {:.1} s", prm.get("advance")),
        6 => format!("Shuttle: tape at {:+.1}×", prm.get("shuttle")),
        _ if fg.speed != fg.rec_speed => format!("Tape speed: {:.2}× of the recording's", (fg.rec_speed + 1) as f64 / (fg.speed + 1) as f64),
        _ => format!("Tape speed: 1.0× ({:.2} cm/s)", fg.v_tape * 100.0),
    }
}

/// Draws the face behind the settings and runs its drag (the RF envelope: tracking).
pub fn draw(ui: &mut egui::Ui, p: &egui::Painter, id: u32, node: &mut Node, vr: Rect, s: &Standard, vals: Option<&[f32]>) {
    let b = blocks(vr);
    // ((v0.8.159) the settings borrowed, the figures worked out once and handed down: until
    // v0.8.158 the settings were cloned and `rf_graph` worked the figures out twice more from
    // the same settings — its tracking drag, the only change, now written at the end, after
    // every use, as the clone made it)
    let prm = &node.params;
    let fg = vcr::figures(prm, s);
    // ((v0.8.144) the module's own body colour: the patch bay's theme)
    p.rect_filled(vr, 4.0, super::theme::BODY);
    // (v0.8.120) what the deck is doing now, between the input and output lines
    status(p, Rect::from_min_max(Pos2::new(vr.min.x + M + 4.0, vr.min.y + 4.0), Pos2::new(vr.max.x - M - 4.0, vr.min.y + 2.0 + STATUS_H)), prm, &fg, vals, s);

    // ---- the chain: Video in → record → tape → heads → playback → Video out
    let mid = |r: Rect| r.min.y + TITLE + 9.0 * LINE_H * 0.5;
    let flow = Stroke::new(2.0, C_FLOW);
    let x_in = vr.min.x + 0.5 * M;
    let yin = mid(b.record);
    p.line_segment([Pos2::new(x_in, vr.min.y - 4.0), Pos2::new(x_in, yin)], flow);
    arrow(p, Pos2::new(x_in, yin), Pos2::new(b.record.min.x, yin), C_FLOW, 2.0);
    for (a, c) in [(b.record, b.tape), (b.tape, b.heads), (b.heads, b.play)] {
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
    // (the RF the heads read goes to the envelope; the sound rides the same tape)
    p.extend(Shape::dashed_line(&[Pos2::new(b.heads.center().x, b.heads.max.y), Pos2::new(b.rf.center().x, b.rf.min.y)], Stroke::new(1.5, C_HEAD.gamma_multiply(0.7)), 4.0, 3.0));

    panel(p, b.record, C_REC, "RECORD  ·  format, deck");
    panel(p, b.tape, C_TAPE, "TAPE  ·  condition");
    panel(p, b.heads, C_HEAD, "HEADS & TRACKING");
    panel(p, b.play, C_PLAY, "PLAYBACK  ·  deck, chroma, picture");
    panel(p, b.history, C_HIST, "TAPE HISTORY  ·  edits, print-through");
    panel(p, b.servo, C_TIME, "SERVOS & TIME BASE");
    panel(p, b.rf, C_HEAD, "RF ENVELOPE  ·  heads A, B");
    panel(p, b.transport, C_FLOW, "TRANSPORT");
    panel(p, b.audio, C_AUDIO, "SOUND");
    panel(p, b.spectrum, C_REC, "RECORDED SPECTRUM  ·  MHz  ·  and the playback RF channel");

    let small = super::theme::face(9.5);
    let grey = Color32::from_gray(185);
    {
        // what the format records at these speeds, beside Generations
        // ((v0.8.124) Generations a line lower: the record deck's TV system above it)
        let t = Pos2::new(b.record.min.x + CELL_W + 6.0, b.record.min.y + TITLE + 180.0 + 4.0);
        let lines = [
            format!("FM {:.1}–{:.1} MHz · CU {:.0} kHz", fg.f_tip / 1e6, fg.f_white / 1e6, fg.f_cu / 1e3),
            format!("writing {:.2} m/s · tape {:.2} cm/s", fg.v_write, fg.v_tape * 100.0),
            format!("tracks {:.0} µm, azimuth {}", fg.pitch_um, if fg.guard_band { "none (guard bands)".to_string() } else { format!("±{:.0}°", fg.azimuth_deg / 2.0) }),
            format!("luma {:.1} MHz · audio {:.0} kHz", fg.luma_bw / 1e6, if fg.hifi { 20.0 } else { fg.audio_bw / 1e3 }),
        ];
        // ((v0.8.144) each line fitted to the panel: the monospaced text ran past its edge)
        let room = b.record.max.x - 4.0 - t.x;
        for (k, l) in lines.iter().enumerate() {
            super::theme::say(p, t + Vec2::new(0.0, 12.5 * k as f32), Align2::LEFT_TOP, l, 9.5, room, grey);
        }
    }
    {
        // playback: the decks and what the deck does with the chroma (beside Chroma delay)
        // (v0.8.120: from the decks and the tape's colour system)
        // ((v0.8.124) the knobs a line lower: the playback deck's TV system above them)
        let t = Pos2::new(b.play.min.x + CELL_W + 6.0, b.play.min.y + TITLE + 222.0 + 4.0);
        let (c1, c2) = if fg.secam4 {
            ("SECAM ÷4: the FM colour divided".to_string(), "by four, multiplied back".to_string())
        } else if !fg.comb && s.color == ntsc_core::standard::ColorSystem::Secam {
            // (v0.8.122) MESECAM: no burst to lock to, no comb
            ("colour-under up-converted".to_string(), "(MESECAM: FM colour, no comb)".to_string())
        } else if fg.play_tbc {
            ("colour-under up-converted,".to_string(), "APC-locked; built-in TBC".to_string())
        } else {
            ("colour-under up-converted,".to_string(), "APC-locked to the burst".to_string())
        };
        let lines = [format!("plays: {}", fg.play_deck), format!("recorded: {}", fg.rec_deck), c1, c2];
        let room = b.play.max.x - 4.0 - t.x;
        for (k, l) in lines.iter().enumerate() {
            super::theme::say(p, t + Vec2::new(0.0, 13.0 * k as f32), Align2::LEFT_TOP, l, 9.5, room, grey);
        }
    }
    {
        // the tape's condition in words
        let t = Pos2::new(b.tape.min.x + 8.0, b.tape.min.y + TITLE + 178.0 + 6.0);
        let room = b.tape.max.x - 4.0 - t.x;
        for (k, l) in ["worn, creased, crinkled tape: dropouts,", "noise bands, tracking wander"].iter().enumerate() {
            super::theme::say(p, t + Vec2::new(0.0, 12.0 * k as f32), Align2::LEFT_TOP, l, 9.5, room, Color32::from_gray(150));
        }
    }
    {
        // the transport's caption under its knobs
        let t = Pos2::new(b.transport.min.x + 8.0, b.transport.min.y + TITLE + 160.0);
        let room = b.transport.max.x - 4.0 - t.x;
        let tt = transport_text(prm, &fg);
        super::theme::say(p, t, Align2::LEFT_TOP, &tt, 9.5, room, C_FLOW);
        // (v0.8.120: the heads that play, the deck's own or forced)
        let note = if fg.heads4 { "4 heads: clean still / search" } else { "2 heads: noise bars in still / search" };
        super::theme::say(p, t + Vec2::new(0.0, 13.0), Align2::LEFT_TOP, note, 9.5, room, Color32::from_gray(150));
        if matches!(prm.idx("mode"), 2 | 3 | 4 | 6) {
            // (the stage records the live input: no tape ahead, a short loop behind)
            let live = "live input: replays the last ~40 fields";
            super::theme::say(p, t + Vec2::new(0.0, 26.0), Align2::LEFT_TOP, live, 9.5, room, Color32::from_gray(150));
        }
    }
    {
        // the sound: what the tracks are and what the output select plays (under its knobs)
        let t = Pos2::new(b.audio.min.x + 8.0, b.audio.min.y + TITLE + 48.0 + CELL_H + 6.0);
        // ((v0.8.122) a line wider than the column breaks at its last ", " that fits: Betamax's
        // four Hi-Fi carriers ran into the Print echo knob)
        let max_w = CW - 16.0;
        let mut k = 0usize;
        for (l, hi) in sound_text(prm, &fg, vals.and_then(|v| v.get(vcr::live::HEARD)).copied()) {
            let c = if hi { C_AUDIO.gamma_multiply(0.95) } else { grey };
            let mut rest = l.as_str();
            while !rest.is_empty() {
                let fits = |t: &str| p.layout_no_wrap(t.to_string(), small.clone(), c).size().x <= max_w;
                // ((v0.8.144) no ", " that fits: the last space that does — "out: Hi-Fi; the linear
                // track when its carrier goes" has none, and ran into the knobs beside it)
                let cut = if fits(rest) {
                    rest.len()
                } else {
                    rest.match_indices(", ")
                        .map(|(i, _)| i + 1)
                        .filter(|&i| fits(&rest[..i]))
                        .last()
                        .or_else(|| rest.match_indices(' ').map(|(i, _)| i).filter(|&i| i > 0 && fits(&rest[..i])).next_back())
                        .unwrap_or(rest.len())
                };
                p.text(t + Vec2::new(0.0, 12.5 * k as f32), Align2::LEFT_TOP, rest[..cut].trim(), small.clone(), c);
                rest = rest[cut..].trim_start();
                k += 1;
            }
        }
        // the linear track's column
        let t = Pos2::new(b.audio.min.x + CW + GAP + 3.0 * CELL_W + 4.0, b.audio.min.y + TITLE + 8.0);
        let lin = if fg.lin_tracks == 0 { "no linear\ntrack".to_string() } else { format!("LINEAR\nTRACK{}", if fg.lin_tracks == 2 { "S" } else { "" }) };
        for (k, l) in lin.lines().enumerate() {
            p.text(t + Vec2::new(0.0, 12.0 * k as f32), Align2::LEFT_TOP, l, small.clone(), C_AUDIO.gamma_multiply(0.7));
        }
        // (v0.8.120) why its settings are dimmed
        let heard = vals.and_then(|v| v.get(vcr::live::HEARD)).copied();
        let why = match heard {
            Some(h) if h < 0.0 => Some("not made"),
            Some(h) if h == 2.0 => Some("not heard:\nHi-Fi plays"),
            Some(h) if h == 0.0 => Some("muted"),
            None if fg.hifi && prm.idx("audio") != 3 && fg.lin_tracks > 0 => Some("not heard:\nHi-Fi plays"),
            _ => None,
        };
        if let Some(w) = why {
            for (k, l) in w.lines().enumerate() {
                p.text(t + Vec2::new(0.0, 28.0 + 12.0 * k as f32), Align2::LEFT_TOP, l, small.clone(), Color32::from_gray(150));
            }
        }
    }
    let tracking = rf_graph(ui, p, id, prm, &fg, b.rf, s, vals.and_then(|v| v.get(vcr::live::HEARD)).copied());
    // (v0.8.120) the RF channel's edge as the stage has it (the settings' when not running)
    let fac = vals.and_then(|v| v.get(vcr::live::RF_FAC)).copied().filter(|&f| f > 0.0).map_or_else(|| vcr::rf_factor(prm), |f| f as f64);
    spectrum(p, b.spectrum, &fg, fac);
    if let Some(v) = tracking {
        node.params.set("tracking", v);
    }
}

/// (v0.8.119) The sound in words: the tracks the format has, what the tape carries, what the
/// output select plays (bright: what is heard).
/// ((v0.8.122) `heard`: the stage's live "what is heard" — muted in search / still, nothing
/// is bright)
fn sound_text(prm: &ParamSet, fg: &vcr::Figures, heard: Option<f32>) -> Vec<(String, bool)> {
    let mhz = mhz1;
    let (hifi_lit, lin_lit) = match heard {
        Some(h) => (h >= 2.0, h == 1.0 || h == 3.0),
        None => (fg.hifi, !fg.hifi || prm.idx("audio") == 3),
    };
    let mut v = Vec::new();
    let has_afm = fg.afm[0][0] > 0.0;
    if has_afm {
        let car = if fg.lin_tracks == 0 {
            format!("AFM {} MHz (L+R){}", mhz(fg.afm[0][0]), if fg.stereo { format!(", {} MHz (L−R)", mhz(fg.afm[0][1])) } else { String::new() })
        } else if (fg.afm[0][0] - fg.afm[1][0]).abs() > 1.0 {
            format!("Hi-Fi: A {} / {}, B {} / {} MHz", mhz(fg.afm[0][0]), mhz(fg.afm[0][1]), mhz(fg.afm[1][0]), mhz(fg.afm[1][1]))
        } else {
            format!("Hi-Fi: L {} / R {} MHz", mhz(fg.afm[0][0]), mhz(fg.afm[0][1]))
        };
        let nr = if fg.afm_nr { ", 2:1 compander" } else { ", no compander" };
        v.push((format!("{car} ±{:.0} kHz{nr}", fg.afm_dev / 1e3), hifi_lit));
        if !fg.hifi_rec {
            v.push(("(the record deck has no Hi-Fi: not on this tape)".into(), false));
        }
    }
    if fg.lin_tracks > 0 {
        let what = if fg.lin_tracks == 2 { "two linear tracks" } else { "linear track (mono)" };
        v.push((format!("{what}: {:.1} kHz, S/N {:.0} dB", fg.audio_bw / 1e3, fg.audio_snr - prm.get("audio_noise") as f64), lin_lit));
    }
    let out = match prm.idx("audio") {
        _ if fg.lin_tracks == 0 => "plays its AFM; no carrier: silence",
        _ if !has_afm => "plays the linear tracks",
        0 => "out: the linear track",
        2 => "out: Hi-Fi only (muted without carrier)",
        3 => "out: Hi-Fi + linear mixed",
        _ => "out: Hi-Fi; the linear track when its carrier goes",
    };
    v.push((out.into(), false));
    v
}

/// The RF envelope off the heads down two fields (head A, then B), as a service scope shows
/// it, from the stage's geometry (`vcr::rf_envelope`); the tracking meter (its mean, dB).
/// Drag sideways: the tracking control.
/// ((v0.8.159) the settings `prm` and their figures `fg` from `draw`; the tracking the drag
/// sets returned, for `draw` to write)
#[allow(clippy::too_many_arguments)]
fn rf_graph(ui: &mut egui::Ui, p: &egui::Painter, id: u32, prm: &ParamSet, fg: &vcr::Figures, r: Rect, s: &Standard, heard: Option<f32>) -> Option<f32> {
    let pr = Rect::from_min_max(r.min + Vec2::new(8.0, TITLE + 22.0), r.max - Vec2::new(8.0, 40.0));
    p.rect_filled(pr, 2.0, Color32::from_rgb(20, 24, 22));
    let n = 60;
    let env = vcr::rf_envelope(prm, s, n);
    let cy = pr.center().y;
    let half = pr.height() * 0.46;
    let w2 = pr.width() * 0.5;
    for (k, e) in env.iter().enumerate() {
        let x0 = pr.min.x + w2 * k as f32;
        let mut top = Vec::with_capacity(n);
        let mut bot = Vec::with_capacity(n);
        for (i, &g) in e.iter().enumerate() {
            let x = x0 + w2 * (i as f32 + 0.5) / n as f32;
            top.push(Pos2::new(x, cy - half * g.clamp(0.0, 1.2)));
            bot.push(Pos2::new(x, cy + half * g.clamp(0.0, 1.2)));
        }
        let c = Color32::from_rgb(120, 230, 140);
        // (the band between: the FM carrier itself, as the scope draws it)
        let mut mesh = egui::Mesh::default();
        let fc = Color32::from_rgba_unmultiplied(120, 230, 140, 46);
        for (i, (t, b)) in top.iter().zip(&bot).enumerate() {
            mesh.colored_vertex(*t, fc);
            mesh.colored_vertex(*b, fc);
            if i > 0 {
                let a = 2 * i as u32;
                mesh.add_triangle(a - 2, a - 1, a);
                mesh.add_triangle(a - 1, a + 1, a);
            }
        }
        p.add(Shape::mesh(mesh));
        p.add(Shape::line(top, Stroke::new(1.4, c)));
        p.add(Shape::line(bot, Stroke::new(1.4, c)));
        p.text(Pos2::new(x0 + w2 * 0.5, pr.max.y + 2.0), Align2::CENTER_TOP, if k == 0 { "head A" } else { "head B" }, super::theme::face(9.0), Color32::from_gray(170));
    }
    p.line_segment([Pos2::new(pr.center().x, pr.min.y), Pos2::new(pr.center().x, pr.max.y)], Stroke::new(0.8, Color32::from_gray(90)));
    p.line_segment([Pos2::new(pr.min.x, cy), Pos2::new(pr.max.x, cy)], Stroke::new(0.5, Color32::from_gray(60)));
    // (v0.8.119) the Hi-Fi carrier off its heads (amber; VHS: 26 µm heads over 26 µm tracks —
    // it leaves before the picture does) and the level the deck gives up at (dotted)
    if let Some((hf, lost)) = vcr::hifi_envelope(prm, s, n) {
        let c = C_AUDIO;
        for (k, e) in hf.iter().enumerate() {
            let x0 = pr.min.x + w2 * k as f32;
            let top: Vec<Pos2> = e.iter().enumerate().map(|(i, &g)| Pos2::new(x0 + w2 * (i as f32 + 0.5) / n as f32, cy - half * g.clamp(0.0, 1.2))).collect();
            p.add(Shape::line(top, Stroke::new(1.2, c)));
        }
        let yl = cy - half * lost as f32;
        p.extend(Shape::dashed_line(&[Pos2::new(pr.min.x, yl), Pos2::new(pr.max.x, yl)], Stroke::new(0.8, c.gamma_multiply(0.6)), 2.0, 3.0));
        let worst = hf.iter().flatten().fold(f32::MAX, |a, &g| a.min(g)) as f64;
        let wdb = 20.0 * worst.max(1e-3).log10();
        let txt = if !fg.hifi {
            format!("Hi-Fi carrier (amber) {:.0} dB at worst · not heard", wdb)
        } else if worst < lost {
            format!("Hi-Fi carrier {:.0} dB at worst: lost · {}", wdb, if fg.lin_tracks == 0 { "mutes" } else { "linear track" })
        } else if heard.is_some_and(|h| h < 2.0) {
            // ((v0.8.122) the live state: no sound made, muted in search / still, or the linear
            // track plays)
            let what = match heard {
                Some(h) if h < 0.0 => "no sound made",
                Some(h) if h == 1.0 => "linear track",
                _ => "muted",
            };
            format!("Hi-Fi carrier (amber) {:.0} dB at worst · {}", wdb, what)
        } else {
            format!("Hi-Fi carrier (amber) {:.0} dB at worst · Hi-Fi", wdb)
        };
        // ((v0.8.144) fitted to the panel)
        // ((v0.8.145) one size for its longest wording, 54 characters)
        super::theme::say_n(p, Pos2::new(r.min.x + 8.0, r.min.y + TITLE + 5.0), Align2::LEFT_TOP, &txt, 9.5, 54, r.width() - 12.0, if worst < lost { WARN } else { c });
    }
    // the tracking meter: the envelope's mean (dB re on track)
    let mean: f32 = env.iter().flat_map(|e| e.iter()).sum::<f32>() / (2 * n) as f32;
    let db = 20.0 * mean.max(1e-3).log10();
    let col = if db > -1.5 { Color32::from_rgb(120, 230, 140) } else if db > -6.0 { WARN } else { BAD };
    let mr = Rect::from_min_size(Pos2::new(r.min.x + 8.0, r.max.y - 24.0), Vec2::new(r.width() - 16.0, 8.0));
    p.rect_filled(mr, 2.0, Color32::from_rgb(40, 42, 47));
    let fill = ((db + 20.0) / 20.0).clamp(0.0, 1.0);
    p.rect_filled(Rect::from_min_size(mr.min, Vec2::new(mr.width() * fill, mr.height())), 2.0, col);
    p.text(Pos2::new(r.min.x + 8.0, r.max.y - 13.0), Align2::LEFT_TOP, format!("TRACKING LEVEL {}{:.1} dB{}", if db < 0.0 { "−" } else { "+" }, db.abs(), if fg.auto_track { " · auto" } else { "" }), super::theme::face(9.5), col);
    let resp = ui.interact(pr, ui.make_persistent_id(("vcr_rf", id)), Sense::drag());
    let mut tracking = None;
    if resp.dragged() {
        // (screen-space movement: a full width is the whole ±1 track range)
        let dx = ui.ctx().input(|i| i.pointer.delta().x);
        let scale = ui.ctx().layer_transform_to_global(ui.layer_id()).map_or(1.0, |t| t.scaling);
        let v = (prm.get("tracking") + 2.0 * dx / (pr.width() * scale)).clamp(-1.0, 1.0);
        tracking = Some((v * 100.0).round() / 100.0);
    }
    resp.on_hover_text("The FM level off the heads down each field (head A, then head B), as a service scope shows it: the tracking error (auto tracking takes the constant part out), the track linearity and the decks' differences, the head and track widths, worn heads, a clogged head.\nDrag sideways: the tracking control.");
    tracking
}

/// The recorded spectrum: the colour-under band and the FM luminance band (sync tip to peak
/// white, its sidebands to the luminance bandwidth), against the playback RF channel (its
/// high-pass and the head / tape upper edge, lowered by worn heads and aged tape).
/// (v0.8.120: the names in a legend row above the plot — on the curves they collided — and the
/// RF channel's edge `fac` from the stage)
fn spectrum(p: &egui::Painter, r: Rect, fg: &vcr::Figures, fac: f64) {
    let pr = Rect::from_min_max(r.min + Vec2::new(30.0, TITLE + 24.0), r.max - Vec2::new(10.0, 22.0));
    let fmax = (fg.f_white + fg.luma_bw + 1.0e6).max(fg.rf_hi + 1.0e6);
    let x_of = |f: f64| pr.min.x + pr.width() * (f / fmax).clamp(0.0, 1.0) as f32;
    let (dlo, dhi) = (-50.0f64, 3.0f64);
    let y_of = |d: f64| pr.max.y - pr.height() * ((d.clamp(dlo, dhi) - dlo) / (dhi - dlo)) as f32;
    let small = super::theme::face(8.5);
    for d in [-40.0, -20.0, 0.0] {
        p.line_segment([Pos2::new(pr.min.x, y_of(d)), Pos2::new(pr.max.x, y_of(d))], Stroke::new(0.5, Color32::from_gray(58)));
        p.text(Pos2::new(pr.min.x - 3.0, y_of(d)), Align2::RIGHT_CENTER, format!("{d:.0}"), small.clone(), Color32::from_gray(140));
    }
    let mut m = 0;
    while (m as f64) * 1e6 <= fmax {
        let xx = x_of(m as f64 * 1e6);
        p.line_segment([Pos2::new(xx, pr.max.y), Pos2::new(xx, pr.max.y + 3.0)], Stroke::new(1.0, Color32::from_gray(110)));
        p.text(Pos2::new(xx, pr.max.y + 3.0), Align2::CENTER_TOP, format!("{m}"), small.clone(), Color32::from_gray(140));
        m += 1;
    }
    let clip = p.with_clip_rect(pr.expand(1.0));
    // the colour-under band (≈ −16 dB re the FM carrier: the format's recording level)
    let cu = fg.f_cu;
    let cu_db = 20.0 * 0.16f64.log10();
    let hump = |f: f64, c: f64, w: f64, top: f64| top - 30.0 * ((f - c) / w).powi(2);
    let n = 300;
    let pts_cu: Vec<Pos2> = (0..=n).map(|k| fmax * k as f64 / n as f64).map(|f| Pos2::new(x_of(f), y_of(hump(f, cu, 0.5e6, cu_db).max(dlo)))).collect();
    let c_cu = Color32::from_rgb(255, 120, 200);
    clip.add(Shape::line(pts_cu, Stroke::new(1.4, c_cu)));
    // the FM band: carrier swing (sync tip … white), sidebands out to the luma bandwidth
    let (ft, fw) = (fg.f_tip, fg.f_white);
    let pts_fm: Vec<Pos2> = (0..=n)
        .map(|k| fmax * k as f64 / n as f64)
        .map(|f| {
            let d = if f >= ft && f <= fw { 0.0 } else if f < ft { -40.0 * ((ft - f) / fg.luma_bw).min(1.5) } else { -40.0 * ((f - fw) / fg.luma_bw).min(1.5) };
            Pos2::new(x_of(f), y_of(d))
        })
        .collect();
    clip.add(Shape::line(pts_fm, Stroke::new(1.6, Color32::from_rgb(120, 230, 140))));
    clip.rect_filled(Rect::from_min_max(Pos2::new(x_of(ft), y_of(0.0)), Pos2::new(x_of(fw), y_of(dlo))), 0.0, Color32::from_rgba_unmultiplied(120, 230, 140, 30));
    clip.text(Pos2::new(x_of(ft), y_of(0.0) - 2.0), Align2::RIGHT_BOTTOM, "sync tip ", small.clone(), Color32::from_rgb(150, 240, 160));
    clip.text(Pos2::new(x_of(fw), y_of(0.0) - 2.0), Align2::LEFT_BOTTOM, " peak white", small.clone(), Color32::from_rgb(150, 240, 160));
    // the playback RF channel: high-pass (takes the colour-under out), the head / tape edge
    let (lo, hi) = (fg.rf_lo, fg.rf_hi * fac);
    let pts_rf: Vec<Pos2> = (1..=n)
        .map(|k| fmax * k as f64 / n as f64)
        .map(|f| {
            let h = 1.0 / (1.0 + (lo / f).powi(12)).sqrt() / (1.0 + (f / hi).powi(8)).sqrt();
            Pos2::new(x_of(f), y_of(20.0 * h.max(1e-4).log10()))
        })
        .collect();
    clip.extend(Shape::dashed_line(&pts_rf, Stroke::new(1.2, C_PLAY), 4.0, 3.0));
    // (v0.8.119) the sound's FM carriers (VHS Hi-Fi: recorded deep under the video; Betamax /
    // Video8: by the video heads between the colour-under and the luminance), ± the deviation
    let afm_on = fg.afm[0][0] > 0.0 && fg.hifi_rec;
    let c_afm = if fg.hifi { C_AUDIO } else { C_AUDIO.gamma_multiply(0.5) };
    if afm_on {
        let mut cs: Vec<f64> = fg.afm.iter().flatten().copied().filter(|&f| f > 0.0).collect();
        if fg.lin_tracks == 0 && !fg.stereo {
            cs.truncate(1);
        }
        cs.sort_by(|a, b| a.total_cmp(b));
        cs.dedup_by(|a, b| (*a - *b).abs() < 1.0);
        let top = if fg.lin_tracks > 0 && fg.afm[0][0] == fg.afm[1][0] { -12.0 } else { -16.0 };
        let col = c_afm;
        for &fc in &cs {
            let pts: Vec<Pos2> = (0..=60)
                .map(|k| fc + fg.afm_dev * 2.0 * (k as f64 / 60.0 - 0.5) * 1.6)
                .map(|f| Pos2::new(x_of(f), y_of((top - 30.0 * ((f - fc) / (1.3 * fg.afm_dev)).powi(2)).max(dlo))))
                .collect();
            clip.add(Shape::line(pts, Stroke::new(1.4, col)));
        }
        // ((v0.8.122) carriers closer than a label's width share one label over the group:
        // Betamax's four were printed on top of each other)
        let xs: Vec<f32> = cs.iter().map(|&f| x_of(f)).collect();
        let crowded = xs.windows(2).any(|w| w[1] - w[0] < 26.0);
        if crowded {
            let txt = cs.iter().map(|&f| mhz1(f)).collect::<Vec<_>>().join(" / ");
            let x = 0.5 * (xs[0] + xs[xs.len() - 1]);
            clip.text(Pos2::new(x, y_of(top) - 2.0), Align2::CENTER_BOTTOM, txt, small.clone(), col);
        } else {
            for (&fc, &x) in cs.iter().zip(&xs) {
                clip.text(Pos2::new(x, y_of(top) - 2.0), Align2::CENTER_BOTTOM, mhz1(fc), small.clone(), col);
            }
        }
    }
    // the legend, above the plot
    let mut x = pr.min.x;
    let y = r.min.y + TITLE + 9.0;
    let mut item = |txt: String, c: Color32, dashed: bool| {
        if dashed {
            p.extend(Shape::dashed_line(&[Pos2::new(x, y), Pos2::new(x + 14.0, y)], Stroke::new(1.2, c), 4.0, 3.0));
        } else {
            p.line_segment([Pos2::new(x, y), Pos2::new(x + 14.0, y)], Stroke::new(1.6, c));
        }
        let g = p.layout_no_wrap(txt, small.clone(), c);
        let w = g.size().x;
        p.galley(Pos2::new(x + 18.0, y - 0.5 * g.size().y), g, c);
        x += 18.0 + w + 12.0;
    };
    item(format!("colour-under {:.0} kHz", cu / 1e3), c_cu, false);
    item("FM luminance".into(), Color32::from_rgb(120, 230, 140), false);
    if afm_on {
        item(if fg.lin_tracks == 0 { "AFM sound".into() } else { "Hi-Fi sound".into() }, c_afm, false);
    }
    item(if fac < 0.999 { format!("RF channel (edge {:.0} %: worn heads / aged tape)", 100.0 * fac) } else { "RF channel".into() }, C_PLAY, true);
}

fn mhz1(f: f64) -> String {
    format!("{:.2}", f / 1e6).trim_end_matches('0').trim_end_matches('.').to_string()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Every setting of the stage has its place on the face, inside its block, none
    /// overlapping, each with a caption.
    #[test]
    fn places_cover_every_setting() {
        let s = Standard::new(ntsc_core::standard::System::NtscM);
        let st = ntsc_core::stages::make("vcr", &s).unwrap();
        let ps = st.params();
        let face = Rect::from_min_size(Pos2::ZERO, Vec2::new(FACE_W, FACE_H));
        let cells = layout(face, ps);
        assert_eq!(cells.len(), ps.0.len(), "a setting with no place on the face");
        let b = blocks(face);
        let all = [b.record, b.tape, b.heads, b.play, b.history, b.servo, b.transport, b.audio];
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
