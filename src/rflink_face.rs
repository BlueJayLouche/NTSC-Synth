//! (v0.8.136) The RF link's face: every setting on the module, in one tight grid.
//!
//! As the other mastered faces (owner: "UI, tight condensed but with all the options"; v0.8.131:
//! "keep the UI small, tight, square/rectangle, do not section this ui"): no blocks, titles or
//! dividers — the choice / switch lines in three columns (the transmitter's sound and its
//! clamp, pre-correction and raster; the interferers' kinds; the receiver's tuning, detector,
//! noise inverter, AGC and sound; the supply), then rows of nine knobs along the signal's way:
//! the transmitter and the front end; the echoes; the aircraft, the fading and the impulses (the
//! channel's frequency first); the co-channel station, the adjacent channels, the interfering
//! carrier and the tuner's overload; the receiver (tuning, AGC, its detector's non-linearities,
//! the reference coil); its tired parts (the IF coils, the video amplifier, the supply's ripple).
//! Controls only: the figures — what the transmitter sends, what the channel does, what the
//! receiver makes of it (tuning, detector lock, AGC, the sound decoder) — are in the inspector's
//! Module tab (`figures_text`). The knobs and lines are the patch editor's own (`layout` places
//! them).

use eframe::egui::{self, Color32, Pos2, Rect, Vec2};
use ntsc_core::stage::ParamSet;
use ntsc_core::stages::rf::{self as rfl, live, SndSys, ECHO_OFF_DB, OFF_DB, XMOD_NEVER};
use ntsc_core::standard::Standard;

const M: f32 = 10.0;
const CELL_W: f32 = 57.0;
const CELL_H: f32 = 64.0;
const LINE_H: f32 = 22.0;
/// Nine knob columns; the lines in three columns of three knobs' width each.
const COLS: f32 = 9.0;
const IW: f32 = COLS * CELL_W;
const LINES: f32 = 6.0;
const KNOB_ROWS: f32 = 6.0;
pub const FACE_W: f32 = 2.0 * M + IW;
pub const FACE_H: f32 = 6.0 + LINES * LINE_H + 6.0 + KNOB_ROWS * CELL_H + 4.0;

#[derive(Clone, Copy)]
enum At {
    /// (row, column of three)
    Line(u8, u8),
    /// (row, column of nine)
    Knob(u8, u8),
}

/// Lines in threes (the sound system, its programme, SAP; the input clamp, the pre-correction,
/// the raster; the co-channel carriers, the interfering carrier's modulation, the impulses'
/// source; the AFT, the detector, the noise inverter; the AGC, the sound IF, the sound trap; the
/// decoder, the mains, the rectifier); knobs row by row along the signal.
const PLACES: &[(&str, At)] = &[
    ("sound_system", At::Line(0, 0)),
    ("snd_prog", At::Line(0, 1)),
    ("sap", At::Line(0, 2)),
    ("tx_clamp", At::Line(1, 0)),
    ("precorr", At::Line(1, 1)),
    ("raster", At::Line(1, 2)),
    ("co_precision", At::Line(2, 0)),
    ("cw_mod", At::Line(2, 1)),
    ("impulse_src", At::Line(2, 2)),
    ("aft", At::Line(3, 0)),
    ("detector", At::Line(3, 1)),
    ("noise_inv", At::Line(3, 2)),
    ("agc_mode", At::Line(4, 0)),
    ("sound_if", At::Line(4, 1)),
    ("sound_trap", At::Line(4, 2)),
    ("sound_rx", At::Line(5, 0)),
    ("mains", At::Line(5, 1)),
    ("ps_rect", At::Line(5, 2)),
    // the transmitter; the front end
    ("snd_rel_db", At::Knob(0, 0)),
    ("sub_rel_db", At::Knob(0, 1)),
    ("am_pct", At::Knob(0, 2)),
    ("icpm_deg", At::Knob(0, 3)),
    ("tx_dg", At::Knob(0, 4)),
    ("white_clip", At::Knob(0, 5)),
    ("level_dbuv", At::Knob(0, 6)),
    ("nf_db", At::Knob(0, 7)),
    ("rf_agc_dbuv", At::Knob(0, 8)),
    // the echoes
    ("echo1_us", At::Knob(1, 0)),
    ("echo1_db", At::Knob(1, 1)),
    ("echo1_deg", At::Knob(1, 2)),
    ("echo2_us", At::Knob(1, 3)),
    ("echo2_db", At::Knob(1, 4)),
    ("echo2_deg", At::Knob(1, 5)),
    ("echo3_us", At::Knob(1, 6)),
    ("echo3_db", At::Knob(1, 7)),
    ("echo3_deg", At::Knob(1, 8)),
    // the channel's frequency, the aircraft, the fading, the impulses
    ("rf_mhz", At::Knob(2, 0)),
    ("flutter_db", At::Knob(2, 1)),
    ("flutter_us", At::Knob(2, 2)),
    ("flutter_speed", At::Knob(2, 3)),
    ("flutter_every", At::Knob(2, 4)),
    ("fade_db", At::Knob(2, 5)),
    ("fade_s", At::Knob(2, 6)),
    ("impulse_rate", At::Knob(2, 7)),
    ("impulse_amp", At::Knob(2, 8)),
    // the other stations, the interfering carrier, the tuner's overload
    ("cochannel_db", At::Knob(3, 0)),
    ("cochannel_offset_hz", At::Knob(3, 1)),
    ("co_sync_ppm", At::Knob(3, 2)),
    ("adj_upper_db", At::Knob(3, 3)),
    ("adj_lower_db", At::Knob(3, 4)),
    ("cw_db", At::Knob(3, 5)),
    ("cw_mhz", At::Knob(3, 6)),
    ("xmod_dbuv", At::Knob(3, 7)),
    // the receiver: tuning, AGC, the detector's non-linearities, the reference coil
    ("fine_tune_khz", At::Knob(4, 0)),
    ("lo_drift_khz", At::Knob(4, 1)),
    ("agc_attack_ms", At::Knob(4, 2)),
    ("agc_rel50_ms", At::Knob(4, 3)),
    ("agc_keyed_ms", At::Knob(4, 4)),
    ("rx_dg", At::Knob(4, 5)),
    ("rx_dp", At::Knob(4, 6)),
    ("ref_coil_khz", At::Knob(4, 7)),
    // its tired parts: the IF coils, the video amplifier, the supply
    ("if_c1", At::Knob(5, 0)),
    ("if_c2", At::Knob(5, 1)),
    ("if_c3", At::Knob(5, 2)),
    ("if_c4", At::Knob(5, 3)),
    ("va_loss", At::Knob(5, 4)),
    ("va_tau_us", At::Knob(5, 5)),
    ("va_drift", At::Knob(5, 6)),
    ("ps_ripple", At::Knob(5, 7)),
];

/// The settings' cells on a face at `face`: (param index, cell, jack, knob?), every setting
/// placed (`places_cover_every_setting`).
pub fn layout(face: Rect, p: &ParamSet) -> Vec<(usize, Rect, Pos2, bool)> {
    let (x0, y0) = (face.min.x + M, face.min.y + 6.0);
    let lw = IW / 3.0;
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
        "sound_system" => "Sound",
        "snd_prog" => "Programme",
        "sap" => "SAP",
        "tx_clamp" => "Clamp",
        "precorr" => "Pre-corr.",
        "raster" => "Raster",
        "co_precision" => "Co-ch.",
        "cw_mod" => "Carrier",
        "impulse_src" => "Impulses",
        "aft" => "AFT",
        "detector" => "Detector",
        "noise_inv" => "Noise inv.",
        "agc_mode" => "AGC",
        "sound_if" => "Sound IF",
        "sound_trap" => "Sound trap",
        "sound_rx" => "Decoder",
        "mains" => "Mains",
        "ps_rect" => "Rectifier",
        "snd_rel_db" => "Sound",
        "sub_rel_db" => "2nd/NICAM",
        "am_pct" => "AM depth",
        "icpm_deg" => "ICPM",
        "tx_dg" => "TX DG",
        "white_clip" => "White clip",
        "level_dbuv" => "Antenna",
        "nf_db" => "Noise fig.",
        "rf_agc_dbuv" => "RF AGC",
        "echo1_us" => "E1 delay",
        "echo1_db" => "E1 level",
        "echo1_deg" => "E1 phase",
        "echo2_us" => "E2 delay",
        "echo2_db" => "E2 level",
        "echo2_deg" => "E2 phase",
        "echo3_us" => "E3 delay",
        "echo3_db" => "E3 level",
        "echo3_deg" => "E3 phase",
        "rf_mhz" => "Channel",
        "flutter_db" => "Aircraft",
        "flutter_us" => "Air delay",
        "flutter_speed" => "Air speed",
        "flutter_every" => "Air every",
        "fade_db" => "Fading",
        "fade_s" => "Fade time",
        "impulse_rate" => "Impulses",
        "impulse_amp" => "Imp. level",
        "cochannel_db" => "Co-chan.",
        "cochannel_offset_hz" => "Co-ch. off.",
        "co_sync_ppm" => "Sync drift",
        "adj_upper_db" => "Adj. upper",
        "adj_lower_db" => "Adj. lower",
        "cw_db" => "Carrier",
        "cw_mhz" => "Carr. freq.",
        "xmod_dbuv" => "Overload",
        "fine_tune_khz" => "Fine tune",
        "lo_drift_khz" => "LO drift",
        "agc_attack_ms" => "AGC attack",
        "agc_rel50_ms" => "AGC release",
        "agc_keyed_ms" => "AGC keyed",
        "rx_dg" => "RX DG",
        "rx_dp" => "RX DP",
        "ref_coil_khz" => "Ref. coil",
        "if_c1" => "IF coil 1",
        "if_c2" => "IF coil 2",
        "if_c3" => "IF coil 3",
        "if_c4" => "IF coil 4",
        "va_loss" => "LF loss",
        "va_tau_us" => "Coupling τ",
        "va_drift" => "Ageing",
        "ps_ripple" => "Ripple",
        _ => return None,
    })
}

/// A knob's value in words where it is not a number: the impairments "off" at their bottom, the
/// white clipper at its top, the overload "never" (the numbers are the knobs' own: Shift shows
/// their decimals).
pub fn value_text(key: &str, v: f32) -> Option<String> {
    match key {
        "echo1_db" | "echo2_db" | "echo3_db" | "flutter_db" if v <= ECHO_OFF_DB + 0.05 => Some("off".into()),
        "cochannel_db" | "adj_upper_db" | "adj_lower_db" | "cw_db" if v <= OFF_DB + 0.05 => Some("off".into()),
        "impulse_rate" | "fade_db" | "va_loss" | "ps_ripple" | "tx_dg" | "rx_dg" if v <= 0.0 => Some("off".into()),
        "white_clip" if v >= 139.95 => Some("off".into()),
        "xmod_dbuv" if v >= XMOD_NEVER - 0.05 => Some("never".into()),
        _ => None,
    }
}

/// A choice field's text, shorter than the list's (every option named): Auto's sound system
/// with the one the standard takes, a system the standard cannot carry with what goes out
/// instead; Auto's mains with the standard's frequency.
pub fn choice_text(key: &str, idx: usize, s: &Standard) -> Option<String> {
    if key == "sound_system" {
        let want = match idx {
            0 => return Some(format!("auto: {}", rfl::sound_name(rfl::sound_fits(rfl::auto_sound(s.system), s)))),
            1 => SndSys::Mono,
            2 => SndSys::Btsc,
            3 => SndSys::A2,
            4 => SndSys::Nicam,
            _ => SndSys::Eiaj,
        };
        let got = rfl::sound_fits(want, s);
        return Some(if got == want { rfl::sound_name(want).to_string() } else { format!("{}: mono here", rfl::sound_name(want)) });
    }
    if (key, idx) == ("mains", 0) {
        return Some(format!("auto: {} Hz", if s.lines == 525 { 60 } else { 50 }));
    }
    Some(
        match (key, idx) {
            ("snd_prog", 0) => "stereo",
            ("snd_prog", 1) => "dual A / B",
            ("sap", 0) => "off",
            ("sap", 1) => "carries L",
            ("sap", 2) => "carrier only",
            ("precorr", 0) => "standard",
            ("precorr", 1) => "off",
            ("raster", 0) => "VHF 7 MHz",
            ("raster", 1) => "UHF 8 MHz",
            ("co_precision", 0) => "precision",
            ("co_precision", 1) => "non-precision",
            ("cw_mod", 0) => "CW",
            ("cw_mod", 1) => "AM sound",
            ("cw_mod", 2) => "FM sound",
            ("impulse_src", 0) => "traffic",
            ("impulse_src", 1) => "one engine",
            ("detector", 0) => "envelope",
            ("detector", 1) => "PLL",
            ("detector", 2) => "quasi-sync",
            ("agc_mode", 0) => "peak",
            ("agc_mode", 1) => "keyed",
            ("sound_if", 0) => "intercarrier",
            ("sound_if", 1) => "quasi-split",
            ("sound_rx", 0) => "auto",
            ("sound_rx", 1) => "mono",
            ("sound_rx", 2) => "SAP / 2nd",
            ("mains", 1) => "60 Hz",
            ("mains", 2) => "50 Hz",
            ("ps_rect", 0) => "full-wave",
            ("ps_rect", 1) => "half-wave",
            _ => return None,
        }
        .into(),
    )
}

/// The settings with nothing to act on: the programme choice without A2, NICAM or EIAJ, SAP
/// without BTSC, the second carrier's level without A2 or NICAM, AM depth and the sound IF
/// choice without FM sound / with it (L is AM and always quasi-split), the decoder on mono; the
/// raster off the 7 MHz systems; an echo's delay and phase without its level, the aircraft's
/// delay, speed and interval without its echo, the fading's time without its depth, the
/// impulses' level and source without their rate, the co-channel station's offset, carriers and
/// drift without it, the interfering carrier's frequency and modulation without it, the overload
/// without anything unwanted; the peak AGC's times when keyed and the keyed one's when peak, the
/// reference coil without the AFT or the quasi-sync detector; the video amplifier's time
/// constant and ageing without its loss, the mains and rectifier without ripple — unless a cable
/// modulates the partner.
fn inactive(prm: &ParamSet, s: &Standard, modulated: &[&str]) -> Vec<&'static str> {
    let on = |k: &str, off: f32| modulated.contains(&k) || prm.get(k) > off + 0.05;
    let sys = rfl::sound_in_effect(prm, s.system);
    let mut v = Vec::new();
    if !matches!(sys, SndSys::A2 | SndSys::Nicam | SndSys::Eiaj) {
        v.push("snd_prog");
    }
    if sys != SndSys::Btsc {
        v.push("sap");
    }
    if !matches!(sys, SndSys::A2 | SndSys::Nicam) {
        v.push("sub_rel_db");
    }
    if s.sound_fm {
        v.push("am_pct");
    } else {
        v.push("sound_if");
    }
    if sys == SndSys::Mono {
        v.push("sound_rx");
    }
    if (s.channel_width - 7.0e6).abs() > 1e3 {
        v.push("raster");
    }
    for (db, us, deg) in [("echo1_db", "echo1_us", "echo1_deg"), ("echo2_db", "echo2_us", "echo2_deg"), ("echo3_db", "echo3_us", "echo3_deg")] {
        if !on(db, ECHO_OFF_DB) {
            v.push(us);
            v.push(deg);
        }
    }
    if !on("flutter_db", ECHO_OFF_DB) {
        v.extend(["flutter_us", "flutter_speed", "flutter_every"]);
    }
    if !on("fade_db", 0.0) {
        v.push("fade_s");
    }
    if !on("impulse_rate", 0.0) {
        v.extend(["impulse_amp", "impulse_src"]);
    }
    let co = on("cochannel_db", OFF_DB);
    if !co {
        v.extend(["cochannel_offset_hz", "co_precision", "co_sync_ppm"]);
    }
    let cw = on("cw_db", OFF_DB);
    if !cw {
        v.extend(["cw_mhz", "cw_mod"]);
    }
    if !(co || cw || on("adj_upper_db", OFF_DB) || on("adj_lower_db", OFF_DB)) {
        v.push("xmod_dbuv");
    }
    if prm.idx("agc_mode") == 1 {
        v.extend(["agc_attack_ms", "agc_rel50_ms"]);
    } else {
        v.push("agc_keyed_ms");
    }
    if !prm.on("aft") && prm.idx("detector") != 2 {
        v.push("ref_coil_khz");
    }
    if !on("va_loss", 0.0) {
        v.extend(["va_tau_us", "va_drift"]);
    }
    if !on("ps_ripple", 0.0) {
        v.extend(["mains", "ps_rect"]);
    }
    v
}

/// Dims the settings with nothing to act on (after the knobs are drawn).
pub fn dim(p: &egui::Painter, prm: &ParamSet, s: &Standard, modulated: &[&str], cells: &[(usize, Rect, Pos2, bool)]) {
    let off = inactive(prm, s, modulated);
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

/// A live value (`rf::live`), when the module runs and has it.
fn lv(vals: Option<&[f32]>, k: usize) -> Option<f32> {
    vals.and_then(|x| x.get(k)).copied().filter(|v| v.is_finite())
}

/// A figure with its sign and one decimal, no "−0.0".
fn sg(v: f32) -> String {
    format!("{:+.1}", if v.abs() < 0.05 { 0.0 } else { v })
}

/// Megahertz with their sign (two decimals: 4.50, 5.50; three when finer: 5.742, 6.552).
fn mhz(hz: f64) -> String {
    let m = hz / 1e6;
    if ((m * 100.0).round() - m * 100.0).abs() < 1e-6 {
        format!("{m:+.2} MHz")
    } else {
        format!("{m:+.3} MHz")
    }
}

/// The inspector's Module tab: (heading?, text, warning?) lines — what the transmitter sends,
/// what the channel adds, what the receiver makes of it.
pub fn figures_text(prm: &ParamSet, s: &Standard, vals: Option<&[f32]>) -> Vec<(bool, String, bool)> {
    let mut o = Vec::new();
    let tx = rfl::tx_figures(prm, s.system);
    // --- the transmitter
    o.push((true, "On the air".to_string(), false));
    let neg = !s.positive_mod;
    o.push((
        false,
        format!(
            "vision ({} modulation): the carrier at {:.0} % at sync, {:.0} % at blanking, {:.1} % at reference white; {:.2} MHz of video",
            if neg { "negative" } else { "positive" },
            tx.sync_pct,
            tx.blank_pct,
            tx.white_pct,
            tx.vision_bw / 1e6
        ),
        false,
    ));
    let wc = prm.get("white_clip");
    if wc < 139.95 {
        o.push((false, format!("the white clipper at {wc:.0} % of reference white"), false));
    }
    let snd = if tx.snd_dev > 0.0 { format!("FM ±{:.0} kHz", tx.snd_dev / 1e3) } else { format!("AM {:.0} %", prm.get("am_pct")) };
    o.push((false, format!("sound ({}): {} at {}, {:.1} dB re the vision peak", rfl::sound_name(tx.snd), snd, mhz(tx.snd_hz), tx.snd_db), false));
    let dual = prm.idx("snd_prog") == 1;
    match (tx.snd, tx.sub) {
        (SndSys::A2, Some((f, db))) => o.push((false, format!("A2 carrier 2 at {}, {db:.1} dB; pilot 54.69 kHz ({} ident)", mhz(f), if dual { "dual-sound 274.1 Hz" } else { "stereo 117.5 Hz" }), false)),
        (SndSys::Nicam, Some((f, db))) => o.push((false, format!("NICAM-728 at {}, {db:.1} dB{}", mhz(f), if dual { " (dual mono)" } else { "" }), false)),
        (SndSys::Btsc, _) => o.push((
            false,
            format!(
                "BTSC: pilot at fH, L − R (dbx-TV) at 2 fH{}",
                match prm.idx("sap") {
                    1 => ", SAP (dbx-TV, 10 kHz) at 5 fH carrying L",
                    2 => ", the SAP carrier silent at 5 fH",
                    _ => "",
                }
            ),
            false,
        )),
        (SndSys::Eiaj, _) => o.push((false, format!("EIAJ: the sub-channel FM at 2 fH ({}), the control tone at 3.5 fH", if dual { "programme B: dual" } else { "L − R: stereo" }), false)),
        _ => {}
    }
    // --- the channel
    o.push((true, "The channel".to_string(), false));
    let lvl = prm.get("level_dbuv");
    let tko = prm.get("rf_agc_dbuv");
    let cnr = lv(vals, live::CNR).unwrap_or(rfl::front_end_cnr(prm, s) as f32);
    o.push((
        false,
        format!("at {:.0} MHz, {lvl:.0} dBµV at the antenna: C/N {cnr:.1} dB{}", prm.get("rf_mhz"), if lvl > tko { format!(" (the RF AGC holds it from {tko:.0} dBµV)") } else { String::new() }),
        cnr < 40.0,
    ));
    for k in 1..=3 {
        let db = prm.get(&format!("echo{k}_db"));
        if db > ECHO_OFF_DB + 0.05 {
            let us = prm.get(&format!("echo{k}_us"));
            let lead = if db > 0.0 { ": stronger than the direct path (a leading ghost)" } else { "" };
            o.push((false, format!("echo {k}: {us:.2} µs later, {db:+.1} dB, {:+.0}°{lead}", prm.get(&format!("echo{k}_deg"))), db > -10.0));
        }
    }
    let fl = prm.get("flutter_db");
    if fl > ECHO_OFF_DB + 0.05 {
        let v = prm.get("flutter_speed") as f64;
        let fd = v * prm.get("rf_mhz") as f64 * 1e6 / 299_792_458.0;
        o.push((false, format!("an aircraft every {:.0} s at {v:.0} m/s: its echo {fl:+.1} dB at {:.1} µs as it crosses (Doppler up to {fd:.0} Hz: flutter)", prm.get("flutter_every"), prm.get("flutter_us")), false));
    }
    let fd = prm.get("fade_db");
    if fd > 0.0 {
        let now = lv(vals, live::FADE_DB).map_or(String::new(), |g| format!(": {g:+.1} dB now"));
        o.push((false, format!("slow fading, {fd:.1} dB rms over {:.0} s{now}", prm.get("fade_s")), false));
    }
    let ir = prm.get("impulse_rate");
    if ir > 0.0 {
        let src = if prm.idx("impulse_src") == 1 { "one engine's firing" } else { "traffic: clusters" };
        o.push((false, format!("impulse noise ({src}): {ir:.0} a second at {:.1}× the sync tip", prm.get("impulse_amp")), false));
    }
    // --- the other stations
    let co = prm.get("cochannel_db");
    let au = prm.get("adj_upper_db");
    let al = prm.get("adj_lower_db");
    let cw = prm.get("cw_db");
    let unwanted: Vec<f32> = [co, au, al, cw].into_iter().filter(|&d| d > OFF_DB + 0.05).collect();
    if !unwanted.is_empty() {
        o.push((true, "Interference".to_string(), false));
    }
    if co > OFF_DB + 0.05 {
        let prec = if prm.idx("co_precision") == 0 { "precision offset" } else { "non-precision: ±500 Hz off, wandering" };
        o.push((false, format!("co-channel station {co:+.1} dB at {:+.2} kHz ({prec}); its picture drifts {:.1} ppm", prm.get("cochannel_offset_hz") / 1e3, prm.get("co_sync_ppm")), co > -40.0));
    }
    if au > OFF_DB + 0.05 {
        o.push((false, format!("upper adjacent vision carrier {au:+.1} dB"), au > -10.0));
    }
    if al > OFF_DB + 0.05 {
        o.push((false, format!("lower adjacent sound carrier {al:+.1} dB"), al > -10.0));
    }
    if cw > OFF_DB + 0.05 {
        let m = ["unmodulated", "AM with the programme's sound", "FM with the programme's sound"][prm.idx("cw_mod").min(2)];
        o.push((false, format!("a carrier at {} ({m}), {cw:+.1} dB", mhz(prm.get("cw_mhz") as f64 * 1e6)), cw > -40.0));
    }
    let xm = prm.get("xmod_dbuv");
    if let (Some(&worst), true) = (unwanted.iter().max_by(|a, b| a.total_cmp(b)), xm < XMOD_NEVER - 0.05) {
        let margin = xm - (lvl.min(tko) + worst);
        o.push((
            false,
            if margin > 0.0 { format!("the tuner's 1 % cross-modulation at {xm:.0} dBµV: the strongest unwanted {margin:.1} dB short of it") } else { format!("the tuner overloads: the strongest unwanted {:.1} dB past its 1 % cross-modulation", -margin) },
            margin < 6.0,
        ));
    }
    // --- the receiver
    o.push((true, "The receiver".to_string(), false));
    let Some(det) = lv(vals, live::DET) else {
        o.push((false, "not running".into(), false));
        return o;
    };
    if let (Some(t), Some(d)) = (lv(vals, live::TUNE_KHZ), lv(vals, live::DRIFT_KHZ)) {
        let aft = if prm.on("aft") { lv(vals, live::AFT_KHZ).map_or(String::new(), |a| format!(", the AFT {} kHz", sg(-a))) } else { String::new() };
        o.push((false, format!("tuning: {:+.0} kHz fine, {} kHz drift{aft}: the carrier {} kHz off in the IF", prm.get("fine_tune_khz"), sg(d), sg(t)), t.abs() > 300.0));
    }
    let rc = prm.get("ref_coil_khz");
    if rc.abs() >= 0.5 && (prm.on("aft") || prm.idx("detector") == 2) {
        o.push((false, format!("the reference coil {rc:+.0} kHz off: the AFT tunes the carrier there"), rc.abs() > 100.0));
    }
    let lock = lv(vals, live::LOCK).unwrap_or(0.0);
    let vco = lv(vals, live::VCO_KHZ).unwrap_or(0.0);
    o.push(match det as i32 {
        0 => (false, "detector: envelope (diode)".to_string(), false),
        1 => (false, format!("detector: PLL locked (VCO {} kHz, lock {lock:.2})", sg(vco)), false),
        2 => (false, format!("detector: PLL hunting (VCO {} kHz, lock {lock:.2}): the picture beats", sg(vco)), true),
        _ => (false, "detector: quasi-synchronous (the tank's Q 65)".to_string(), false),
    });
    if let Some(n) = lv(vals, live::INV).filter(|&n| n > 0.0) {
        o.push((false, format!("the noise inverter caught {n:.0} impulses in the last frame"), false));
    }
    if let Some(g) = lv(vals, live::AGC_DB) {
        let kind = if prm.idx("agc_mode") == 1 {
            "keyed"
        } else if s.positive_mod {
            "peak white"
        } else {
            "sync tip"
        };
        o.push((false, format!("AGC ({kind}): {} dB re the nominal signal", sg(g)), g.abs() > 20.0));
    }
    let coils: Vec<String> = (1..=4)
        .filter_map(|k| {
            let v = prm.get(&format!("if_c{k}"));
            (v.abs() >= 0.005).then(|| format!("coil {k} {v:+.2} MHz"))
        })
        .collect();
    if !coils.is_empty() {
        o.push((false, format!("IF alignment off: {}", coils.join(", ")), true));
    }
    // --- the sound decoder
    let sys = match lv(vals, live::SND_SYS).map(|v| v as i32) {
        Some(1) => SndSys::Btsc,
        Some(2) => SndSys::A2,
        Some(3) => SndSys::Nicam,
        Some(4) => SndSys::Eiaj,
        _ => SndSys::Mono,
    };
    let path = if !s.sound_fm || prm.idx("sound_if") == 1 { "quasi-split" } else { "intercarrier" };
    if lv(vals, live::SND_ON) == Some(0.0) {
        o.push((false, format!("sound ({path}): not taken (nothing patched to it), its decoder idle"), false));
    } else {
        let mode = lv(vals, live::SND_MODE).map_or(0, |m| m as i32);
        let err = lv(vals, live::NIC_ERR).unwrap_or(0.0);
        let what = match (sys, mode) {
            (SndSys::Mono, _) => "mono".to_string(),
            (SndSys::Nicam, 0) if lv(vals, live::NIC_LOCK) == Some(1.0) => format!("NICAM muted (error rate {err:.1e}): the FM / AM carrier's mono"),
            (SndSys::Nicam, 0) => "NICAM not locked: the FM / AM carrier's mono".to_string(),
            (SndSys::Nicam, m) => format!("NICAM {} (error rate {err:.1e})", if m == 2 { "dual mono" } else { "stereo" }),
            (x, 1) => format!("{} stereo", rfl::sound_name(x)),
            (x, 2) => format!("{} dual sound", rfl::sound_name(x)),
            (x, _) => format!("{}: mono (no stereo signal found)", rfl::sound_name(x)),
        };
        o.push((false, format!("sound ({path}): {what}"), false));
    }
    o
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Every setting has its place on the face, once, with a caption; every choice its words on
    /// every standard; the face is small and square.
    #[test]
    fn places_cover_every_setting() {
        let std = Standard::new(ntsc_core::standard::System::NtscM);
        let st = ntsc_core::stages::make("rf", &std).unwrap();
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
        for sys in ntsc_core::standard::System::ALL {
            let s = Standard::new(sys);
            for q in &p.0 {
                if let ntsc_core::stage::ParamKind::Choice(opts) = &q.kind {
                    for i in 0..opts.len() {
                        assert!(choice_text(q.key, i, &s).is_some(), "{} option {i}", q.key);
                    }
                }
            }
            // (`inactive` reads only settings the module has: `get` of another key panics)
            let _ = inactive(p, &s, &[]);
            let _ = figures_text(p, &s, None);
        }
        assert!(FACE_W < 560.0 && FACE_H < 560.0 && (FACE_W / FACE_H - 1.0).abs() < 0.15, "{FACE_W} × {FACE_H}");
    }

    /// The Module tab: not running without live values; running, the receiver's lines (the PLL
    /// locked on a clean signal, the sound system named, the front end's C/N).
    #[test]
    fn module_tab_follows_the_link() {
        let std = Standard::new(ntsc_core::standard::System::NtscM);
        let mut st = ntsc_core::stages::make("rf", &std).unwrap();
        let none = figures_text(st.params(), &std, None);
        assert!(none.iter().any(|l| l.1 == "not running"));
        let n = std.samples_per_frame();
        let na = (ntsc_core::stage::AUDIO_RATE / std.frame_rate).round() as usize;
        let mut vals = None;
        for f in 0..4u64 {
            let mut b = ntsc_core::stage::Block { video: vec![0.0; n], audio: vec![0.0; na], audio_r: vec![0.0; na], ..ntsc_core::stage::Block::new() };
            st.process(&ntsc_core::stage::Ctx { std: &std, frame: f, abs_start: f * n as u64 }, &mut b);
            vals = st.readout();
        }
        let lines = figures_text(st.params(), &std, vals.as_deref());
        let t = lines.iter().map(|l| l.1.clone()).collect::<Vec<_>>().join("\n");
        assert!(!t.contains("not running"), "{t}");
        assert!(t.contains("detector: PLL locked"), "{t}");
        assert!(t.contains("sound (BTSC)"), "{t}");
        assert!(t.contains("C/N 61.0 dB"), "{t}");
    }
}
