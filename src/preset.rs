//! Preset files: JSON snapshot of the whole patch (modules, parameters,
//! modulation depths, cables, positions) plus receiver / display settings.
//! Version-1 presets (the old fixed chain) are converted to a linear patch.

use crate::patch::{CablePhys, Jack, Node, Patch};
use crate::pipeline::Controls;
use crate::stage::ParamSet;
use crate::standard::{Standard, System};
use serde_json::{json, Map, Value};

fn set_to_json(p: &ParamSet) -> Value {
    let mut m = Map::new();
    for x in &p.0 {
        m.insert(x.key.to_string(), json!(x.value));
    }
    Value::Object(m)
}

fn apply_set(p: &mut ParamSet, v: &Value) {
    if let Some(o) = v.as_object() {
        for x in &mut p.0 {
            if let Some(f) = o.get(x.key).and_then(|f| f.as_f64()) {
                // (limited to the parameter's range: `Param::clamp_value`)
                x.value = x.clamp_value(f as f32);
            }
        }
        migrate_vcr(p, o);
        migrate_ld(p, o);
        migrate_sat(p, o);
        migrate_coax(p, o);
        migrate_rf(p, o);
        migrate_sync_split(p, o);
    }
}

/// (v0.8.137) A Sync splitter saved before 0.8.137 sliced at a fixed level (no clamp, no input
/// filter): one whose level was set away from the default keeps slicing there, unfiltered (a
/// level chosen on purpose — to slice picture content, say); one left at the default takes the
/// LM1881 clamp and filter, which split what the old one did and also halved or offset signals.
fn migrate_sync_split(p: &mut ParamSet, o: &Map<String, Value>) {
    if !p.0.iter().any(|x| x.key == "slicing") || o.contains_key("slicing") {
        return;
    }
    let Some(thr) = o.get("thr").and_then(|x| x.as_f64()) else { return };
    if (thr + 0.15).abs() > 1e-4 {
        for (k, v) in [("slicing", 1.0), ("filter", 0.0)] {
            if let Some(x) = p.0.iter_mut().find(|x| x.key == k) {
                x.value = v;
            }
        }
    }
}

/// (v0.8.136) An RF link saved before 0.8.136 (its remaster: the old keys, no `snd_rel_db`):
/// the sound carriers' levels were dB re the vision peak (now re the standard's own: the old
/// defaults, -13 and -20 dB, are the standard's), the AM depth a fraction (now %), the echoes'
/// and the flutter's amplitudes fractions (now dB; 0 is off), the C/N a number (now the antenna
/// level over the noise figure's: + 9 dB at the default 8 dB), the AGC's release a time constant
/// (now the time for 50 dB: 5.76 of them), the mains 60 / 50 Hz (now after an Auto). What it
/// lacked stays off — the AFT, the noise inverter, the input clamp, the white clipper, the
/// tuner's overload, the co-channel carriers' wander — so the picture is the one saved.
fn migrate_rf(p: &mut ParamSet, o: &Map<String, Value>) {
    // (an old link saved its settings under the old keys; one without any of them — a remastered
    // one, or a hand-written patch's empty settings — is left alone)
    const OLD: [&str; 8] = ["sound_db", "sub_db", "am_depth", "echo1_amp", "flutter_amp", "cnr_db", "agc_release_ms", "ps_mains"];
    if !p.0.iter().any(|x| x.key == "snd_rel_db") || o.contains_key("snd_rel_db") || !OLD.iter().any(|k| o.contains_key(*k)) {
        return;
    }
    let get = |k: &str| o.get(k).and_then(|x| x.as_f64());
    let set = |p: &mut ParamSet, k: &str, v: f64| {
        if let Some(x) = p.0.iter_mut().find(|x| x.key == k) {
            x.value = x.clamp_value(v as f32);
        }
    };
    let db = |a: f64| if a > 1e-4 { 20.0 * a.log10() } else { -1000.0 };
    if let Some(v) = get("sound_db") {
        set(p, "snd_rel_db", v + 13.0);
    }
    if let Some(v) = get("sub_db") {
        set(p, "sub_rel_db", v + 20.0);
    }
    if let Some(v) = get("am_depth") {
        set(p, "am_pct", 100.0 * v);
    }
    for (a, d) in [("echo1_amp", "echo1_db"), ("echo2_amp", "echo2_db"), ("echo3_amp", "echo3_db"), ("flutter_amp", "flutter_db")] {
        if let Some(v) = get(a) {
            set(p, d, db(v));
        }
    }
    if get("flutter_amp").is_some_and(|v| v > 1e-4) {
        // (the old flutter never stopped: an aircraft as often as the new one comes)
        set(p, "flutter_every", 10.0);
    }
    if let Some(v) = get("cnr_db") {
        set(p, "level_dbuv", v + 9.0);
    }
    if let Some(v) = get("agc_release_ms") {
        set(p, "agc_rel50_ms", v * 5.756);
    }
    if let Some(v) = get("ps_mains") {
        set(p, "mains", v.round() + 1.0);
    }
    for (k, v) in [("aft", 0.0), ("noise_inv", 0.0), ("tx_clamp", 0.0), ("white_clip", 140.0), ("co_precision", 0.0), ("xmod_dbuv", 130.0)] {
        set(p, k, v);
    }
}

/// (v0.8.135) A coax cable saved before 0.8.135: its equaliser was a share of the loss (%); now
/// the length it is set for — that share of the cable's (its value within the knob's range:
/// none, 0 %, is "off").
fn migrate_coax(p: &mut ParamSet, o: &Map<String, Value>) {
    if !p.0.iter().any(|x| x.key == "eq_m") || o.contains_key("eq_m") {
        return;
    }
    if let Some(e) = o.get("eq").and_then(|x| x.as_f64()) {
        let len = o.get("length").and_then(|x| x.as_f64()).unwrap_or(30.0);
        if let Some(x) = p.0.iter_mut().find(|x| x.key == "eq_m") {
            x.value = x.clamp_value((e.clamp(0.0, 100.0) / 100.0 * len) as f32);
        }
    }
}

/// (v0.8.135) A coax cable's modulation saved before 0.8.135: its length and its equaliser were
/// linear knobs (0–1000 m, 0–100 % of the loss), now logarithmic (0.1–1000 m: a depth there
/// multiplies) — each depth made the one that swings as far up at full modulation.
fn migrate_coax_depth(p: &ParamSet, depth: &mut [f32], o: &Map<String, Value>) {
    if !o.contains_key("eq") || o.contains_key("eq_m") {
        return;
    }
    let len = p.get("length").max(0.1) as f64;
    let at = |k: &str| p.0.iter().position(|x| x.key == k);
    let up = |d: f32, swing: f64, base: f64| (d.signum() as f64 * (1.0 + swing * d.abs() as f64 / base).log10() / 4.0) as f32;
    if let Some(i) = at("length") {
        depth[i] = up(depth[i], 1000.0, len);
    }
    if let Some(i) = at("eq_m") {
        depth[i] = up(depth[i], len, p.get("eq_m").max(0.1) as f64);
    }
}

/// (v0.8.130) Satellite settings saved before 0.8.130: `cnr_db` was the C/N in the receiver's
/// IF filter; `cnr27_db` is in 27 MHz (the IF takes its share): 10 log (27 MHz / B) dB less for
/// the same C/N in an IF of width B — the picture as it was saved.
fn migrate_sat(p: &mut ParamSet, o: &Map<String, Value>) {
    if !p.0.iter().any(|x| x.key == "cnr27_db") || o.contains_key("cnr27_db") {
        return;
    }
    if let Some(c) = o.get("cnr_db").and_then(|x| x.as_f64()) {
        let rx = crate::stages::satellite::RX_BW_HZ;
        let b = rx[o.get("rx_bw").and_then(|x| x.as_f64()).map_or(2, |v| (v.round().max(0.0) as usize).min(rx.len() - 1))];
        p.set("cnr27_db", (c - 10.0 * (27e6 / b).log10()) as f32);
    }
}

/// (v0.8.133) A vision mixer saved before 0.8.133 (no key mask among its settings): the wipe's
/// direction was a toggle that always flip-flopped (now one way by default: kept flip-flop,
/// plain or reversed); a choice's modulation spans its options (the patterns 5 → 11, the
/// direction 2 → 4, the colour framing 2 → 3: the depths scaled to the same steps); the luma
/// key's clip was the key's half-way point (now its threshold: 1 / (2·gain) lower, inverted on
/// the source's 1 − Y — the key as it was).
fn migrate_switcher(p: &mut ParamSet, depth: &mut [f32], o: &Map<String, Value>) {
    if o.contains_key("mask") || !p.0.iter().any(|x| x.key == "mask") {
        return;
    }
    let at = |p: &ParamSet, k: &str| p.0.iter().position(|x| x.key == k);
    if let Some(r) = o.get("reverse").and_then(|x| x.as_f64()) {
        p.set("reverse", if r >= 0.5 { 3.0 } else { 2.0 });
    }
    for (k, f) in [("pattern", 4.0 / 10.0), ("cframe", 0.5), ("reverse", 1.0 / 3.0)] {
        if let Some(i) = at(p, k) {
            depth[i] *= f;
        }
    }
    if let Some(c) = o.get("key_clip").and_then(|x| x.as_f64()) {
        let g = p.get("key_gain").max(1.0) as f64;
        let inv = o.get("key_invert").and_then(|x| x.as_f64()).unwrap_or(0.0) >= 0.5;
        p.set("key_clip", if inv { 1.0 - c - 0.5 / g } else { c - 0.5 / g } as f32);
        if let (true, Some(i)) = (inv, at(p, "key_clip")) {
            depth[i] = -depth[i];
        }
    }
}

/// (v0.8.130) Settings saved under an older key (their cables and modulation depths kept):
/// (module, old key, new key) — the satellite's `cnr_db`, (v0.8.135) the coax's `eq` (its value
/// made metres: `migrate_coax`).
/// (v0.8.136) The RF link's remastered settings (their values made over: `migrate_rf`).
const RENAMED: &[(&str, &str, &str)] = &[
    ("satellite", "cnr_db", "cnr27_db"),
    ("coax", "eq", "eq_m"),
    ("rf", "sound_db", "snd_rel_db"),
    ("rf", "sub_db", "sub_rel_db"),
    ("rf", "am_depth", "am_pct"),
    ("rf", "echo1_amp", "echo1_db"),
    ("rf", "echo2_amp", "echo2_db"),
    ("rf", "echo3_amp", "echo3_db"),
    ("rf", "flutter_amp", "flutter_db"),
    ("rf", "cnr_db", "level_dbuv"),
    ("rf", "agc_release_ms", "agc_rel50_ms"),
    ("rf", "ps_mains", "mains"),
];

fn param_alias(kind: &str, key: &str) -> Option<&'static str> {
    RENAMED.iter().find(|r| r.0 == kind && r.1 == key).map(|r| r.2)
}

fn param_old_key(kind: &str, key: &str) -> Option<&'static str> {
    RENAMED.iter().find(|r| r.0 == kind && r.2 == key).map(|r| r.1)
}

/// (v0.8.127) LaserDisc settings saved before 0.8.127: `cnr` was the C/N in 15 MHz; `vcnr` is
/// in 30 kHz, as disc figures are: 10 log (15 MHz / 30 kHz) = 27 dB more (the noise model
/// changed with it: the old 51 dB default, 78 dB in 30 kHz, was ~17 dB cleaner than real discs
/// — taken as saved, limited to the new range).
fn migrate_ld(p: &mut ParamSet, o: &Map<String, Value>) {
    if !p.0.iter().any(|x| x.key == "vcnr") || o.contains_key("vcnr") {
        return;
    }
    if let Some(c) = o.get("cnr").and_then(|x| x.as_f64()) {
        let i = p.0.iter().position(|x| x.key == "vcnr").unwrap();
        let v = p.0[i].clamp_value(c as f32 + 27.0);
        p.0[i].value = v;
    }
}

/// (v0.8.120) VCR settings saved before 0.8.120: `speed` was the playback speed and
/// `rec_speed` the recorded one (0: the same); now `rec_spd` is the recorded speed and
/// `play_spd` the playback one (0: as recorded, as a deck follows the control track). Only a
/// set with the VCR's keys and the old ones, not the new.
fn migrate_vcr(p: &mut ParamSet, o: &Map<String, Value>) {
    // (v0.8.122) a patch from before the line NR's modes with its NR turned up: set by hand
    // (its amount kept); turned down (the old default, 0): the default mode — the deck's own in
    // v0.8.122–125, (v0.8.126) off now, as it played when it was saved
    if p.0.iter().any(|x| x.key == "nr_mode") && !o.contains_key("nr_mode") {
        if let Some(nr) = o.get("nr").and_then(|x| x.as_f64()).filter(|&v| v > 0.0) {
            p.set("nr_mode", 2.0);
            p.set("nr", nr as f32);
        }
    }
    if !p.0.iter().any(|x| x.key == "rec_spd") || o.contains_key("rec_spd") || o.contains_key("play_spd") {
        return;
    }
    let old = |k: &str| o.get(k).and_then(|x| x.as_f64()).map(|x| x.round().max(0.0) as usize);
    let (sp, rs) = (old("speed"), old("rec_speed"));
    if sp.is_none() && rs.is_none() {
        return;
    }
    let (sp, rs) = (sp.unwrap_or(0), rs.unwrap_or(0));
    let (rec, play) = if rs == 0 { (sp, 0) } else { (rs - 1, sp + 1) };
    p.set("rec_spd", rec as f32);
    p.set("play_spd", play as f32);
}

pub fn patch_to_json(p: &Patch) -> Value {
    let nodes: Vec<Value> = p
        .nodes
        .iter()
        .map(|n| {
            let depth: Map<String, Value> =
                n.params.0.iter().zip(&n.depth).filter(|(_, d)| **d != 0.0).map(|(p, d)| (p.key.to_string(), json!(d))).collect();
            let pinned: Vec<&str> = n.params.0.iter().zip(&n.pinned).filter(|(_, b)| **b).map(|(p, _)| p.key).collect();
            json!({
                "id": n.id, "kind": n.kind, "params": set_to_json(&n.params), "pos": n.pos,
                "depth": depth, "pinned": pinned, "sync": n.sync, "bypass": n.bypass,
                "data": n.data, "title": n.title,
            })
        })
        .collect();
    // input and output port keys per module kind (one module made per kind)
    type Keys = (Vec<&'static str>, Vec<&'static str>);
    let mut keys: std::collections::HashMap<&str, Keys> = std::collections::HashMap::new();
    let std0 = Standard::new(System::NtscM);
    for n in &p.nodes {
        keys.entry(n.kind.as_str()).or_insert_with(|| {
            crate::patch::modules::make(&n.kind, &std0).map(|m| (m.desc().ins.iter().map(|x| x.key).collect(), m.desc().outs.iter().map(|x| x.key).collect())).unwrap_or_default()
        });
    }
    let cables: Vec<Value> = p
        .cables
        .iter()
        .map(|c| {
            let to = match c.to.1 {
                // (with the port's key: inputs found by name when a module's
                // inputs change)
                Jack::In(i) => {
                    let pk = p.node(c.to.0).and_then(|n| keys.get(n.kind.as_str())).and_then(|k| k.0.get(i as usize).copied());
                    match pk {
                        Some(k) => json!([c.to.0, "in", i, k]),
                        None => json!([c.to.0, "in", i]),
                    }
                }
                Jack::Param(i) => {
                    let key = p.node(c.to.0).and_then(|n| n.params.0.get(i as usize)).map(|p| p.key).unwrap_or("");
                    json!([c.to.0, "param", key])
                }
            };
            // (outputs with their key too: found by name when a module's
            // outputs change)
            let ok = p.node(c.from.0).and_then(|n| keys.get(n.kind.as_str())).and_then(|k| k.1.get(c.from.1 as usize).copied());
            let from = match ok {
                Some(k) => json!([c.from.0, c.from.1, k]),
                None => json!([c.from.0, c.from.1]),
            };
            let mut v = json!({"from": from, "to": to});
            if let Some(ph) = c.phys {
                v["phys"] = json!({"kind": ph.kind, "length": ph.length});
            }
            v
        })
        .collect();
    json!({"nodes": nodes, "cables": cables, "mod_rate": p.mod_rate, "ram_load": p.ram_load})
}

/// A follower in place of audio source `src`'s old Envelope output (see
/// `patch_from_json`): its Mono output into the follower's input, the old
/// attack / release, gain (dB) and offset (output range). Returns its id.
fn migrate_envelope(p: &mut Patch, src: u32, old: Option<&Value>, std: &Standard) -> Option<u32> {
    let pos = p.node(src)?.pos;
    let id = p.add("envf", [pos[0] + 300.0, pos[1]], std)?;
    let num = |k: &str, d: f64| old.and_then(|o| o.get(k)).and_then(|x| x.as_f64()).unwrap_or(d) as f32;
    let gain = num("gain", 1.0);
    let off = num("offset", 0.0);
    if let Some(n) = p.node_mut(id) {
        n.params.set("attack", num("attack", 5.0));
        n.params.set("release", num("release", 150.0));
        n.params.set("gain", (20.0 * gain.max(1e-3).log10()).clamp(-24.0, 48.0));
        n.params.set("out_min", off);
        n.params.set("out_max", off + 1.0);
    }
    p.connect((src, 2), (id, Jack::In(0)));
    Some(id)
}

pub fn patch_from_json(v: &Value, std: &Standard) -> Patch {
    patch_from_json_warn(v, std, &mut Vec::new())
}

/// `patch_from_json`, with what could not be loaded said in `warn`: a
/// module of a kind this version does not know is left out with its
/// cables (before v0.8.98 silently: e.g. the main TV's input open and
/// black with no word why).
pub fn patch_from_json_warn(v: &Value, std: &Standard, warn: &mut Vec<String>) -> Patch {
    let mut p = Patch::default();
    for n in v.get("nodes").and_then(|a| a.as_array()).into_iter().flatten() {
        let kind = n.get("kind").and_then(|k| k.as_str()).unwrap_or("");
        let Some(m) = crate::patch::modules::make(kind, std) else {
            let id = n.get("id").and_then(|i| i.as_u64());
            let nc = v
                .get("cables")
                .and_then(|a| a.as_array())
                .into_iter()
                .flatten()
                .filter(|c| ["from", "to"].iter().any(|e| c.get(*e).and_then(|a| a.get(0)).and_then(|x| x.as_u64()) == id))
                .count();
            let id = id.map_or("?".to_string(), |i| i.to_string());
            warn.push(format!("unknown module kind \"{kind}\" (node {id}) left out, with its {nc} cable(s)"));
            continue;
        };
        let mut params = m.params().clone();
        // ((v0.8.160) a reverb saved before its overhaul: the plate it was, in real time —
        // `reverb::migrate_old`)
        let mut saved = n.get("params").cloned();
        if kind == "fx_reverb" {
            if let Some(o) = saved.as_mut().and_then(|x| x.as_object_mut()) {
                crate::patch::modules::reverb::migrate_old(o);
            }
        }
        if let Some(ps) = &saved {
            apply_set(&mut params, ps);
        }
        let np = params.0.len();
        let mut depth = vec![0.0; np];
        if let Some(d) = n.get("depth").and_then(|d| d.as_object()) {
            for (i, prm) in params.0.iter().enumerate() {
                let x = d.get(prm.key).or_else(|| param_old_key(kind, prm.key).and_then(|o| d.get(o)));
                if let Some(x) = x.and_then(|x| x.as_f64()) {
                    depth[i] = x as f32;
                }
            }
        }
        if kind == "switcher" {
            if let Some(o) = n.get("params").and_then(|x| x.as_object()) {
                migrate_switcher(&mut params, &mut depth, o);
            }
        }
        if kind == "coax" {
            if let Some(o) = n.get("params").and_then(|x| x.as_object()) {
                migrate_coax_depth(&params, &mut depth, o);
            }
        }
        let mut pinned = crate::patch::default_pins(m.desc(), &params);
        if let Some(arr) = n.get("pinned").and_then(|a| a.as_array()) {
            let keys: Vec<&str> = arr.iter().filter_map(|x| x.as_str()).collect();
            for (i, prm) in params.0.iter().enumerate() {
                pinned[i] = keys.contains(&prm.key);
            }
        }
        let pos = n
            .get("pos")
            .and_then(|a| a.as_array())
            .map(|a| {
                let at = |i: usize| a.get(i).and_then(|v| v.as_f64()).unwrap_or(0.0) as f32;
                [at(0), at(1)]
            })
            .unwrap_or([0.0, 0.0]);
        let id = n.get("id").and_then(|i| i.as_u64()).unwrap_or(0) as u32;
        p.nodes.push(Node {
            id,
            kind: kind.to_string(),
            params,
            pos,
            depth,
            pinned,
            sync: n.get("sync").and_then(|x| x.as_u64()).unwrap_or(0) as u8,
            bypass: n.get("bypass").and_then(|x| x.as_bool()).unwrap_or(false),
            data: n.get("data").and_then(|x| x.as_str()).unwrap_or("").to_string(),
            title: n.get("title").and_then(|x| x.as_str()).unwrap_or("").to_string(),
        });
        p.next_id = p.next_id.max(id + 1);
    }
    // input and output port keys per module kind (one module made per kind)
    let mut in_keys: std::collections::HashMap<String, Vec<&'static str>> = std::collections::HashMap::new();
    let mut out_keys: std::collections::HashMap<String, Vec<&'static str>> = std::collections::HashMap::new();
    for n in &p.nodes {
        if !in_keys.contains_key(&n.kind) {
            let (i, o) = crate::patch::modules::make(&n.kind, std).map(|m| (m.desc().ins.iter().map(|x| x.key).collect(), m.desc().outs.iter().map(|x| x.key).collect())).unwrap_or_default();
            in_keys.insert(n.kind.clone(), i);
            out_keys.insert(n.kind.clone(), o);
        }
    }
    // Audio sources' Envelope output (port 3, before v0.8.59) became the
    // Envelope follower module: one per audio source whose envelope was
    // used, fed from its Mono output, with its old settings
    let old_params: std::collections::HashMap<u32, &Value> = v
        .get("nodes")
        .and_then(|a| a.as_array())
        .into_iter()
        .flatten()
        .filter(|n| n.get("kind").and_then(|k| k.as_str()) == Some("audio_src"))
        .filter_map(|n| Some((n.get("id")?.as_u64()? as u32, n.get("params")?)))
        .collect();
    let mut env_of: std::collections::HashMap<u32, u32> = std::collections::HashMap::new();
    for c in v.get("cables").and_then(|a| a.as_array()).into_iter().flatten() {
        let from = c.get("from").and_then(|a| a.as_array());
        let to = c.get("to").and_then(|a| a.as_array());
        let (Some(f), Some(t)) = (from, to) else { continue };
        let mut fid = f[0].as_u64().unwrap_or(0) as u32;
        let mut fport = f[1].as_u64().unwrap_or(0) as u16;
        // the output by its key (saved since v0.8.90), else by index
        let fkey = f.get(2).and_then(|k| k.as_str());
        let fkind = p.node(fid).map(|n| n.kind.clone()).unwrap_or_default();
        if let Some(j) = fkey.and_then(|k| out_keys.get(&fkind).and_then(|ks| ks.iter().position(|x| *x == k))) {
            fport = j as u16;
        }
        if fkey.is_none() && fport == 3 && fkind == "audio_src" {
            let e = match env_of.get(&fid) {
                Some(&e) => e,
                None => {
                    let Some(e) = migrate_envelope(&mut p, fid, old_params.get(&fid).copied(), std) else { continue };
                    env_of.insert(fid, e);
                    e
                }
            };
            fid = e;
            fport = 0;
        }
        let tid = t[0].as_u64().unwrap_or(0) as u32;
        let jack = match t[1].as_str() {
            Some("in") => {
                let i = t[2].as_u64().unwrap_or(0) as usize;
                let kind = p.node(tid).map(|n| n.kind.clone()).unwrap_or_default();
                let by_key = t.get(3).and_then(|k| k.as_str()).and_then(|k| in_keys.get(&kind).and_then(|ks| ks.iter().position(|x| *x == k)));
                // saved without port keys (before v0.8.30): the SDR had
                // Video 1–3, Audio 1–6
                let i = match by_key {
                    Some(j) => j,
                    None if t.get(3).is_none() && kind == "sdr" => crate::patch::modules::sdr::legacy_input(i),
                    // ((v0.8.136) the RF link's "Other station in" came in after the video)
                    None if t.get(3).is_none() && kind == "rf" && i >= 1 => i + 1,
                    None => i,
                };
                Jack::In(i as u16)
            }
            Some("param") => {
                let key = t[2].as_str().unwrap_or("");
                let found = |k: &str| p.node(tid).and_then(|n| n.params.0.iter().position(|q| q.key == k));
                let alias = p.node(tid).and_then(|n| param_alias(&n.kind, key));
                match found(key).or_else(|| alias.and_then(found)) {
                    Some(i) => Jack::Param(i as u16),
                    None => {
                        // ((v0.8.133) said, as an unknown module is: before, left out silently)
                        let kind = p.node(tid).map(|n| n.kind.clone()).unwrap_or_default();
                        warn.push(format!("cable into the unknown setting \"{key}\" of node {tid} ({kind}) left out"));
                        continue;
                    }
                }
            }
            _ => continue,
        };
        if p.connect((fid, fport), (tid, jack)) {
            if let Some(ph) = c.get("phys") {
                let kind = ph.get("kind").and_then(|x| x.as_u64()).unwrap_or(0) as u8;
                let length = ph.get("length").and_then(|x| x.as_f64()).unwrap_or(1.0) as f32;
                if let Some(cb) = p.cables.last_mut() {
                    cb.phys = Some(CablePhys { kind, length });
                }
            }
        }
    }
    p.ram_load = v.get("ram_load").and_then(|x| x.as_bool()).unwrap_or(false);
    p.mod_rate = v.get("mod_rate").and_then(|x| x.as_u64()).unwrap_or(0).min(crate::patch::MOD_RATES.len() as u64 - 1) as u8;
    p.sanitize(std);
    p
}

pub fn to_json(c: &Controls, display: &ParamSet) -> String {
    let v = json!({
        "format": "ntsc-synth-preset/2",
        "system": c.system.label(),
        // (the main TV's settings, as older versions read them)
        "receiver": set_to_json(&{
            let mut d = c.dec.clone();
            if let Some(n) = c.patch.tv_ids().first().and_then(|&id| c.patch.node(id)) {
                d.copy_values(&n.params);
            }
            d
        }),
        "display": set_to_json(display),
        // (the TVs' settings are in their nodes; "receiver" is a copy of the
        // main TV's for older versions: when loading, the node's win)
        "tv_settings_in_nodes": true,
        "patch": patch_to_json(&c.patch),
    });
    serde_json::to_string_pretty(&v).unwrap_or_default()
}

/// Load a preset. Ok: the warnings (the preset loaded, but part of it was
/// not understood, e.g. an unknown "system" — the current one is kept);
/// Err: not a preset at all. A preset defines the receiver fully: settings
/// it does not name are the defaults, not the previous preset's.
pub fn apply_json(c: &mut Controls, display: &mut ParamSet, text: &str) -> Result<Vec<String>, String> {
    let v: Value = serde_json::from_str(text).map_err(|e| e.to_string())?;
    let mut warn = Vec::new();
    if let Some(s) = v.get("system").and_then(|s| s.as_str()) {
        // any spelling `--sys` takes ("PAL-BG", "pal-b/g", "PAL-N"); an
        // unknown one keeps the current system and says so
        match System::parse(s) {
            Ok(sys) => c.system = sys,
            Err(e) => warn.push(format!("preset system: {e} — kept {}", c.system.label())),
        }
    }
    let std = Standard::new(c.system);
    let rx = v.get("receiver").filter(|g| g.is_object());
    c.dec = crate::decoder::decoder_params();
    if let Some(g) = rx {
        apply_set(&mut c.dec, g);
    }
    if let Some(g) = v.get("display").filter(|g| g.is_object()) {
        display.reset();
        apply_set(display, g);
    }
    if let Some(p) = v.get("patch") {
        c.patch = patch_from_json_warn(p, &std, &mut warn);
        // The main TV's settings are its node's params (every TV keeps its
        // own since 0.8.90; saved presets mark it). Presets before 0.8.90
        // kept them only in "receiver" (the node's values were unused):
        // without the mark, the keys "receiver" names override the node's
        // — only those, so a hand-written `"receiver": {}` or a partial set
        // leaves the rest of the node as it is. (0.8.90–0.8.92 saves carry
        // the same values in both.)
        let marked = v.get("tv_settings_in_nodes").and_then(|b| b.as_bool()).unwrap_or(false);
        if let (false, Some(g)) = (marked, rx) {
            if let Some(n) = c.patch.tv_ids().first().copied().and_then(|id| c.patch.node_mut(id)) {
                apply_set(&mut n.params, g);
            }
        }
        return Ok(warn);
    }
    // ---- version 1 (fixed chain) → linear patch
    let enabled = |key: &str| -> Vec<(String, Value)> {
        v.get(key)
            .and_then(|a| a.as_array())
            .into_iter()
            .flatten()
            .filter(|e| e.get("enabled").and_then(|b| b.as_bool()).unwrap_or(false))
            .map(|e| (e.get("id").and_then(|i| i.as_str()).unwrap_or("").to_string(), e.get("params").cloned().unwrap_or(Value::Null)))
            .collect()
    };
    let pics = enabled("picture_chain");
    let devs = enabled("chain");
    let pk: Vec<&str> = pics.iter().map(|p| p.0.as_str()).collect();
    let dk: Vec<&str> = devs.iter().map(|p| p.0.as_str()).collect();
    let (mut patch, ids) = crate::patch::linear(&std, &pk, &dk);
    let set = |patch: &mut Patch, id: Option<u32>, val: &Value| {
        if let Some(n) = id.and_then(|id| patch.node_mut(id)) {
            apply_set(&mut n.params, val);
        }
    };
    // ids: source, pictures…, encoder, devices…, tv
    if let Some(&Some(src)) = ids.first() {
        if let Some(n) = patch.node_mut(src) {
            if let Some(t) = v.get("timing").and_then(|t| t.as_u64()) {
                n.params.set("timing", t as f32);
            }
            if let Some(f) = v.get("frame_a") {
                apply_set(&mut n.params, f);
            }
        }
    }
    for (k, (_, prm)) in pics.iter().enumerate() {
        set(&mut patch, ids[1 + k], prm);
    }
    let enc = ids[1 + pics.len()];
    if let Some(g) = v.get("generator") {
        set(&mut patch, enc, g);
    }
    if let Some(t) = v.get("cc_text").and_then(|t| t.as_str()) {
        if let Some(n) = enc.and_then(|e| patch.node_mut(e)) {
            n.data = t.to_string();
        }
    }
    for (k, (_, prm)) in devs.iter().enumerate() {
        set(&mut patch, ids[2 + pics.len() + k], prm);
    }
    c.patch = patch;
    c.dec_to_main_tv();
    Ok(warn)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// (v0.8.127) A LaserDisc saved with `cnr` (15 MHz) loads with `vcnr` 27 dB higher (30 kHz);
    /// a set with the new key is left alone.
    #[test]
    fn ld_cnr_migrates() {
        let std = Standard::new(System::NtscM);
        let st = crate::stages::make("laserdisc", &std).unwrap();
        let mut p = st.params().clone();
        apply_set(&mut p, &json!({"cnr": 40.0}));
        assert_eq!(p.get("vcnr"), 67.0);
        let mut q = st.params().clone();
        apply_set(&mut q, &json!({"cnr": 51.0, "vcnr": 60.0}));
        assert_eq!(q.get("vcnr"), 60.0);
    }

    /// (v0.8.130) A satellite link saved with `cnr_db` (the C/N in its IF) loads with the same
    /// C/N in its IF under `cnr27_db` (in 27 MHz: 18 MHz IF → 1.76 dB less); a set with the new
    /// key is left alone; a cable and a modulation depth on the old key land on the new one.
    #[test]
    fn switcher_before_v0_8_133_migrates() {
        // (v0.8.133) a vision mixer saved before the key mask: its wipe flip-flops as it did,
        // the choices' modulation depths keep their steps, the luma key keys where it did; a
        // cable into a setting this version does not know is said
        let std = Standard::new(System::NtscM);
        let v = json!({"nodes": [
            {"id": 1, "kind": "lfo", "params": {}, "pos": [0, 0]},
            {"id": 2, "kind": "switcher", "params": {"mode": 6.0, "reverse": 1.0, "pattern": 2.0, "key_clip": 0.4, "key_gain": 10.0, "key_invert": 1.0},
             "depth": {"pattern": 0.5, "reverse": 0.6, "key_clip": 0.2}, "pos": [0, 0]},
            {"id": 3, "kind": "switcher", "params": {"mask": 0.0, "reverse": 1.0}, "pos": [0, 0]}
        ], "cables": [{"from": [1, 0], "to": [2, "param", "pattern"]}, {"from": [1, 0], "to": [2, "param", "wobble"]}]});
        let mut warn = Vec::new();
        let pt = patch_from_json_warn(&v, &std, &mut warn);
        let n = pt.node(2).unwrap();
        let at = |k: &str| n.params.0.iter().position(|q| q.key == k).unwrap();
        assert_eq!(n.params.idx("reverse"), 3, "flip-flop, reversed");
        assert!((n.depth[at("pattern")] - 0.2).abs() < 1e-6 && (n.depth[at("reverse")] - 0.2).abs() < 1e-6);
        assert!((n.params.get("key_clip") - 0.55).abs() < 1e-6 && (n.depth[at("key_clip")] + 0.2).abs() < 1e-6, "{}", n.params.get("key_clip"));
        assert_eq!(pt.node(3).unwrap().params.idx("reverse"), 1, "saved by this version: as it is");
        assert!(warn.iter().any(|w| w.contains("wobble") && w.contains("switcher")), "{warn:?}");
    }

    #[test]
    fn coax_before_v0_8_135_migrates() {
        // (v0.8.135) the equaliser's share of the loss becomes the length it is set for
        let std = Standard::new(System::NtscM);
        let v = json!({"nodes": [{"id": 1, "kind": "coax", "params": {"type": 1.0, "length": 300.0, "eq": 25.0}, "pos": [0, 0]}], "cables": []});
        let pt = patch_from_json(&v, &std);
        let n = pt.node(1).unwrap();
        assert!((n.params.get("eq_m") - 75.0).abs() < 1e-4, "{}", n.params.get("eq_m"));
        assert_eq!(n.params.idx("type"), 1);
        // its modulation: as far up at full depth (the length's 0.2 of 1000 m on 300 m: ×1.667,
        // the equaliser's 0.1 of 300 m on 75 m: ×1.4); none stays none, 0 % is off
        let v = json!({"nodes": [{"id": 1, "kind": "coax", "params": {"length": 300.0, "eq": 25.0}, "depth": {"length": 0.2, "eq": -0.1}, "pos": [0, 0]},
                                 {"id": 2, "kind": "coax", "params": {"length": 30.0, "eq": 0.0}, "pos": [0, 0]}], "cables": []});
        let pt = patch_from_json(&v, &std);
        let n = pt.node(1).unwrap();
        let d = |k: &str| n.depth[n.params.0.iter().position(|q| q.key == k).unwrap()];
        assert!((10f32.powf(4.0 * d("length")) - 500.0 / 300.0).abs() < 1e-4, "{}", d("length"));
        assert!((10f32.powf(-4.0 * d("eq_m")) - 105.0 / 75.0).abs() < 1e-4, "{}", d("eq_m"));
        let m = pt.node(2).unwrap();
        assert!(m.depth.iter().all(|&x| x == 0.0) && m.params.get("eq_m") <= crate::stages::cable::EQ_OFF_M);
    }

    /// (v0.8.136) An RF link saved before its remaster opens as it was: levels re the standard's,
    /// the depth in %, amplitudes in dB, the C/N as an antenna level, the release's 50 dB time,
    /// the mains after Auto, what the old link lacked off; its cables into renamed settings and
    /// by index into the audio jacks keep. A remastered one is left alone.
    #[test]
    fn rf_link_before_its_remaster() {
        let std = Standard::new(System::NtscM);
        let st = crate::stages::make("rf", &std).unwrap();
        let mut p = st.params().clone();
        apply_set(&mut p, &json!({"sound_db": -16.0, "am_depth": 0.5, "echo1_amp": 0.1, "echo2_amp": 0.0, "cnr_db": 40.0, "agc_release_ms": 100.0, "ps_mains": 1.0}));
        assert_eq!(p.get("snd_rel_db"), -3.0);
        assert_eq!(p.get("am_pct"), 50.0);
        assert!((p.get("echo1_db") + 20.0).abs() < 1e-4 && p.get("echo2_db") <= crate::stages::rf::ECHO_OFF_DB);
        assert_eq!(p.get("level_dbuv"), 49.0);
        assert!((p.get("agc_rel50_ms") - 575.6).abs() < 0.1);
        assert_eq!(p.idx("mains"), 2);
        assert!(!p.on("aft") && !p.on("noise_inv") && !p.on("tx_clamp") && p.get("white_clip") >= 140.0 && p.get("xmod_dbuv") >= crate::stages::rf::XMOD_NEVER);
        let mut q = st.params().clone();
        apply_set(&mut q, &json!({"snd_rel_db": 2.0, "cnr_db": 10.0}));
        assert!(q.on("aft") && q.get("snd_rel_db") == 2.0 && q.get("level_dbuv") == 70.0);
        // the cables: into the old C/N, and an old patch's (no port keys) into Audio L by index
        let v = json!({"nodes": [{"id": 1, "kind": "lfo", "params": {}, "pos": [0, 0]}, {"id": 2, "kind": "rf", "params": {"cnr_db": 30.0}, "depth": {"cnr_db": 0.25}, "pos": [0, 0]}, {"id": 3, "kind": "audio_src", "params": {}, "pos": [0, 0]}],
                       "cables": [{"from": [1, 0], "to": [2, "param", "cnr_db"]}, {"from": [3, 0], "to": [2, "in", 1]}]});
        let pt = patch_from_json(&v, &std);
        let n = pt.node(2).unwrap();
        let li = n.params.0.iter().position(|q| q.key == "level_dbuv").unwrap();
        assert_eq!(n.depth[li], 0.25);
        assert!(pt.cables.iter().any(|c| c.to == (2, Jack::Param(li as u16))), "the modulation cable");
        assert!(pt.cables.iter().any(|c| c.to == (2, Jack::In(2))), "the audio cable to Audio L in");
    }

    #[test]
    fn satellite_cnr_migrates() {
        let std = Standard::new(System::NtscM);
        let st = crate::stages::make("satellite", &std).unwrap();
        let mut p = st.params().clone();
        apply_set(&mut p, &json!({"cnr_db": 20.0, "rx_bw": 0}));
        assert!((p.get("cnr27_db") - (20.0 - 10.0 * (27.0f32 / 18.0).log10())).abs() < 1e-4, "{}", p.get("cnr27_db"));
        let mut q = st.params().clone();
        apply_set(&mut q, &json!({"cnr_db": 12.0}));
        assert_eq!(q.get("cnr27_db"), 12.0);
        let mut r = st.params().clone();
        apply_set(&mut r, &json!({"cnr_db": 12.0, "cnr27_db": 9.0}));
        assert_eq!(r.get("cnr27_db"), 9.0);
        let v = json!({"nodes": [
            {"id": 1, "kind": "lfo", "params": {}, "pos": [0, 0]},
            {"id": 2, "kind": "satellite", "params": {"cnr_db": 15.0}, "depth": {"cnr_db": 0.25}, "pos": [0, 0]}
        ], "cables": [{"from": [1, 0], "to": [2, "param", "cnr_db"]}]});
        let pt = patch_from_json(&v, &std);
        let n = pt.node(2).unwrap();
        let i = n.params.0.iter().position(|q| q.key == "cnr27_db").unwrap();
        assert_eq!(n.depth[i], 0.25);
        assert!(pt.cables.iter().any(|c| c.to == (2, crate::patch::Jack::Param(i as u16))), "the cable lost");
    }

    /// (v0.8.120) A VCR saved with the old speed keys (`speed` = playback, `rec_speed` =
    /// recorded, 0: the same) loads with the same speeds under the new ones (`rec_spd` =
    /// recorded, `play_spd` = playback, 0: as recorded); a set with the new keys is left alone.
    #[test]
    fn vcr_speed_keys_migrate() {
        let std = Standard::new(System::NtscM);
        let st = crate::stages::make("vcr", &std).unwrap();
        let load = |v: Value| {
            let mut p = st.params().clone();
            apply_set(&mut p, &v);
            (p.idx("rec_spd"), p.idx("play_spd"))
        };
        // EP recorded, played at SP
        assert_eq!(load(json!({"speed": 0, "rec_speed": 3})), (2, 1));
        // the same speed both ways (rec_speed 0): recorded at LP, played as recorded
        assert_eq!(load(json!({"speed": 1})), (1, 0));
        assert_eq!(load(json!({"speed": 2, "rec_speed": 0})), (2, 0));
        // new keys win
        assert_eq!(load(json!({"rec_spd": 1, "play_spd": 0, "speed": 2})), (1, 0));
        // nothing about speeds: the defaults
        assert_eq!(load(json!({"format": 1})), (0, 0));
        // (v0.8.122) the line NR: turned up before its modes → set by hand, amount kept;
        // left at the old default (0: no line NR) → the default mode — (v0.8.126) off, as it
        // played when saved; a saved mode wins
        let nr = |v: Value| {
            let mut p = st.params().clone();
            apply_set(&mut p, &v);
            (p.idx("nr_mode"), p.get("nr"))
        };
        assert_eq!(nr(json!({"nr": 0.5})), (2, 0.5));
        assert_eq!(nr(json!({"nr": 0.0})).0, 1);
        assert_eq!(nr(json!({"nr": 0.5, "nr_mode": 1})).0, 1);
    }

    /// Cable outputs are saved with their port key and found by it (an
    /// index that no longer matches the key is corrected); without a key
    /// the index is used. The "receiver" set becomes the main TV's settings;
    /// saving writes the main TV's values there.
    /// Preset values are limited to their parameters' ranges (receiver
    /// set, nodes): `peak_freq` 0 (crashed the receiver before v0.8.98),
    /// contrast −5, input 7, killer_delay 1e9, a negative time constant.
    /// An unknown module kind is left out with a warning naming it.
    #[test]
    fn preset_values_are_limited_and_unknown_modules_named() {
        let c = Controls::new();
        let mut v: Value = serde_json::from_str(&to_json(&c, &ParamSet::default())).unwrap();
        let bad = json!({"peak_freq": 0.0, "contrast": -5.0, "input": 7.0, "killer_delay": 1e9, "acc_tau": -3.0, "yc": 99.0, "afc_auto": 0.3});
        v["receiver"] = bad.clone();
        v.as_object_mut().unwrap().remove("tv_settings_in_nodes");
        let tv = c.patch.tv_ids()[0];
        for n in v["patch"]["nodes"].as_array_mut().unwrap() {
            if n["id"] == json!(tv) {
                n["params"] = bad.clone();
            }
        }
        v["patch"]["nodes"].as_array_mut().unwrap().push(json!({"id": 77, "kind": "wobbulator", "params": {}}));
        v["patch"]["cables"].as_array_mut().unwrap().push(json!({"from": [77, 0], "to": [tv, "in", 0]}));
        let mut c2 = Controls::new();
        let w = apply_json(&mut c2, &mut ParamSet::default(), &v.to_string()).unwrap();
        assert!(w.iter().any(|w| w.contains("wobbulator") && w.contains("77") && w.contains("1 cable")), "{w:?}");
        for ps in [c2.dec.clone(), c2.main_rx()] {
            assert_eq!(ps.get("peak_freq"), 1.0);
            assert_eq!(ps.get("contrast"), 0.2);
            assert_eq!(ps.idx("input"), 3);
            assert_eq!(ps.get("killer_delay"), 60.0);
            assert_eq!(ps.get("acc_tau"), 0.1);
            assert!(!ps.on("afc_auto"));
            for p in &ps.0 {
                assert_eq!(p.clamp_value(p.value), p.value, "{} out of range", p.key);
            }
        }
        // `set` (simtest --set / --dec) and a non-finite value
        let mut ps = crate::decoder::decoder_params();
        ps.set("peak_freq", 0.02);
        assert_eq!(ps.get("peak_freq"), 1.0);
        ps.set("saturation", f32::NAN);
        assert_eq!(ps.get("saturation"), 1.0);
    }

    #[test]
    fn output_keys_and_main_tv_settings() {
        let std = Standard::new(System::NtscM);
        let mut c = Controls::new();
        let tv = c.patch.tv_ids()[0];
        let enc = c.patch.nodes.iter().find(|n| n.kind == "encoder").unwrap().id;
        c.patch.connect((enc, 1), (tv, Jack::In(1)));
        c.patch.node_mut(tv).unwrap().params.set("input", 1.0);
        let text = to_json(&c, &ParamSet::default());
        let v: Value = serde_json::from_str(&text).unwrap();
        let has_key = v["patch"]["cables"].as_array().unwrap().iter().any(|x| x["from"][0] == enc && x["from"][2] == "y");
        assert!(has_key, "{}", v["patch"]["cables"]);
        assert_eq!(v["receiver"]["input"], json!(1.0));
        // a wrong index with the right key, and an old cable without a key
        let mut v2 = v.clone();
        for x in v2["patch"]["cables"].as_array_mut().unwrap() {
            if x["from"][2] == "y" {
                x["from"][1] = json!(7);
            }
            if x["from"][2] == "video" {
                x["from"] = json!([enc, 0]);
            }
        }
        let p = patch_from_json(&v2["patch"], &std);
        assert!(p.cables.iter().any(|x| x.from == (enc, 1) && x.to == (tv, Jack::In(1))));
        assert!(p.cables.iter().any(|x| x.from == (enc, 0) && x.to == (tv, Jack::In(0))));
        // an old preset: the TV node at Composite, the Receiver tab at S-Video
        let mut v3 = v.clone();
        v3.as_object_mut().unwrap().remove("tv_settings_in_nodes");
        for n in v3["patch"]["nodes"].as_array_mut().unwrap() {
            if n["id"] == tv {
                n["params"]["input"] = json!(0.0);
            }
        }
        let mut c3 = Controls::new();
        apply_json(&mut c3, &mut ParamSet::default(), &v3.to_string()).unwrap();
        assert_eq!(c3.patch.node(tv).unwrap().params.idx("input"), 1);
        assert_eq!(c3.main_rx().idx("input"), 1);
    }

    /// Items 40 / 41 (pass 2): the "receiver" set applies only the keys it
    /// names, and only to presets without the node mark (older versions);
    /// a marked preset's TV node wins; settings a preset does not name are
    /// the defaults, not the previous preset's; "system" takes any spelling
    /// `--sys` takes, an unknown one is reported and the system kept.
    #[test]
    fn receiver_keys_and_system_names() {
        let mut c = Controls::new();
        let tv = c.patch.tv_ids()[0];
        c.patch.node_mut(tv).unwrap().params.set("input", 1.0);
        c.patch.node_mut(tv).unwrap().params.set("hue", 12.0);
        let base: Value = serde_json::from_str(&to_json(&c, &ParamSet::default())).unwrap();
        let load = |v: &Value, c: &mut Controls| apply_json(c, &mut ParamSet::default(), &v.to_string()).unwrap();
        // hand-written: "receiver": {} (no mark) → the node's input 1 stays
        let mut v = base.clone();
        v.as_object_mut().unwrap().remove("tv_settings_in_nodes");
        v["receiver"] = json!({});
        let mut c2 = Controls::new();
        c2.dec.set("hue", 30.0); // a previous preset's leftover
        assert!(load(&v, &mut c2).is_empty());
        assert_eq!(c2.main_rx().idx("input"), 1);
        assert_eq!(c2.main_rx().get("hue"), 12.0);
        assert_eq!(c2.dec.get("hue"), 0.0, "previous preset's receiver value left over");
        // partial, old preset: only the named key overrides the node
        v["receiver"] = json!({"input": 2.0});
        load(&v, &mut c2);
        assert_eq!(c2.main_rx().idx("input"), 2);
        assert_eq!(c2.main_rx().get("hue"), 12.0);
        // marked (saved by this version): the node wins
        let mut v = base.clone();
        v["receiver"]["input"] = json!(3.0);
        load(&v, &mut c2);
        assert_eq!(c2.main_rx().idx("input"), 1);
        // system names
        for (name, sys) in [("PAL-BG", System::PalBG), ("pal-b/g", System::PalBG), ("PAL-N", System::PalN), ("SECAM-L", System::SecamL)] {
            let mut v = base.clone();
            v["system"] = json!(name);
            let mut c3 = Controls::new();
            assert!(load(&v, &mut c3).is_empty(), "{name}");
            assert_eq!(c3.system, sys, "{name}");
        }
        let mut v = base.clone();
        v["system"] = json!("XYZ");
        let mut c3 = Controls::new();
        c3.system = System::SecamL;
        let w = load(&v, &mut c3);
        assert_eq!(c3.system, System::SecamL);
        assert!(w.len() == 1 && w[0].contains("XYZ"), "{w:?}");
    }

    /// An audio source's Envelope output (before v0.8.59) loads as an
    /// Envelope follower fed from its Mono output, with the old settings,
    /// driving what the envelope drove; one follower per audio source.
    #[test]
    fn audio_envelope_becomes_a_follower() {
        let std = Standard::new(System::NtscM);
        let old = json!({"nodes": [
            {"id": 1, "kind": "audio_src", "params": {"gain": 2.0, "offset": 0.1, "attack": 12.0, "release": 400.0}, "pos": [10, 20]},
            {"id": 2, "kind": "lfo", "params": {}, "pos": [0, 0]},
            {"id": 3, "kind": "mixer", "params": {}, "pos": [0, 0]}
        ], "cables": [
            {"from": [1, 3], "to": [2, "param", "rate"]},
            {"from": [1, 3], "to": [3, "in", 1]},
            {"from": [1, 0], "to": [3, "in", 0]}
        ]});
        let p = patch_from_json(&old, &std);
        let env: Vec<&Node> = p.nodes.iter().filter(|n| n.kind == "envf").collect();
        assert_eq!(env.len(), 1);
        let e = env[0];
        assert_eq!(e.params.get("attack"), 12.0);
        assert_eq!(e.params.get("release"), 400.0);
        assert!((e.params.get("gain") - 6.0206).abs() < 1e-3);
        assert!((e.params.get("out_min") - 0.1).abs() < 1e-6 && (e.params.get("out_max") - 1.1).abs() < 1e-6);
        let has = |f: (u32, u16), t: (u32, Jack)| p.cables.iter().any(|c| c.from == f && c.to == t);
        assert!(has((1, 2), (e.id, Jack::In(0))), "Mono -> follower");
        let rate = p.node(2).unwrap().params.0.iter().position(|q| q.key == "rate").unwrap() as u16;
        assert!(has((e.id, 0), (2, Jack::Param(rate))));
        assert!(has((e.id, 0), (3, Jack::In(1))));
        assert!(has((1, 0), (3, Jack::In(0))), "other outputs untouched");
    }

    /// SDR cables saved before v0.8.30 (Video 1–3, Audio 1–6, no port keys)
    /// land on the same inputs today; new saves carry the port key and
    /// load back on the same index.
    #[test]
    fn sdr_inputs_old_and_new_layout() {
        let std = Standard::new(System::NtscM);
        let old = json!({"nodes": [
            {"id": 1, "kind": "source", "params": {}, "pos": [0, 0]},
            {"id": 2, "kind": "sdr", "params": {}, "pos": [0, 0]}
        ], "cables": [
            {"from": [1, 0], "to": [2, "in", 2]},
            {"from": [1, 1], "to": [2, "in", 3]},
            {"from": [1, 2], "to": [2, "in", 8]}
        ]});
        let p = patch_from_json(&old, &std);
        let mut ins: Vec<u16> = p.cables.iter().filter_map(|c| if let Jack::In(i) = c.to.1 { Some(i) } else { None }).collect();
        ins.sort();
        // Video 3 stays 2; Audio 1 (3) → 8; Audio 6 (8) → 13
        assert_eq!(ins, vec![2, 8, 13]);
        let v = patch_to_json(&p);
        assert!(v["cables"].as_array().unwrap().iter().any(|c| c["to"][3] == "a1"));
        let p2 = patch_from_json(&v, &std);
        let mut ins2: Vec<u16> = p2.cables.iter().filter_map(|c| if let Jack::In(i) = c.to.1 { Some(i) } else { None }).collect();
        ins2.sort();
        assert_eq!(ins2, ins);
    }

    /// Patches saved before the band ports load as they were: the SDR's
    /// cables keep their ends (by key, by index, and the pre-v0.8.30 index
    /// map), its new settings take their defaults; a band cable is saved with
    /// its port keys and comes back.
    #[test]
    fn rf_band_old_patches_load_unchanged() {
        let _cap = crate::rf::test_cap::Cap::new("rf_band_old_patches_load_unchanged", 120.0);
        let std = Standard::new(System::NtscM);
        let old = json!({
            "nodes": [
                {"id": 1, "kind": "source", "params": {}},
                {"id": 2, "kind": "encoder", "params": {}},
                {"id": 3, "kind": "sdr", "params": {"start": 60.0, "rate": 2.0, "v1_db": -25.0}},
                {"id": 4, "kind": "tv", "params": {}}
            ],
            "cables": [
                {"from": [1, 0], "to": [2, "in", 0]},
                {"from": [2, 0, "composite"], "to": [3, "in", 0, "v1"]},
                {"from": [3, 0, "video"], "to": [4, "in", 0]},
                {"from": [2, 0], "to": [3, "in", 3]}
            ]
        });
        let p = patch_from_json(&old, &std);
        let sdr = p.node(3).unwrap();
        assert_eq!((sdr.params.get("start"), sdr.params.get("rate"), sdr.params.get("v1_db")), (60.0, 2.0, -25.0));
        assert_eq!((sdr.params.get("ant_fs_dbm"), sdr.params.get("ant_db"), sdr.params.get("tx_fs_dbm"), sdr.params.get("band_out")), (-10.0, 0.0, -10.0, 0.0));
        let ends: Vec<((u32, u16), (u32, Jack))> = p.cables.iter().map(|c| (c.from, c.to)).collect();
        assert_eq!(ends, vec![((1, 0), (2, Jack::In(0))), ((2, 0), (3, Jack::In(0))), ((3, 0), (4, Jack::In(0))), ((2, 0), (3, Jack::In(8)))]);
        // a band cable: saved with its keys, loaded back
        let mut p2 = p.clone();
        let s5 = p2.add("sdr", [0.0, 0.0], &std).unwrap();
        assert!(p2.connect((3, 3), (s5, Jack::In(16))));
        let v = patch_to_json(&p2);
        let c = v["cables"].as_array().unwrap().iter().find(|c| c["to"][0] == json!(s5)).unwrap().clone();
        assert_eq!(c, json!({"from": [3, 3, "band"], "to": [s5, "in", 16, "band"]}));
        let p3 = patch_from_json(&v, &std);
        assert!(p3.cables.iter().any(|c| c.from == (3, 3) && c.to == (s5, Jack::In(16))));
        assert_eq!(p3.cables.len(), p2.cables.len());
    }
}
