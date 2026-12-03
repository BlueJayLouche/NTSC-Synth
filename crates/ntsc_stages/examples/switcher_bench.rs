//! (v0.8.133) The vision mixer alone, for profiling and checking: `cargo build --profile prof
//! -p ntsc_stages --example switcher_bench`, then `switcher_bench NTSC 40 [key=value …]`. Two
//! frames of composite (the line table's syncs and burst; A: an 8-step luma staircase under
//! eight chroma phases, B: the staircase the other way with the phases turned) through the
//! mixer in each of its main states (bypass, A cut through the reference, B re-timed, mix with
//! and without B's chroma turned, wipe plain and with the generator, the keys with and without
//! the mask), the settings given added to every state; prints the time a frame and a hash of
//! the output for each (an optimisation must leave the hashes unchanged).

use ntsc_base::dsp::rc_step;
use ntsc_base::stage::{wire, Block, Ctx};
use ntsc_base::standard::{ColorSystem, Pulse, Standard, System};
use std::f64::consts::PI;

/// One frame of the test signal: `flip` mirrors the staircase and turns the chroma.
fn frame(std: &Standard, f: u64, flip: bool) -> Vec<f32> {
    let spl = std.spl;
    let tab = std.line_table(f % 2);
    let mut out = vec![0.0f32; spl * std.lines];
    let pal = std.color == ColorSystem::Pal;
    let span = (std.v_white - std.v_black) as f64;
    for (i, li) in tab.iter().enumerate() {
        let n0 = f * (spl * std.lines) as u64 + (i * spl) as u64;
        let alt = if pal { std.pal_vswitch(f, i) as f64 } else { 1.0 };
        for k in 0..spl {
            let t = std.t_of(k as f64);
            let hh = 0.5 / std.fh;
            let pulse = |t: f64, w: f64| rc_step(t, std.sync_rise) - rc_step(t - w, std.sync_rise);
            let pw = |p: Pulse| match p {
                Pulse::HSync => std.hsync_w,
                Pulse::Eq => std.eq_w,
                Pulse::Broad => std.broad_w,
                Pulse::None => 0.0,
            };
            let mut v = std.v_sync as f64 * (pulse(t, pw(li.first)) + pulse(t - hh, pw(li.second)));
            let th = 2.0 * PI * std.sc_phase(n0 + k as u64);
            if li.burst && std.color != ColorSystem::Secam {
                let b0 = std.burst_start;
                let b1 = b0 + std.burst_cycles / std.fsc;
                let env = rc_step(t - b0, std.burst_rise) - rc_step(t - b1, std.burst_rise);
                let a = std.burst_amp as f64;
                v += env * if pal { a * std::f64::consts::FRAC_1_SQRT_2 * (-th.sin() + alt * th.cos()) } else { -a * th.sin() };
            }
            if li.video.is_some() {
                let g = rc_step(t - std.active_start, std.blank_rise) - rc_step(t - std.active_end, std.blank_rise);
                let x = ((t - std.active_start) / (std.active_end - std.active_start)).clamp(0.0, 0.999);
                let x = if flip { 0.999 - x } else { x };
                let bar = (8.0 * x).floor();
                let y = std.v_black as f64 + span * 0.8 * bar / 7.0;
                let ph = bar * PI / 4.0 + if flip { PI / 3.0 } else { 0.0 };
                let (u, w) = (0.25 * span * ph.cos(), 0.25 * span * ph.sin());
                let c = if std.color == ColorSystem::Secam { 0.0 } else { u * th.sin() + alt * w * th.cos() };
                v += g * (y + c);
            }
            out[i * spl + k] = v as f32;
        }
    }
    out
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let sys = match args.get(1).map(|s| s.as_str()) {
        Some("PAL") => System::PalBG,
        Some("SECAM") => System::SecamL,
        _ => System::NtscM,
    };
    let frames: u64 = args.get(2).and_then(|s| s.parse().ok()).unwrap_or(40);
    let std = Standard::new(sys);
    let n = std.spl * std.lines;
    // (the colour framing repeats every 4 frames — PAL's sequence)
    let a: Vec<Vec<f32>> = (0..4).map(|f| frame(&std, f, false)).collect();
    let b: Vec<Vec<f32>> = (0..4).map(|f| frame(&std, f, true)).collect();
    let extra: Vec<(String, f32)> = args.iter().skip(3).filter_map(|kv| kv.split_once('=').map(|(k, v)| (k.to_string(), v.parse().unwrap_or(0.0)))).collect();
    let states: &[(&str, &[(&str, f32)])] = &[
        ("bypass", &[("mode", 0.0)]),
        // ((v0.8.133) A on air through the mixer's reference; B re-timed; B's chroma turned)
        ("cut A", &[("mode", 2.0)]),
        ("B timed", &[("mode", 1.0), ("h_phase", -0.53)]),
        ("mix", &[("mode", 3.0), ("tbar", 0.5)]),
        ("mix SC", &[("mode", 3.0), ("tbar", 0.5), ("sc_err", 10.0)]),
        ("wipe", &[("mode", 6.0), ("tbar", 0.5), ("pattern", 3.0), ("border", 0.03)]),
        ("wipe+mods", &[("mode", 6.0), ("tbar", 0.5), ("pattern", 3.0), ("rotation", 30.0), ("mult_h", 2.0), ("mod_amp", 4.0)]),
        ("clock", &[("mode", 6.0), ("tbar", 0.4), ("pattern", 10.0), ("mod_amp", 3.0)]),
        ("luma key", &[("mode", 7.0), ("tbar", 1.0)]),
        ("luma+mask", &[("mode", 7.0), ("tbar", 1.0), ("mask", 2.0)]),
        ("chroma key", &[("mode", 8.0), ("tbar", 1.0)]),
        ("chroma+mask", &[("mode", 8.0), ("tbar", 1.0), ("mask", 1.0)]),
    ];
    for (name, kv) in states {
        let mut st = ntsc_stages::make("switcher", &std).unwrap();
        for (k, v) in kv.iter() {
            st.params_mut().set(k, *v);
        }
        for (k, v) in &extra {
            st.params_mut().set(k, *v);
        }
        let (mut dt, mut h) = (0.0f64, 0xcbf29ce484222325u64);
        for f in 0..frames {
            let ctx = Ctx { std: &std, frame: f, abs_start: f * n as u64 };
            let mut blk = Block { video: a[(f % 4) as usize].clone(), ..Block::new() };
            blk.set_wire(wire::B_VIDEO, b[(f % 4) as usize].clone());
            let t0 = std::time::Instant::now();
            st.process(&ctx, &mut blk);
            std::hint::black_box(&blk.video);
            if f >= 2 {
                dt += t0.elapsed().as_secs_f64();
            }
            for &x in &blk.video {
                h = (h ^ x.to_bits() as u64).wrapping_mul(0x100000001b3);
            }
        }
        println!("{sys:?} {name:<12} {:6.2} ms a frame  hash {h:016x}", 1000.0 * dt / (frames - 2).max(1) as f64);
    }
}
