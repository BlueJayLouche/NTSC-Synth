//! (v0.8.135) The coax cable alone, for profiling and checking: `cargo build --profile prof
//! -p ntsc_stages --example coax_bench`, then `coax_bench NTSC 40`. Frames of composite (the
//! line table's syncs and burst, an 8-step luma staircase under eight chroma phases) through
//! the cable in each of its main states (a patch lead, a long run, a thin run with its
//! equaliser, a 50 Ω cable's echo, a low-impedance source ringing in an open cable, a consumer
//! output's ghost, the ground loop); prints the time a frame and a hash of the output for each
//! (an optimisation must leave the hashes unchanged), and the time a setting's change takes (a
//! redesign: a modulated knob's, once a frame).

use ntsc_base::dsp::rc_step;
use ntsc_base::stage::{Block, Ctx};
use ntsc_base::standard::{ColorSystem, Pulse, Standard, System};
use std::f64::consts::PI;

/// One frame of the test signal.
fn frame(std: &Standard, f: u64) -> Vec<f32> {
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
                let bar = (8.0 * x).floor();
                let y = std.v_black as f64 + span * 0.8 * bar / 7.0;
                let ph = bar * PI / 4.0;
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
    let src: Vec<Vec<f32>> = (0..2).map(|f| frame(&std, f)).collect();
    let states: &[(&str, &[(&str, f32)])] = &[
        ("lead 2 m", &[("length", 2.0)]),
        ("30 m", &[("length", 30.0)]),
        ("300 m", &[("length", 300.0)]),
        ("RG-179+EQ", &[("type", 3.0), ("length", 300.0), ("eq_m", 300.0)]),
        ("RG-58 echo", &[("type", 2.0), ("length", 150.0)]),
        ("low-Z open", &[("length", 30.0), ("source", 2.0), ("term", 1.0)]),
        ("1 km 10Ω open", &[("length", 1000.0), ("source", 2.0), ("term", 1.0)]),
        ("consumer open", &[("length", 100.0), ("source", 1.0), ("term", 1.0)]),
        ("RG-179 1 km", &[("type", 3.0), ("length", 1000.0)]),
        ("hum", &[("length", 100.0), ("hum_ma", 100.0)]),
        ("open lead", &[("length", 1.0), ("term", 1.0)]),
    ];
    let only = std::env::var("COAX_ONLY").ok();
    for (name, kv) in states {
        if only.as_deref().is_some_and(|o| o != *name) {
            continue;
        }
        let mut st = ntsc_stages::make("coax", &std).unwrap();
        for (k, v) in kv.iter() {
            st.params_mut().set(k, *v);
        }
        let (mut dt, mut h) = (0.0f64, 0xcbf29ce484222325u64);
        for f in 0..frames {
            let ctx = Ctx { std: &std, frame: f, abs_start: f * n as u64 };
            let mut blk = Block { video: src[(f % 2) as usize].clone(), ..Block::new() };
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
        // a redesign: the length 1 % longer, then back
        let ctx = Ctx { std: &std, frame: frames, abs_start: frames * n as u64 };
        let l = st.params().get("length");
        let t0 = std::time::Instant::now();
        for k in 0..4 {
            st.params_mut().set("length", l * if k % 2 == 0 { 1.01 } else { 1.0 });
            let mut blk = Block { video: src[0].clone(), ..Block::new() };
            st.process(&ctx, &mut blk);
        }
        let re = 1000.0 * t0.elapsed().as_secs_f64() / 4.0;
        println!("{sys:?} {name:<14} {:6.2} ms a frame  hash {h:016x}  ({re:.1} ms a frame with a redesign)", 1000.0 * dt / (frames - 2).max(1) as f64);
    }
}
