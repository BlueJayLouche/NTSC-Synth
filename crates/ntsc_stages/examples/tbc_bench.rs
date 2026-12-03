//! (v0.8.131) The time-base corrector alone, for profiling and checking: `cargo build --profile
//! prof -p ntsc_stages --example tbc_bench`, then `tbc_bench NTSC 60 [key=value …]`. A frame of
//! composite (the line table's syncs, the burst, an 8-step luma staircase under eight chroma
//! phases) whose lines wander by a random walk (`JIT_NS`, default 20 ns a line, a VCR's), through
//! the stage with its defaults or the settings given; prints the time a frame, the picture's
//! error against the same frame without the wander (RMS and peak over the picture area, IRE),
//! the chroma's phase error (degrees) and a hash of the output (an optimisation must leave it
//! unchanged). `REPS=k`: the frames made once and fed k times over (the stream goes on; for
//! profiling: the stage's time, not the test signal's); `PROF=1`: the stage's sections.

use ntsc_base::dsp::rc_step;
use ntsc_base::stage::{Block, Ctx};
use ntsc_base::standard::{ColorSystem, Standard, System};
use std::f64::consts::PI;

/// One frame of the test signal; `dt(line)`: the line's time-base error (samples, + late).
fn frame(std: &Standard, f: u64, dt: &dyn Fn(usize) -> f64) -> Vec<f32> {
    let spl = std.spl;
    let tab = std.line_table(f % 2);
    let mut out = vec![0.0f32; spl * std.lines];
    let pal = std.color == ColorSystem::Pal;
    let span = (std.v_white - std.v_black) as f64;
    for (i, li) in tab.iter().enumerate() {
        let d = dt(i);
        let n0 = f * (spl * std.lines) as u64 + (i * spl) as u64;
        let alt = if pal { std.pal_vswitch(f, i) as f64 } else { 1.0 };
        for k in 0..spl {
            let t = std.t_of(k as f64 - d);
            let hh = 0.5 / std.fh;
            let pulse = |t: f64, w: f64| rc_step(t, std.sync_rise) - rc_step(t - w, std.sync_rise);
            let pw = |p: ntsc_base::standard::Pulse| match p {
                ntsc_base::standard::Pulse::HSync => std.hsync_w,
                ntsc_base::standard::Pulse::Eq => std.eq_w,
                ntsc_base::standard::Pulse::Broad => std.broad_w,
                ntsc_base::standard::Pulse::None => 0.0,
            };
            let mut v = std.v_sync as f64 * (pulse(t, pw(li.first)) + pulse(t - hh, pw(li.second)));
            let th = 2.0 * PI * (std.sc_phase(n0 + k as u64) - d * std.fsc / std.fs);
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
                let step = (8.0 * x).floor() / 7.0;
                let y = std.v_black as f64 + span * 0.8 * step;
                // eight chroma phases, 0.25 of the span, smooth edges (the bars' band)
                let bar = (8.0 * x).floor();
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
    let frames: u64 = args.get(2).and_then(|s| s.parse().ok()).unwrap_or(60);
    let std = Standard::new(sys);
    let mut st = ntsc_stages::make("tbc", &std).unwrap();
    for kv in args.iter().skip(3) {
        if let Some((k, v)) = kv.split_once('=') {
            st.params_mut().set(k, v.parse().unwrap_or(0.0));
        }
    }
    if std::env::var("PROF").is_ok() {
        ntsc_base::prof::ON.store(true, std::sync::atomic::Ordering::Relaxed);
    }
    let jit_ns: f64 = std::env::var("JIT_NS").ok().and_then(|s| s.parse().ok()).unwrap_or(20.0);
    let spl = std.spl;
    let n = spl * std.lines;
    let mut dt = 0.0f64;
    let mut h = 0xcbf29ce484222325u64;
    let (mut se, mut cnt, mut peak) = (0.0f64, 0usize, 0.0f64);
    // the wander: a random walk of the line start (samples), reproducible
    let mut seed = 0x1234_5678_9abc_def0u64;
    let mut walk = 0.0f64;
    let ire = std.v_white as f64 / 100.0;
    let (a, e) = (((std.active_start + 0.5e-6) * std.fs) as usize + std.lead, ((std.active_end - 0.5e-6) * std.fs) as usize + std.lead);
    // (the input frames made first: the profile is the stage's)
    let inputs: Vec<Vec<f32>> = (0..frames)
        .map(|f| {
            let mut d = Vec::with_capacity(std.lines);
            for _ in 0..std.lines {
                seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
                let r = ((seed >> 11) as f64 / (1u64 << 53) as f64) - 0.5;
                walk = 0.98 * walk + r * 2.0 * jit_ns * 1e-9 * std.fs;
                d.push(walk);
            }
            frame(&std, f, &|i| d[i])
        })
        .collect();
    // (the colour framing repeats every 4 frames — PAL's sequence; NTSC's 2)
    let ideals: Vec<Vec<f32>> = (0..4).map(|f| frame(&std, f, &|_| 0.0)).collect();
    let reps: u64 = std::env::var("REPS").ok().and_then(|s| s.parse().ok()).unwrap_or(1).max(1);
    let frames_in = frames;
    let frames = frames * reps;
    for f in 0..frames {
        let input = inputs[(f % frames_in) as usize].clone();
        let ctx = Ctx { std: &std, frame: f, abs_start: f * n as u64 };
        let mut b = Block { video: input, ..Block::new() };
        let t0 = std::time::Instant::now();
        st.process(&ctx, &mut b);
        std::hint::black_box(&b.video);
        dt += t0.elapsed().as_secs_f64();
        for &x in &b.video {
            h = (h ^ x.to_bits() as u64).wrapping_mul(0x100000001b3);
        }
        if f == 5 && std::env::var("DBG").is_ok() {
            // the chroma of a few bars of line 100 against the ideal's: gain and phase
            let ideal = frame(&std, f, &|_| 0.0);
            let i = 100;
            let (pa, pe) = (((std.active_start) * std.fs) as usize + std.lead, ((std.active_end) * std.fs) as usize + std.lead);
            for bar in [1usize, 3, 5] {
                let c = pa + (pe - pa) * (2 * bar + 1) / 16;
                let dem = |x: &[f32]| {
                    let (mut re, mut im) = (0.0f64, 0.0f64);
                    for k in c - 16..c + 16 {
                        let th = 2.0 * PI * std.sc_phase((f * n as u64) + (i * spl + k) as u64);
                        re += x[i * spl + k] as f64 * th.cos();
                        im += x[i * spl + k] as f64 * th.sin();
                    }
                    (re, im)
                };
                let (o, d) = (dem(&b.video), dem(&ideal));
                let g = (o.0.hypot(o.1)) / d.0.hypot(d.1);
                let ph = (o.1.atan2(o.0) - d.1.atan2(d.0)).to_degrees();
                let ly = |x: &[f32]| (c - 16..c + 16).map(|k| x[i * spl + k] as f64).sum::<f64>() / 32.0;
                println!("bar {bar}: chroma gain {g:.3}, phase {ph:.1}°, luma out {:.4} ideal {:.4}", ly(&b.video), ly(&ideal));
            }
        }
        if f >= 4 {
            // (the ideal frame: the picture's are the same every frame; only the colour framing
            // changes, over 4 frames)
            let ideal = &ideals[(f % 4) as usize];
            let tab = std.line_table(f % 2);
            for (i, li) in tab.iter().enumerate() {
                // (625's half lines 23 / 623: the test frame fills them whole)
                if li.video.is_none() || !matches!(li.video, Some((_, ntsc_base::standard::Gate::Full))) {
                    continue;
                }
                for k in a..e {
                    let x = (b.video[i * spl + k] - ideal[i * spl + k]) as f64 / ire;
                    se += x * x;
                    cnt += 1;
                    peak = peak.max(x.abs());
                }
            }
        }
    }
    if std::env::var("PROF").is_ok() {
        ntsc_base::prof::report(frames as usize);
    }
    println!(
        "{:?}: {:.2} ms a frame ({} frames); picture error {:.2} IRE rms, {:.1} IRE peak; hash {h:016x}",
        sys,
        1000.0 * dt / frames as f64,
        frames,
        (se / cnt.max(1) as f64).sqrt(),
        peak
    );
}
