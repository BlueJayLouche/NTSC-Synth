//! (v0.8.130) The satellite FM link stage alone, for profiling: `cargo build --profile prof -p
//! ntsc_stages --example sat_bench`, then `perf record -g target/prof/examples/sat_bench NTSC
//! 60`. A frame of composite (line syncs, a luma staircase, a band of subcarrier: colour bars'
//! work for the FM and the filters) and a 997 Hz tone (L) / 1499 Hz (R) through the stage with
//! its defaults, or `key=value` settings after the frame count; prints the time a frame, the
//! samples that came out non-finite (picture, sound), the picture's range and hashes of the
//! picture and the sound (an optimisation must leave them unchanged).

use ntsc_base::stage::{Block, Ctx, AUDIO_RATE};
use ntsc_base::standard::{Standard, System};

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let sys = match args.get(1).map(|s| s.as_str()) {
        Some("PAL") => System::PalBG,
        Some("SECAM") => System::SecamL,
        _ => System::NtscM,
    };
    let frames: u64 = args.get(2).and_then(|s| s.parse().ok()).unwrap_or(60);
    let std = Standard::new(sys);
    let mut st = ntsc_stages::make("satellite", &std).unwrap();
    for kv in args.iter().skip(3) {
        if let Some((k, v)) = kv.split_once('=') {
            st.params_mut().set(k, v.parse().unwrap_or(0.0));
        }
    }
    let n = std.samples_per_frame();
    let sw = (std.hsync_w * std.fs) as usize;
    let (a, e) = ((std.active_start * std.fs) as usize, (std.active_end * std.fs) as usize);
    let mut frame = vec![0.0f32; n];
    for line in frame.chunks_exact_mut(std.spl) {
        line[std.lead..std.lead + sw].fill(std.v_sync);
        for (i, x) in line[std.lead + a..std.lead + e].iter_mut().enumerate() {
            let t = i as f64 / std.fs;
            let step = (8 * i / (e - a)) as f32 / 7.0;
            let chroma = if (2 * i / (e - a)) == 1 { 0.3 * (2.0 * std::f64::consts::PI * std.fsc * t).sin() as f32 } else { 0.0 };
            *x = std.v_black + (std.v_white - std.v_black) * 0.8 * step + chroma * (std.v_white - std.v_black);
        }
    }
    let mut dt = 0.0f64;
    // (SAT_BENCH_AUDIO=path: the output sound, interleaved L / R f32 at 48 kHz)
    let mut sound = Vec::new();
    let (mut hv, mut ha) = (0xcbf29ce484222325u64, 0xcbf29ce484222325u64);
    let fnv = |h: &mut u64, x: f32| *h = (*h ^ x.to_bits() as u64).wrapping_mul(0x100000001b3);
    let (mut bad_v, mut bad_a, mut lo, mut hi) = (0usize, 0usize, f32::INFINITY, f32::NEG_INFINITY);
    for f in 0..frames {
        let a0 = (f as f64 * n as f64 * AUDIO_RATE / std.fs).floor() as usize;
        let a1 = ((f + 1) as f64 * n as f64 * AUDIO_RATE / std.fs).floor() as usize;
        let tone = |hz: f32| (a0..a1).map(|i| 0.3 * (2.0 * std::f32::consts::PI * hz * i as f32 / 48000.0).sin()).collect::<Vec<f32>>();
        let ctx = Ctx { std: &std, frame: f, abs_start: f * n as u64 };
        let mut b = Block { video: frame.clone(), audio: tone(997.0), audio_r: tone(1499.0), ..Block::new() };
        let t0 = std::time::Instant::now();
        st.process(&ctx, &mut b);
        std::hint::black_box(&b.video);
        dt += t0.elapsed().as_secs_f64();
        bad_v += b.video.iter().filter(|x| !x.is_finite()).count();
        bad_a += b.audio.iter().chain(&b.audio_r).filter(|x| !x.is_finite()).count();
        for (l, r) in b.audio.iter().zip(&b.audio_r) {
            sound.push(*l);
            sound.push(*r);
            fnv(&mut ha, *l);
            fnv(&mut ha, *r);
        }
        for &x in &b.video {
            fnv(&mut hv, x);
        }
        for &x in b.video.iter().filter(|x| x.is_finite()) {
            lo = lo.min(x);
            hi = hi.max(x);
        }
    }
    if let Ok(path) = std::env::var("SAT_BENCH_AUDIO") {
        let bytes: Vec<u8> = sound.iter().flat_map(|x| x.to_le_bytes()).collect();
        std::fs::write(path, bytes).unwrap();
    }
    let cnr = st.readout().and_then(|v| v.get(ntsc_stages::satellite::live::CNR).copied()).unwrap_or(f32::NAN);
    println!(
        "{:?}: {:.2} ms a frame ({} frames); non-finite: picture {bad_v}, sound {bad_a}; picture {lo:.3} … {hi:.3}; C/N estimate {cnr:.1} dB; picture hash {hv:016x}, sound hash {ha:016x}",
        sys,
        1000.0 * dt / frames as f64,
        frames
    );
}
