//! (v0.8.127) The LaserDisc stage alone, for profiling: `cargo build --profile prof -p
//! ntsc_stages --example ld_bench`, then `perf record -g target/prof/examples/ld_bench NTSC 60`.
//! A frame of composite (line syncs, a luma staircase, a band of subcarrier: colour bars'
//! work for the FM, the readout and the demodulator) through the stage with its defaults, or
//! `key=value` settings after the frame count; prints the time a frame, the samples that came
//! out non-finite (picture, sound) and the picture's range (a check at the knobs' extremes).

use ntsc_base::stage::{Block, Ctx, AUDIO_RATE};
use ntsc_base::standard::{Standard, System};

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let sys = match args.get(1).map(|s| s.as_str()) {
        Some("PAL") => System::PalBG,
        _ => System::NtscM,
    };
    let frames: u64 = args.get(2).and_then(|s| s.parse().ok()).unwrap_or(60);
    let std = Standard::new(sys);
    let mut st = ntsc_stages::make("laserdisc", &std).unwrap();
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
    // (the stage's time alone: the checks below are not counted)
    let mut dt = 0.0f64;
    // (LD_BENCH_AUDIO=path: the output sound's left channel, raw f32 at 48 kHz)
    let mut sound = Vec::new();
    let mut hash = 0xcbf29ce484222325u64;
    let (mut bad_v, mut bad_a, mut lo, mut hi) = (0usize, 0usize, f32::INFINITY, f32::NEG_INFINITY);
    for f in 0..frames {
        let a0 = (f as f64 * n as f64 * AUDIO_RATE / std.fs).floor() as usize;
        let a1 = ((f + 1) as f64 * n as f64 * AUDIO_RATE / std.fs).floor() as usize;
        let audio: Vec<f32> = (a0..a1).map(|i| 0.3 * (2.0 * std::f32::consts::PI * 997.0 * i as f32 / 48000.0).sin()).collect();
        let ctx = Ctx { std: &std, frame: f, abs_start: f * n as u64 };
        let mut b = Block { video: frame.clone(), audio: audio.clone(), audio_r: audio, ..Block::new() };
        let t0 = std::time::Instant::now();
        st.process(&ctx, &mut b);
        std::hint::black_box(&b.video);
        dt += t0.elapsed().as_secs_f64();
        bad_v += b.video.iter().filter(|x| !x.is_finite()).count();
        bad_a += b.audio.iter().chain(&b.audio_r).filter(|x| !x.is_finite()).count();
        sound.extend_from_slice(&b.audio);
        // (FNV-1a over the picture's bits: an optimisation must leave it unchanged)
        for x in &b.video {
            hash = (hash ^ x.to_bits() as u64).wrapping_mul(0x100000001b3);
        }
        for &x in b.video.iter().filter(|x| x.is_finite()) {
            lo = lo.min(x);
            hi = hi.max(x);
        }
    }
    if let Ok(path) = std::env::var("LD_BENCH_AUDIO") {
        let bytes: Vec<u8> = sound.iter().flat_map(|x| x.to_le_bytes()).collect();
        std::fs::write(path, bytes).unwrap();
    }
    // (the RF losses a second the dropout detector counted, as the face shows them)
    let drops = st.readout().and_then(|v| v.get(ntsc_stages::laserdisc::live::DROPS).copied()).unwrap_or(f32::NAN);
    println!("{:?}: {:.2} ms a frame ({} frames); non-finite: picture {bad_v}, sound {bad_a}; picture {lo:.3} … {hi:.3}; RF losses {drops:.0}/s; latency {} samples; picture hash {hash:016x}", sys, 1000.0 * dt / frames as f64, frames, st.latency());
}
