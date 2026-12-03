//! CPU cost of the tube's side in hosted mode: one call to `Crt::advance` per displayed frame,
//! fed as a host would, with H and V drive and 720-sample line drive of colour bars.
//!
//! `cargo run --release -p crt_core --example cpu_bench -- [frames] [525|625]`
use crt_core::params::{LiveParams, TubeParams};
use crt_core::{Crt, Timing};
fn main() {
    let args: Vec<String> = std::env::args().collect();
    let frames: u32 = args.get(1).and_then(|v| v.parse().ok()).unwrap_or(120);
    let (timing, lines, active) = if args.get(2).is_some_and(|v| v == "625") { (Timing::LINES_625, 312.5, 132.0) } else { (Timing::LINES_525, 262.5, 122.0) };
    let mut crt = Crt::new(TubeParams::default(), timing);
    let live = LiveParams::default();
    let t_line = timing.fs / timing.fh;
    let pitch = timing.fs / 13.5e6;
    const BARS: [[f32; 3]; 7] = [[0.75, 0.75, 0.75], [0.75, 0.75, 0.0], [0.0, 0.75, 0.75], [0.0, 0.75, 0.0], [0.75, 0.0, 0.75], [0.75, 0.0, 0.0], [0.0, 0.0, 0.75]];
    let bars: Vec<[f32; 3]> = (0..720).map(|k| BARS[k * 7 / 720]).collect();
    let (mut next_line, mut next_field) = (0u64, 0u64);
    let mut samples = Vec::new();
    let mut count = 0usize;
    let mut hash = 0xcbf29ce484222325u64;
    let mut spent = std::time::Duration::ZERO;
    let frame = timing.fs / 60.0;
    for f in 0..frames {
        let (a, b) = (f as f64 * frame, (f + 1) as f64 * frame);
        // The host's side, not timed: drive for the next field arrives ahead.
        while (next_line as f64 * t_line).min(next_field as f64 * lines * t_line) < b + timing.fs / 50.0 {
            let (tl, tf) = (next_line as f64 * t_line, next_field as f64 * lines * t_line);
            if tf <= tl {
                crt.push_vdrive(tf);
                next_field += 1;
            } else {
                crt.push_hdrive(tl);
                let in_field = (tl - (next_field - 1) as f64 * lines * t_line) / t_line;
                if in_field > 20.0 && in_field < lines - 1.0 {
                    crt.push_line(tl + active / 13.5e6 * timing.fs, pitch, &bars);
                }
                next_line += 1;
            }
        }
        let t = std::time::Instant::now();
        crt.advance(a, b, &live, &mut samples);
        spent += t.elapsed();
        count += samples.len();
    }
    let ms = spent.as_secs_f64() * 1e3 / frames as f64;
    for b in bytemuck::cast_slice::<_, u8>(&samples) {
        hash = (hash ^ *b as u64).wrapping_mul(0x100000001b3);
    }
    println!("{ms:.3} ms a frame, {} beam samples a frame, last frame hash {hash:x}", count / frames as usize);
}
