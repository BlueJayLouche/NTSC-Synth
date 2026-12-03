//! Automatic crop: finds the black bars a video file carries in its
//! picture (letterbox top / bottom, pillarbox left / right, or both: a 4:3
//! show inside a 16:9 frame inside a 4:3 frame…) so the Source can cut them
//! off before framing the picture into the standard's 4:3 — no black bars
//! of the file's own, no picture made smaller to fit them.
//!
//! How: ffmpeg decodes `FRAMES` frames at `SAMPLES` points spread over
//! the file, shrunk to `GW`×`GH` grey; for every column and row, the share
//! of its pixels (over all those frames) brighter than `BRIGHT` is counted.
//! A column / row with less than `CONTENT` of them is bar. From each edge
//! inwards, the picture starts where `RUN` (2 % of the size) columns / rows
//! in a row are picture: noise in the bars, a thin bright line at an edge
//! (a tape's head-switching at the bottom, a capture card's edge) does not
//! stop it, and a dark scene does not cut the picture (one point where it
//! is bright is enough). Runs once per file in a background thread;
//! results are kept for the program's lifetime (`request` starts it,
//! `result` reads it). (Before v0.8.83: ffmpeg's `cropdetect`, which any
//! single bright pixel in a bar defeated.)

use std::collections::HashMap;
use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::Mutex;

/// Points sampled over the file (between 8 % and 92 % of its length).
const SAMPLES: usize = 8;
/// Frames looked at per point.
const FRAMES: usize = 4;
/// The grey picture looked at (the whole frame, squeezed).
const GW: usize = 320;
const GH: usize = 240;
/// Brighter than this (8-bit video levels: black 16, white 235) is
/// picture: a tenth of the way from black to white.
const BRIGHT: u8 = 38;
/// A column / row with at least this share of bright pixels is picture.
const CONTENT: f64 = 0.04;
/// Picture starts where this share of the size is picture without a break.
const RUN: f64 = 0.02;
/// Less than this (% of the picture) on a side is no bar.
const MIN_PCT: f32 = 0.3;

/// A file's bars as a crop: left, right, top, bottom in % of the picture
/// (the Source's crop_l / crop_r / crop_t / crop_b).
pub type Crop = [f32; 4];

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Status {
    /// Being looked at (or not asked for).
    Pending,
    /// Done: the bars (all 0: none; None: the file could not be read, or no
    /// picture was found in it).
    Done(Option<Crop>),
}

static RESULTS: Mutex<Option<HashMap<PathBuf, Status>>> = Mutex::new(None);

/// Start looking at `path` (once: later calls do nothing).
pub fn request(path: &Path) {
    {
        let mut g = RESULTS.lock().unwrap();
        let m = g.get_or_insert_with(HashMap::new);
        if m.contains_key(path) {
            return;
        }
        m.insert(path.to_path_buf(), Status::Pending);
    }
    let p = path.to_path_buf();
    let _ = std::thread::Builder::new().name("autocrop".into()).spawn(move || {
        let r = detect(&p);
        RESULTS.lock().unwrap().get_or_insert_with(HashMap::new).insert(p, Status::Done(r));
    });
}

/// What is known of `path` (Pending until `request`'s thread is done).
pub fn result(path: &Path) -> Status {
    RESULTS.lock().unwrap().as_ref().and_then(|m| m.get(path).copied()).unwrap_or(Status::Pending)
}

/// The bars of `path` (blocking: ffmpeg runs up to twice per sample point).
pub fn detect(path: &Path) -> Option<Crop> {
    let pr = crate::source::probe(path);
    let times: Vec<Option<f64>> = match pr.duration.filter(|d| *d > 2.0 && !pr.still) {
        Some(d) => (0..SAMPLES).map(|i| Some(d * (0.08 + 0.84 * i as f64 / (SAMPLES - 1) as f64))).collect(),
        None => vec![None],
    };
    // bright pixels per column and per row, over every frame looked at
    let (mut col, mut row) = (vec![0u32; GW], vec![0u32; GH]);
    let mut frames = 0usize;
    for t in times {
        // (keyframes only: cheap; a point with none after it — a short file,
        // a long keyframe interval — decodes ordinary frames)
        let Some(g) = grab(path, t, true).or_else(|| grab(path, t, false)) else { continue };
        for f in g.chunks_exact(GW * GH) {
            for (y, line) in f.chunks_exact(GW).enumerate() {
                for (x, &v) in line.iter().enumerate() {
                    if v > BRIGHT {
                        col[x] += 1;
                        row[y] += 1;
                    }
                }
            }
            frames += 1;
        }
    }
    if frames == 0 {
        return None;
    }
    let pic_c: Vec<bool> = col.iter().map(|&n| n as f64 >= CONTENT * (GH * frames) as f64).collect();
    let pic_r: Vec<bool> = row.iter().map(|&n| n as f64 >= CONTENT * (GW * frames) as f64).collect();
    let (l, r) = edges(&pic_c)?;
    let (t, b) = edges(&pic_r)?;
    let pct = |v: usize, n: usize| ((v as f64 / n as f64 * 100.0) as f32).clamp(0.0, 45.0);
    let c = [pct(l, GW), pct(GW - 1 - r, GW), pct(t, GH), pct(GH - 1 - b, GH)];
    let c = c.map(|v| if v < MIN_PCT { 0.0 } else { v });
    // (what is left must be a picture, not a sliver)
    if 100.0 - c[0] - c[1] < 20.0 || 100.0 - c[2] - c[3] < 20.0 {
        return None;
    }
    Some(c)
}

/// First and last index of the picture: from each end inwards, where
/// `RUN` of the length is picture without a break. None: no such run.
fn edges(pic: &[bool]) -> Option<(usize, usize)> {
    let n = pic.len();
    let run = ((n as f64 * RUN).ceil() as usize).max(2);
    let first = (0..=n.saturating_sub(run)).find(|&i| pic[i..i + run].iter().all(|&p| p))?;
    let last = (run - 1..n).rev().find(|&i| pic[i + 1 - run..=i].iter().all(|&p| p))?;
    (last > first).then_some((first, last))
}

/// `FRAMES` frames from `t` (None: the file's start; a still picture) as
/// `GW`×`GH` 8-bit grey (video levels), one after the other. `key_only`:
/// keyframes only (no other frame decoded). One decoding thread, below
/// normal priority (Windows): it runs while files play and must not take
/// their CPU.
fn grab(path: &Path, t: Option<f64>, key_only: bool) -> Option<Vec<u8>> {
    let mut cmd = Command::new(crate::source::ffmpeg_path());
    cmd.args(["-hide_banner", "-loglevel", "error", "-nostdin", "-threads", "1"]);
    if key_only {
        cmd.args(["-skip_frame", "nokey", "-noaccurate_seek"]);
    }
    if let Some(t) = t {
        cmd.args(["-ss", &format!("{t:.3}")]);
    }
    cmd.arg("-i").arg(path);
    cmd.args(["-map", "0:v:0", "-frames:v", &FRAMES.to_string(), "-an", "-sn", "-filter_threads", "1", "-vf", &format!("scale={GW}:{GH}:flags=area,format=gray"), "-f", "rawvideo", "-pix_fmt", "gray", "-"]);
    #[cfg(windows)]
    {
        use std::os::windows::process::CommandExt;
        cmd.creation_flags(0x0800_0000 | 0x0000_4000); // CREATE_NO_WINDOW | BELOW_NORMAL_PRIORITY_CLASS
    }
    let out = cmd.output().ok()?;
    let k = out.stdout.len() / (GW * GH);
    (k > 0).then(|| out.stdout[..k * GW * GH].to_vec())
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A 4:3 picture pillarboxed into 16:9 and then letterboxed into 4:3
    /// (bars on all four sides, black scenes at times): the crop is the
    /// picture's own edges.
    #[test]
    fn finds_bars_on_all_sides() {
        let dir = std::env::temp_dir().join("ntsc_autocrop_test");
        let _ = std::fs::create_dir_all(&dir);
        let f = dir.join("boxed.mp4");
        // 640x480 frame; picture 320x240 at (160, 120) — bars of 25 % on
        // every side — black for the first 2 s
        let ok = Command::new(crate::source::ffmpeg_path())
            .args(["-hide_banner", "-loglevel", "error", "-y", "-f", "lavfi", "-i", "testsrc2=size=320x240:rate=25:duration=10"])
            .args(["-vf", "pad=640:480:160:120:black,drawbox=enable='lt(t,2)':c=black:t=fill", "-c:v", "libx264", "-pix_fmt", "yuv420p"])
            .arg(&f)
            .status()
            .map(|s| s.success())
            .unwrap_or(false);
        if !ok {
            eprintln!("(no ffmpeg with libx264: skipped)");
            return;
        }
        let c = detect(&f).expect("bars found");
        eprintln!("crop L R T B: {c:?}");
        for v in c {
            assert!((v - 25.0).abs() < 1.0, "{c:?}");
        }
        // tape-like bars: noise in them and a bright line along the
        // bottom edge (head switching): still found
        let n = dir.join("noisy.mp4");
        Command::new(crate::source::ffmpeg_path())
            .args(["-hide_banner", "-loglevel", "error", "-y", "-f", "lavfi", "-i", "testsrc2=size=320x240:rate=25:duration=6"])
            .args(["-vf", "pad=640:480:160:120:black,noise=alls=12:allf=t,drawbox=y=472:w=640:h=4:c=white:t=fill", "-c:v", "libx264", "-pix_fmt", "yuv420p"])
            .arg(&n)
            .status()
            .unwrap();
        let c = detect(&n).expect("bars found");
        eprintln!("noisy crop L R T B: {c:?}");
        for v in c {
            assert!((v - 25.0).abs() < 1.5, "{c:?}");
        }
        // no bars: no crop
        let g = dir.join("full.mp4");
        Command::new(crate::source::ffmpeg_path())
            .args(["-hide_banner", "-loglevel", "error", "-y", "-f", "lavfi", "-i", "testsrc2=size=320x240:rate=25:duration=4", "-c:v", "libx264", "-pix_fmt", "yuv420p"])
            .arg(&g)
            .status()
            .unwrap();
        assert_eq!(detect(&g), Some([0.0; 4]));
    }
}
