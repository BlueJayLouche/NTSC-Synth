//! Video files held in RAM, already in the raster's form: a file chosen in
//! a Source module is decoded once, in the background, into memory with its
//! pictures scaled, framed (zoom / pan / fit, aspect) and cropped by ffmpeg
//! straight onto the raster's sample grid (the active picture's samples ×
//! the picture rows, 8-bit YUV 4:2:0) — so playing a picture is only
//! converting its lines to R, G, B on the raster. The sound is held per
//! file as 48 kHz stereo floats (`AudioClip`).
//!
//! * Pictures are stored at the file's frame rate (at most 60 per second);
//!   the player picks the one showing at each field / frame time.
//! * The framing is part of a clip (its ffmpeg filter): a framing change
//!   loads the file again in the background, from the play position (then
//!   the start), while the old framing keeps playing; the Source switches
//!   when the new pictures are there.
//! * Loading: one ffmpeg, normal priority, decoding on the graphics card
//!   when it can (`-hwaccel auto`). Pass 1 from the start position to the
//!   end, pass 2 from the file's start to there. The Source plays from the
//!   clip while it fills (it waits for a picture not there yet, as it did
//!   for a streaming ffmpeg); a seek past what is loaded streams from
//!   ffmpeg meanwhile.
//! * Memory: a clip is loaded only if it fits in the free physical memory
//!   minus 2 GB (and what clips still loading will take); otherwise the
//!   Source streams. Clips and sounds are freed when no Source uses them.

use crate::framing::RasterFmt;
use crate::source::{ffmpeg_path, Probe};
use std::collections::HashMap;
use std::io::Read;
use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::{Arc, Condvar, Mutex, OnceLock, RwLock, Weak};

/// Memory kept free for everything else (bytes).
const SPARE: u64 = 2 << 30;
/// Stored audio: 48 kHz stereo.
pub const AUDIO_RATE: usize = 48_000;

/// A file's sound in memory (loading or loaded).
pub struct AudioClip {
    /// Interleaved stereo (L, R, …).
    samples: RwLock<Vec<f32>>,
    pub done: AtomicBool,
    child: Mutex<Option<Child>>,
}

impl AudioClip {
    /// Stereo samples decoded so far.
    pub fn loaded(&self) -> usize {
        self.samples.read().unwrap().len() / 2
    }
    /// Copies stereo sound from sample `pos` (frames of L, R) into `l`, `r`
    /// (`n` samples; past the end: wraps when `looped` and loaded, else
    /// silence). Returns the position after.
    /// (v0.8.126) `n` frames from position `pos` (samples, fractional) read `step` samples apart:
    /// at 1 from a whole position the samples as they are (`take`); a retimed file's (`step` its
    /// speed, `source::retime`) by 4-point cubic interpolation (as the speakers' resampler).
    /// Returns the next position.
    pub fn take_at(&self, pos: f64, n: usize, step: f64, looped: bool, l: &mut Vec<f32>, r: &mut Vec<f32>) -> f64 {
        if step == 1.0 && pos.fract() == 0.0 {
            return self.take(pos.max(0.0) as usize, n, looped, l, r) as f64;
        }
        let a = self.samples.read().unwrap();
        let len = a.len() / 2;
        let done = self.done.load(Ordering::Acquire);
        // a sample (channel c) at index i, wrapped when looping, silence past the end
        let at = |i: i64, c: usize| -> f32 {
            let i = if looped && done && len > 0 { i.rem_euclid(len as i64) } else { i };
            if i >= 0 && (i as usize) < len { a[2 * i as usize + c] } else { 0.0 }
        };
        let mut p = pos;
        for _ in 0..n {
            let i = p.floor() as i64;
            let t = (p - i as f64) as f32;
            for (c, out) in [(0usize, &mut *l), (1, &mut *r)] {
                let (y0, y1, y2, y3) = (at(i - 1, c), at(i, c), at(i + 1, c), at(i + 2, c));
                // Catmull-Rom
                let v = y1 + 0.5 * t * (y2 - y0 + t * (2.0 * y0 - 5.0 * y1 + 4.0 * y2 - y3 + t * (3.0 * (y1 - y2) + y3 - y0)));
                out.push(v);
            }
            p += step;
        }
        if looped && done && len > 0 {
            p = p.rem_euclid(len as f64);
        }
        p
    }

    pub fn take(&self, pos: usize, n: usize, looped: bool, l: &mut Vec<f32>, r: &mut Vec<f32>) -> usize {
        let a = self.samples.read().unwrap();
        let len = a.len() / 2;
        let done = self.done.load(Ordering::Acquire);
        let mut p = pos;
        for _ in 0..n {
            if looped && done && len > 0 && p >= len {
                p %= len;
            }
            if p < len {
                l.push(a[2 * p]);
                r.push(a[2 * p + 1]);
            } else {
                l.push(0.0);
                r.push(0.0);
            }
            p += 1;
        }
        if looped && done && len > 0 {
            p %= len;
        }
        p
    }
}

impl Drop for AudioClip {
    fn drop(&mut self) {
        if let Some(mut c) = self.child.lock().unwrap().take() {
            let _ = c.kill();
            let _ = c.wait();
        }
    }
}

/// A file's pictures in memory, in one framing (loading or loaded).
pub struct Clip {
    pub path: PathBuf,
    /// The stored form: raster samples from `fmt.k0`, `fmt.w` × `fmt.h`,
    /// made by `fmt.vf`.
    pub fmt: RasterFmt,
    pub fps: f64,
    pub dar: f64,
    /// Expected pictures (from the probed duration) and decoded size.
    pub expect: usize,
    pub bytes: u64,
    /// Pass 1 starts at picture `base` (the play position when loading
    /// began); pass 2 fills 0…base.
    pub base: usize,
    frames: RwLock<Vec<Option<Arc<[u8]>>>>,
    /// Pictures stored so far (both passes).
    filled: AtomicUsize,
    /// Pictures in the file (after pass 1: base + its count), 0 = unknown.
    end: AtomicUsize,
    pub video_done: AtomicBool,
    pub audio: Arc<AudioClip>,
    /// When loading started (the remaining time estimate).
    t0: std::time::Instant,
    /// Signalled on every new picture and at the end.
    news: (Mutex<()>, Condvar),
    error: Mutex<Option<String>>,
    child: Mutex<Option<Child>>,
}

impl Clip {
    /// Picture `i` (YUV 4:2:0: Y w·h, then U and V (w/2)·(h/2)), if stored.
    pub fn frame(&self, i: usize) -> Option<Arc<[u8]>> {
        self.frames.read().unwrap().get(i).cloned().flatten()
    }
    pub fn has(&self, i: usize) -> bool {
        self.frames.read().unwrap().get(i).is_some_and(|f| f.is_some())
    }
    /// Pictures stored so far.
    pub fn loaded(&self) -> usize {
        self.filled.load(Ordering::Acquire)
    }
    /// Waits (at most `t`) until picture `i` is stored or loading has
    /// ended; true if it is there.
    pub fn wait_frame(&self, i: usize, t: std::time::Duration) -> bool {
        let until = std::time::Instant::now() + t;
        let mut g = self.news.0.lock().unwrap();
        loop {
            if self.has(i) {
                return true;
            }
            if self.video_done.load(Ordering::Acquire) {
                return false;
            }
            let now = std::time::Instant::now();
            if now >= until {
                return false;
            }
            g = self.news.1.wait_timeout(g, until - now).unwrap().0;
        }
    }
    fn notify(&self) {
        let _g = self.news.0.lock().unwrap();
        self.news.1.notify_all();
    }
    fn put(&self, i: usize, f: Arc<[u8]>) {
        let mut v = self.frames.write().unwrap();
        if v.len() <= i {
            v.resize(i + 1, None);
        }
        if v[i].is_none() {
            self.filled.fetch_add(1, Ordering::AcqRel);
        }
        v[i] = Some(f);
    }
    /// Pictures in the file, once all are stored.
    pub fn total(&self) -> Option<usize> {
        self.video_done.load(Ordering::Acquire).then(|| self.end.load(Ordering::Acquire).max(self.loaded()))
    }
    /// Pictures in the file once pass 1 has reached the end (looping is
    /// known from then on), else None.
    pub fn end(&self) -> Option<usize> {
        Some(self.end.load(Ordering::Acquire)).filter(|&e| e > 0)
    }
    /// Duration (s) once known exactly.
    pub fn duration(&self) -> Option<f64> {
        self.end().map(|n| n as f64 / self.fps)
    }
    /// Loading progress 0…1.
    pub fn progress(&self) -> f32 {
        if self.video_done.load(Ordering::Acquire) {
            1.0
        } else {
            (self.loaded() as f32 / self.expect.max(1) as f32).min(0.99)
        }
    }
    /// Seconds of loading left (from the speed so far), None when done or
    /// not yet measurable.
    pub fn eta(&self) -> Option<f64> {
        if self.video_done.load(Ordering::Acquire) {
            return None;
        }
        let n = self.loaded();
        let el = self.t0.elapsed().as_secs_f64();
        if n < 10 || el < 0.5 {
            return None;
        }
        Some(self.expect.saturating_sub(n) as f64 / (n as f64 / el))
    }
    pub fn error(&self) -> Option<String> {
        self.error.lock().unwrap().clone()
    }
}

impl Drop for Clip {
    fn drop(&mut self) {
        if let Some(mut c) = self.child.lock().unwrap().take() {
            let _ = c.kill();
            let _ = c.wait();
        }
    }
}

type ClipKey = (PathBuf, String);

fn cache() -> &'static Mutex<HashMap<ClipKey, Weak<Clip>>> {
    static C: OnceLock<Mutex<HashMap<ClipKey, Weak<Clip>>>> = OnceLock::new();
    C.get_or_init(|| Mutex::new(HashMap::new()))
}

fn audio_cache() -> &'static Mutex<HashMap<PathBuf, Weak<AudioClip>>> {
    static C: OnceLock<Mutex<HashMap<PathBuf, Weak<AudioClip>>>> = OnceLock::new();
    C.get_or_init(|| Mutex::new(HashMap::new()))
}

/// Free physical memory (bytes), if the system says.
pub fn available_ram() -> Option<u64> {
    #[cfg(windows)]
    {
        use windows_sys::Win32::System::SystemInformation::{GlobalMemoryStatusEx, MEMORYSTATUSEX};
        let mut m: MEMORYSTATUSEX = unsafe { std::mem::zeroed() };
        m.dwLength = std::mem::size_of::<MEMORYSTATUSEX>() as u32;
        if unsafe { GlobalMemoryStatusEx(&mut m) } != 0 {
            return Some(m.ullAvailPhys);
        }
        None
    }
    #[cfg(not(windows))]
    {
        let s = std::fs::read_to_string("/proc/meminfo").ok()?;
        let l = s.lines().find(|l| l.starts_with("MemAvailable:"))?;
        let kb: u64 = l.split_whitespace().nth(1)?.parse().ok()?;
        Some(kb * 1024)
    }
}

/// Why a file is not in RAM (shown by the Source).
#[derive(Clone, Debug)]
pub enum NotCached {
    /// Its duration is unknown (a stream).
    Unknown,
    /// It would need `need` bytes, `free` are free.
    TooLarge { need: u64, free: u64 },
}

/// The file's sound in memory (shared; loading starts on first use).
pub fn audio(path: &Path) -> Arc<AudioClip> {
    let mut c = audio_cache().lock().unwrap();
    c.retain(|_, w| w.strong_count() > 0);
    if let Some(a) = c.get(path).and_then(|w| w.upgrade()) {
        return a;
    }
    let a = Arc::new(AudioClip { samples: RwLock::new(Vec::new()), done: AtomicBool::new(false), child: Mutex::new(None) });
    c.insert(path.to_path_buf(), Arc::downgrade(&a));
    match ffmpeg(&[], path, &["-map", "0:a:0?", "-vn", "-sn", "-dn", "-af", crate::audio::PAN_STEREO, "-ac", "2", "-ar", "48000", "-f", "f32le", "pipe:1"]) {
        Ok(mut child) => {
            let out = child.stdout.take();
            *a.child.lock().unwrap() = Some(child);
            let weak = Arc::downgrade(&a);
            let _ = std::thread::Builder::new().name("clip-audio".into()).spawn(move || {
                let Some(mut out) = out else { return };
                let mut bytes = vec![0u8; 1 << 16];
                let mut rest: Vec<u8> = Vec::new();
                loop {
                    let k = match out.read(&mut bytes) {
                        Ok(0) | Err(_) => break,
                        Ok(k) => k,
                    };
                    rest.extend_from_slice(&bytes[..k]);
                    let whole = rest.len() / 4 * 4;
                    let Some(c) = weak.upgrade() else { return };
                    c.samples.write().unwrap().extend(rest[..whole].chunks_exact(4).map(|b| f32::from_le_bytes([b[0], b[1], b[2], b[3]])));
                    rest.drain(..whole);
                }
                if let Some(c) = weak.upgrade() {
                    if let Some(mut ch) = c.child.lock().unwrap().take() {
                        let _ = ch.wait();
                    }
                    c.done.store(true, Ordering::Release);
                }
            });
        }
        Err(_) => a.done.store(true, Ordering::Release),
    }
    a
}

/// Patch setting (saved with the patch, off by default): video files are
/// loaded into RAM (decoded once, in the raster's form) instead of streamed.
pub static RAM_LOAD: AtomicBool = AtomicBool::new(false);

/// The clip of `path` in raster form `fmt` (already in memory, or started
/// loading now from `start` seconds), or why it is streamed instead.
pub fn open(path: &Path, pr: &Probe, fmt: &RasterFmt, start: f64) -> Result<Arc<Clip>, NotCached> {
    let key = (path.to_path_buf(), fmt.vf.clone());
    let mut c = cache().lock().unwrap();
    c.retain(|_, w| w.strong_count() > 0);
    if let Some(clip) = c.get(&key).and_then(|w| w.upgrade()) {
        return Ok(clip);
    }
    let dur = pr.duration.filter(|d| *d > 0.0).ok_or(NotCached::Unknown)?;
    // ((v0.8.126) the banner's "59.94" as 60000/1001: `fps=` at the rounded rate drops a frame
    // every few hours, and the retime needs the exact one)
    let fps = crate::source::snap_rate(pr.fps.filter(|f| *f > 1.0).unwrap_or(30.0).min(60.0));
    let pic = (fmt.w * fmt.h * 3 / 2) as u64;
    let expect = (dur * fps).ceil() as usize + 2;
    let bytes = expect as u64 * pic;
    let free = available_ram().unwrap_or(0);
    // what other clips still loading will take (another framing of this
    // file is being replaced: not counted)
    let pending: u64 = c
        .iter()
        .filter(|(k, _)| k.0 != path)
        .filter_map(|(_, w)| w.upgrade())
        .filter(|k| !k.video_done.load(Ordering::Acquire))
        .map(|k| k.bytes.saturating_sub(k.loaded() as u64 * (k.fmt.w * k.fmt.h * 3 / 2) as u64))
        .sum();
    // (a framing of this file already in memory goes when replaced)
    let replaced: u64 = c.iter().filter(|(k, _)| k.0 == path).filter_map(|(_, w)| w.upgrade()).map(|k| k.loaded() as u64 * pic).max().unwrap_or(0);
    if bytes + pending + SPARE > free + replaced {
        return Err(NotCached::TooLarge { need: bytes, free: (free + replaced).saturating_sub(SPARE + pending) });
    }
    let base = ((start.max(0.0) * fps).round() as usize).min(expect.saturating_sub(2));
    let clip = Arc::new(Clip {
        path: path.to_path_buf(),
        fmt: fmt.clone(),
        fps,
        dar: pr.dar.unwrap_or(4.0 / 3.0),
        expect,
        bytes,
        base,
        frames: RwLock::new(Vec::with_capacity(expect)),
        filled: AtomicUsize::new(0),
        end: AtomicUsize::new(0),
        video_done: AtomicBool::new(false),
        audio: audio(path),
        t0: std::time::Instant::now(),
        news: (Mutex::new(()), Condvar::new()),
        error: Mutex::new(None),
        child: Mutex::new(None),
    });
    c.insert(key, Arc::downgrade(&clip));
    start_loading(&clip);
    Ok(clip)
}

fn ffmpeg(args: &[&str], path: &Path, tail: &[&str]) -> std::io::Result<Child> {
    let mut cmd = Command::new(ffmpeg_path());
    cmd.args(["-hide_banner", "-loglevel", "error", "-nostdin"]).args(args).arg("-i").arg(path).args(tail);
    cmd.stdout(Stdio::piped()).stderr(Stdio::null()).stdin(Stdio::null());
    #[cfg(windows)]
    {
        use std::os::windows::process::CommandExt;
        // CREATE_NO_WINDOW; normal priority, as the streaming ffmpeg (at idle
        // priority, next to the app's high-priority workers, the loaders got
        // almost no CPU and never finished)
        cmd.creation_flags(0x0800_0000);
    }
    cmd.spawn()
}

/// The picture loader: pass 1 (base → end), then pass 2 (0 → base), one
/// ffmpeg at a time, on a thread holding the clip weakly (when every
/// Source lets go it stops, killing its ffmpeg).
fn start_loading(clip: &Arc<Clip>) {
    let (fps, base) = (clip.fps, clip.base);
    let fbytes = clip.fmt.w * clip.fmt.h * 3 / 2;
    // (decoded on the graphics card when it can — `-hwaccel auto`, ffmpeg
    // falls back to the CPU itself; the filter scales, frames and crops
    // onto the raster grid)
    let vf = format!("fps={fps},{},setsar=1,format=yuv420p", clip.fmt.vf);
    let path = clip.path.clone();
    let weak = Arc::downgrade(clip);
    let _ = std::thread::Builder::new().name("clip-video".into()).spawn(move || {
        let start = base as f64 / fps;
        let ss = format!("{start:.4}");
        let nb = base.to_string();
        let passes: Vec<(Vec<&str>, Vec<&str>, usize)> = if base > 0 {
            vec![(vec!["-hwaccel", "auto", "-ss", &ss], vec![], base), (vec!["-hwaccel", "auto"], vec!["-frames:v", &nb], 0)]
        } else {
            vec![(vec!["-hwaccel", "auto"], vec![], 0)]
        };
        for (pi, (pre, post, first)) in passes.into_iter().enumerate() {
            let mut tail: Vec<&str> = vec!["-an", "-sn", "-dn", "-vf", &vf];
            tail.extend(post);
            tail.extend(["-f", "rawvideo", "pipe:1"]);
            let child = match ffmpeg(&pre, &path, &tail) {
                Ok(c) => c,
                Err(e) => {
                    if let Some(c) = weak.upgrade() {
                        *c.error.lock().unwrap() = Some(format!("cannot start ffmpeg ({}): {e}", ffmpeg_path().display()));
                        c.video_done.store(true, Ordering::Release);
                        c.notify();
                    }
                    return;
                }
            };
            let mut child = child;
            let Some(mut out) = child.stdout.take() else { return };
            match weak.upgrade() {
                Some(c) => *c.child.lock().unwrap() = Some(child),
                None => {
                    let _ = child.kill();
                    let _ = child.wait();
                    return;
                }
            }
            let mut i = first;
            loop {
                let mut buf = vec![0u8; fbytes];
                if out.read_exact(&mut buf).is_err() {
                    break;
                }
                let Some(c) = weak.upgrade() else { return };
                c.put(i, Arc::from(buf.into_boxed_slice()));
                i += 1;
                c.notify();
            }
            let Some(c) = weak.upgrade() else { return };
            if let Some(mut ch) = c.child.lock().unwrap().take() {
                let _ = ch.wait();
            }
            if pi == 0 {
                if i == first {
                    *c.error.lock().unwrap() = Some("ffmpeg decoded no pictures".into());
                    c.video_done.store(true, Ordering::Release);
                    c.notify();
                    return;
                }
                c.end.store(i, Ordering::Release);
            }
        }
        if let Some(c) = weak.upgrade() {
            c.video_done.store(true, Ordering::Release);
            c.notify();
        }
    });
}

/// Writes one raster line (`r.len()` samples per plane) from row `row` of a
/// stored picture (`w` × `h`, from sample `k0`): R, G, B (limited-range
/// BT.601 → 0…1); the samples outside the picture black.
#[inline]
pub fn raster_line(pic: &[u8], w: usize, h: usize, k0: usize, row: usize, r: &mut [f32], g: &mut [f32], b: &mut [f32]) {
    let (cw, ch) = (w / 2, h / 2);
    let end = (k0 + w).min(r.len());
    for o in [&mut *r, &mut *g, &mut *b] {
        let n = o.len();
        o[..k0.min(n)].fill(0.0);
        o[end..].fill(0.0);
    }
    if k0 >= end {
        return;
    }
    let yr = &pic[row * w..row * w + w];
    let cy = (row / 2).min(ch.saturating_sub(1));
    let u = &pic[w * h + cy * cw..w * h + cy * cw + cw];
    let v = &pic[w * h + cw * ch + cy * cw..w * h + cw * ch + cy * cw + cw];
    const K: f32 = 1.0 / 255.0;
    let (r, g, b) = (&mut r[k0..end], &mut g[k0..end], &mut b[k0..end]);
    for j in 0..end - k0 {
        let yy = 1.164 * K * (yr[j] as f32 - 16.0);
        let (uu, vv) = (K * (u[j / 2] as f32 - 128.0), K * (v[j / 2] as f32 - 128.0));
        r[j] = (yy + 1.596 * vv).clamp(0.0, 1.0);
        g[j] = (yy - 0.392 * uu - 0.813 * vv).clamp(0.0, 1.0);
        b[j] = (yy + 2.017 * uu).clamp(0.0, 1.0);
    }
}

/// Converts row `y` of a stored picture to RGB24 (limited-range BT.601,
/// chroma from the 2 × 2 block).
pub fn yuv_row_rgb(yuv: &[u8], w: usize, h: usize, y: usize, out: &mut [u8]) {
    let (cw, ch) = (w / 2, h / 2);
    let yr = &yuv[y * w..y * w + w];
    let cy = (y / 2).min(ch.saturating_sub(1));
    let u = &yuv[w * h + cy * cw..w * h + cy * cw + cw];
    let v = &yuv[w * h + cw * ch + cy * cw..w * h + cw * ch + cy * cw + cw];
    for x in 0..w {
        let yy = 1.164 * (yr[x] as f32 - 16.0);
        let (uu, vv) = (u[x / 2] as f32 - 128.0, v[x / 2] as f32 - 128.0);
        let px = &mut out[3 * x..3 * x + 3];
        px[0] = (yy + 1.596 * vv).round().clamp(0.0, 255.0) as u8;
        px[1] = (yy - 0.392 * uu - 0.813 * vv).round().clamp(0.0, 255.0) as u8;
        px[2] = (yy + 2.017 * uu).round().clamp(0.0, 255.0) as u8;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn yuv_grey_and_red() {
        // 2 × 2 picture: Y 126 (mid grey) / U, V 128; then red (Y 81, U 90, V 240)
        let grey = [126u8, 126, 126, 126, 128, 128];
        let mut o = [0u8; 6];
        yuv_row_rgb(&grey, 2, 2, 0, &mut o);
        assert!(o.iter().all(|&v| (v as i32 - 128).abs() <= 1), "{o:?}");
        let red = [81u8, 81, 81, 81, 90, 240];
        yuv_row_rgb(&red, 2, 2, 1, &mut o);
        assert!(o[0] > 250 && o[1] < 5 && o[2] < 5, "{o:?}");
    }
}
