//! Video file source: ffmpeg subprocess delivering RGB24 frames at the
//! standard's exact frame (or field / film) rate as a fixed-size "canvas"
//! (`CANVAS_W`×`CANVAS_H`, the whole source picture stretched to it), or a
//! clip held in RAM (`media`) played at the same rates. The
//! display aspect ratio and duration come from a quick probe (`probe`); the
//! live crop / zoom / pan into the 4:3 raster is done by `framing::Framer`,
//! so it can change every frame without restarting ffmpeg. Seeking restarts
//! ffmpeg with a fast input seek (`-ss` before `-i`).

use crate::media::Clip;
use std::sync::Arc;
use std::io::Read;
use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::sync::mpsc::{sync_channel, Receiver, TryRecvError};

/// Canvas delivered by ffmpeg (aspect is carried separately in `dar`).
pub const CANVAS_W: usize = 1280;
pub const CANVAS_H: usize = 720;

/// Where the pictures come from: ffmpeg decoding live, or a clip in RAM
/// (`media`).
enum Backend {
    Pipe { rx: Receiver<Vec<u8>>, child: Child },
    Ram { clip: Arc<Clip>, looped: bool },
}

pub struct VideoSource {
    backend: Backend,
    /// A clip still loading into RAM (and whether it loops): this source
    /// streams from ffmpeg meanwhile and switches to the clip, at the same
    /// play time, once it is complete — playback never waits for loading.
    pending: Option<(Arc<Clip>, bool)>,
    pub name: String,
    /// Frames delivered so far (since `start`).
    pub frames: u64,
    pub ended: bool,
    /// Display aspect ratio of the source picture.
    pub dar: f64,
    /// Duration in seconds (None = unknown / live).
    pub duration: Option<f64>,
    /// Start position (s) this source was opened at.
    pub start: f64,
    /// Delivery rate (frames per second).
    pub rate: f64,
    /// (v0.8.126) The file's seconds a played second: 1, or 1/K when the file is retimed
    /// (`retime`: its every frame played, slowed or sped up by K).
    pub speed: f64,
    /// (v0.8.126) The file's own frame rate (snapped, `snap_rate`), and the file frame the last
    /// delivery showed: the rate conversion's lost / repeated pictures (`lost::Place::SourceRate`).
    file_fps: Option<f64>,
    last_index: Option<i64>,
}

/// What `probe` learns about a file.
#[derive(Clone, Copy, Debug, Default)]
pub struct Probe {
    pub dar: Option<f64>,
    pub duration: Option<f64>,
    /// Coded picture size and frame rate of the first video stream.
    pub size: Option<(f64, f64)>,
    pub fps: Option<f64>,
    /// A still image (PNG, JPEG, BMP, TIFF, WebP, …: ffmpeg opens it with
    /// its "image2" or an "…_pipe" reader). GIFs are not: they play as
    /// clips (an animated one loops like a video).
    pub still: bool,
    /// A GIF (ffmpeg's "gif" reader): short and small, so it is loaded
    /// into memory whatever the RAM setting (when it fits) instead of being
    /// decoded and scaled again on every loop.
    pub gif: bool,
}

/// Rate (pictures/s) a still image is held at as a one-picture clip.
pub const STILL_FPS: f64 = 25.0;

impl Probe {
    /// A still image as a one-picture clip `1/STILL_FPS` s long: it loads
    /// into memory once and is shown for as long as it plays (looped).
    pub fn held(self) -> Probe {
        Probe { duration: Some(1.0 / STILL_FPS), fps: Some(STILL_FPS), ..self }
    }
}

/// File extensions offered by the Source module's file dialog (any file
/// ffmpeg reads plays; these fill the dialog's filters, and `VIDEO_EXTS`
/// picks the files of a folder played as a list).
pub const VIDEO_EXTS: &[&str] = &["mp4", "mkv", "avi", "mov", "webm", "m4v", "mpg", "mpeg", "ts", "wmv", "flv", "vob"];
pub const IMAGE_EXTS: &[&str] = &["png", "jpg", "jpeg", "gif", "bmp", "webp", "tif", "tiff", "tga", "jfif"];

/// Probe a file with `ffmpeg -i` (no ffprobe needed): parses the stderr
/// banner for "Duration: hh:mm:ss.xx" and the first video stream's
/// "WxH [SAR a:b DAR c:d]" (and a ±90° display rotation).
pub fn probe(path: &Path) -> Probe {
    let mut cmd = Command::new(ffmpeg_path());
    cmd.args(["-hide_banner", "-nostdin", "-i"]).arg(path);
    cmd.stdout(Stdio::null()).stderr(Stdio::piped()).stdin(Stdio::null());
    #[cfg(windows)]
    {
        use std::os::windows::process::CommandExt;
        cmd.creation_flags(0x0800_0000); // CREATE_NO_WINDOW
    }
    let Ok(out) = cmd.output() else { return Probe::default() };
    parse_probe(&String::from_utf8_lossy(&out.stderr))
}

fn parse_probe(text: &str) -> Probe {
    let mut p = Probe::default();
    // "Input #0, png_pipe, from '…'": the reader ffmpeg picked
    if let Some(i) = text.find("Input #0, ") {
        let fmt = text[i + 10..].split(',').next().unwrap_or("").trim();
        p.still = fmt == "image2" || fmt.ends_with("_pipe");
        p.gif = fmt == "gif";
    }
    if let Some(i) = text.find("Duration: ") {
        let t = &text[i + 10..];
        let hms: Vec<f64> = t.split(',').next().unwrap_or("").trim().split(':').filter_map(|v| v.parse().ok()).collect();
        if hms.len() == 3 {
            p.duration = Some(hms[0] * 3600.0 + hms[1] * 60.0 + hms[2]);
        }
    }
    if let Some(line) = text.lines().find(|l| l.contains("Video:")) {
        let ratio = |key: &str| -> Option<f64> {
            let i = line.find(key)? + key.len();
            let r = line[i..].split([']', ',', ' ']).next()?;
            let (a, b) = r.split_once(':')?;
            let (a, b): (f64, f64) = (a.parse().ok()?, b.parse().ok()?);
            (a > 0.0 && b > 0.0).then_some(a / b)
        };
        // the first "<digits>x<digits>" token is the coded size
        let size = line
            .split([' ', ','])
            .filter_map(|tok| {
                let (a, b) = tok.split_once('x')?;
                Some((a.parse::<f64>().ok()?, b.parse::<f64>().ok()?))
            })
            .find(|(w, h)| *w >= 16.0 && *h >= 16.0);
        p.dar = ratio("DAR ").or_else(|| size.map(|(w, h)| w / h * ratio("SAR ").unwrap_or(1.0)));
        p.size = size;
        // "29.97 fps", else "30 tbr"
        let rate = |unit: &str| -> Option<f64> {
            let i = line.find(unit)?;
            line[..i].trim_end().rsplit([' ', ',']).next()?.parse::<f64>().ok().filter(|v| *v > 0.0)
        };
        // (a GIF's "fps" is its average rate; each picture has its own
        // delay, in 1/100 s steps, and "tbr" is the rate they all fall on —
        // stored at that rate in memory, every picture keeps its timing)
        p.fps = if p.gif { rate(" tbr").or_else(|| rate(" fps")) } else { rate(" fps").or_else(|| rate(" tbr")) };
        let rot = text.contains("rotation of -90") || text.contains("rotation of 90") || text.contains("rotate          : 90") || text.contains("rotate          : 270");
        if rot {
            p.dar = p.dar.map(|d| 1.0 / d);
            p.size = p.size.map(|(w, h)| (h, w));
        }
    }
    p
}

/// The clip picture showing at play time `t` (s): wrapped once the clip's
/// length is known when looping; None past the end when not.
pub fn ram_index(clip: &Clip, looped: bool, t: f64) -> Option<usize> {
    let i = (t * clip.fps + 1e-6).floor().max(0.0) as usize;
    match clip.end() {
        Some(n) if i >= n => looped.then_some(i % n),
        _ => Some(i),
    }
}

pub enum Poll {
    /// A canvas picture (RGB24, `CANVAS_W` × `CANVAS_H`) from ffmpeg.
    Frame(Vec<u8>),
    /// Picture `i` of a clip in RAM (YUV 4:2:0 at the clip's canvas).
    Ram(Arc<[u8]>, usize),
    NotReady,
    Ended,
}

/// An ffmpeg rate string ("60000/1001", "25") as pictures a second.
pub fn rate_of(rate: &str) -> f64 {
    match rate.split_once('/') {
        Some((a, b)) => a.parse::<f64>().unwrap_or(30.0) / b.parse::<f64>().unwrap_or(1.0),
        None => rate.parse().unwrap_or(30.0),
    }
}

/// (v0.8.126) A frame rate as ffmpeg's banner rounds it ("59.94", "23.98") back to the standard
/// one it stands for (60000/1001, 24000/1001 …); any other as it is.
pub fn snap_rate(fps: f64) -> f64 {
    const STD: [f64; 12] = [24000.0 / 1001.0, 30000.0 / 1001.0, 60000.0 / 1001.0, 120000.0 / 1001.0, 24.0, 25.0, 30.0, 48.0, 50.0, 60.0, 100.0, 120.0];
    STD.into_iter().find(|r| (fps - r).abs() < 0.006).unwrap_or(fps)
}

/// (v0.8.126) The file's frames all played: a file at the delivery rate's 1000/1001 neighbour (60
/// for 59.94, 30 for 29.97, 24 for 23.976, their doubles and halves) or across the 24/25 film
/// pair is slowed or sped up by K = its rate / (a whole multiple or fraction of the delivery
/// rate) — NTSC's 1000/1001, PAL's film speed-up, as a telecine does it: its sound with it (and
/// its pitch, `audio::retime_filter`). None: played at its own speed — the same rate, or rates
/// far apart (converted: pictures dropped or repeated, counted). Before, ffmpeg's `fps` filter
/// dropped and repeated a 60 fps file's frames to fit 59.94: 55 dropped and 51 repeated a
/// minute, in bursts (owner: "dropped video frames or skipped frames sometimes … with a 60fps
/// clock hand").
pub fn retime(file_fps: Option<f64>, rate: f64) -> Option<f64> {
    let f = snap_rate(file_fps?);
    if !(f > 1.0 && rate > 1.0) {
        return None;
    }
    let m = if f >= rate { (f / rate).round() } else { 1.0 / (rate / f).round() };
    let k = f / (m * rate);
    ((k - 1.0).abs() >= 1e-4 && (k - 1.0).abs() <= 0.045).then_some(k)
}

/// (v0.8.125) Pictures a streaming ffmpeg decodes ahead of the patch: half a second at the
/// delivery rate, 3 to 32.
pub fn read_ahead(rate: f64) -> usize {
    ((0.5 * rate).ceil() as usize).clamp(3, 32)
}

/// Find ffmpeg: next to the exe, in the exe's `tools` or `../tools`, or on
/// PATH.
pub fn ffmpeg_path() -> PathBuf {
    let exe_name = if cfg!(windows) { "ffmpeg.exe" } else { "ffmpeg" };
    if let Ok(exe) = std::env::current_exe() {
        if let Some(dir) = exe.parent() {
            for c in [dir.join(exe_name), dir.join("tools").join(exe_name), dir.join("..").join("tools").join(exe_name)] {
                if c.is_file() {
                    return c;
                }
            }
        }
    }
    PathBuf::from(exe_name)
}

impl VideoSource {
    /// Open delivering frames at `rate` (ffmpeg rate string, e.g. "60000/1001"
    /// for field-rate motion or "24000/1001" for film / 3:2 pulldown),
    /// starting at `start` seconds.
    pub fn open_rate(path: &Path, looped: bool, rate: &str, start: f64, pr: Probe) -> Result<Self, String> {
        let (w, h) = (CANVAS_W, CANVAS_H);
        let rate_f = rate_of(rate);
        // (v0.8.126) a file at the delivery rate's 1000/1001 or 24/25 neighbour: its timestamps
        // scaled by K first, so `fps` passes every frame (`retime`)
        let k = retime(pr.fps, rate_f);
        let pts = k.map_or(String::new(), |k| format!("setpts=PTS*{k:.9},"));
        // (bicubic: the framer resamples this canvas again into the 704-pixel
        // raster, so lanczos — about 20 % more of this ffmpeg's time, 25 vs
        // 20 ms per 1080p picture on one core — bought nothing visible)
        let vf = format!("{pts}fps={rate},scale={w}:{h}:flags=bicubic,setsar=1,format=rgb24");
        let mut cmd = Command::new(ffmpeg_path());
        // (decoded on the graphics card when it can; ffmpeg falls back to
        // the CPU itself)
        cmd.args(["-hide_banner", "-loglevel", "error", "-nostdin", "-hwaccel", "auto"]);
        if looped {
            cmd.args(["-stream_loop", "-1"]);
        }
        if start > 0.0 {
            cmd.args(["-ss", &format!("{start:.3}")]);
        }
        cmd.arg("-i").arg(path);
        cmd.args(["-an", "-sn", "-vf", &vf, "-pix_fmt", "rgb24", "-f", "rawvideo", "pipe:1"]);
        cmd.stdout(Stdio::piped()).stderr(Stdio::null()).stdin(Stdio::null());
        #[cfg(windows)]
        {
            use std::os::windows::process::CommandExt;
            cmd.creation_flags(0x0800_0000); // CREATE_NO_WINDOW
        }
        let mut child = cmd.spawn().map_err(|e| format!("cannot start ffmpeg ({}): {e}", ffmpeg_path().display()))?;
        let mut out = child.stdout.take().ok_or("no ffmpeg stdout")?;
        // (v0.8.125) half a second of pictures decoded ahead (was 3: 50 ms at the field rate):
        // ffmpeg's own pauses — its loop back to the start (`-stream_loop`: a seek, the
        // decoder set up again), a heavy stretch — held the patch: the owner's hiccup logs
        // 2026-11-12 05:56 / 05:59, the Sources waiting 248 / 342 ms, the sound running out.
        // At most 32 pictures (2.8 MB each: 88 MB), at least 3.
        let (tx, rx) = sync_channel::<Vec<u8>>(read_ahead(rate_f));
        let fbytes = w * h * 3;
        std::thread::Builder::new()
            .name("ffmpeg-reader".into())
            .spawn(move || loop {
                // (v0.8.157) read into an unfilled buffer (a picture's worth of room) instead
                // of zero-filling 2.76 MB first and reading over it: the same bytes; a short
                // read (the pipe's end) stops the reader as `read_exact`'s error did
                let mut buf = Vec::with_capacity(fbytes);
                match (&mut out).take(fbytes as u64).read_to_end(&mut buf) {
                    Ok(k) if k == fbytes => {}
                    _ => break,
                }
                if tx.send(buf).is_err() {
                    break;
                }
            })
            .map_err(|e| e.to_string())?;
        let name = path.file_name().map(|s| s.to_string_lossy().into_owned()).unwrap_or_default();
        Ok(VideoSource {
            backend: Backend::Pipe { rx, child },
            pending: None,
            name,
            frames: 0,
            ended: false,
            dar: pr.dar.unwrap_or(w as f64 / h as f64),
            duration: pr.duration,
            start,
            rate: rate_f,
            speed: k.map_or(1.0, |k| 1.0 / k),
            file_fps: pr.fps.map(snap_rate),
            last_index: None,
        })
    }

    /// Play a clip held in RAM at `rate` pictures per second from `start` s:
    /// each delivery is the clip's picture showing at that time.
    pub fn open_ram(clip: Arc<Clip>, looped: bool, rate: &str, start: f64) -> Self {
        let rate_f = rate_of(rate);
        let name = clip.path.file_name().map(|s| s.to_string_lossy().into_owned()).unwrap_or_default();
        let (dar, duration) = (clip.dar, clip.duration().or(Some(clip.expect as f64 / clip.fps)));
        // ((v0.8.126) the clip holds the file's own frames: retimed, every one is shown)
        let k = retime(Some(clip.fps), rate_f);
        let file_fps = Some(snap_rate(clip.fps));
        VideoSource { backend: Backend::Ram { clip, looped }, pending: None, name, frames: 0, ended: false, dar, duration, start, rate: rate_f, speed: k.map_or(1.0, |k| 1.0 / k), file_fps, last_index: None }
    }

    /// (v0.8.126) The file's time (s) of delivery `n` (from `start`, at the file's own speed).
    fn file_time(&self, n: u64) -> f64 {
        self.start + n as f64 / self.rate * self.speed
    }

    /// (v0.8.126) A picture was delivered (`frames` counted): which file frame it shows against
    /// the one before, as the rate conversion makes them — more file frames passed than a
    /// delivery takes (a file frame never shown: lost), or fewer when each is due once or more
    /// a delivery (one shown again: repeated). A file at a whole multiple (or the 1000/1001 /
    /// 24/25 neighbour, retimed) of the delivery rate loses and repeats none. (The stream's
    /// ffmpeg `fps` filter makes the same choices to within its rounding; the clip in RAM, these.)
    fn delivered(&mut self) {
        let Some(f) = self.file_fps.filter(|&f| f > 0.0) else { return };
        let n = self.frames.saturating_sub(1);
        let i = (self.file_time(n) * f + 1e-6).floor() as i64;
        // file frames a delivery takes: 2 for 60p to 29.97 frames, ½ for 30p to 59.94 fields
        let e = f * self.speed / self.rate;
        if let Some(last) = self.last_index {
            let d = i - last;
            if d >= 0 {
                let m = e.round().max(1.0) as i64;
                if e >= 0.75 {
                    if d > m {
                        crate::lost::lost(crate::lost::Place::SourceRate, (d - m) as u64, &format!("{f:.3} fps file into {:.3} pictures a second: {} file frame(s) passed over", self.rate, d - m));
                    } else if d < m {
                        crate::lost::repeated(crate::lost::Place::SourceRate, (m - d) as u64, &format!("{f:.3} fps file into {:.3} pictures a second: a file frame shown again", self.rate));
                    }
                } else if d > 1 {
                    crate::lost::lost(crate::lost::Place::SourceRate, (d - 1) as u64, &format!("{f:.3} fps file into {:.3} pictures a second: {} file frame(s) passed over", self.rate, d - 1));
                }
            }
        }
        self.last_index = Some(i);
    }

    /// Stream from ffmpeg now and switch to `clip` when it has loaded.
    pub fn switch_when_loaded(&mut self, clip: Arc<Clip>, looped: bool) {
        self.pending = Some((clip, looped));
    }

    /// The clip loading for this source, if any.
    pub fn pending_clip(&self) -> Option<&Arc<Clip>> {
        self.pending.as_ref().map(|p| &p.0)
    }

    /// Play time (s) of the next delivery (not wrapped).
    pub fn play_time(&self) -> f64 {
        self.file_time(self.frames)
    }

    /// The pending clip has the pictures (and sound) from the play time to
    /// a second past it: ffmpeg stops, the clip plays on from the same time.
    fn maybe_switch(&mut self) {
        let t = self.play_time();
        let ready = self.pending.as_ref().is_some_and(|(c, looped)| {
            if c.error().is_some() {
                return false;
            }
            let at = |tt: f64| ram_index(c, *looped, tt);
            let pics = match (at(t), at(t + 1.0)) {
                (Some(i), Some(j)) => c.has(i) && c.has(j),
                _ => c.video_done.load(std::sync::atomic::Ordering::Acquire),
            };
            let snd = c.audio.done.load(std::sync::atomic::Ordering::Acquire) || c.audio.loaded() as f64 > (t + 1.0) * crate::media::AUDIO_RATE as f64;
            pics && snd
        });
        if !ready {
            return;
        }
        let (clip, looped) = self.pending.take().unwrap();
        if let Backend::Pipe { child, .. } = &mut self.backend {
            let _ = child.kill();
            let _ = child.wait();
        }
        self.duration = clip.duration().or(self.duration);
        self.dar = clip.dar;
        self.backend = Backend::Ram { clip, looped };
    }

    /// The clip in RAM this plays, if it does.
    pub fn clip(&self) -> Option<&Arc<Clip>> {
        match &self.backend {
            Backend::Ram { clip, .. } => Some(clip),
            _ => None,
        }
    }

    /// RAM: the picture of the next delivery (Ended past the end when not
    /// looping; NotReady while it is still being decoded).
    fn ram_next(&mut self) -> Poll {
        let Backend::Ram { clip, looped } = &self.backend else { return Poll::NotReady };
        if clip.error().is_some() {
            self.ended = true;
            return Poll::Ended;
        }
        if let Some(d) = clip.duration() {
            self.duration = Some(d);
        }
        let t = self.file_time(self.frames);
        let Some(i) = ram_index(clip, *looped, t) else {
            self.ended = true;
            return Poll::Ended;
        };
        match clip.frame(i) {
            Some(f) => {
                self.frames += 1;
                self.delivered();
                Poll::Ram(f, i)
            }
            None => Poll::NotReady,
        }
    }

    /// Current position in seconds (wraps when looping).
    pub fn position(&self) -> f64 {
        let t = self.file_time(self.frames);
        match self.duration {
            Some(d) if d > 0.0 => t % d,
            _ => t,
        }
    }

    /// Like `poll`, but waits up to `wait` for a frame that is not decoded
    /// yet. Keeps picture and sound together: if ffmpeg falls behind (CPU
    /// busy), the whole pipeline waits for it instead of repeating pictures
    /// while the audio runs on.
    pub fn poll_wait(&mut self, wait: std::time::Duration) -> Poll {
        self.maybe_switch();
        if let Backend::Ram { clip, looped } = &self.backend {
            // a picture still being decoded: wait for it (as for a streaming
            // ffmpeg)
            let t = self.file_time(self.frames);
            if let Some(i) = ram_index(clip, *looped, t) {
                if !clip.has(i) && !clip.video_done.load(std::sync::atomic::Ordering::Acquire) {
                    clip.wait_frame(i, wait);
                }
            }
            return self.ram_next();
        }
        let Backend::Pipe { rx, .. } = &self.backend else { unreachable!() };
        match rx.recv_timeout(wait) {
            Ok(f) => {
                self.frames += 1;
                self.delivered();
                Poll::Frame(f)
            }
            Err(std::sync::mpsc::RecvTimeoutError::Timeout) => Poll::NotReady,
            Err(std::sync::mpsc::RecvTimeoutError::Disconnected) => {
                self.ended = true;
                Poll::Ended
            }
        }
    }

    pub fn poll(&mut self) -> Poll {
        self.maybe_switch();
        let rx = match &self.backend {
            Backend::Pipe { rx, .. } => rx,
            Backend::Ram { .. } => return self.ram_next(),
        };
        match rx.try_recv() {
            Ok(f) => {
                self.frames += 1;
                self.delivered();
                Poll::Frame(f)
            }
            Err(TryRecvError::Empty) => Poll::NotReady,
            Err(TryRecvError::Disconnected) => {
                self.ended = true;
                Poll::Ended
            }
        }
    }
}

impl Drop for VideoSource {
    fn drop(&mut self) {
        if let Backend::Pipe { child, .. } = &mut self.backend {
            let _ = child.kill();
            let _ = child.wait();
        }
    }
}

#[cfg(test)]
mod tests {
    /// (v0.8.125) Half a second of pictures ahead: 30 at the field rate, 15 at the frame rate,
    /// 12 for film; never fewer than 3 or more than 32.
    #[test]
    fn streaming_reads_half_a_second_ahead() {
        assert_eq!(super::read_ahead(60_000.0 / 1001.0), 30);
        assert_eq!(super::read_ahead(30_000.0 / 1001.0), 15);
        assert_eq!(super::read_ahead(24_000.0 / 1001.0), 12);
        assert_eq!((super::read_ahead(1.0), super::read_ahead(240.0)), (3, 32));
    }

    /// (v0.8.126) Retimed: the 1000/1001 neighbours (and their doubles / halves) and the 24/25
    /// film pair; not: the same rate, or rates far apart.
    #[test]
    fn retime_takes_the_neighbours_only() {
        let (f60, f30, f24) = (60_000.0 / 1001.0, 30_000.0 / 1001.0, 24_000.0 / 1001.0);
        let k = |file: f64, rate: f64| super::retime(Some(file), rate);
        let near = |a: Option<f64>, b: f64| a.is_some_and(|a| (a - b).abs() < 1e-9);
        assert!(near(k(60.0, f60), 1.001) && near(k(30.0, f60), 1.001) && near(k(60.0, f30), 1.001));
        assert!(near(k(24.0, f24), 1.001) && near(k(24.0, 25.0), 0.96) && near(k(25.0, f24), 25.0 / f24));
        // ("59.94" from the banner is 60000/1001: no retime)
        assert_eq!((k(59.94, f60), k(29.97, f30), k(23.98, f24), k(25.0, 25.0), k(50.0, 25.0)), (None, None, None, None, None));
        assert_eq!((k(50.0, f60), k(30.0, 25.0), k(25.0, f60)), (None, None, None));
    }

    /// (v0.8.126) The rate conversion's count: a 60 fps file into 50 pictures a second (no
    /// retime) passes over one file frame in six; retimed into 59.94, none.
    #[test]
    fn rate_conversion_is_counted() {
        let mut v = super::VideoSource { backend: super::Backend::Pipe { rx: std::sync::mpsc::sync_channel(1).1, child: std::process::Command::new("true").spawn().unwrap() }, pending: None, name: String::new(), frames: 0, ended: false, dar: 1.0, duration: None, start: 0.0, rate: 50.0, speed: 1.0, file_fps: Some(60.0), last_index: None };
        let before = crate::lost::counts()[crate::lost::Place::SourceRate as usize].0;
        for _ in 0..300 {
            v.frames += 1;
            v.delivered();
        }
        // (6 s: 360 file frames into 300 pictures)
        let lost = crate::lost::counts()[crate::lost::Place::SourceRate as usize].0 - before;
        assert!((58..=60).contains(&lost), "{lost}");
        let f60 = 60_000.0 / 1001.0;
        (v.rate, v.speed, v.frames, v.last_index) = (f60, 1.0 / super::retime(Some(60.0), f60).unwrap(), 0, None);
        let before = crate::lost::counts()[crate::lost::Place::SourceRate as usize];
        for _ in 0..6000 {
            v.frames += 1;
            v.delivered();
        }
        assert_eq!(crate::lost::counts()[crate::lost::Place::SourceRate as usize], before);
    }

    /// (v0.8.126) The owner's check, here: a 60 fps file whose every frame carries its number (12
    /// bits, blocks across the middle row) through the Source at 59.94 fields a second, as the
    /// patch plays it — every frame once, in order (before: 55 skipped and 51 repeated a
    /// minute). `IDX60=<file> cargo test … --lib sixty_fps -- --ignored --nocapture`.
    #[test]
    #[ignore]
    fn sixty_fps_file_plays_every_frame() {
        let Ok(path) = std::env::var("IDX60") else { return };
        let path = std::path::Path::new(&path);
        let mut v = super::VideoSource::open_rate(path, false, "60000/1001", 0.0, super::probe(path)).unwrap();
        assert!((v.speed - 1000.0 / 1001.0).abs() < 1e-9, "retimed: speed {}", v.speed);
        let (w, h) = (super::CANVAS_W, super::CANVAS_H);
        let mut idx = Vec::new();
        loop {
            match v.poll_wait(std::time::Duration::from_secs(5)) {
                super::Poll::Frame(f) => {
                    // (the clip's 320 × 240 stretched onto the canvas: block b's centre at
                    // x = 20 + 25 b, y = 120)
                    let y = 120 * h / 240;
                    let n: u32 = (0..12).map(|b| ((20 + 25 * b) * w / 320, b)).filter(|&(x, _)| f[(y * w + x) * 3 + 1] > 128).map(|(_, b)| 1 << b).sum();
                    idx.push(n);
                }
                _ => break,
            }
        }
        let steps: Vec<i64> = idx.windows(2).map(|p| p[1] as i64 - p[0] as i64).collect();
        let (skips, repeats) = (steps.iter().filter(|&&d| d > 1).count(), steps.iter().filter(|&&d| d == 0).count());
        eprintln!("{} pictures, first {:?}, last {:?}: {skips} skips, {repeats} repeats", idx.len(), idx.first(), idx.last());
        assert!(idx.len() > 1000);
        assert_eq!((skips, repeats), (0, 0), "first bad steps at {:?}", steps.iter().position(|&d| d != 1));
    }

    #[test]
    fn probe_banner() {
        let t = "  Duration: 00:01:20.50, start: 0.000000, bitrate: 3097 kb/s\n  Stream #0:0[0x1](und): Video: h264 (High) (avc1 / 0x31637661), yuv420p(progressive), 720x480 [SAR 32:27 DAR 16:9], 30 fps\n";
        let p = super::parse_probe(t);
        assert!((p.duration.unwrap() - 80.5).abs() < 1e-9);
        assert!((p.dar.unwrap() - 16.0 / 9.0).abs() < 1e-9);
        assert_eq!(p.size, Some((720.0, 480.0)));
        assert_eq!(p.fps, Some(30.0));
        let t2 = "Duration: 00:00:05.00, start\n Stream #0:0: Video: h264, yuv420p, 1280x720, 30 fps\n";
        assert!((super::parse_probe(t2).dar.unwrap() - 1280.0 / 720.0).abs() < 1e-9);
        assert!(!super::parse_probe(t2).still);
        // still images (ffmpeg's image readers) vs a GIF (a clip)
        let jpg = "Input #0, image2, from 'a.jpg':\n  Duration: 00:00:00.04, start: 0.000000, bitrate: 6543 kb/s\n  Stream #0:0: Video: mjpeg (Baseline), yuvj444p(pc, bt470bg/unknown/unknown), 640x480 [SAR 1:1 DAR 4:3], 25 fps, 25 tbr, 25 tbn\n";
        let png = "Input #0, png_pipe, from 'a.png':\n  Duration: N/A, bitrate: N/A\n  Stream #0:0: Video: png, rgb24(pc, gbr/unknown/unknown), 640x480 [SAR 1:1 DAR 4:3], 25 fps, 25 tbr, 25 tbn\n";
        let gif = "Input #0, gif, from 'a.gif':\n  Duration: 00:00:02.00, start: 0.000000, bitrate: 477 kb/s\n  Stream #0:0: Video: gif, bgra, 320x240 [SAR 64:64 DAR 4:3], 10 fps, 10 tbr, 100 tbn\n";
        let (j, p, g) = (super::parse_probe(jpg), super::parse_probe(png), super::parse_probe(gif));
        assert!(j.still && p.still && !g.still && g.gif && !j.gif);
        assert_eq!(p.duration, None);
        assert_eq!(p.size, Some((640.0, 480.0)));
        assert!((p.held().duration.unwrap() - 0.04).abs() < 1e-9);
        assert!((g.duration.unwrap() - 2.0).abs() < 1e-9);
        let vfr = "Input #0, gif, from 'v.gif':\n  Duration: 00:00:01.60, start: 0.000000, bitrate: 10 kb/s\n  Stream #0:0: Video: gif, bgra, 320x240, 2.50 fps, 25 tbr, 100 tbn\n";
        assert_eq!(super::parse_probe(vfr).fps, Some(25.0));
    }
}
