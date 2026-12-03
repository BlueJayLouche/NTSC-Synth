//! Recording the receiver output to a video file.
//!
//! Format chosen for "best quality per byte that plays everywhere":
//! H.264 High profile, yuv420p, MP4 with faststart, AAC-LC 192 kb/s audio
//! by default; `RecSettings` chooses H.265, constant quality or bitrate,
//! speed preset, output size (upscaled), 4:4:4 colour and audio bitrate.
//! Picture: the 704-pixel active width (4:3) is resampled to square pixels at
//! 960×720 (or upscaled: `REC_SIZES`), at the capture rate — by default the
//! full field rate (59.94 / 50 fps), so interlaced motion is kept. Default
//! encoder is NVENC on the GPU (no CPU load → no effect on the simulation's
//! timing); x264 is available as a CPU fallback (slightly better
//! compression, costs CPU). ffmpeg runs at below-normal priority (Windows)
//! and is started and fed from its own thread through a bounded queue (3 s of
//! pictures), so its start-up, a slow disk or encoder can never stall the
//! simulation (beyond the queue, frames are counted as dropped and made up
//! by repeating the previous one, so the video keeps its length).

use crate::source::ffmpeg_path;
use std::io::{BufWriter, Read, Write};
use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::sync::atomic::{AtomicU8, Ordering};
use std::sync::mpsc::{channel, sync_channel, Receiver, SyncSender, TrySendError};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Encoder {
    Nvenc,
    X264,
}

/// Output picture sizes (square pixels, 4:3). Larger sizes upscale the
/// 960×720 picture (Lanczos): sharper on sites that give big videos more
/// bitrate.
pub const REC_SIZES: [(usize, usize); 4] = [(960, 720), (1440, 1080), (1920, 1440), (2880, 2160)];
/// Encoder speed / quality presets: (label, x264, x265, NVENC).
pub const REC_PRESETS: [(&str, &str, &str, &str); 3] = [("Fast", "veryfast", "fast", "p3"), ("Balanced", "medium", "medium", "p6"), ("Best (slow)", "slow", "slow", "p7")];

/// How a recording is encoded.
#[derive(Clone, Debug, PartialEq)]
pub struct RecSettings {
    /// GPU (NVENC) or CPU (x264 / x265).
    pub enc: Encoder,
    /// false: H.264; true: H.265 / HEVC (smaller files at the same quality).
    pub hevc: bool,
    /// true: constant quality (`quality`); false: average bitrate (`kbps`).
    pub by_quality: bool,
    /// CRF / CQ: 0 (lossless-ish) … 51 (worst); 18–23 is visually good.
    pub quality: u32,
    /// Video bitrate (kb/s) in bitrate mode (peaks up to 1.5×).
    pub kbps: u32,
    /// `REC_PRESETS` index.
    pub preset: usize,
    /// `REC_SIZES` index.
    pub size: usize,
    /// Full colour resolution (4:4:4) instead of 4:2:0 (sharper colour
    /// edges; plays in fewer players).
    pub chroma444: bool,
    /// AAC bitrate (kb/s).
    pub audio_kbps: u32,
}

impl Default for RecSettings {
    fn default() -> Self {
        RecSettings { enc: Encoder::Nvenc, hevc: false, by_quality: true, quality: 20, kbps: 12_000, preset: 1, size: 0, chroma444: false, audio_kbps: 192 }
    }
}

/// NVENC probe result: 0 not probed, 1 probing, 2 available, 3 not available.
static NVENC: AtomicU8 = AtomicU8::new(0);

/// Find out once, in the background, whether ffmpeg can encode with NVENC
/// (one frame of a null source to the null muxer). Recording with NVENC
/// uses x264 instead when it cannot (an ffmpeg started with an unusable
/// encoder only fails after its first frame, too late to fall back).
pub fn probe_nvenc() {
    if NVENC.compare_exchange(0, 1, Ordering::AcqRel, Ordering::Acquire).is_err() {
        return;
    }
    std::thread::spawn(|| {
        let mut c = command();
        c.args(["-hide_banner", "-loglevel", "error", "-f", "lavfi", "-i", "nullsrc=s=256x256:d=1", "-frames:v", "1"]);
        c.args(["-c:v", "h264_nvenc", "-f", "null", "-"]);
        c.stdin(Stdio::null()).stdout(Stdio::null()).stderr(Stdio::null());
        let ok = c.status().map(|s| s.success()).unwrap_or(false);
        NVENC.store(if ok { 2 } else { 3 }, Ordering::Release);
    });
}

/// NVENC usable? None while not (yet) probed.
pub fn nvenc_available() -> Option<bool> {
    match NVENC.load(Ordering::Acquire) {
        2 => Some(true),
        3 => Some(false),
        _ => None,
    }
}

/// Pictures the recorder queues before it drops any (seconds of video):
/// ffmpeg's start-up and short stalls are waited out.
const QUEUE_SECS: f64 = 3.0;

pub struct Recorder {
    /// Pictures to the writer, each with the number of dropped pictures
    /// before it (the writer repeats the previous one that many times).
    tx: Option<SyncSender<(Vec<u8>, u64)>>,
    /// Picture buffers the writer is done with (reused).
    free: Receiver<Vec<u8>>,
    pool: Vec<Vec<u8>>,
    writer: Option<JoinHandle<()>>,
    /// ffmpeg, once the writer thread has started it (None before, or if
    /// it could not be started: see `start_err`).
    child: Arc<Mutex<Option<Child>>>,
    start_err: Arc<Mutex<Option<String>>>,
    /// ffmpeg's error output (its tail).
    stderr: Arc<Mutex<String>>,
    audio: BufWriter<std::fs::File>,
    abuf: Vec<u8>,
    tmp_video: PathBuf,
    tmp_audio: PathBuf,
    out: PathBuf,
    pub frames: u64,
    pub dropped: u64,
    /// Dropped pictures not yet made up (they go with the next queued one).
    owed: u64,
    pub fps: f64,
    /// What the file was started with: picture size, colour tags.
    pub width: usize,
    pub height: usize,
    pub pal: bool,
    /// The settings it was started with (the encoder actually used).
    pub set: RecSettings,
}

fn command() -> Command {
    #[allow(unused_mut)]
    let mut c = Command::new(ffmpeg_path());
    #[cfg(windows)]
    {
        use std::os::windows::process::CommandExt;
        // CREATE_NO_WINDOW | BELOW_NORMAL_PRIORITY_CLASS
        c.creation_flags(0x0800_0000 | 0x0000_4000);
    }
    c
}

impl Recorder {
    /// Start recording. `pal` selects colour tags; `fps` is the picture rate
    /// (the capture rate).
    pub fn start(out: &Path, width: usize, height: usize, fps: f64, pal: bool, set: &RecSettings) -> Result<Self, String> {
        let mut set = set.clone();
        // NVENC known to be unusable (driver / GPU): the CPU encoder
        if set.enc == Encoder::Nvenc && nvenc_available() == Some(false) {
            set.enc = Encoder::X264;
        }
        let enc = set.enc;
        let tmp_video = out.with_extension("video.tmp.mp4");
        let tmp_audio = out.with_extension("audio.tmp.f32");
        let rate = if (fps - 59.94).abs() < 0.1 { "60000/1001".to_string() } else { format!("{fps}") };
        let tag = if pal { "bt470bg" } else { "smpte170m" };
        let mut cmd = command();
        cmd.args(["-hide_banner", "-loglevel", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgba"]);
        cmd.args(["-s", &format!("{width}x{height}"), "-r", &rate, "-i", "pipe:0"]);
        let (ow, oh) = REC_SIZES[set.size.min(REC_SIZES.len() - 1)];
        let pix = if set.chroma444 { "yuv444p" } else { "yuv420p" };
        cmd.args(["-vf", &format!("crop=704:{height}:8:0,scale={ow}:{oh}:flags=lanczos,format={pix}")]);
        let pr = REC_PRESETS[set.preset.min(REC_PRESETS.len() - 1)];
        let q = set.quality.min(51).to_string();
        let (kb, maxr, buf) = (format!("{}k", set.kbps), format!("{}k", set.kbps * 3 / 2), format!("{}k", set.kbps * 2));
        match (enc, set.hevc) {
            (Encoder::Nvenc, hevc) => {
                cmd.args(["-c:v", if hevc { "hevc_nvenc" } else { "h264_nvenc" }, "-preset", pr.3, "-tune", "hq", "-rc", "vbr"]);
                if set.by_quality {
                    cmd.args(["-cq", &q, "-b:v", "0"]);
                } else {
                    cmd.args(["-b:v", &kb, "-maxrate", &maxr, "-bufsize", &buf]);
                }
                cmd.args(["-spatial-aq", "1", "-bf", "3"]);
                cmd.args(["-profile:v", match (hevc, set.chroma444) {
                    (false, false) => "high",
                    (false, true) => "high444p",
                    (true, false) => "main",
                    (true, true) => "rext",
                }]);
            }
            (Encoder::X264, false) => {
                cmd.args(["-c:v", "libx264", "-preset", pr.1, "-threads", "4", "-profile:v", if set.chroma444 { "high444" } else { "high" }]);
                if set.by_quality {
                    cmd.args(["-crf", &q]);
                } else {
                    cmd.args(["-b:v", &kb, "-maxrate", &maxr, "-bufsize", &buf]);
                }
            }
            (Encoder::X264, true) => {
                cmd.args(["-c:v", "libx265", "-preset", pr.2, "-profile:v", if set.chroma444 { "main444-8" } else { "main" }]);
                if set.by_quality {
                    cmd.args(["-crf", &q]);
                } else {
                    cmd.args(["-b:v", &kb, "-maxrate", &maxr, "-bufsize", &buf]);
                }
            }
        }
        if set.hevc {
            // (the tag Apple players and browsers expect for HEVC in MP4)
            cmd.args(["-tag:v", "hvc1"]);
        }
        cmd.args(["-colorspace", tag, "-color_primaries", tag, "-color_trc", if pal { "gamma28" } else { tag }]);
        cmd.args(["-movflags", "+faststart"]).arg(&tmp_video);
        cmd.stdin(Stdio::piped()).stdout(Stdio::null()).stderr(Stdio::piped());
        // ffmpeg is started by the writer thread (starting it and its
        // encoder takes a moment — NVENC up to a second: the receiver must
        // not wait for it), which then feeds it. The queue holds up to
        // `QUEUE_SECS` of pictures, so that start-up and short hiccups of the
        // disk or encoder are waited out instead of dropping pictures.
        let stderr = Arc::new(Mutex::new(String::new()));
        let child_slot: Arc<Mutex<Option<Child>>> = Arc::new(Mutex::new(None));
        let start_err: Arc<Mutex<Option<String>>> = Arc::new(Mutex::new(None));
        let depth = ((fps * QUEUE_SECS).ceil() as usize).max(24);
        let (tx, rx) = sync_channel::<(Vec<u8>, u64)>(depth);
        let (ftx, free) = channel::<Vec<u8>>();
        let (cs, se, st) = (child_slot.clone(), start_err.clone(), stderr.clone());
        let writer = std::thread::Builder::new()
            .name("recorder".into())
            .spawn(move || {
                let mut child = match cmd.spawn() {
                    Ok(c) => c,
                    Err(e) => {
                        *se.lock().unwrap() = Some(format!("cannot start ffmpeg: {e}"));
                        return;
                    }
                };
                // keep the tail of ffmpeg's error output (shown if it dies)
                if let Some(mut e) = child.stderr.take() {
                    std::thread::spawn(move || {
                        let mut b = [0u8; 1024];
                        while let Ok(n) = e.read(&mut b) {
                            if n == 0 {
                                break;
                            }
                            let mut s = st.lock().unwrap();
                            s.push_str(&String::from_utf8_lossy(&b[..n]));
                            if s.len() > 4000 {
                                let mut k = s.len() - 2000;
                                while !s.is_char_boundary(k) {
                                    k += 1;
                                }
                                s.drain(..k);
                            }
                        }
                    });
                }
                let Some(mut stdin) = child.stdin.take() else {
                    *se.lock().unwrap() = Some("no ffmpeg stdin".into());
                    *cs.lock().unwrap() = Some(child);
                    return;
                };
                *cs.lock().unwrap() = Some(child);
                let mut prev: Option<Vec<u8>> = None;
                'run: while let Ok((f, dups)) = rx.recv() {
                    // pictures dropped before this one: the previous one again
                    // (constant frame rate: the video stays in step with the audio)
                    if let Some(p) = &prev {
                        for _ in 0..dups {
                            if stdin.write_all(p).is_err() {
                                break 'run;
                            }
                        }
                    }
                    if f.is_empty() {
                        continue; // (the final make-up only)
                    }
                    if stdin.write_all(&f).is_err() {
                        break;
                    }
                    if let Some(old) = prev.replace(f) {
                        let _ = ftx.send(old);
                    }
                }
                // dropping stdin closes the pipe -> ffmpeg finalises the file
            })
            .map_err(|e| e.to_string())?;
        let audio = BufWriter::new(std::fs::File::create(&tmp_audio).map_err(|e| e.to_string())?);
        Ok(Recorder {
            tx: Some(tx),
            free,
            pool: Vec::new(),
            writer: Some(writer),
            child: child_slot,
            start_err,
            stderr,
            audio,
            abuf: Vec::new(),
            tmp_video,
            tmp_audio,
            out: out.to_path_buf(),
            frames: 0,
            dropped: 0,
            owed: 0,
            fps,
            width,
            height,
            pal,
            set,
        })
    }

    /// Queue one picture (RGBA). Never blocks: a picture that does not
    /// fit in the queue is counted as dropped and made up by the writer
    /// (the previous picture repeated).
    pub fn push_video(&mut self, rgba: &[u8]) {
        let Some(tx) = &self.tx else { return };
        // (picture buffers circulate instead of one allocation per picture)
        while let Ok(b) = self.free.try_recv() {
            self.pool.push(b);
        }
        let mut buf = self.pool.pop().unwrap_or_default();
        buf.clear();
        buf.extend_from_slice(rgba);
        match tx.try_send((buf, self.owed)) {
            Ok(()) => {
                self.frames += 1;
                self.owed = 0;
            }
            Err(TrySendError::Full((b, _)) | TrySendError::Disconnected((b, _))) => {
                self.dropped += 1;
                // (v0.8.126)
                crate::lost::lost(crate::lost::Place::Recorder, 1, "the encoder was behind: a picture not recorded (the one before repeated in the file)");
                self.owed += 1;
                self.pool.push(b);
            }
        }
    }

    /// Append stereo programme audio (48 kHz).
    pub fn push_audio(&mut self, l: &[f32], r: &[f32]) {
        // interleaved little-endian f32, written at once
        self.abuf.clear();
        for (a, b) in l.iter().zip(r) {
            self.abuf.extend_from_slice(&a.to_le_bytes());
            self.abuf.extend_from_slice(&b.to_le_bytes());
        }
        let _ = self.audio.write_all(&self.abuf);
    }

    /// Length of the video so far (dropped pictures are made up in the file).
    pub fn seconds(&self) -> f64 {
        (self.frames + self.dropped) as f64 / self.fps
    }

    /// ffmpeg has exited while recording (it only ends when its input is
    /// closed): the error to show.
    pub fn failed(&mut self) -> Option<String> {
        if let Some(e) = self.start_err.lock().unwrap().clone() {
            return Some(format!("Recording stopped: {e}"));
        }
        let st = self.child.lock().unwrap().as_mut()?.try_wait().ok().flatten()?;
        // (its error output: give the reader a moment to finish)
        std::thread::sleep(std::time::Duration::from_millis(50));
        let e = self.stderr.lock().unwrap().trim().lines().last().unwrap_or("").to_string();
        Some(format!("Recording stopped: ffmpeg exited ({st}){}{e}", if e.is_empty() { "" } else { ": " }))
    }

    /// Finish: close the video encoder, then mux the audio in (AAC) on a
    /// background thread. Returns immediately.
    pub fn stop(mut self) -> JoinHandle<()> {
        let _ = self.audio.flush();
        let tx = self.tx.take();
        let owed = self.owed;
        let writer = self.writer.take();
        std::thread::spawn(move || {
            // pictures dropped at the very end are made up too
            if let Some(tx) = tx {
                if owed > 0 {
                    let _ = tx.send((Vec::new(), owed));
                }
            }
            if let Some(w) = writer {
                let _ = w.join();
            }
            if let Some(mut c) = self.child.lock().unwrap().take() {
                let _ = c.wait();
            }
            let mut mux = command();
            mux.args(["-hide_banner", "-loglevel", "error", "-y", "-i"]).arg(&self.tmp_video);
            mux.args(["-f", "f32le", "-ar", "48000", "-ac", "2", "-i"]).arg(&self.tmp_audio);
            mux.args(["-map", "0:v", "-map", "1:a", "-c:v", "copy", "-c:a", "aac", "-b:a", &format!("{}k", self.set.audio_kbps.clamp(64, 512))]);
            mux.args(["-shortest", "-movflags", "+faststart"]).arg(&self.out);
            mux.stdin(Stdio::null()).stdout(Stdio::null()).stderr(Stdio::null());
            let ok = mux.status().map(|s| s.success()).unwrap_or(false);
            if ok {
                let _ = std::fs::remove_file(&self.tmp_video);
            } else {
                // keep the video-only file under the requested name
                let _ = std::fs::rename(&self.tmp_video, &self.out);
            }
            let _ = std::fs::remove_file(&self.tmp_audio);
        })
    }
}

/// Bob deinterlace: keep the field's rows (parity 0 = even, 1 = odd) and
/// interpolate the other rows from the field's own neighbouring lines.
pub fn bob_rgba(rgba: &[u8], w: usize, h: usize, parity: u8, out: &mut Vec<u8>) {
    let stride = w * 4;
    out.resize(rgba.len(), 0);
    let p = parity as usize;
    for r in 0..h {
        let dst = &mut out[r * stride..(r + 1) * stride];
        if r % 2 == p {
            dst.copy_from_slice(&rgba[r * stride..(r + 1) * stride]);
        } else {
            let a = if r >= 1 { r - 1 } else { r + 1 };
            let b = if r + 1 < h { r + 1 } else { a };
            let (ra, rb) = (&rgba[a * stride..(a + 1) * stride], &rgba[b * stride..(b + 1) * stride]);
            for i in 0..stride {
                dst[i] = ((ra[i] as u16 + rb[i] as u16 + 1) >> 1) as u8;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The encoder's start-up is waited out: a second of pictures pushed
    /// before ffmpeg reads anything is queued, none dropped.
    #[test]
    fn startup_drops_nothing() {
        let dir = std::env::temp_dir().join(format!("ntsc_rec_test_{}", std::process::id()));
        let _ = std::fs::create_dir_all(&dir);
        let out = dir.join("t.mp4");
        let set = RecSettings { enc: Encoder::X264, preset: 0, ..Default::default() };
        let Ok(mut r) = Recorder::start(&out, 720, 480, 59.94, false, &set) else {
            eprintln!("no ffmpeg: skipped");
            return;
        };
        let pic = vec![128u8; 720 * 480 * 4];
        for _ in 0..60 {
            r.push_video(&pic);
            std::thread::sleep(std::time::Duration::from_millis(16));
        }
        assert_eq!(r.dropped, 0, "pictures dropped during the encoder's start-up");
        let _ = r.stop().join();
        let _ = std::fs::remove_dir_all(&dir);
    }
}

