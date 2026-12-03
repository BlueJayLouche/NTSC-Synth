//! Source feeder: turns a source (test pattern or video file) into the two
//! **field images** of each frame, according to the source timing mode.
//!
//! * `Frame`  — both fields from the same picture (what a progressive source
//!   looks like; motion at the frame rate).
//! * `Field`  — each field from its own moment (ffmpeg at the field rate;
//!   true interlaced motion at 59.94 / 50 Hz, like a video camera).
//! * `Film`   — film at 23.976 fps transferred with 3:2 pulldown (525-line)
//!   or 25 fps with 2:2 (625-line), like a telecine: repeated fields and
//!   mixed-frame "dirty" frames appear exactly as on real NTSC film transfers.

use crate::framing::{framing_params, Framer};
use crate::source::{probe, Poll, Probe, VideoSource, CANVAS_H, CANVAS_W};
use crate::stage::ParamSet;
use crate::stage::FieldImage;
use crate::standard::{Scan, Standard};
use std::path::{Path, PathBuf};
use std::sync::Arc;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Timing {
    Frame,
    Field,
    Film,
}

impl Timing {
    pub fn from_index(i: usize) -> Self {
        match i {
            1 => Timing::Field,
            2 => Timing::Film,
            _ => Timing::Frame,
        }
    }
}

/// Source timing choices (the signal itself is always interlaced 525/59.94
/// or 625/50; this is how the source's motion is spread over the fields).
pub const TIMING_LABELS: &[&str] = &[
    "Progressive 29.97p / 25p (both fields from one picture)",
    "Interlaced 59.94i / 50i (each field its own moment)",
    "Film 23.976p 3:2 / 25p 2:2 pulldown",
];

/// One frame's worth of source pictures.
pub struct FramePics {
    pub fields: [FieldImage; 2],
    /// Whether each field shows a new moment of the source.
    pub new_picture: [bool; 2],
}

pub struct Feeder {
    timing: Timing,
    file: Option<PathBuf>,
    video: Option<VideoSource>,
    /// Last decoded source picture (RGB8).
    cur: Vec<u8>,
    /// Film frames consumed so far (525-line Film mode).
    pics: u64,
    /// Fields produced so far.
    field: u64,
    pub late: u64,
    /// Test pattern without a file (`pattern::PATTERNS`; 0 = SMPTE bars)
    /// and the picture made for it.
    pattern: usize,
    pat: Option<(usize, FieldImage)>,
    /// Pictures that came too late (repeated instead): skipped as soon as
    /// the decoder has them, so the picture doesn't stay behind the sound.
    owed: u64,
    /// The first picture was just fetched (start-up): the frame's own
    /// fetch shows it instead of skipping to the second.
    have_first: bool,
    pub error: Option<String>,
    w: usize,
    h: usize,
    s525: bool,
    /// Live crop / zoom / pan of file pictures (see `framing`).
    framing: ParamSet,
    framer: Framer,
    /// `cur` rendered through the framer, valid while `framed_ok`.
    framed: FieldImage,
    framed_ok: bool,
    /// Probe result of the open file (kept across seeks).
    probe: Option<(PathBuf, Probe)>,
    /// A file played from RAM: the picture shown (clip picture, index).
    ram_pic: Option<(Arc<[u8]>, usize)>,
    /// Why the open file is streamed rather than held in RAM (when it was
    /// asked for).
    pub ram_note: Option<String>,
    /// Running totals for the performance log.
    pub stats: FeedStats,
    /// Picture generation: +1 per new picture or framing change; per field
    /// slot, the generation its image holds (a file's field images are
    /// drawn straight into the caller's buffers, each only at its own rows,
    /// and only when its picture changed).
    gen: u64,
    field_gen: [Option<u64>; 2],
    /// A file playing from RAM: each field's stored picture (already in the
    /// raster's form: the Source converts its lines; nothing is drawn here).
    field_pics: [Option<Arc<[u8]>>; 2],
    /// The raster's sample grid: pixel of sample 0, pixels per sample,
    /// samples per line (the RAM form's geometry).
    grid: (f64, f64, usize),
    /// What a framing change needs to load the file again: path, probe,
    /// delivery rate, loop.
    reopen: Option<(PathBuf, Probe, &'static str, bool)>,
    /// The framing changed at (a new RAM form is made once it rests).
    framing_at: Option<std::time::Instant>,
    /// The file in the new framing, loading (plays once it has the picture
    /// for the play time and a second more).
    next_clip: Option<Arc<crate::media::Clip>>,
}

/// Running totals of a feeder (performance log: differences over time).
#[derive(Clone, Copy, Debug, Default)]
pub struct FeedStats {
    /// Time spent waiting for a picture (ffmpeg / the clip), ms.
    pub wait_ms: f64,
    /// Pictures asked for, framer renders and their time (ms).
    pub pictures: u64,
    pub renders: u64,
    pub render_ms: f64,
}

impl Feeder {
    pub fn new(std: &Standard) -> Self {
        Feeder {
            timing: Timing::Frame,
            file: None,
            video: None,
            cur: Vec::new(),
            pics: 0,
            field: 0,
            late: 0,
            pattern: 0,
            pat: None,
            owed: 0,
            have_first: false,
            error: None,
            w: std.width,
            h: std.height,
            s525: std.scan == Scan::L525,
            framing: framing_params(),
            framer: Framer::default(),
            framed: FieldImage::black(0, 0),
            framed_ok: false,
            probe: None,
            ram_pic: None,
            ram_note: None,
            stats: FeedStats::default(),
            gen: 0,
            field_gen: [None; 2],
            field_pics: [None, None],
            grid: {
                let r = crate::patch::Raster::new(std);
                (r.px_of_k[0], r.px_of_k[1] - r.px_of_k[0], r.spl)
            },
            reopen: None,
            framing_at: None,
            next_clip: None,
        }
    }

    /// The RAM form for the current framing (file aspect `dar`).
    fn raster_fmt(&self, dar: f64) -> crate::framing::RasterFmt {
        let (px0, b, spl) = self.grid;
        crate::framing::raster_fmt(px0, b, spl, self.h, dar, &self.framing)
    }

    /// A file playing from RAM: the two fields' pictures (raster form) and
    /// the form; None otherwise (the field images hold the picture).
    pub fn raster_pics(&self) -> Option<([&Arc<[u8]>; 2], &crate::framing::RasterFmt)> {
        let c = self.video.as_ref()?.clip()?;
        match &self.field_pics {
            [Some(a), Some(b)] => Some(([a, b], &c.fmt)),
            _ => None,
        }
    }

    /// The framing changed while playing from RAM: once it has rested
    /// (0.4 s) the file is loaded again in the new framing, from the play
    /// position; the old one plays until the new one has the pictures (the
    /// play time and a second more), then the Source switches. A still
    /// image (one small picture) is loaded again at once and switched to
    /// as soon as its picture is there (waiting for it, ≤ 1 s): the new
    /// framing shows on the next frame.
    fn follow_framing(&mut self) {
        let still = self.is_still();
        let Some(v) = self.video.as_ref() else { return };
        let Some(cur) = v.clip().cloned() else { return };
        let t = v.play_time();
        if self.next_clip.is_none() {
            let Some(at) = self.framing_at else { return };
            if !still && at.elapsed().as_secs_f64() < 0.4 {
                return;
            }
            self.framing_at = None;
            let fmt = self.raster_fmt(cur.dar);
            if fmt == cur.fmt {
                return;
            }
            if let Some((p, pr, _, _)) = &self.reopen {
                // (a still from its one picture: a later "position" is past
                // it, and ffmpeg would give no picture at all)
                let start = if still { 0.0 } else { v.position() };
                match crate::media::open(p, pr, &fmt, start) {
                    Ok(c) => {
                        if still {
                            // (until loading has ended: its one picture is
                            // stored at the clip's own index)
                            c.wait_frame(usize::MAX, std::time::Duration::from_secs(1));
                        }
                        self.next_clip = Some(c);
                    }
                    Err(_) => self.ram_note = Some("new framing: not enough free RAM to load it again".into()),
                }
            }
            if !still {
                return;
            }
        }
        let Some(n) = &self.next_clip else { return };
        let looped = self.reopen.as_ref().is_some_and(|r| r.3);
        let ready = if still {
            n.video_done.load(std::sync::atomic::Ordering::Acquire)
        } else {
            match (crate::source::ram_index(n, looped, t), crate::source::ram_index(n, looped, t + 1.0)) {
                (Some(i), Some(j)) => n.has(i) && n.has(j),
                _ => n.video_done.load(std::sync::atomic::Ordering::Acquire),
            }
        };
        if ready || n.error().is_some() {
            let n = self.next_clip.take().unwrap();
            if n.error().is_none() {
                if let Some((_, _, rate, looped)) = &self.reopen {
                    let mut nv = VideoSource::open_ram(n, *looped, rate, t);
                    nv.name = self.video.as_ref().map(|v| v.name.clone()).unwrap_or_default();
                    self.video = Some(nv);
                    self.ram_pic = None;
                    self.field_pics = [None, None];
                    self.invalidate();
                }
            }
        }
    }

    /// Set the framing (crop / zoom / pan) used for file pictures; takes
    /// effect on the next frame.
    pub fn set_framing(&mut self, p: &ParamSet) {
        if self.framing.0.iter().zip(&p.0).any(|(a, b)| a.value != b.value) || self.framing.0.len() != p.0.len() {
            self.framing.copy_values(p);
            self.invalidate();
            self.framing_at = Some(std::time::Instant::now());
        }
    }

    /// Loading into RAM in progress: (fraction done, seconds left if known).
    pub fn loading(&self) -> Option<(f32, Option<f64>)> {
        let v = self.video.as_ref()?;
        let c = self.next_clip.as_ref().or(v.pending_clip()).or(v.clip())?;
        c.total().is_none().then(|| (c.progress(), c.eta()))
    }

    /// The open file is a still image (one picture, held): the transport
    /// bar shows no position for it.
    pub fn is_still(&self) -> bool {
        self.probe.as_ref().is_some_and(|p| p.1.still) && !self.clip().and_then(|c| c.total()).is_some_and(|n| n > 1)
    }

    /// How the source plays (performance log): RAM / streaming / pattern.
    pub fn mode(&self) -> String {
        match &self.video {
            None => format!("test pattern {}", self.pattern),
            Some(v) => match (v.clip(), v.pending_clip()) {
                (Some(c), _) => format!(
                    "RAM{}: {} pictures {}x{} (raster form) at {:.3} fps, YUV 4:2:0",
                    if c.total().is_some() { String::new() } else { format!(" (still loading, {:.0} %)", c.progress() * 100.0) },
                    c.loaded(),
                    c.fmt.w,
                    c.fmt.h,
                    c.fps
                ),
                (None, Some(c)) => format!("streaming from ffmpeg {CANVAS_W}x{CANVAS_H} while loading into RAM ({:.0} %, {} pictures {}x{})", c.progress() * 100.0, c.loaded(), c.fmt.w, c.fmt.h),
                (None, None) => format!("streaming from ffmpeg {CANVAS_W}x{CANVAS_H}{}", self.ram_note.as_ref().map(|n| format!(" ({n})")).unwrap_or_default()),
            },
        }
    }

    /// Play time (s, not wrapped) of the open file's next picture.
    pub fn play_time(&self) -> Option<f64> {
        self.video.as_ref().map(|v| v.play_time())
    }

    /// (v0.8.126) The open file's seconds a played second: 1, or 1/K when it is retimed to play
    /// every frame (`source::retime`) — its sound must follow (`audio::retime_filter`).
    pub fn speed(&self) -> f64 {
        self.video.as_ref().map_or(1.0, |v| v.speed)
    }

    /// The clip in RAM the open file plays from, if it does.
    pub fn clip(&self) -> Option<Arc<crate::media::Clip>> {
        self.video.as_ref().and_then(|v| v.clip().cloned())
    }

    /// Is `p` the file currently open?
    pub fn is_file(&self, p: &Path) -> bool {
        self.file.as_deref() == Some(p)
    }

    /// Decode the open file's first picture now (waiting for ffmpeg to
    /// start and seek: up to 3 s). For a file opened ahead of time in
    /// another thread: when it is put in, the patch does not wait for it.
    pub fn prime(&mut self) {
        if self.cur.is_empty() && self.ram_pic.is_none() && self.video.is_some() && !self.have_first {
            self.have_first = self.next_pic(0.0);
        }
    }

    /// The open file's display aspect (None: bars).
    pub fn dar(&self) -> Option<f64> {
        self.video.as_ref().map(|v| v.dar)
    }

    /// The open file played to its end (not looping): its last picture is
    /// held. False for bars.
    pub fn ended(&self) -> bool {
        self.video.as_ref().is_some_and(|v| v.ended)
    }

    /// (position, duration) in seconds of the open file; None for bars.
    pub fn position(&self) -> Option<(f64, Option<f64>)> {
        self.video.as_ref().map(|v| (v.position(), v.duration))
    }

    /// Select source + timing. `file = None` = colour bars.
    pub fn open(&mut self, std: &Standard, file: Option<&Path>, timing: Timing, looped: bool) {
        self.open_at(std, file, timing, looped, 0.0, false);
    }

    /// As `open`, starting the file at `start` seconds (seek). Keeps the
    /// framing settings and the file's probe. `ram`: play the file from
    /// memory (decoded once, see `media`) when it fits.
    pub fn open_at(&mut self, std: &Standard, file: Option<&Path>, timing: Timing, looped: bool, start: f64, ram: bool) {
        let framing = std::mem::replace(&mut self.framing, framing_params());
        let old_probe = self.probe.take();
        let stats = self.stats;
        // the clips in memory stay alive through the reset: a seek (or a
        // timing / loop change) finds them in the cache instead of loading
        // the file again (dropped at the end, once the new source holds
        // the one it uses)
        let _keep: Vec<std::sync::Arc<crate::media::Clip>> = [self.video.as_ref().and_then(|v| v.clip().cloned()), self.video.as_ref().and_then(|v| v.pending_clip().cloned()), self.next_clip.clone()].into_iter().flatten().collect();
        *self = Feeder::new(std);
        self.stats = stats;
        self.framing = framing;
        self.timing = timing;
        self.file = file.map(|p| p.to_path_buf());
        if let Some(p) = file {
            let pr = match old_probe {
                Some((op, pr)) if op == p => pr,
                _ => probe(p),
            };
            self.probe = Some((p.to_path_buf(), pr));
            let rate = match (timing, std.scan) {
                (Timing::Frame, Scan::L525) => "30000/1001",
                (Timing::Frame, Scan::L625) => "25",
                (Timing::Field, Scan::L525) => "60000/1001",
                (Timing::Field, Scan::L625) => "50",
                (Timing::Film, Scan::L525) => "24000/1001",
                (Timing::Film, Scan::L625) => "25",
            };
            // a still image: one picture, decoded once into memory (always,
            // whatever the RAM setting: it is small) and held — looped, from
            // its start. (Streamed with ffmpeg's -stream_loop, a JPEG gives
            // no pictures at all and a PNG is decoded again every picture.)
            let still = pr.still;
            let (pr, looped, start, ram) = if still { (pr.held(), true, 0.0, true) } else { (pr, looped, start, ram || pr.gif) };
            let start = match pr.duration {
                Some(d) if d > 0.5 => start.clamp(0.0, d - 0.25),
                _ => start.max(0.0),
            };
            self.reopen = Some((p.to_path_buf(), pr, rate, looped));
            let fmt = self.raster_fmt(pr.dar.unwrap_or(4.0 / 3.0));
            let clip = if ram {
                match crate::media::open(p, &pr, &fmt, start) {
                    Ok(c) => Some(c),
                    Err(crate::media::NotCached::Unknown) => {
                        self.ram_note = Some("streamed (length unknown)".into());
                        None
                    }
                    Err(crate::media::NotCached::TooLarge { need, free }) => {
                        self.ram_note = Some(format!("streamed: needs {:.1} GB of RAM, {:.1} GB free", need as f64 / 1e9, free as f64 / 1e9));
                        None
                    }
                }
            } else {
                None
            };
            // the clip plays from RAM while it loads (one decoder, as
            // streaming did); a start well past what is loaded (a seek
            // ahead): ffmpeg streams from there until the clip catches up
            let reachable = |c: &crate::media::Clip| {
                let i = (start * c.fps) as usize;
                c.error().is_none() && (c.has(i) || (!c.video_done.load(std::sync::atomic::Ordering::Acquire) && i >= c.base && i <= c.base + c.loaded() + (2.0 * c.fps) as usize))
            };
            match clip {
                Some(c) if reachable(&c) => self.video = Some(VideoSource::open_ram(c, looped, rate, start)),
                // (a still that did not fit in memory: ffmpeg gives its one
                // picture, which stays on screen — not looped, see above)
                c => match VideoSource::open_rate(p, looped && !still, rate, start, pr) {
                    Ok(mut v) => {
                        if let Some(c) = c {
                            v.switch_when_loaded(c, looped);
                        }
                        self.video = Some(v)
                    }
                    Err(e) => self.error = Some(e),
                },
            }
        }
    }

    pub fn name(&self) -> String {
        match (&self.file, &self.video) {
            (None, _) => crate::pattern::PATTERNS[self.pattern].into(),
            (Some(_), Some(v)) => {
                let load = self.loading().map(|(p, eta)| format!(" (loading into RAM {:.0} %{})", p * 100.0, eta.map(|s| format!(", {} left", fmt_eta(s))).unwrap_or_default())).unwrap_or_default();
                let note = self.ram_note.as_ref().map(|n| format!(" ({n})")).unwrap_or_default();
                // (an image read as a still that holds more pictures — an
                // animated WebP to a newer ffmpeg — plays them, looped)
                let still = match (self.probe.as_ref().is_some_and(|p| p.1.still), v.clip().and_then(|c| c.total())) {
                    (false, _) => String::new(),
                    (true, Some(n)) if n > 1 => format!(" (animated image, {n} pictures)"),
                    (true, _) => " (still image)".into(),
                };
                format!("{}{still}{}{load}{note}", v.name, if v.ended { " (ended)" } else { "" })
            }
            (Some(p), None) => p.display().to_string(),
        }
    }

    /// Fetch the next source picture (file: next decoded frame; bars: render
    /// at time `t` in frames). Returns true if a new picture was obtained.
    fn next_pic(&mut self, t: f64) -> bool {
        if std::mem::take(&mut self.have_first) {
            return true;
        }
        match self.video.as_mut() {
            None => {
                // test pattern: a still one is made once per pattern / size,
                // a moving one every picture (at its time t)
                let moving = crate::pattern::moving(self.pattern);
                let same = self.pat.as_ref().is_some_and(|p| p.0 == self.pattern && p.1.w == self.w && p.1.h == self.h);
                // (a moving one whose changing part is known is only updated there)
                let updated = same && moving && crate::pattern::update_image(self.pattern, &mut self.pat.as_mut().unwrap().1, self.s525, t);
                if !same || (moving && !updated) {
                    self.pat = Some((self.pattern, crate::pattern::test_image(self.pattern, self.w, self.h, self.s525, t)));
                }
                true
            }
            // wait for the decoder (long at start-up while ffmpeg opens the
            // file / seeks, briefly afterwards) so audio and video stay in step
            Some(v) => match {
                let t0 = std::time::Instant::now();
                let p = v.poll_wait(std::time::Duration::from_millis(if v.frames == 0 { 3000 } else { 250 }));
                self.stats.wait_ms += t0.elapsed().as_secs_f64() * 1e3;
                self.stats.pictures += 1;
                p
            } {
                Poll::Frame(mut f) => {
                    // catch up on pictures that were late (already decoded
                    // ones only: no waiting)
                    while self.owed > 0 {
                        match v.poll() {
                            Poll::Frame(g) => {
                                f = g;
                                self.owed -= 1;
                                // (v0.8.126) the late picture is passed over: lost
                                crate::lost::lost(crate::lost::Place::SourceLate, 1, "a picture the decoder (ffmpeg) gave late, skipped to stay with the sound");
                            }
                            _ => break,
                        }
                    }
                    self.cur = f;
                    self.invalidate();
                    true
                }
                Poll::Ram(mut f, mut i) => {
                    while self.owed > 0 {
                        match v.poll() {
                            Poll::Ram(g, j) => {
                                (f, i) = (g, j);
                                self.owed -= 1;
                                crate::lost::lost(crate::lost::Place::SourceLate, 1, "a picture still being loaded into memory when due, skipped to stay with the sound");
                            }
                            _ => break,
                        }
                    }
                    // the framer runs only when the picture changes (a file
                    // slower than the field / frame rate repeats pictures)
                    if self.ram_pic.as_ref().map(|p| p.1) != Some(i) {
                        self.invalidate();
                    }
                    self.ram_pic = Some((f, i));
                    true
                }
                Poll::NotReady => {
                    self.late += 1;
                    self.owed += 1;
                    // (v0.8.126)
                    crate::lost::repeated(crate::lost::Place::SourceLate, 1, "the decoder (ffmpeg) had no picture in time (waited 250 ms): the last one repeated");
                    false
                }
                Poll::Ended => false,
            },
        }
    }

    /// Advance one frame without producing pictures: the Source module
    /// keeps the raster of a still test pattern and only moves the clock
    /// (as `next_frame` would for it).
    pub fn skip_frame(&mut self) {
        let f0 = self.field;
        self.field += 2;
        if self.timing == Timing::Film && self.s525 {
            let want = 2 * (f0 + 1) / 5 + 1;
            self.pics = self.pics.max(want);
        }
    }

    /// `next_frame` for a test pattern shown with both fields from one
    /// picture (frame timing, 625-line film, or paused): advances the same
    /// way and returns that picture itself — no copies into field images.
    /// None (nothing done) otherwise; then use `next_frame`.
    pub fn next_pattern_frame(&mut self, paused: bool) -> Option<&FieldImage> {
        let one = paused || self.timing == Timing::Frame || (self.timing == Timing::Film && !self.s525);
        // (paused before any picture: next_frame's black picture)
        if self.video.is_some() || !one || (paused && self.pat.is_none()) {
            return None;
        }
        let f0 = self.field;
        self.field += 2;
        if !paused {
            self.next_pic(f0 as f64 / 2.0);
        }
        self.pat.as_ref().map(|p| &p.1)
    }

    /// The test pattern shown now, if it is a still one (no file).
    pub fn still_pattern(&self) -> Option<usize> {
        (self.video.is_none() && !crate::pattern::moving(self.pattern)).then_some(self.pattern)
    }

    /// Time (frames) of the frame `next_frame` produced last: the test
    /// patterns' clock.
    pub fn last_frame_time(&self) -> f64 {
        self.field.saturating_sub(2) as f64 / 2.0
    }

    /// Choose the test pattern shown without a file (0 = SMPTE bars).
    pub fn set_pattern(&mut self, p: usize) {
        self.pattern = p.min(crate::pattern::PATTERNS.len() - 1);
    }

    /// The current picture changed (new picture, framing): images drawn
    /// from it are out of date.
    fn invalidate(&mut self) {
        self.framed_ok = false;
        self.gen += 1;
    }

    /// A file's field `k` image into `dst` (the caller's buffer of that
    /// field): the rows of field k of the current picture, drawn only when
    /// it changed (rows of the other field are never read in it).
    fn field_into(&mut self, k: usize, dst: &mut FieldImage) {
        let Some(v) = &self.video else { return };
        if v.clip().is_some() {
            // from RAM: the stored picture is already the raster's form
            if let Some((pic, _)) = &self.ram_pic {
                self.field_pics[k] = Some(pic.clone());
                return;
            }
        }
        if self.field_gen[k] == Some(self.gen) && dst.w == self.w && dst.h == self.h && dst.rgb.len() == self.w * self.h * 3 {
            return;
        }
        let t0 = std::time::Instant::now();
        self.stats.renders += 1;
        let rows = Some((self.s525, k));
        if self.cur.len() == CANVAS_W * CANVAS_H * 3 {
            // ((v0.8.157) with the picture's generation: the second field of the same picture
            // reuses the framer's horizontal pass of the first, `Framer::render_rows`)
            self.framer.render_rows(crate::framing::Src::Rgb24(&self.cur), CANVAS_W, CANVAS_H, v.dar, &self.framing, self.w, self.h, dst, rows, Some(self.gen));
        } else {
            *dst = FieldImage::black(self.w, self.h);
        }
        self.stats.render_ms += t0.elapsed().as_secs_f64() * 1e3;
        self.field_gen[k] = Some(self.gen);
    }

    /// Both field images from the current picture.
    fn both_into(&mut self, out: &mut FramePics) {
        if self.video.is_some() {
            let [a, b] = &mut out.fields;
            self.field_into(0, a);
            self.field_into(1, b);
        } else {
            self.img_into(&mut out.fields[0]);
            let (a, b) = out.fields.split_at_mut(1);
            b[0].clone_from(&a[0]);
        }
    }

    /// Field `k`'s image from the current picture.
    fn one_into(&mut self, k: usize, out: &mut FramePics) {
        if self.video.is_some() {
            self.field_into(k, &mut out.fields[k]);
        } else {
            self.img_into(&mut out.fields[k]);
        }
    }

    /// Field image of the current source picture: bars as they are, file
    /// pictures through the framer (rendered once per new picture / framing
    /// change).
    /// (into an existing image: its buffer is reused, no allocation)
    fn img_into(&mut self, dst: &mut FieldImage) {
        if self.video.is_none() {
            if let Some((_, im)) = &self.pat {
                dst.clone_from(im);
                return;
            }
        }
        if let Some(v) = &self.video {
            if !self.framed_ok {
                let t0 = std::time::Instant::now();
                self.stats.renders += 1;
                if self.cur.len() == CANVAS_W * CANVAS_H * 3 {
                    self.framer.render(&self.cur, CANVAS_W, CANVAS_H, v.dar, &self.framing, self.w, self.h, &mut self.framed);
                } else {
                    self.framed = FieldImage::black(self.w, self.h);
                }
                self.stats.render_ms += t0.elapsed().as_secs_f64() * 1e3;
                self.framed_ok = true;
            }
            dst.clone_from(&self.framed);
            return;
        }
        // (no picture yet: `cur` only ever holds a file's pictures)
        *dst = FieldImage::black(self.w, self.h);
    }

    /// Produce the two field images of the next frame. `paused` freezes.
    pub fn next_frame(&mut self, paused: bool) -> FramePics {
        let mut o = FramePics { fields: [FieldImage::black(0, 0), FieldImage::black(0, 0)], new_picture: [false; 2] };
        self.next_frame_into(paused, &mut o);
        o
    }

    /// `next_frame` into `out` (its image buffers reused from frame to
    /// frame: no per-frame allocation of the two 720-px field images).
    pub fn next_frame_into(&mut self, paused: bool, out: &mut FramePics) {
        self.follow_framing();
        if self.cur.is_empty() && self.ram_pic.is_none() && self.video.is_some() {
            self.have_first = self.next_pic(0.0);
        }
        let f0 = self.field;
        self.field += 2;
        if paused {
            self.both_into(out);
            out.new_picture = [false, false];
            return;
        }
        match self.timing {
            Timing::Frame => {
                let n = self.next_pic(f0 as f64 / 2.0);
                self.both_into(out);
                out.new_picture = [n, false];
            }
            Timing::Field => {
                let n0 = self.next_pic(f0 as f64 / 2.0);
                self.one_into(0, out);
                let n1 = self.next_pic((f0 + 1) as f64 / 2.0);
                self.one_into(1, out);
                out.new_picture = [n0, n1];
            }
            Timing::Film => {
                if !self.s525 {
                    // 625-line: 25 fps film, 2:2 pulldown (one film frame per video frame)
                    let n = self.next_pic(f0 as f64 / 2.0);
                    self.both_into(out);
                    out.new_picture = [n, false];
                    return;
                }
                // 3:2 pulldown: film frame index for video field k = floor(2k/5)
                // (fields A A A B B C C C D D ...); fetch film frames as needed.
                let mut newp = [false; 2];
                for (i, k) in [f0, f0 + 1].into_iter().enumerate() {
                    let want = 2 * k / 5 + 1; // film frames needed so far
                    while self.pics < want {
                        // film time in frames of the 29.97 video clock (bars only)
                        let t = self.pics as f64 * (30.0 / 24.0);
                        if !self.next_pic(t) {
                            break;
                        }
                        self.pics += 1;
                        newp[i] = true;
                    }
                    if self.video.is_none() {
                        self.pics = self.pics.max(want);
                    }
                    self.one_into(i, out);
                }
                out.new_picture = newp;
            }
        }
    }
}

/// Seconds as m:ss (h:mm:ss past an hour).
pub fn fmt_eta(s: f64) -> String {
    let t = s.max(0.0).round() as u64;
    if t >= 3600 {
        format!("{}:{:02}:{:02}", t / 3600, t / 60 % 60, t % 60)
    } else {
        format!("{}:{:02}", t / 60, t % 60)
    }
}

#[cfg(test)]
mod bench {
    use super::*;
    /// Timing of the per-picture work of a RAM clip (dev: `--ignored`).
    #[test]
    #[ignore]
    fn bench_ram_picture() {
        let std = Standard::new(crate::standard::System::NtscM);
        let (sw, sh) = (1024, 576);
        let yuv: Vec<u8> = (0..sw * sh * 3 / 2).map(|i| (i * 7 % 251) as u8).collect();
        let mut fr = Framer::default();
        let p = framing_params();
        let mut out = FieldImage::black(0, 0);
        let r = crate::patch::Raster::new(&std);
        let mut planes: [Vec<f32>; 3] = Default::default();
        let t0 = std::time::Instant::now();
        for _ in 0..20 {
            fr.render_src(crate::framing::Src::Yuv420(&yuv), sw, sh, 16.0 / 9.0, &p, std.width, std.height, &mut out);
        }
        let t1 = std::time::Instant::now();
        let mut f2 = FieldImage::black(0, 0);
        for _ in 0..20 {
            f2.clone_from(&out);
        }
        let t2 = std::time::Instant::now();
        for _ in 0..20 {
            r.rasterize(true, [&out, &f2], &mut planes);
        }
        let t3 = std::time::Instant::now();
        let mut half = FieldImage::black(0, 0);
        for _ in 0..20 {
            fr.render_rows(crate::framing::Src::Yuv420(&yuv), sw, sh, 16.0 / 9.0, &p, std.width, std.height, &mut half, Some((true, 0)), None);
        }
        let t4 = std::time::Instant::now();
        let ms = |a: std::time::Instant, b: std::time::Instant| (b - a).as_secs_f64() * 1e3 / 20.0;
        eprintln!("render {:.2} ms, one field's rows {:.2} ms, clone {:.2} ms, rasterize {:.2} ms", ms(t0, t1), ms(t3, t4), ms(t1, t2), ms(t2, t3));
    }
}


#[cfg(test)]
mod seek_tests {
    use super::*;

    /// A seek in a file loaded into RAM keeps the clip (no new load).
    #[test]
    fn seek_keeps_the_clip_in_ram() {
        let f = std::path::Path::new("/tmp/pf/v1.mp4");
        if !f.exists() {
            eprintln!("no test video: skipped");
            return;
        }
        let std = Standard::new(crate::standard::System::NtscM);
        let mut fd = Feeder::new(&std);
        fd.open_at(&std, Some(f), Timing::Frame, true, 0.0, true);
        let c0 = fd.clip().expect("in RAM");
        let t = std::time::Instant::now();
        while !c0.video_done.load(std::sync::atomic::Ordering::Acquire) && t.elapsed().as_secs() < 60 {
            std::thread::sleep(std::time::Duration::from_millis(50));
        }
        let n = c0.loaded();
        // (only the feeder holds it now)
        let w = std::sync::Arc::downgrade(&c0);
        drop(c0);
        fd.open_at(&std, Some(f), Timing::Frame, true, 5.0, true);
        let c1 = fd.clip().expect("still in RAM");
        assert!(w.upgrade().is_some_and(|c0| std::sync::Arc::ptr_eq(&c0, &c1)), "the clip was loaded again");
        assert_eq!(c1.loaded(), n);
    }
}
