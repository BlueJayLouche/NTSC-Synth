//! # ntsc_crtx — CRTX: the CRT Simulator's tube as NTSC Synth's display
//!
//! (v0.8.104, DECISIONS 295.) The main TV's receiver (`ntsc_signal::decoder`,
//! `want_drive`) sends one [`DriveField`] per set field: the H drive of every
//! line, the V drive, the picture lines' cathode drive. Everything up to there
//! is NTSC Synth's (sync, oscillators, AFC, colour, contrast, beam limiter,
//! the video output stage); from the deflection output stages and the
//! cathodes on, the tube is the CRT Simulator's own code (`crt_core`,
//! `crt_gpu`, imported unmodified), as its INTEGRATION.md sets the boundary.
//!
//! ```text
//! receiver thread ──Packet──▶ DriveQueue ──▶ tube thread ("crtx")
//!   (back-pressure: the queue full = the            Crt::advance → CrtRenderer (own Vulkan
//!    simulation waits, as with the 2D display)       device, ray query) → readback (RGBA16F)
//!                                                         │ Frame
//! UI thread: settings / camera ──Settings──▶             ▼
//!            uploads the newest Frame into a wgpu texture, draws it tone mapped
//! ```
//!
//! The tube thread paces itself by the clock at the chosen frame rate. Each
//! frame it draws the stream interval real time × the speed slider says
//! (time-based, so the simulation keeps real time whatever the GPU's load),
//! taking drive packets from the queue as it needs them; the receiver blocks
//! while the queue is full. The power key, the warm-up, the degauss and the
//! scan collapse at switch-off are the CRT app's sequence, run here.

pub mod orbit;
pub mod present;
pub mod sound;
pub mod tubecam;
pub mod vcam;

pub use crt_core;
pub use crt_gpu;
pub use ntsc_signal::decoder::{DriveField, DriveLine};

use crt_core::mesh::Cabinet;
use crt_core::{BeamSample, Crt, FrameStats, LiveParams, Timing, TubeParams, H_LEAD};
use crt_gpu::{Camera, CrtRenderer, FrameTimings, Governor, GovernorReading, GovernorSettings, Gpu, RenderInput};
pub use crt_audio;
use std::collections::VecDeque;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Condvar, Mutex};
use std::time::{Duration, Instant};

/// The host's hiccup recorder, for the tube's frames (NTSC Synth registers
/// it), two rows a frame: 0 = [real time since the last frame µs, stream
/// drawn as real time µs, stream skipped (more than 2 fields owed) µs, frame
/// slots owed, drive queue depth + 256 × ran out of drive]; 1 = its cost
/// [`advance` µs, the last frame's GPU work µs, beam entries, time waiting
/// for the last frame's GPU work µs, the frame slots' real time µs];
/// (v0.8.123) 2 = the tube camera's frame [camera time scanned µs, fields
/// the beams finished, fields come back from the GPU, optics rays a cell,
/// its GPU time last frame µs]; 3 = the GPU governor, on a change and once a
/// second [GPU work per submission it asks for µs, 1 = another process shares
/// the GPU, mean time between submissions µs, GPU work a frame (mean ~1 s)
/// µs, the most in the last second µs].
pub static HICCUP: std::sync::OnceLock<fn(u32, [u64; 5])> = std::sync::OnceLock::new();

/// (v0.8.126) The host's count of lost and repeated pictures (NTSC Synth registers it), as
/// (lost, repeated) fields: lost, fields of drive the tube took from the queue and drew less than
/// half of before its cursor passed them — jumped over after a frame later than two fields (the
/// stream keeps real time: the rest is skipped), or the buffered ones given up when the drive
/// resumes after a gap (the fields the receiver dropped in between, before the tube took them,
/// it counts itself: the two never count the same field); repeated, frame time owed and not
/// drawn for want of drive (the simulation behind real time: the picture holds), in fields.
pub static LOST: std::sync::OnceLock<fn(u64, u64)> = std::sync::OnceLock::new();

/// The tube's frame clock: frame slots at `fps` on the wall clock from
/// `origin` (re-anchored when the rate changes; (v0.8.165) not when the speed does: the speed
/// only scales the drive a slot takes, and a slider gliding changes it every frame — each
/// change re-anchored the clock, and the frame after it waited a whole slot from wherever the
/// last one had ended: frames came late and drew one slot each, the picture stuttering while
/// the speed moved). Each frame
/// draws the slots that have passed since the last (normally one; more
/// after a slow frame — the stream keeps real time), at most `most` of them
/// (two fields' worth); the rest is skipped (the receiver has dropped that
/// drive). (v0.8.107: the most was a quarter second, 15 fields. A tube
/// slower than real time then drew more each frame, each frame slower than
/// the last, to 15 fields a frame at 4 frames a second, with the GPU and a
/// core taken the whole time; and 15 fields of a noisy picture are 2.5
/// million beam entries, of which the renderer takes 960 000: the newest
/// fields were not drawn.)
#[derive(Clone, Copy, Debug)]
pub(crate) struct FrameClock {
    origin: Instant,
    fps: f64,
    done: u64,
    most: u64,
}

impl FrameClock {
    pub(crate) fn new(now: Instant) -> Self {
        FrameClock { origin: now, fps: 0.0, done: 0, most: 1 }
    }

    /// `per_field` frames a field at `fps`; the most a frame draws is two
    /// fields.
    pub(crate) fn retune(&mut self, fps: f64, per_field: u32, now: Instant) {
        if fps != self.fps {
            *self = FrameClock { origin: now, fps, done: 0, most: 1 };
        }
        self.most = 2 * per_field.max(1) as u64;
    }

    /// When the next frame slot begins.
    pub(crate) fn next_at(&self) -> Instant {
        self.origin + Duration::from_secs_f64((self.done + 1) as f64 / self.fps.max(1.0))
    }

    /// The slots passed since the last step: (to draw, skipped).
    pub(crate) fn step(&mut self, now: Instant) -> (u64, u64) {
        let due = (now.saturating_duration_since(self.origin).as_secs_f64() * self.fps).floor() as u64;
        let owed = due.saturating_sub(self.done);
        self.done = due.max(self.done);
        if owed > self.most {
            (self.most, owed - self.most)
        } else {
            (owed, 0)
        }
    }
}

/// The fewest frames a second the tube draws (Auto). (v0.8.125, owner: "stop limiting the
/// framerate of CRTX below 60 fps": in PAL one frame a field was 50 a second.)
pub const AUTO_MIN_FPS: f64 = 59.94;

/// (v0.8.125) Tube frames per field: `per_field` (1–4) as set, or for 0 (Auto, the default) the
/// fewest whole frames a field that make `AUTO_MIN_FPS` or more a second — NTSC 1 (59.94), PAL 2
/// (100): whole frames a field still hold still against the scan (DECISIONS 297a).
pub fn frames_per_field(per_field: u32, field_rate: f64) -> u32 {
    if per_field == 0 {
        // (59.94 against NTSC's 59.94006: one)
        ((AUTO_MIN_FPS - 1e-3) / field_rate.max(1.0)).ceil().clamp(1.0, 4.0) as u32
    } else {
        per_field.clamp(1, 4)
    }
}

/// One field of drive for the tube, on a stream clock that only goes
/// forward (the receiver offsets a new decoder's times past the old one's).
pub struct Packet {
    pub timing: Timing,
    pub field: DriveField,
}

/// Drive fields between the receiver and the tube thread. The receiver
/// waits while it holds `capacity` fields (the tube draws them in real
/// time): the same back-pressure that paces the simulation for the 2D
/// display (`pipeline::DisplayQueue`, 8 fields: the same latency, so the
/// sound stays where it was against the picture).
pub struct DriveQueue {
    pub q: Mutex<VecDeque<Packet>>,
    pub cv: Condvar,
    pub capacity: usize,
    /// Fields more while the RTX sound delays the sound (the convolution
    /// block, the wave solver's bass wait): the picture waits as long.
    pub extra: std::sync::atomic::AtomicUsize,
}

impl DriveQueue {
    pub fn new(capacity: usize) -> Self {
        DriveQueue { q: Mutex::new(VecDeque::new()), cv: Condvar::new(), capacity, extra: Default::default() }
    }

    /// Fields the receiver may queue now.
    pub fn cap(&self) -> usize {
        self.capacity + self.extra.load(Ordering::Relaxed)
    }
}

/// The CRT app's power-on and power-off sequence state (`crt_app/src/app.rs`):
/// carried over when CRTX closes and opens again (the set cools while closed).
#[derive(Clone, Copy, Debug)]
pub struct PowerState {
    /// The cathodes' heat (0 cold, 1 working), the deflection / EHT (1
    /// running, 0 collapsed), the degauss PTC's heat, seconds on / off.
    pub warmth: f32,
    pub collapse: f32,
    pub ptc: f32,
    pub on_for: f32,
    pub off_for: f32,
}

impl Default for PowerState {
    /// A cold set, switched off.
    fn default() -> Self {
        PowerState { warmth: 0.0, collapse: 0.0, ptc: 0.0, on_for: 0.0, off_for: 1e3 }
    }
}

impl PowerState {
    /// After `secs` unplugged (CRTX closed): the cathodes and the PTC cool.
    pub fn cooled(mut self, secs: f32) -> Self {
        self.warmth *= (-secs / COOL_DOWN_S).exp();
        self.ptc *= (-secs / PTC_COOL_S).exp();
        self.collapse = 0.0;
        self.on_for = 0.0;
        self.off_for += secs;
        self
    }
}

/// Switching on: seconds from the relay to the degauss coil. The cathodes'
/// time constants heating and cooling, the degauss thermistor's cooling, how
/// fast the spot killer blanks the beam at switch-off (all seconds; the CRT
/// app's values, after Sony's KV-13FM12 service manual).
const DEGAUSS_AFTER: f32 = 1.0;
const HEAT_UP_S: f32 = 2.6;
const COOL_DOWN_S: f32 = 25.0;
const PTC_COOL_S: f32 = 90.0;
const SPOT_KILL_S: f32 = 0.012;
/// The sound unmutes this long after switching on (s); the most GPU time the
/// wave solver may take in a frame before it steps down (ms). The CRT app's.
const AUDIO_ON_AFTER: f32 = 2.5;
const WAVE_MOST_MS: f32 = 3.5;

/// What the UI sets (copied by the tube thread every frame).
#[derive(Clone)]
pub struct Settings {
    pub live: LiveParams,
    pub camera: Camera,
    /// The view's size in physical pixels, and the render size against it.
    pub size: (u32, u32),
    pub render_scale: f32,
    /// Tube frames per field of the TV's system (1–4): the tube draws at a
    /// whole multiple of the field rate (59.94 → 59.94 / 119.88 / …), every
    /// frame the same share of a field, so the frames hold still against
    /// the scan (v0.8.106: a free rate such as 60 beat with 59.94 into
    /// slow bands). 0 (the default, v0.8.125): Auto, `frames_per_field`.
    pub per_field: u32,
    /// NTSC Synth's speed slider: tube seconds per real second.
    pub speed: f64,
    /// The set's power switch, and a degauss press counter.
    pub power: bool,
    pub degauss: u32,
    pub governor: GovernorSettings,
    /// Construction: a change (with `rebuild` counted up) builds and
    /// calibrates the tube again.
    pub tube: TubeParams,
    pub cabinet: Cabinet,
    pub rebuild: u32,
    /// RTX sound: a test sound in place of the programme (None: the programme).
    pub test_sound: Option<crt_audio::test_sound::TestSound>,
    /// A window of its own to present to (Windows: the UI's child window
    /// over the video; HDR when the display offers it and `hdr`); None: the
    /// frames go back to the UI (readback).
    pub window: Option<present::Window>,
    pub hdr: bool,
    /// The virtual camera (v0.8.108): a second camera in the room whose
    /// pictures feed the patch's "CRTX camera" source.
    pub vcam: vcam::VCam,
    /// The tube camera's debug view (v0.8.109): its tube, rays and
    /// electrons drawn into the picture.
    pub tube_debug: tubecam::Debug,
}

impl Default for Settings {
    fn default() -> Self {
        Settings {
            // (the CRT app's own defaults, its RTX sound on: v0.8.105,
            // DECISIONS 296)
            live: LiveParams::default(),
            camera: orbit::Orbit::default().camera(),
            size: (640, 480),
            render_scale: 1.0,
            per_field: 0,
            speed: 1.0,
            power: true,
            degauss: 0,
            governor: GovernorSettings::default(),
            tube: TubeParams::default(),
            cabinet: Cabinet::default(),
            rebuild: 0,
            test_sound: None,
            window: None,
            hdr: true,
            vcam: vcam::VCam::default(),
            tube_debug: tubecam::Debug::default(),
        }
    }
}

#[derive(Clone, Debug, Default, PartialEq)]
pub enum Phase {
    #[default]
    Starting,
    Calibrating,
    Compiling,
    Running,
    Failed(String),
}

/// What the tube thread reports, for the UI.
#[derive(Clone, Default)]
pub struct Status {
    pub phase: Phase,
    pub device: String,
    pub stats: FrameStats,
    pub timings: FrameTimings,
    pub reading: Option<GovernorReading>,
    /// Real time per tube frame and per `advance` (ms, smoothed), the
    /// slowest recent frame (ms, fading).
    pub frame_ms: f32,
    pub advance_ms: f32,
    pub slowest_ms: f32,
    /// GPU time by pass (ms), the submissions (count, longest ms), VRAM.
    pub profile: Vec<(&'static str, f32)>,
    pub chunks: (usize, f32),
    pub vram: Option<u64>,
    pub phosphors: u32,
    pub shader_seconds: f32,
    pub still: bool,
    /// The tube as calibrated (its Q and grading) and the render size.
    pub tube: Option<TubeParams>,
    pub render: (u32, u32),
    /// Drive: fields waiting in the queue, times the tube ran out of drive
    /// (the simulation behind real time), stream jumps (drive dropped).
    pub queued: usize,
    pub starved: u64,
    pub jumps: u64,
    pub power: PowerState,
    /// Tube frames a second now (per field × the field rate).
    pub fps: f64,
    /// Stream drawn and skipped so far, and frame time owed but not drawn
    /// for want of drive, in seconds of real time; when this was written.
    /// (drawn + short keeps pace with the clock.)
    pub drawn_s: f64,
    pub short_s: f64,
    /// The virtual camera's pictures read back so far.
    pub vcam_shots: u64,
    pub at: Option<Instant>,
    pub sound: SoundStatus,
    /// Drawing to its own window: the output (SDR / scRGB / HDR10), frames
    /// presented, the window it presents to and the newest one it has seen
    /// (older windows can go), why it could not.
    pub output: Option<present::Output>,
    pub presented: u64,
    pub window_gen: u32,
    pub window_seen: u32,
    pub present_error: Option<String>,
}

/// The RTX sound as the tube thread last saw it.
#[derive(Clone, Default)]
pub struct SoundStatus {
    /// The room sound runs (its ears in the speakers' path), at this rate.
    pub running: bool,
    pub rate: f32,
    /// The speakers play (NTSC Synth's speaker output on, real time).
    pub playing: bool,
    pub heads: Vec<String>,
    /// What reaches the head (the debugging views), when asked for.
    pub view: Option<Arc<crt_audio::ir::SoundView>>,
    /// Sound rays a frame, paths in flight, reverberation at 1 kHz (s).
    pub rays: u64,
    pub in_flight: u32,
    pub decay: f32,
    /// Wave solver: GPU ms a frame, the sound's wait for the bass (ms),
    /// bass samples too late; the sound's whole delay (ms) and the picture's
    /// extra fields to match it; the ears' longest audio callback (µs).
    pub wave_ms: f32,
    pub wait_ms: u32,
    pub late: u64,
    pub delay_ms: f32,
    pub extra_fields: usize,
    pub callback_us: u32,
    /// The wave solver took too long: (count, grid to use, turn it off) —
    /// the UI applies it to its settings, as the CRT app changes its own —
    /// and the note to show.
    pub wave_change: (u32, usize, bool),
    pub note: Option<String>,
}

/// One drawn frame for the UI: RGBA16F texels (scRGB, linear Rec.709, 1.0 =
/// 80 cd/m²), rows unpadded.
pub struct Frame {
    pub w: u32,
    pub h: u32,
    pub texels: Vec<u16>,
    pub seq: u64,
}

pub struct Shared {
    pub drive: DriveQueue,
    pub settings: Mutex<Settings>,
    pub status: Mutex<Status>,
    /// The newest frame not yet taken by the UI; buffers the UI is done with.
    pub frame: Mutex<Option<Frame>>,
    pub spare: Mutex<Vec<Vec<u16>>>,
    /// The tube thread runs while this is set.
    pub running: AtomicBool,
    /// The tube takes drive (running, past its start-up): the receiver waits
    /// on a full queue only then, and drops the oldest field otherwise.
    pub consuming: AtomicBool,
    /// Frames published so far.
    pub seq: AtomicU64,
    /// The tube thread has ended (its device and swapchain are gone).
    pub finished: AtomicBool,
}

impl Shared {
    /// Take the newest frame (None: nothing new since the last take).
    pub fn take_frame(&self) -> Option<Frame> {
        self.frame.lock().unwrap().take()
    }

    /// Give a frame's buffer back for reuse.
    pub fn give_back(&self, f: Frame) {
        let mut s = self.spare.lock().unwrap();
        if s.len() < 3 {
            s.push(f.texels);
        }
    }
}

/// A running CRTX: the tube thread and what it shares.
pub struct Crtx {
    pub shared: Arc<Shared>,
    handle: Option<std::thread::JoinHandle<()>>,
}

/// A tube calibrated before (CRTX closed and opened again with the same
/// construction): kept so the factory setup (about a second) runs once.
static PARKED: Mutex<Option<(TubeParams, Cabinet, Crt)>> = Mutex::new(None);

impl Crtx {
    /// Start the tube thread. `power`: the set's state when it was last
    /// closed, already cooled for the time since.
    pub fn start(settings: Settings, power: PowerState) -> Crtx {
        let shared = Arc::new(Shared {
            drive: DriveQueue::new(8),
            settings: Mutex::new(settings),
            status: Mutex::new(Status { power, ..Default::default() }),
            frame: Mutex::new(None),
            spare: Mutex::new(Vec::new()),
            running: AtomicBool::new(true),
            consuming: AtomicBool::new(false),
            seq: AtomicU64::new(0),
            finished: AtomicBool::new(false),
        });
        let sh = shared.clone();
        // (normal priority within the process: the budget's "normal or lower";
        // never the receiver's or the UI's)
        let handle = crt_gpu::os::spawn("crtx tube", crt_gpu::os::Priority::Normal, move || tube_thread(sh, power));
        Crtx { shared, handle: Some(handle) }
    }

    /// Stop the tube thread; it lets the GPU finish and frees everything on
    /// its own (the caller does not wait). Its last power state stays in
    /// `status`.
    pub fn stop(&mut self) {
        self.shared.running.store(false, Ordering::Relaxed);
        self.shared.consuming.store(false, Ordering::Relaxed);
        self.shared.drive.cv.notify_all();
        self.handle.take();
    }

    /// Stop and wait at most `most` for the tube thread to end (at exit: it
    /// lets the GPU finish and frees its device; one busy compiling shaders
    /// is left to the process's end).
    pub fn stop_wait(&mut self, most: Duration) {
        self.shared.running.store(false, Ordering::Relaxed);
        self.shared.consuming.store(false, Ordering::Relaxed);
        self.shared.drive.cv.notify_all();
        let t = Instant::now();
        while self.handle.as_ref().is_some_and(|h| !h.is_finished()) && t.elapsed() < most {
            std::thread::sleep(Duration::from_millis(5));
        }
        if let Some(h) = self.handle.take().filter(|h| h.is_finished()) {
            let _ = h.join();
        }
    }

    /// Wait for the tube thread to end (tests).
    pub fn join(&mut self) {
        self.shared.running.store(false, Ordering::Relaxed);
        self.shared.drive.cv.notify_all();
        if let Some(h) = self.handle.take() {
            let _ = h.join();
        }
    }
}

impl Drop for Crtx {
    fn drop(&mut self) {
        self.stop();
    }
}

fn set_phase(sh: &Shared, p: Phase) {
    sh.status.lock().unwrap().phase = p;
}

/// Builds and calibrates a tube (the factory setup, about a second) on a
/// lowest-priority thread, or takes the one parked with this construction.
fn tube_for(tube: &TubeParams, cab: &Cabinet) -> Crt {
    if let Some((t, c, crt)) = PARKED.lock().unwrap().take() {
        if &t == tube && &c == cab {
            return crt;
        }
    }
    let t = tube.clone();
    crt_gpu::os::spawn("crtx calibration", crt_gpu::os::Priority::Lowest, move || Crt::new(t, Timing::LINES_525)).join().expect("calibration")
}

/// The seconds of light a frame gathers (`RenderInput::exposure_time`): the tube time it drew
/// (its light is then per second of it), slowed down × speed^−0.45 (the CRT app keeps the
/// picture viewable though little light arrives: at a steady frame rate (display · speed)^0.55
/// · display^0.45, as before). (v0.8.119: it was the display period whatever the frame drew —
/// a frame the drive left short held a fraction of a frame's light, one catching up two: the
/// screen flashed with every uneven frame, the virtual camera's picture too.)
fn exposure_time(dt: f32, _display: f32, speed: f32) -> f32 {
    (dt * speed.max(1e-7).powf(-crt_gpu::SLOW_EXPOSURE)).max(1e-6)
}

/// The drive stream as the tube reads it.
struct Stream {
    /// Drawn up to (stream samples; NaN: not started), and drive complete up
    /// to (NaN: none yet).
    cursor: f64,
    avail: f64,
    starved: u64,
    jumps: u64,
    /// (v0.8.126) The fields taken from the queue that the cursor has not passed yet:
    /// (start, end, stream drawn of it). One it passes less than half drawn is lost (`account`).
    fields: VecDeque<(f64, f64, f64)>,
    /// (v0.8.126) Frame time owed and not drawn for want of drive, in fields not yet counted as
    /// repeated; and the stream drawn since the stream started (the shortfall counts once it has
    /// run a second: the tube's start waits for the drive, as the 2D screen's prebuffer).
    held: f64,
    ran: f64,
}

impl Stream {
    fn new() -> Self {
        Stream { cursor: f64::NAN, avail: f64::NAN, starved: 0, jumps: 0, fields: VecDeque::new(), held: 0.0, ran: 0.0 }
    }

    /// Take packets until the drive covers `cursor + span` (or the queue is
    /// empty) and return the interval to draw.
    fn take(&mut self, sh: &Shared, crt: &mut Crt, span: f64, grid: f64) -> (f64, f64) {
        loop {
            let need = if self.cursor.is_nan() { true } else { self.avail.is_nan() || self.avail < self.cursor + span };
            if !need {
                break;
            }
            let p = {
                let mut q = sh.drive.q.lock().unwrap();
                let p = q.pop_front();
                if p.is_some() {
                    sh.drive.cv.notify_all();
                }
                p
            };
            let Some(p) = p else { break };
            if p.timing != crt.timing() {
                // (another system: the deflection set up again, the stream
                // starts afresh)
                crt.set_timing(p.timing);
                self.restart();
            }
            let f = &p.field;
            // (a start is put on the retrace: the frame grid then begins
            // where a field does)
            let start = f.vdrive;
            let field = p.timing.fs / p.timing.field_rate;
            if self.cursor.is_nan() || self.avail.is_nan() || start > self.avail + 2.0 * field {
                // first drive, or the receiver dropped fields while the tube
                // was held up (a stall): draw on from here
                if !self.cursor.is_nan() {
                    self.jumps += 1;
                }
                self.cursor = start;
            }
            self.fields.push_back((start, f.end, 0.0));
            for &t in &f.hdrive {
                crt.push_hdrive(t);
            }
            crt.push_vdrive(f.vdrive);
            for l in &f.lines {
                crt.push_line(l.t0, l.pitch, &l.rgb);
            }
            // (each H drive up to H_LEAD after the drawn interval must be in)
            self.avail = f.end - H_LEAD * p.timing.fs - 1.0;
        }
        if self.cursor.is_nan() {
            return (0.0, 0.0);
        }
        let mut to = (self.cursor + span).min(if self.avail.is_nan() { self.cursor } else { self.avail }).max(self.cursor);
        if to < self.cursor + span - 1.0 {
            self.starved += 1;
            // (out of drive: stopped on the frame grid, so the frames keep
            // their place against the fields)
            if grid > 0.0 {
                to = self.cursor + ((to - self.cursor) / grid).floor() * grid;
            }
        }
        let from = self.cursor;
        self.cursor = to;
        (from, to)
    }

    /// The stream starts afresh (another system, the tube rebuilt): nothing before counts.
    fn restart(&mut self) {
        self.cursor = f64::NAN;
        self.avail = f64::NAN;
        self.fields.clear();
        (self.held, self.ran) = (0.0, 0.0);
    }

    /// (v0.8.126) This frame drew `from`..`to` of the `owed` stream samples it was due, fields of
    /// `field` samples (`fs` a second): (lost, repeated) fields. A field the cursor has passed
    /// with less than half of it drawn is lost (a jump of n field lengths, wherever it falls
    /// against the fields, loses n); the samples owed and not drawn add up to repeated fields.
    fn account(&mut self, from: f64, to: f64, owed: f64, field: f64, fs: f64) -> (u64, u64) {
        if to > from {
            for f in self.fields.iter_mut() {
                f.2 += (f.1.min(to) - f.0.max(from)).max(0.0);
            }
            self.ran += to - from;
        }
        let mut lost = 0;
        while let Some(&(start, end, drawn)) = self.fields.front() {
            if end > to {
                break;
            }
            lost += u64::from(drawn < 0.5 * (end - start));
            self.fields.pop_front();
        }
        if self.ran >= fs {
            self.held += (owed - (to - from)).max(0.0) / field.max(1.0);
        }
        let repeated = self.held.floor();
        self.held -= repeated;
        (lost, repeated as u64)
    }

    /// A stall's skipped stream: the cursor jumps over it (the receiver
    /// dropped that drive).
    fn skip(&mut self, span: f64) {
        if self.cursor.is_finite() && span > 0.0 {
            self.cursor += span;
            self.jumps += 1;
        }
    }
}

/// GPU objects the host keeps beside the renderer.
struct Cmds {
    pool: ash::vk::CommandPool,
    cmd: ash::vk::CommandBuffer,
    spare: Vec<ash::vk::CommandBuffer>,
    fence: ash::vk::Fence,
}

impl Cmds {
    fn new(gpu: &Gpu) -> Cmds {
        use ash::vk;
        unsafe {
            let d = &gpu.device;
            let pool = d.create_command_pool(&vk::CommandPoolCreateInfo::default().queue_family_index(gpu.queue_family).flags(vk::CommandPoolCreateFlags::RESET_COMMAND_BUFFER), None).unwrap();
            let all = d.allocate_command_buffers(&vk::CommandBufferAllocateInfo::default().command_pool(pool).command_buffer_count(crt_gpu::SPLIT_MAX)).unwrap();
            let fence = d.create_fence(&vk::FenceCreateInfo::default().flags(vk::FenceCreateFlags::SIGNALED), None).unwrap();
            Cmds { pool, cmd: all[0], spare: all[1..].to_vec(), fence }
        }
    }

    fn destroy(&self, gpu: &Gpu) {
        unsafe {
            let d = &gpu.device;
            let _ = d.device_wait_idle();
            d.destroy_fence(self.fence, None);
            d.destroy_command_pool(self.pool, None);
        }
    }
}

/// The tube thread: start-up (Vulkan device, calibration, shaders), then one
/// tube frame per period until `running` drops.
fn tube_thread(sh: Arc<Shared>, power: PowerState) {
    // (with the extensions to present to a window: Windows)
    let (iexts, dexts) = present::extensions();
    let gpu = match Gpu::new(&iexts, &dexts) {
        Ok(g) => g,
        Err(e) => {
            set_phase(&sh, Phase::Failed(format!("No Vulkan device with ray query: {e}")));
            return;
        }
    };
    sh.status.lock().unwrap().device = gpu.device_name.clone();
    set_phase(&sh, Phase::Calibrating);
    let mut set = sh.settings.lock().unwrap().clone();
    let mut crt = tube_for(&set.tube, &set.cabinet);
    let mut built = (set.tube.clone(), set.cabinet, set.rebuild);
    sh.status.lock().unwrap().tube = Some(crt.tube.clone());
    if !sh.running.load(Ordering::Relaxed) {
        *PARKED.lock().unwrap() = Some((built.0, built.1, crt));
        return;
    }
    // (the first start after a shader change compiles for many seconds;
    // the driver's cache makes the next ones fast)
    set_phase(&sh, Phase::Compiling);
    let mut renderer = CrtRenderer::new(&gpu);
    let mut render = render_size(&set);
    renderer.resize(&gpu, render.0, render.1);
    renderer.set_tube(&gpu, &crt, &set.cabinet);
    let cmds = Cmds::new(&gpu);
    let mut gov = Governor::new(set.governor);
    // (v0.8.123) the governor's state last written to the hiccup log, and when
    let mut gov_seen: (f32, bool, Instant) = (f32::NAN, false, Instant::now());
    let mut st = Stream::new();
    let mut pw = power;
    let (mut degauss, mut degauss_amp, mut degauss_seen) = (0.0f32, 1.0f32, set.degauss);
    let mut samples: Vec<BeamSample> = Vec::new();
    // RTX sound: the room (made while it is on), what the ears were last
    // reset for, the wave solver's slow frames, its low signal
    let mut room: Option<sound::Room> = None;
    let mut sound_key: Option<(crt_audio::head::Head, f32, bool)> = None;
    let (mut wave_slow, mut wave_change, mut wave_note) = (0u32, (0u32, 0usize, false), None::<String>);
    let mut low: Vec<[f32; 2]> = Vec::new();
    // drawing to a window of its own: the presenter, the window last tried,
    // a new window size and since when, the last check of the formats
    let mut pres: Option<present::Presenter> = None;
    let mut tried: Option<u32> = None;
    let mut pres_size: Option<((u32, u32), Instant)> = None;
    let mut format_check = Instant::now();
    let mut presented = 0u64;
    let mut stats = FrameStats::default();
    let (mut frame_ms, mut advance_ms, mut slowest_ms) = (0.0f32, 0.0f32, 0.0f32);
    let mut cpu_mark = crt_gpu::os::thread_cpu();
    let mut last = Instant::now();
    let mut clock = FrameClock::new(Instant::now());
    let mut vfollow = vcam::Follow::default();
    // the tube camera (v0.8.109): made while the patch's source asks for a
    // tube and the virtual camera is on
    let mut tubecam: Option<tubecam::gpu::TubeCam> = None;
    // (v0.8.116) the picture in front of the lens (the patch's CRTX camera, its Video input), as
    // the tubes' lens image
    let mut plane_img: Option<tubecam::plane::PlaneImg> = None;
    // (since when the source has not asked: the camera is kept through a
    // lapse, made anew only after 5 s)
    let mut tube_idle: Option<Instant> = None;
    let (mut drawn_s, mut short_s) = (0.0f64, 0.0f64);
    // (a new view size is taken once it has held for this long: a window
    // being resized does not rebuild the targets on every step)
    let mut size_since: Option<((u32, u32), Instant)> = None;
    set_phase(&sh, Phase::Running);
    sh.consuming.store(true, Ordering::Relaxed);

    while sh.running.load(Ordering::Relaxed) {
        // pacing: k frames a field of the TV's system, on the wall clock,
        // asleep until the next frame slot
        let per_field = frames_per_field(set.per_field, crt.timing().field_rate);
        let fps = per_field as f64 * crt.timing().field_rate;
        clock.retune(fps, per_field, Instant::now());
        let now = Instant::now();
        let at = clock.next_at();
        if now < at {
            std::thread::sleep(at - now);
        }
        set = sh.settings.lock().unwrap().clone();

        // The frame's CPU part (the set's power, the sound room, the drive,
        // `advance`) runs while the GPU may still be drawing the last frame;
        // the GPU part waits for it below. (v0.8.107: before, the fence was
        // waited for first, and the CPU and the GPU took turns: a frame took
        // `advance` + the GPU work. A bright picture with noise on it costs
        // `advance` and the beam passes up to 3.5 × the entries — the gun
        // current's steps pass the run tolerance — and the sum went over the
        // frame slot.)
        // time: real time drives the tube (× the speed slider)
        let now = Instant::now();
        let wall = (now - last).as_secs_f64();
        last = now;
        let display = 1.0 / fps;
        frame_ms += (wall as f32 * 1000.0 - frame_ms) * 0.1;
        slowest_ms = (slowest_ms * 0.995).max(wall as f32 * 1000.0);
        let speed = set.speed.clamp(1e-7, 1.0);

        // the set's power, degauss (the CRT app's sequence)
        let mut live = set.live.clone();
        live.subpixel_layout = 0;
        let w = wall.min(0.25) as f32;
        if set.degauss != degauss_seen {
            degauss_seen = set.degauss;
            degauss = 1.0;
            degauss_amp = 1.0;
        }
        degauss = (degauss - w / 2.0).max(0.0);
        if set.power {
            pw.on_for += w;
            pw.off_for = 0.0;
            if pw.on_for - w < DEGAUSS_AFTER && pw.on_for >= DEGAUSS_AFTER {
                degauss = 1.0;
                degauss_amp = 1.0 - pw.ptc;
            }
            if pw.on_for >= DEGAUSS_AFTER {
                pw.ptc += (1.0 - pw.ptc) * (1.0 - (-w / 2.0).exp());
            }
            pw.collapse = (pw.collapse + w / 0.3).min(1.0);
            pw.warmth += (1.0 - pw.warmth) * (1.0 - (-w / HEAT_UP_S).exp());
            let c = pw.collapse;
            live.v_size *= c.max(0.002);
            live.h_size *= c.max(0.002);
            let emission = |lag: f32| {
                let k = ((pw.warmth - lag - 0.55) / (0.97 - 0.55)).clamp(0.0, 1.0);
                k * k * (3.0 - 2.0 * k)
            };
            // (the video stays blanked until the scan is up)
            let ready = ((pw.on_for - 0.3) / 0.15).clamp(0.0, 1.0);
            let e = [emission(0.02) * ready, emission(0.0) * ready, emission(-0.012) * ready];
            live.gun_gain = [live.gun_gain[0] * e[0], live.gun_gain[1] * e[1], live.gun_gain[2] * e[2]];
            live.peak_current *= ((e[0] + e[1] + e[2]) / 3.0).max(0.02);
        } else {
            pw.off_for += w;
            pw.on_for = 0.0;
            pw.ptc *= (-w / PTC_COOL_S).exp();
            pw.collapse = (pw.collapse - w / 0.09).max(0.0);
            pw.warmth *= (-w / COOL_DOWN_S).exp();
            let c = pw.collapse;
            live.v_size *= (c * 2.2).min(1.0).powi(3).max(0.002);
            live.h_size *= (c * 1.0).powi(2).max(0.002);
            let kill = (-pw.off_for / SPOT_KILL_S).exp();
            live.gun_gain = live.gun_gain.map(|g| g * kill);
        }
        live.degaussing = degauss > 0.0;
        if degauss > 0.0 {
            let (t, a) = (degauss, degauss_amp);
            let swing = (stats.samples as f32 + t * 3000.0).sin();
            live.earth_field[0] += 4.0e-4 * t * t * swing * a;
            live.earth_field[1] += 2.5e-4 * t * t * (swing * 1.7).cos() * a;
        }

        // RTX sound (the CRT app's frame, in its order): the room is made at
        // the output's rate while the sound is on; it plays what the speakers
        // play, muted while the set is off and until it has settled after
        // switching on
        if !live.sound_on {
            room = None;
        } else if room.as_ref().is_none_or(|r| r.stale()) {
            // (the old room goes first, then the new one installs its ears)
            drop(room.take());
            room = Some(sound::Room::start());
            sound_key = None;
        }
        live.sound_playing = room.is_some() && sound::SPEAKERS.load(Ordering::Relaxed);
        if let Some(r) = &room {
            let heard = set.power && pw.on_for >= AUDIO_ON_AFTER;
            r.set(true, live.sound_volume * if heard { 1.0 } else { 0.0 });
            r.set_test(set.test_sound);
            // (the picture waits as long as the sound: the convolution block,
            // the bass's wait)
            let wave = live.sound_playing && live.sound_wave;
            let field_ms = 1000.0 / crt.timing().field_rate as f32;
            let extra = if live.sound_playing { (r.delay_ms(wave) / field_ms).round() as usize } else { 0 };
            sh.drive.extra.store(extra, Ordering::Relaxed);
        } else {
            sh.drive.extra.store(0, Ordering::Relaxed);
        }

        // the drive: the frame slots passed × a slot's share of a field (×
        // the speed) — real time; more than 2 fields owed: the rest is jumped
        // (v0.8.106: before, each frame drew its measured time but at most
        // 0.1 s, and frames slower than that lost the rest: the tube took
        // the drive slower than real time and the sound drained)
        let t0 = Instant::now();
        let fs = crt.timing().fs;
        let (owed, skipped) = clock.step(Instant::now());
        let slot = fs / fps * speed;
        st.skip(skipped as f64 * slot);
        let starved_before = st.starved;
        let (from, to) = st.take(&sh, &mut crt, owed as f64 * slot, slot);
        // (v0.8.126) fields jumped over undrawn: lost; frame time without drive: repeated
        let (lost, repeated) = st.account(from, to, owed as f64 * slot, fs / crt.timing().field_rate, fs);
        if lost + repeated > 0 {
            if let Some(h) = LOST.get() {
                h(lost, repeated);
            }
        }
        drawn_s += ((to - from) / fs + skipped as f64 / fps * speed) / speed;
        short_s += (owed as f64 * slot - (to - from)).max(0.0) / fs / speed;
        stats = crt.advance(from, to, &live, &mut samples);
        let t_adv = t0.elapsed().as_secs_f64();
        advance_ms += (t_adv as f32 * 1000.0 - advance_ms) * 0.1;
        if let Some(h) = HICCUP.get() {
            let us = |s: f64| (s.max(0.0) * 1e6) as u64;
            let depth = sh.drive.q.lock().unwrap().len() as u64;
            h(0, [us(wall), us((to - from) / fs / speed), us(skipped as f64 / fps), owed, depth.min(255) + 256 * (st.starved > starved_before) as u64]);
        }

        // the last frame's GPU work (its readback with it): polled, asleep
        let fence_from = Instant::now();
        unsafe {
            while !gpu.device.get_fence_status(cmds.fence).unwrap_or(true) {
                std::thread::sleep(Duration::from_micros(250));
            }
        }
        let fence_wait = fence_from.elapsed().as_secs_f64();
        publish(&sh, &gpu, &mut renderer);
        let mut cam_back = 0u64;
        if let Some(tc) = tubecam.as_mut() {
            let mut feed = tubecam::FIELDS.lock().unwrap();
            for f in tc.take(&gpu) {
                feed.put(f);
                cam_back += 1;
            }
        }

        // construction changed: build and calibrate again (the drive waits)
        if set.rebuild != built.2 && (set.tube != built.0 || set.cabinet != built.1) {
            // (a press of "Apply and rebuild" with the construction changed)
            set_phase(&sh, Phase::Calibrating);
            sh.consuming.store(false, Ordering::Relaxed);
            let timing = crt.timing();
            crt = tube_for(&set.tube, &set.cabinet);
            crt.set_timing(timing);
            // (this frame's beam entries are the old tube's)
            samples.clear();
            // (the tube built anew: its picture starts again — not a loss)
            st.restart();
            renderer.set_tube(&gpu, &crt, &set.cabinet);
            sh.status.lock().unwrap().tube = Some(crt.tube.clone());
            set_phase(&sh, Phase::Running);
            sh.consuming.store(true, Ordering::Relaxed);
        }
        built = (set.tube.clone(), set.cabinet, set.rebuild);
        // a window of its own: a new one (or none) → the swapchain moves
        if set.window.map(|w| w.gen) != pres.as_ref().map(|p| p.window.gen) && set.window.map(|w| w.gen) != tried {
            if let Some(p) = pres.take() {
                p.destroy(&gpu);
            }
            tried = set.window.map(|w| w.gen);
            let mut s = sh.status.lock().unwrap();
            s.present_error = None;
            if let Some(w) = set.window {
                match present::Presenter::new(&gpu, w, set.hdr, renderer.output_view(), renderer.screen_cover().view) {
                    Ok(p) => pres = Some(p),
                    Err(e) => s.present_error = Some(e),
                }
                s.window_seen = w.gen;
            }
            s.output = pres.as_ref().map(|p| p.output);
            s.window_gen = pres.as_ref().map_or(0, |p| p.window.gen);
        }
        // its swapchain follows the window's size (once it has held 150 ms),
        // the display's formats (HDR switched on or off, checked twice a
        // second) and the HDR switch
        if let Some(p) = pres.as_mut() {
            let size = p.window_size(&gpu);
            let resized = size.is_some_and(|s| (s.0, s.1) != (p.extent.width, p.extent.height));
            if resized {
                match pres_size {
                    Some((s, t)) if Some(s) == size && t.elapsed() >= Duration::from_millis(150) => p.stale = true,
                    Some((s, _)) if Some(s) == size => {}
                    _ => pres_size = size.map(|s| (s, Instant::now())),
                }
            }
            if format_check.elapsed() >= Duration::from_millis(500) {
                format_check = Instant::now();
                p.stale |= p.format_changed(&gpu, set.hdr);
            }
            if p.stale && size.is_some() {
                pres_size = None;
                if let Err(e) = p.make_swapchain_hdr(&gpu, set.hdr) {
                    sh.status.lock().unwrap().present_error = Some(e);
                }
                sh.status.lock().unwrap().output = Some(p.output);
            }
        }
        // the virtual camera: its picture (made or dropped between frames,
        // after the tube is set: its descriptor set copies the view's), and
        // where it stands this frame
        let want2 = set.vcam.on.then_some(set.vcam.size);
        if renderer.second_size() != want2 {
            renderer.set_second_view(&gpu, want2);
            if want2.is_none() {
                vcam::FEED.lock().unwrap().clear();
            }
        }
        // (its pose glides after the sliders: `vcam::Follow`)
        let cam2 = vfollow.step(&set.vcam, wall.min(0.25) as f32);
        renderer.set_second_camera(set.vcam.on.then(|| cam2.camera()));
        // the tube camera: the tube the source asks for, set up on a thread
        // of its own (seconds), then its buffers (the GPU waits once)
        // (a picture in front of the lens needs no room drawn: the tubes film it alone)
        let plane = vcam::plane_now();
        let tube_req = tubecam::request().filter(|_| (set.vcam.on && renderer.second_size().is_some()) || plane.is_some());
        let tube_prep = tube_req.as_ref().and_then(|r| tubecam::prep::get(tubecam::prep::Key::new(r.kind, r.size, r.focus)));
        match (&tube_req, &tube_prep) {
            (Some(r), Some(p)) => {
                tube_idle = None;
                let tc = tubecam.get_or_insert_with(|| tubecam::gpu::TubeCam::new(&gpu));
                if tc.needs(p, r) {
                    tc.prepare(&gpu, p, r);
                    tubecam::FIELDS.lock().unwrap().clear();
                }
                renderer.set_rays_taken(r.ray_share.clamp(0.0, 0.5));
            }
            _ => {
                // (a lapse — the source a moment late, a tube being set up —
                // keeps the camera and its target; gone for 5 s, it goes)
                let since = *tube_idle.get_or_insert_with(Instant::now);
                if since.elapsed().as_secs_f64() > 5.0 {
                    if let Some(tc) = tubecam.take() {
                        tc.destroy(&gpu);
                        tubecam::FIELDS.lock().unwrap().clear();
                    }
                }
                renderer.set_rays_taken(0.0);
            }
        }
        {
            let mut ts = tubecam::STATUS.lock().unwrap();
            ts.running = tube_prep.is_some() && tubecam.is_some();
            ts.f_number = tube_req.as_ref().map_or(0.0, |r| r.f_number);
            ts.note = match (&tube_req, &tube_prep) {
                (None, _) if tubecam::request().is_some() => "The virtual camera is off: the tubes see nothing".into(),
                (None, _) => String::new(),
                (Some(_), None) => match tubecam::prep::making() {
                    Some((_, secs)) => format!("Setting the tube up (tracing its electrons): {secs:.0} s"),
                    None => "Setting the tube up".into(),
                },
                (Some(_), Some(_)) => String::new(),
            };
            if let (Some(p), Some(tc)) = (&tube_prep, &tubecam) {
                ts.tube = p.spec.name.to_string();
                ts.focus_gauss = p.setup.focus_gauss;
                ts.spot_um = p.setup.spot_rms / std::f64::consts::SQRT_2 * 1e6;
                ts.crossover_um = p.setup.crossover_sigma * 1e6;
                ts.setup_s = p.seconds;
                ts.elements = tc.grid;
                ts.rays = tc.sums.iter().map(|g| g[3] as u64).sum();
                ts.rays_per_cell = tc.rays_per_cell;
                for k in 0..3 {
                    ts.absorbed[k] = [tc.sums[k][0], tc.sums[k][1]];
                }
                ts.fields = tc.fields;
                ts.gpu_ms = tc.gpu_ms;
            }
        }
        // the render size: the window's (its own, or the view's) at the scale
        let want = match pres.as_ref() {
            Some(p) => scaled((p.extent.width, p.extent.height), set.render_scale),
            None => render_size(&set),
        };
        if want != render {
            match size_since {
                Some((s, t)) if (s == want && t.elapsed() >= Duration::from_millis(150)) || pres.is_some() => {
                    renderer.resize(&gpu, want.0, want.1);
                    render = want;
                    size_since = None;
                    if let Some(p) = &pres {
                        p.bind_scene(&gpu, renderer.output_view(), renderer.screen_cover().view);
                    }
                }
                Some((s, _)) if s == want => {}
                _ => size_since = Some((want, Instant::now())),
            }
        }

        // GPU: last frame's timings, the governor's cut, this frame
        let timings = renderer.read_timings(&gpu);
        renderer.set_front_clear(&gpu, live.front_frosted);
        gov.settings = set.governor;
        let gpu_work: f32 = renderer.chunk_times().iter().sum::<f32>() + renderer.async_ms();
        if let Some(h) = HICCUP.get() {
            let us = |s: f64| (s.max(0.0) * 1e6) as u64;
            h(1, [us(t_adv), us(gpu_work as f64 / 1e3), samples.len() as u64, us(fence_wait), us(owed as f64 / fps)]);
        }
        let gaps = renderer.frame_profile().iter().filter(|p| p.0 == crt_gpu::GAP_LABEL).map(|p| p.1).sum();
        let cpu = crt_gpu::os::thread_cpu();
        let busy = match (cpu, cpu_mark) {
            (Some(a), Some(b)) if wall > 0.0 => (a.saturating_sub(b).as_secs_f64() / wall) as f32,
            _ => 0.0,
        };
        cpu_mark = cpu;
        // (v0.8.125) the frame's whole GPU work — the tube camera's too — and whether it came
        // late (a frame slot passed without a frame): the governor's cut never costs the frame
        // its slot (DECISIONS 339)
        let cam_ms: f32 = tubecam.as_ref().filter(|_| tube_prep.is_some()).map_or(0.0, |tc| tc.gpu_ms.iter().sum());
        let cut_ms: f32 = renderer.chunk_times().iter().sum();
        gov.frame((1000.0 / fps) as f32, gpu_work + cam_ms, cut_ms, owed > 1 || skipped > 0);
        gov.update(wall as f32, gpu_work, advance_ms, busy, gaps, renderer.chunk_times().len() as u32);
        renderer.set_split_ms(gov.split_ms());
        // (v0.8.123) the governor into the hiccup log: on a change of its split or of its view
        // of another process on the GPU, and once a second
        if let Some(h) = HICCUP.get() {
            let rd = gov.reading();
            if rd.split_ms != gov_seen.0 || rd.sharing != gov_seen.1 || gov_seen.2.elapsed() >= Duration::from_secs(1) {
                gov_seen = (rd.split_ms, rd.sharing, Instant::now());
                let us = |ms: f32| (ms.max(0.0) as f64 * 1e3) as u64;
                h(3, [us(rd.split_ms), rd.sharing as u64, us(rd.gap_ms), us(rd.gpu_ms), us(rd.gpu_max_ms)]);
            }
            // (v0.8.125) the frame's GPU work by part: the tube camera's optics, target and reads,
            // the frame's whole, and the governor holding the coarsest cut after a late frame
            let us = |ms: f32| (ms.max(0.0) as f64 * 1e3) as u64;
            let cam = tubecam.as_ref().filter(|_| tube_prep.is_some()).map_or([0.0; 3], |tc| tc.gpu_ms);
            h(4, [us(cam[0]), us(cam[1]), us(cam[2]), us(gpu_work + cam_ms), rd.late_hold as u64 + 2 * per_field as u64]);
        }
        let input = RenderInput {
            samples: &samples,
            stats,
            live: &live,
            camera: set.camera,
            dt: ((to - from) / fs) as f32,
            // (slow motion: the CRT app keeps the picture viewable though
            // little light arrives)
            exposure_time: exposure_time(((to - from) / fs) as f32, display as f32, speed as f32),
            // (the frame slots' own time: steady, as the CRT app snaps it)
            wall_dt: (owed.max(1) as f64 / fps).min(display * 1.25) as f32,
            // (v0.8.165) the slow-motion look by the speed slider itself, at once
            speed: speed as f32,
            timing: crt.timing(),
        };
        if let Some(r) = &room {
            // (these stop the frame for a moment, once: the head's filters,
            // the cabinet's pattern)
            renderer.sound_load_head(&gpu, r.heads(), live.sound_head_set, r.rate());
            if live.sound_cabinet_pattern {
                renderer.sound_load_cabinet(&gpu);
            }
            let wave = live.sound_playing && live.sound_wave;
            r.bass_run(wave, &live);
            if wave {
                let step = r.bass_step(live.sound_wave_grid);
                // (a long way over what a frame needs: a slow frame catches up)
                low.clear();
                r.bass_take(&mut low, 512);
                renderer.wave_feed(&low, live.sound_wave_grid, step);
                if live.sound_wave_head {
                    renderer.wave_load_ears(r.heads(), live.sound_head_set, r.rate());
                }
                // too slow for this GPU: a coarser grid, then the rays alone
                let ms = renderer.profile().iter().find(|p| p.0 == "wave solver").map_or(0.0, |p| p.1);
                wave_slow = if ms > WAVE_MOST_MS { wave_slow + 1 } else { 0 };
                if wave_slow >= 120 {
                    wave_slow = 0;
                    if live.sound_wave_grid + 1 < crt_audio::bass::GRIDS.len() {
                        wave_change = (wave_change.0 + 1, live.sound_wave_grid + 1, false);
                        wave_note = Some(format!("Took {ms:.1} ms a frame, so the grid was made coarser"));
                    } else {
                        wave_change = (wave_change.0 + 1, live.sound_wave_grid, true);
                        wave_note = Some(format!("Took {ms:.1} ms a frame on the coarsest grid, so it was turned off"));
                    }
                }
            }
        }
        // the frame: to its own window (presented, no readback), or back to
        // the UI (readback)
        let last = record(&gpu, &cmds, &mut renderer, &crt, &input);
        // (the virtual camera's picture back to the CPU, with the frame)
        renderer.record_second_readback(&gpu, last);
        // the tube camera's frame: the virtual camera's picture through the
        // tubes, the beams reading the targets on the stream's clock; its
        // debug view into the picture (before it is presented or read back)
        // (v0.8.116: the lens image is the picture in front of the lens when there is one, its
        //  light one field's: no fields to divide by)
        let lens_in = match plane.as_ref() {
            Some(p) => {
                let pi = match plane_img.take() {
                    Some(pi) if pi.size == (p.w, p.h) => pi,
                    other => {
                        if let Some(o) = other {
                            o.destroy(&gpu);
                        }
                        tubecam::plane::PlaneImg::new(&gpu, p.w, p.h)
                    }
                };
                let v = (pi.view, pi.size);
                plane_img = Some(pi);
                Some((v.0, v.1, 1.0f32))
            }
            None => {
                if let Some(pi) = plane_img.take() {
                    pi.destroy(&gpu);
                }
                renderer.second_output().filter(|_| renderer.second_drawn()).map(|(_, view, size)| (view, size, renderer.second_light_fields()))
            }
        };
        if let (Some(tc), Some(r), Some((lens, lens_size, lens_fields))) = (tubecam.as_mut(), tube_req.as_ref(), lens_in) {
            if tc.prepared().is_some() {
                if let (Some(pi), Some(p)) = (plane_img.as_mut(), plane.as_ref()) {
                    pi.upload(&gpu, last, p, set.live.exposure);
                }
                // (written every frame: after the fence wait above nothing in flight uses the set;
                // DECISIONS 328)
                tc.bind_images(&gpu, lens, lens_size, renderer.output_view());
                let fr = tubecam::gpu::FrameIn {
                    req: r,
                    slice: (from / fs, to / fs),
                    fps,
                    ray_capacity: timings.ray_capacity,
                    render_ms: renderer.frame_profile().iter().filter(|p| p.0 != crt_gpu::GAP_LABEL).map(|p| p.1).sum(),
                    late: wall > 1.3 / fps,
                    lens_fields,
                    vcam: cam2.camera(),
                    view: set.camera,
                    out_size: renderer.output_size(),
                    debug: set.tube_debug,
                };
                tc.record(&gpu, last, &fr);
                if let Some(h) = HICCUP.get() {
                    let us = |s: f64| (s.max(0.0) * 1e6) as u64;
                    h(2, [us(tc.scanned.0), tc.scanned.1 as u64, cam_back, tc.rays_per_cell as u64, us((tc.gpu_ms[0] + tc.gpu_ms[1]) as f64 / 1e3)]);
                }
            }
        }
        let index = pres.as_mut().and_then(|p| p.acquire());
        match (pres.as_mut(), index) {
            (Some(p), Some(i)) => {
                p.record(&gpu, last, i, renderer.output_image());
                unsafe { gpu.device.end_command_buffer(last).unwrap() };
                p.submit_present(&gpu, last, i, cmds.fence);
                presented += 1;
            }
            (Some(_), None) => submit(&gpu, &cmds, last),
            (None, _) => {
                renderer.record_readback(&gpu, last);
                submit(&gpu, &cmds, last);
            }
        }
        if let Some(r) = room.as_mut() {
            r.bass_give(renderer.wave_take());
            if live.sound_playing {
                let head = renderer.sound_listener(&live, &set.camera);
                // moved a long way: the room's tail starts afresh (a turn of
                // the head is not a move: the records are in the room's frame)
                if sound_key.is_none_or(|(h, soft, walls)| {
                    let d: f32 = (0..3).map(|k| (h.centre[k] - head.centre[k]).powi(2)).sum();
                    d > 0.25 || soft != live.sound_softness || walls != live.room_walls
                }) {
                    sound_key = Some((head, live.sound_softness, live.room_walls));
                    r.moved();
                }
                if let Some(speakers) = renderer.speakers() {
                    let reading = renderer.take_sound();
                    let listening = crt_audio::ir::Listening {
                        head,
                        set: live.sound_head_set,
                        order: live.sound_order,
                        exact: live.sound_exact,
                        traced: live.sound_traced,
                        sparse: live.sound_sparse,
                        gpu: live.sound_gpu_rest,
                        offset: renderer.sound_offset(),
                        spread: live.sound_tail_spread,
                        blend: live.sound_blend_head,
                        near: live.sound_near_head,
                    };
                    r.want_view(live.show_arrivals || live.show_sound_graphs);
                    let early = renderer.take_early();
                    r.update(listening, speakers, &renderer.sound_open(), early, reading);
                    if live.show_arrivals {
                        if let Some(view) = r.view() {
                            renderer.set_sound_spikes(&view.spikes);
                        }
                    }
                }
            }
        }

        {
            let mut s = sh.status.lock().unwrap();
            s.stats = stats;
            s.timings = timings;
            s.reading = Some(gov.reading());
            (s.frame_ms, s.advance_ms, s.slowest_ms) = (frame_ms, advance_ms, slowest_ms);
            s.profile = renderer.profile().to_vec();
            let ch = renderer.chunk_times();
            s.chunks = (ch.len(), ch.iter().copied().fold(0.0, f32::max));
            s.vram = gpu.vram_used();
            s.phosphors = renderer.phosphor_count();
            s.shader_seconds = renderer.shader_seconds;
            s.still = renderer.still_reuse;
            s.render = render;
            s.queued = sh.drive.q.lock().unwrap().len();
            (s.starved, s.jumps) = (st.starved, st.jumps);
            s.power = pw;
            s.presented = presented;
            s.fps = fps;
            s.drawn_s = drawn_s;
            s.short_s = short_s;
            s.vcam_shots = vcam::FEED.lock().unwrap().seq;
            s.at = Some(Instant::now());
            s.sound = match &room {
                None => SoundStatus::default(),
                Some(r) => SoundStatus {
                    running: true,
                    rate: r.rate(),
                    playing: live.sound_playing,
                    heads: if s.sound.heads.is_empty() { r.head_names() } else { std::mem::take(&mut s.sound.heads) },
                    view: (live.show_sound_graphs || live.show_arrivals).then(|| r.view()).flatten(),
                    rays: timings.sound_rays,
                    in_flight: renderer.sound_in_flight(),
                    decay: r.decay(),
                    wave_ms: renderer.profile().iter().find(|p| p.0 == "wave solver").map_or(0.0, |p| p.1),
                    wait_ms: r.bass_wait(),
                    late: r.bass_late(),
                    delay_ms: r.delay_ms(live.sound_playing && live.sound_wave),
                    extra_fields: sh.drive.extra.load(Ordering::Relaxed),
                    callback_us: r.callback_most(),
                    wave_change,
                    note: wave_note.clone(),
                },
            };
        }
    }

    sh.consuming.store(false, Ordering::Relaxed);
    vcam::FEED.lock().unwrap().clear();
    if let Some(tc) = tubecam.take() {
        tc.destroy(&gpu);
    }
    if let Some(pi) = plane_img.take() {
        pi.destroy(&gpu);
    }
    tubecam::FIELDS.lock().unwrap().clear();
    *tubecam::STATUS.lock().unwrap() = tubecam::Status::default();
    // (the speakers play the programme straight again)
    drop(room);
    sh.drive.extra.store(0, Ordering::Relaxed);
    if let Some(p) = pres.take() {
        p.destroy(&gpu);
    }
    cmds.destroy(&gpu);
    renderer.destroy(&gpu);
    sh.status.lock().unwrap().power = pw;
    // (the calibrated tube is kept for the next opening)
    *PARKED.lock().unwrap() = Some((built.0, built.1, crt));
    drop(gpu);
    sh.finished.store(true, Ordering::Relaxed);
}

/// The render size: the view's size at the render scale.
fn render_size(s: &Settings) -> (u32, u32) {
    scaled(s.size, s.render_scale)
}

fn scaled(size: (u32, u32), scale: f32) -> (u32, u32) {
    let k = scale.clamp(0.25, 1.0);
    (((size.0 as f32 * k) as u32).max(16), ((size.1 as f32 * k) as u32).max(16))
}

/// Hand the newest finished readback to the UI, and the virtual camera's to
/// the patch (never waits).
fn publish(sh: &Shared, gpu: &Gpu, renderer: &mut CrtRenderer) {
    while renderer.take_second_readback(gpu, |tex, w, h| vcam::FEED.lock().unwrap().put(tex, w, h)) {}
    loop {
        let mut out: Option<Frame> = None;
        let got = renderer.take_readback(gpu, |tex, w, h| {
            let mut v = sh.spare.lock().unwrap().pop().unwrap_or_default();
            v.clear();
            v.extend_from_slice(tex);
            let seq = sh.seq.fetch_add(1, Ordering::Relaxed) + 1;
            out = Some(Frame { w, h, texels: v, seq });
        });
        if !got {
            break;
        }
        if let Some(f) = out {
            // (a frame the UI did not take: its buffer goes back)
            if let Some(old) = sh.frame.lock().unwrap().replace(f) {
                sh.give_back(old);
            }
        }
    }
}

/// Record the frame in pieces of about the governor's cut each, submitted as
/// they are recorded (another program's GPU work and presents run between
/// them); returns the last command buffer, still open (the readback or the
/// present pass go in it).
fn record(gpu: &Gpu, c: &Cmds, renderer: &mut CrtRenderer, crt: &Crt, input: &RenderInput) -> ash::vk::CommandBuffer {
    use ash::vk;
    let d = &gpu.device;
    unsafe {
        d.reset_fences(&[c.fence]).unwrap();
        d.reset_command_buffer(c.cmd, vk::CommandBufferResetFlags::empty()).unwrap();
        d.begin_command_buffer(c.cmd, &vk::CommandBufferBeginInfo::default().flags(vk::CommandBufferUsageFlags::ONE_TIME_SUBMIT)).unwrap();
        let mut used = 0usize;
        let mut split = |cb: vk::CommandBuffer| {
            d.end_command_buffer(cb).unwrap();
            let cbs = [cb];
            d.queue_submit(gpu.queue, &[vk::SubmitInfo::default().command_buffers(&cbs)], vk::Fence::null()).unwrap();
            let next = c.spare[used.min(c.spare.len() - 1)];
            used += 1;
            d.reset_command_buffer(next, vk::CommandBufferResetFlags::empty()).unwrap();
            d.begin_command_buffer(next, &vk::CommandBufferBeginInfo::default().flags(vk::CommandBufferUsageFlags::ONE_TIME_SUBMIT)).unwrap();
            next
        };
        renderer.record_frame(gpu, c.cmd, crt, input, None, Some(&mut split), None)
    }
}

/// End and submit the frame's last command buffer, the fence on it.
fn submit(gpu: &Gpu, c: &Cmds, last: ash::vk::CommandBuffer) {
    unsafe {
        gpu.device.end_command_buffer(last).unwrap();
        let cbs = [last];
        gpu.device.queue_submit(gpu.queue, &[ash::vk::SubmitInfo::default().command_buffers(&cbs)], c.fence).unwrap();
    }
}

#[cfg(test)]
mod tests;
