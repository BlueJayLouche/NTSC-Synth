//! Owns every GPU resource of the tube and records the frame.

use crate::vk::{Buf, Gpu};
use std::cell::{Cell, RefCell};
use ash::vk;
use bytemuck::{bytes_of, cast_slice, Pod, Zeroable};
use crt_core::cabinet;
use crt_core::params::RoomLight;
use crt_core::stage::{self, Stage, GRID, GROUP_NODES, LIP_NEAR, LIP_NODES, SCREEN_NODES};
use crt_core::electron::YOKE_STEPS;
use crt_core::mesh::{self, Cabinet, Mesh};
use crt_core::spectrum;
use crt_core::{BeamSample, Crt, FrameStats, Lattice, LiveParams, MaskKind, Timing};
use glam::{Mat3, Mat4, Vec3};

const HEAT_CELLS: u64 = 48 * 36;
/// Must match `MAP_CELLS` in common.glsl.
const MAP_CELLS: u64 = 240 * 180;
/// Cells of the emission map.
/// Summed-area table of the 96 by 72 emission map.
const HAL_CELLS: u64 = 80 * 60;
/// Smaller copies of the screen light, for halation.
const LOW_CELLS: u64 = 60 * 45 + 30 * 22;
/// Share of this GPU's rays everything together may reach while the sun or lamp is on.
const LIGHT_TOTAL_SHARE: f64 = 0.5;
/// The light bake after a tube is built: nearly all of the GPU, for about this many
/// seconds of its measured rays, with a hard stop. Each pass adds samples to the same
/// average, so stopping early only leaves it less refined.
const BAKE_SHARE: f64 = 0.85;
const BAKE_SECONDS: f64 = 7.0;
const BAKE_LIMIT: f64 = 8.0;
/// Fewest and most passes over the plane, the set and the panel's lip.
const PLANE_PASSES: (u32, u32) = (16, 256);
const VERTEX_PASSES: (u32, u32) = (32, 256);
const LIP_PASSES: (u32, u32) = (64, 512);
/// Passes for the sun or lamp's sky light, bounce and reflections.
const PLANE_LIGHT_PASSES: u32 = 128;
const VERTEX_LIGHT_PASSES: u32 = 128;
/// Frames a held camera keeps refining shadows before their rays stop.
const SHADOW_FRAMES: u32 = 48;
/// Cells on the grid that records where scattered electrons land. Matches common.glsl.
const SCATTER_CELLS: u32 = 1728;
/// Cells where those electrons land, and the finer copy the phosphors read. Match common.glsl.
const HAZE_CELLS: u32 = 432;
/// GPU time for sound: a fifth of a 60 Hz frame. While it plays, the rest of the ray budget
/// gives up the same fifth.
const SOUND_MS: f32 = 3.3;
const SOUND_SHARE: f64 = 0.2;
/// Most sound paths in flight for each speaker, or twice this from the head.
const SOUND_PATHS: u32 = 400_000;
/// Exact mirror reflections, both speakers: six once, thirty twice and 150 three times, for each.
/// Places for mirror images of the two speakers: -3 to 3 rooms across, -11 to 11 rooms up.
/// Matches sound.comp, and holds every image that can arrive in the first 80 ms.
const SOUND_IMAGES: u32 = 2 * 7 * 7 * 23;
/// Fixed scatter points of the two speakers, after the mirror images. Matches sound.comp.
const SOUND_POINTS: u32 = 2 * 480;
/// Arrivals of the fixed scatter paths: 512 paths of six bounces to each of two speakers.
const SOUND_FIXED: u32 = 2 * 512 * 6;
const SOUND_FIXED_PATHS: u32 = 512;
/// Arrivals from the rays' cells: 128 directions by 30 steps for two speakers.
const SOUND_CELLS: u32 = 2 * 128 * 30;
/// Arrivals from the set's twelve edges, for two speakers.
const SOUND_EDGES: u32 = 24;
/// Arrivals from the shell: eight points by four times for two speakers.
const SOUND_LEAKS: u32 = 2 * 8 * 4;
/// All the arrivals that go through the head's filter on the GPU.
const SOUND_SLOTS: u32 = SOUND_IMAGES + SOUND_POINTS + SOUND_FIXED + SOUND_CELLS + SOUND_EDGES + SOUND_LEAKS;
/// The arrivals the debugging views read back.
const SOUND_LISTED: u32 = SOUND_IMAGES + SOUND_POINTS + SOUND_FIXED;
/// The fine grid of the cabinet's pattern, and its cell in metres. Match cabinet.comp.
const CAB_SIZE: [u32; 3] = [140, 120, 140];
const CAB_CELL: f32 = 0.025;
/// Length of each of the four early responses, and its fixed point scale. Match arrive.comp.
const EARLY_LEN: usize = 8192;
const EARLY_SCALE: f32 = 67108864.0;
/// Fewest frames in each new set of early responses, and how often a new set comes.
const EARLY_FRAMES: u32 = 3;
const EARLY_SECONDS: f32 = 0.05;
/// How often the rays' records are read.
const SOUND_SECONDS: f32 = 0.1;
/// Single mirror paths kept per reading, and the buffer that holds them with its count.
const SOUND_ECHOES: usize = 32768;
const SOUND_ECHO_BYTES: u64 = 16 + SOUND_ECHOES as u64 * 48;
/// Most steps of the wave solver in one frame.
const WAVE_STEPS: u32 = 1024;
/// Cells of its finest grid.
const WAVE_CELLS: u64 = 97 * 27 * 97;
/// One spike for each direction of each speaker in the arrival view.
const SOUND_SPIKES: u32 = (crt_audio::DIRECTIONS * crt_audio::SPEAKERS) as u32;
/// Frames gathered into one reading of the echogram.
const SOUND_WINDOW: u32 = 6;
const SOUND_IR_WORDS: u32 = crt_audio::FIELD_WORDS as u32;
/// Radius in metres of the sphere that catches mirror paths at the head.
const SOUND_LISTEN_RADIUS: f32 = 0.35;
const HAZE_FINE_CELLS: u32 = 72 * 54;
/// Passes over those cells to measure the scatter, and rays a cell needs in one pass.
const SCATTER_PASSES: u32 = 16;
const SCATTER_RAYS_PER_CELL: f64 = 8000.0;
/// Share of light one wall of the case scatters at full frost, straight through.
const CASE_HAZE: f32 = 0.25;
/// Levels of the pyramid behind frosted plastic. Matches common.glsl.
const FROST_LEVELS: usize = 8;
/// Timer slots for the step by step profile, after the seven the panel always shows.
const PROF_FIRST: u32 = 7;
const PROF_MAX: u32 = 128;
/// Most GPU work in one command buffer, by last frame's timings, when the frame is split, unless
/// `set_split_ms` asks for less.
pub const SPLIT_MS: f32 = 1.5;
/// Most command buffers a split frame uses; the caller keeps this many.
pub const SPLIT_MAX: u32 = 64;
/// Timestamps for the work on the second queue, after the main frame's.
const ASYNC_Q: u32 = 8;
/// Profile label for the time between two command buffers of a split frame.
pub const GAP_LABEL: &str = "between submissions";
/// Passes the sound section usually runs, for spreading its cost.
const SOUND_PASSES: f32 = 9.0;
/// Haze strength for "Calibrated black level": a 4×4 checkerboard then reads about 135:1,
/// the figure measured on one real tube. Applied to the haze alone; no source splits the
/// real figure between electrons and glass, so this is a fit, not a derived value.
const HAZE_CALIBRATED: f32 = 1.9;
/// Points on the grid that holds how much of a magnet gets through. Matches common.glsl.
const MAGNET_CELLS: u32 = 27648;
/// Patches of the mask that can hold a magnet's field. Matches common.glsl.
const KEPT_CELLS: u32 = 6912;
/// Frames the flights to each slot keep running after the field last changed.
const TURN_FRAMES: u32 = 45;
/// From this many pixels a triad, the lit shape inside each phosphor cell is tracked.
const SHAPE_FROM_TRIAD_PX: f32 = 6.0;
/// Still shading kept: once the camera, the settings and the light have held this many frames
/// (about a second, enough for the room's edge smoothing to settle on the new look), each frame
/// shades a quarter of the room's pixels afresh and keeps the rest (`camera.comp`, `skip_room`).
const STILL_REUSE_FROM: u32 = 64;
/// Spot size follows zoom (`LiveParams::spot_follows_zoom`): the slider's spot at triads of this
/// many pixels or fewer, ...
const SPOT_WIDE_TRIAD_PX: f32 = 4.0;
/// ... the narrow spot at this many or more, ...
const SPOT_NARROW_TRIAD_PX: f32 = 16.0;
/// ... which is the slider's spot times this (0.42 mm becomes 0.10 mm).
const SPOT_NARROW_SHARE: f32 = 0.10 / 0.42;
/// Lowest exposure of a close-up, and the average brightness its metering aims for.
const MACRO_GAIN_MIN: f32 = 0.25;
const MACRO_AIM: f32 = 1.0;
/// Glow just outside the picture at full strength, as a share of the picture beside it.
const SCREEN_EDGE_GLOW: f32 = 0.02;
/// Rounds of the sun's or lamp's bounce between the plane and the set, and the passes
/// each round after the first adds. Later bounces are faint and need few samples.
const LIGHT_ROUNDS: u32 = 3;
const LIGHT_ROUND_PASSES: u32 = 24;
/// GPU time a frame may reach, in ms, before work that can wait is held back, and below
/// which it may grow again. Ray counts alone cannot promise this, because different
/// rays cost very different amounts.
const GPU_HOLD_MS: f32 = 13.0;
const GPU_GROW_MS: f32 = 11.0;
const SCREEN_OWN_PASSES: u32 = 64;
/// Four plaster walls. Half width past the camera's furthest orbit, 4 m.
const ROOM_HALF: f32 = 4.8;
const ROOM_HEIGHT: f32 = 2.7;
const WALL_CELLS: u32 = 13440;
const WALL_SCREEN_PASSES: u32 = 12;
const WALL_LIGHT_PASSES: u32 = 32;
/// Passes of what the lip sees, and the directions each lip point records.
const LIP_VIEW_PASSES: u32 = 16;
const LIP_VIEW: u64 = 64;
/// Frames the eye persistence can hold.
const EYE_FRAMES_MAX: u64 = 8;
/// Levels of the glare pyramid.
const GLARE_LEVELS: usize = 7;
/// Room for the samples of the longest frame the app allows, 1/15 s.
const MAX_SAMPLES: u64 = 960_000;

macro_rules! spv {
    ($n:literal) => {
        include_bytes!(concat!("../shaders/spv/", $n, ".spv"))
    };
}

/// Viewing camera, in tube coordinates: metres, screen centre at the origin, +z towards the viewer.
#[derive(Clone, Copy, Debug)]
pub struct Camera {
    pub pos: Vec3,
    pub target: Vec3,
    pub fov_y_deg: f32,
    /// Turn about the line of sight, degrees, clockwise as seen from behind the camera (the
    /// picture turns the other way). 0: level. (NTSC Synth: added for its virtual camera's
    /// twist; DECISIONS 299.)
    pub roll_deg: f32,
}

impl Default for Camera {
    fn default() -> Self {
        Self { pos: Vec3::new(0.0, 0.0, 1.15), target: Vec3::ZERO, fov_y_deg: 30.0, roll_deg: 0.0 }
    }
}

impl Camera {
    /// Forward, right and up, unit vectors: level (right horizontal) at no roll, then turned
    /// about forward by the roll.
    pub fn basis(&self) -> (Vec3, Vec3, Vec3) {
        let fwd = (self.target - self.pos).normalize();
        let right = fwd.cross(Vec3::Y).normalize();
        let up = right.cross(fwd);
        if self.roll_deg == 0.0 {
            return (fwd, right, up);
        }
        let (s, c) = self.roll_deg.to_radians().sin_cos();
        (fwd, right * c - up * s, up * c + right * s)
    }

    /// What a still camera is recognised by: position, aim, field of view, roll.
    fn key(&self) -> CamKey {
        (self.pos.to_array(), self.target.to_array(), [self.fov_y_deg, self.roll_deg])
    }
}

/// `Camera::key`.
type CamKey = ([f32; 3], [f32; 3], [f32; 2]);

/// Everything that changes per frame.
pub struct RenderInput<'a> {
    pub samples: &'a [BeamSample],
    pub stats: FrameStats,
    pub live: &'a LiveParams,
    pub camera: Camera,
    /// Tube seconds covered by this frame.
    pub dt: f32,
    /// Seconds of light gathered into this frame. Equal to `dt` at normal speed.
    pub exposure_time: f32,
    /// Real seconds since the last frame, for the viewer's eye persistence.
    pub wall_dt: f32,
    /// (v0.8.165) The host's speed: tube seconds per real second (1 = real time). The
    /// slow-motion look follows it (`slow_look`). (v0.8.119–164 it followed the drawn time
    /// against the real time over the last third of a second, which lagged a slow-down: the eye
    /// still held full speed's light, already divided by the slow exposure, and the screen
    /// flashed white.)
    pub speed: f32,
    /// The TV's system: its stream clock (what `BeamSample::run` counts) and nominal rates.
    pub timing: Timing,
}

/// One image an upscaler reads or writes. Its layout is always GENERAL.
#[derive(Debug, Clone, Copy)]
pub struct UpscaleImage {
    pub image: vk::Image,
    pub view: vk::ImageView,
    pub memory: vk::DeviceMemory,
    pub format: vk::Format,
    pub size: (u32, u32),
    pub usage: vk::ImageUsageFlags,
}

/// The camera of this frame and the last, for an upscaler. View space has x right, y up and z
/// forward; focal lengths are in render pixels.
#[derive(Debug, Clone, Copy, Default)]
pub struct UpscaleCamera {
    pub pos: [f32; 3],
    pub right: [f32; 3],
    pub up: [f32; 3],
    pub fwd: [f32; 3],
    pub prev_pos: [f32; 3],
    pub prev_right: [f32; 3],
    pub prev_up: [f32; 3],
    pub prev_fwd: [f32; 3],
    pub focal: f32,
    pub prev_focal: f32,
    /// Where the room pass sampled in its pixel this frame, in render pixels (x right, y down).
    pub sample_offset: [f32; 2],
    /// Depth is `near` over the distance along the view direction (reversed, no far plane).
    pub near: f32,
    /// This frame has nothing to do with the last (first frame, new size, a cut).
    pub reset: bool,
}

/// What the room pass made this frame, and where the upscaled room goes.
pub struct UpscaleFrame<'a> {
    /// The room's light, linear, before exposure: everything but the screen's own light and
    /// the screen's light falling on the room, which the picture pass adds at full size.
    pub color: &'a UpscaleImage,
    pub depth: &'a UpscaleImage,
    /// Render pixels from where each pixel's surface is now to where it was last frame.
    pub motion: &'a UpscaleImage,
    pub output: &'a UpscaleImage,
    pub camera: UpscaleCamera,
}

/// An upscaler for the room, such as DLSS. The CRT's screen is never upscaled: the picture pass
/// draws it at full size over the upscaled room.
pub trait RoomUpscaler {
    /// Records the upscale of `frame.color` into `frame.output`. False when it could not, and
    /// the room is then shaded at full size this frame.
    fn upscale(&mut self, cmd: vk::CommandBuffer, frame: &UpscaleFrame) -> bool;
}

/// The distance depth 1 stands for in the room pass's depth. Matches `UPSCALE_NEAR` in common.glsl.
pub const UPSCALE_NEAR: f32 = 0.001;

/// One reading of the sound echogram, for `crt_audio`.
pub struct SoundReading {
    pub field: Vec<u32>,
    /// Mirror paths that arrived early, one by one, for `IrBuilder::add`.
    pub echoes: Vec<crt_audio::ir::Arrival>,
    pub frames: u32,
    /// What the debugging views show. Empty unless a view wants them.
    pub arrivals: Vec<crt_audio::ir::Arrival>,
}

/// The listener's head for these settings.
pub fn sound_head(live: &LiveParams, camera: &Camera) -> crt_audio::head::Head {
    use crt_audio::head::Head;
    if live.sound_follow_camera {
        let f = (camera.target - camera.pos).normalize();
        let yaw = (-f.x).atan2(-f.z).to_degrees();
        Head::new(camera.pos.into(), yaw, f.y.asin().to_degrees(), live.sound_head_width)
    } else {
        Head::new(live.sound_head, live.sound_yaw, live.sound_pitch, live.sound_head_width)
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct FrameTimings {
    pub beam_ms: f32,
    pub resolve_ms: f32,
    pub emit_ms: f32,
    /// Screen light maps and halation.
    pub maps_ms: f32,
    /// Light on the plane and the set, with the shadow rays.
    pub stage_ms: f32,
    /// How far the light bake has got, up to 1.
    pub bake: f32,
    pub camera_ms: f32,
    /// Rays cast in the last frame.
    pub rays: u64,
    /// Of those, rays for the sun or lamp.
    pub light_rays: u64,
    /// Rays by job: camera extras, unused, landing, phosphor to film, sun or lamp, screen light, electrons.
    pub ray_split: [u32; 7],
    /// Rays a second this GPU managed on this scene when measured.
    pub ray_capacity: f64,
    /// Sound rays this frame, and sound paths in flight.
    pub sound_rays: u64,
    pub sound_paths: u64,
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct Globals {
    cam_pos: [f32; 4],
    cam_right: [f32; 4],
    cam_up: [f32; 4],
    cam_fwd: [f32; 4],
    surf: [f32; 4],
    glass: [f32; 4],
    mask: [f32; 4],
    mask2: [f32; 4],
    yoke: [f32; 4],
    yoke2: [f32; 4],
    gunx: [f32; 4],
    aim: [f32; 4],
    spot: [f32; 4],
    focus: [f32; 4],
    motion: [f32; 4],
    frame: [f32; 4],
    decay_r: [f32; 4],
    decay_g: [f32; 4],
    decay_b: [f32; 4],
    phos: [f32; 4],
    lm: [f32; 4],
    earth: [f32; 4],
    room: [f32; 4],
    bezel: [f32; 4],
    conv: [f32; 4],
    qgrade: [f32; 4],
    misc: [f32; 4],
    maps: [f32; 4],
    cab0: [f32; 4],
    cab1: [f32; 4],
    cab2: [f32; 4],
    cab3: [f32; 4],
    cab4: [f32; 4],
    feat0: [f32; 4],
    feat2: [f32; 4],
    feat3: [f32; 4],
    yoke3: [f32; 4],
    yoke4: [f32; 4],
    wind: [[f32; 4]; 48],
    shape_box: [f32; 4],
    mag0: [f32; 4],
    mag1: [f32; 4],
    pass5: [f32; 4],
    pass6: [f32; 4],
    pass7: [f32; 4],
    pass8: [f32; 4],
    pass9: [f32; 4],
    room2: [f32; 4],
    feat1: [f32; 4],
    stage: [f32; 4],
    albedo: [f32; 4],
    pass0: [f32; 4],
    pass1: [f32; 4],
    pass2: [f32; 4],
    pass3: [f32; 4],
    pass4: [f32; 4],
    light: [f32; 4],
    lamp_pos: [f32; 4],
    lamp_axis: [f32; 4],
    sun: [f32; 4],
    sun_col: [f32; 4],
    sky: [f32; 4],
    box_min: [f32; 4],
    box_max: [f32; 4],
    spec_floor: [[f32; 4]; 3],
    spec_wall: [[f32; 4]; 3],
    own_floor: [f32; 4],
    own_wall: [f32; 4],
    case_col: [f32; 4],
    case2: [f32; 4],
    frost_off: [[u32; 4]; 2],
    frost_slot: [u32; 4],
    prev_pos: [f32; 4],
    prev_right: [f32; 4],
    prev_up: [f32; 4],
    prev_fwd: [f32; 4],
    screen_edge: [f32; 4],
    sound: [[f32; 4]; 10],
    sound_clock: [u32; 4],
    wave: [[f32; 4]; 12],
    sound_leak: [[f32; 4]; 2],
    matte: [f32; 4],
    reuse: [f32; 4],
    wake_min: [[f32; 4]; 4],
    wake_max: [[f32; 4]; 4],
    upscale: [[f32; 4]; 5],
    button: [f32; 4],
    to_srgb: [[f32; 4]; 4],
    /// (v0.8.119) The eye window's weight of each frame in the ring, newest first (`eye_weights`).
    eye_w: [[f32; 4]; 2],
}

/// (v0.8.165) The exponent of the slow-motion exposure: slowed down to `speed`, a frame's light is
/// per second of `dt · speed^−SLOW_EXPOSURE` (`RenderInput::exposure_time`, the host's: the CRT
/// app's (display · speed)^0.55 · display^0.45), so the picture keeps `speed^SLOW_EXPOSURE` of
/// its light — viewable though little light arrives.
pub const SLOW_EXPOSURE: f32 = 0.45;

/// (v0.8.165) The slow-motion look at `speed` (tube seconds per real second, the host's setting):
/// the full-speed share of the eye (`held`: 1 at real time, 0 from 0.85 down, smooth between; 1
/// without eye persistence), the eye's time constant in tube seconds (half its `eye_fields` of
/// real time, at least 1 µs) and the brightness the light it holds shows at: `speed^SLOW_EXPOSURE`,
/// as a frame's own light — the two agree at every speed and frame rate, so slowing down neither
/// brightens nor dims the picture as the eye takes over —, times the eye's time constant over
/// its unclamped one below the 1 µs floor (from about 1/16000 down, NTSC: it holds that much
/// longer and its light showed that much brighter before; kept).
pub(crate) fn slow_look(speed: f32, eye_fields: f32, field_rate: f32) -> (f32, f32, f32) {
    let s = speed.clamp(1e-7, 1.0);
    let held = if eye_fields < 0.02 {
        1.0
    } else {
        let k = ((s - 0.85) / 0.15).clamp(0.0, 1.0);
        k * k * (3.0 - 2.0 * k)
    };
    let te = 0.5 * eye_fields / field_rate * s;
    let eye_tau = te.max(1e-6);
    (held, eye_tau, s.powf(SLOW_EXPOSURE) * if te > 0.0 { eye_tau / te } else { 1.0 })
}

/// (v0.8.119) The eye window's weights over the frames in the ring (newest first, from `slot`):
/// each frame by the tube time it drew within the window's `span` seconds (the oldest by its
/// part), summing to 1 — light per second of the window, however uneven the frames. Slowed down
/// (`held` 0) only the newest. Returns the weights and how many frames they reach.
fn eye_weights(dt: &[f32; EYE_FRAMES_MAX as usize], slot: usize, span: f32, held: f32) -> ([[f32; 4]; 2], u32) {
    let n_max = EYE_FRAMES_MAX as usize;
    let mut w = [0.0f32; 8];
    let mut acc = 0.0f32;
    let mut n = 0usize;
    while n < n_max && acc < span {
        let d = dt[(slot + n_max - n) % n_max];
        let take = d.min(span - acc).max(0.0);
        w[n] = take;
        acc += take;
        n += 1;
    }
    if acc > 0.0 {
        w.iter_mut().for_each(|v| *v /= acc);
    } else {
        // (nothing drawn in the window: the newest frame alone)
        w = [0.0; 8];
        w[0] = 1.0;
    }
    // slowed down: the newest frame (the light held in the eye decays instead, resolve.comp)
    let h = held.clamp(0.0, 1.0);
    w.iter_mut().for_each(|v| *v *= h);
    w[0] += 1.0 - h;
    let count = (w.iter().rposition(|&v| v > 0.0).unwrap_or(0) + 1) as u32;
    ([[w[0], w[1], w[2], w[3]], [w[4], w[5], w[6], w[7]]], count)
}

#[cfg(test)]
mod eye_tests {
    use super::*;

    /// (v0.8.119) The eye window by tube time: even frames as before (equal weights, the oldest
    /// by its part); a frame the drive left short counts for its time, one catching up for its
    /// two; nothing drawn: the newest; slowed down: the newest.
    #[test]
    fn eye_weights_follow_the_drawn_time() {
        let f = 1.0 / 59.94f32;
        let mut dt = [f; 8];
        let (w, n) = eye_weights(&dt, 3, 2.0 * f, 1.0);
        let flat: Vec<f32> = w.iter().flatten().copied().collect();
        assert!(n == 2 && (flat[0] - 0.5).abs() < 1e-6 && (flat[1] - 0.5).abs() < 1e-6, "{flat:?}");
        // 144 Hz: 2.4 frames' window as `misc.z` was (1, 1, 0.4) / 2.4
        let g = 1.0 / 144.0f32;
        let (w, n) = eye_weights(&[g; 8], 0, 2.4 * g, 1.0);
        let flat: Vec<f32> = w.iter().flatten().copied().collect();
        assert!(n == 3 && (flat[2] - 0.4 / 2.4).abs() < 1e-5 && (flat[0] - 1.0 / 2.4).abs() < 1e-5, "{flat:?}");
        // a short frame (a quarter field) after even ones: by the time each drew
        dt[3] = 0.25 * f;
        let (w, _) = eye_weights(&dt, 3, 2.0 * f, 1.0);
        let flat: Vec<f32> = w.iter().flatten().copied().collect();
        assert!((flat[0] - 0.125).abs() < 1e-5 && (flat[1] - 0.5).abs() < 1e-5 && (flat[2] - 0.375).abs() < 1e-5, "{flat:?}");
        // one that drew two fields fills the window alone
        dt[3] = 2.0 * f;
        let (w, n) = eye_weights(&dt, 3, 2.0 * f, 1.0);
        assert!(n == 1 && (w[0][0] - 1.0).abs() < 1e-6);
        // nothing drawn anywhere: the newest frame; slowed down: the newest
        let (w, n) = eye_weights(&[0.0; 8], 5, 2.0 * f, 1.0);
        assert!(n == 1 && w[0][0] == 1.0);
        let (w, n) = eye_weights(&[f; 8], 5, 2.0 * f, 0.0);
        assert!(n == 1 && w[0][0] == 1.0 && w.iter().flatten().sum::<f32>() == 1.0);
    }

    /// (v0.8.119) The screen's light through uneven frames, by resolve.comp's arithmetic (a CPU
    /// mirror: llvmpipe leaves the screen dark): dots lit once a field (P22 red: 0.9 / 4 ms, 97 %
    /// fast), frames of one field, then a quarter (the drive short), 1.75 (catching up), halves,
    /// a double. Each frame's light is what it emitted ÷ its exposure; the eye sums the window.
    /// Before (exposure = the display period, the plain sum of eye_fields' worth of frames):
    /// the catching-up frames flash (≥ +40 %). Now (exposure = the drawn time, `eye_weights`):
    /// within 3 % of a steady frame.
    #[test]
    fn uneven_frames_do_not_flash() {
        let field = 1.0 / 59.94f64;
        let (t1, t2, w1) = (0.9e-3f64, 4.0e-3f64, 0.97f64);
        let n_dots = 600;
        let shares = [1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 0.25, 1.75, 1.0, 1.0, 0.5, 0.5, 1.0, 1.0, 2.0, 1.0, 1.0, 1.0];
        let run = |new: bool| -> Vec<f64> {
            let (mut s1, mut s2) = (vec![0.0f64; n_dots], vec![0.0f64; n_dots]);
            let mut ring = [0.0f64; 8];
            let mut dts = [0.0f32; 8];
            let mut t = 0.0f64;
            let mut seen = Vec::new();
            for (k, &sh) in shares.iter().enumerate() {
                let dt = sh * field;
                let (x1, x2) = ((-dt / t1).exp(), (-dt / t2).exp());
                let mut sum_e = 0.0;
                for j in 0..n_dots {
                    // excitations (energy 1) landing in [t, t + dt): the dot's time in each field
                    // (as beam.comp: what it emits before the frame ends, the rest stored)
                    let phase = j as f64 / n_dots as f64;
                    let (mut d1, mut d2, mut dep) = (0.0, 0.0, 0.0);
                    let mut f0 = (t / field - phase).ceil();
                    while (f0 + phase) * field < t + dt {
                        let age = t + dt - (f0 + phase) * field;
                        let (a1, a2) = ((-age / t1).exp(), (-age / t2).exp());
                        dep += w1 * (1.0 - a1) + (1.0 - w1) * (1.0 - a2);
                        d1 += w1 * a1;
                        d2 += (1.0 - w1) * a2;
                        f0 += 1.0;
                    }
                    let e = dep + s1[j] * (1.0 - x1) + s2[j] * (1.0 - x2);
                    s1[j] = s1[j] * x1 + d1;
                    s2[j] = s2[j] * x2 + d2;
                    sum_e += e;
                }
                t += dt;
                let slot = k % 8;
                let wall = if sh > 1.5 { 1.25 * field } else { field };
                let exposure = if new { dt } else { field };
                ring[slot] = sum_e / n_dots as f64 / exposure;
                dts[slot] = dt as f32;
                let level = if new {
                    let (w, n) = eye_weights(&dts, slot, (2.0 * field) as f32, 1.0);
                    (0..n as usize).map(|m| w[m / 4][m % 4] as f64 * ring[(slot + 8 - m) % 8]).sum::<f64>()
                } else {
                    let z = (2.0 * field / wall).clamp(1.0, 8.0);
                    let count = z.ceil() as usize;
                    (0..count).map(|m| if m + 1 == count { z - (count - 1) as f64 } else { 1.0 } * ring[(slot + 8 - m) % 8]).sum::<f64>() / z
                };
                seen.push(level);
            }
            seen
        };
        let (old, new) = (run(false), run(true));
        let dev = |v: &[f64]| v[8..].iter().map(|x| (x / v[7] - 1.0).abs()).fold(0.0, f64::max);
        eprintln!("worst off a steady frame: before {:.1} %, now {:.2} %", 100.0 * dev(&old), 100.0 * dev(&new));
        assert!(dev(&old) > 0.4, "the old arithmetic should flash: {old:?}");
        assert!(dev(&new) < 0.03, "uneven frames: {:.3} off a steady frame's level: {new:?}", dev(&new));
    }

    /// resolve.comp's `eyeShare`.
    fn eye_share(te: f64, tau: f64) -> f64 {
        let mut d = te - tau;
        if d.abs() < 0.02 * tau {
            d = if d < 0.0 { -0.02 * tau } else { 0.02 * tau };
        }
        te / d
    }

    /// (v0.8.165) The screen's light through a change of speed, by beam.comp's and resolve.comp's
    /// arithmetic (a CPU mirror, as `uneven_frames_do_not_flash`): dots lit once a field of tube
    /// time (P22 red), the eye's share of each landing and of the stored light, the host's
    /// exposure (`ntsc_crtx::exposure_time`). Speeds: a sudden slow-down to 1/10, 1/100 and
    /// 1/1000, the same glided as the speed slider glides (a critically damped spring of 70 ms
    /// on its logarithm), back up to real time, and slowing down past 0.85 in PAL (two frames a
    /// field). Before (the slowing measured over a third of a second, the eye kept as energy,
    /// its light ÷ the exposure): the screen flashes — up to 45 times its light — when the speed
    /// drops, and PAL jumps when the eye takes over. Now (`slow_look` by the speed, the eye kept
    /// as a rate): every 10-frame average stays within 5 % under the brighter of the levels before
    /// and after.
    #[test]
    fn slowing_down_does_not_flash() {
        let (t1, t2, w1) = (0.9e-3f64, 4.0e-3f64, 0.97f64);
        let n_dots = 3000;
        // the speed in frame k of `n`, frames at `fps` a second
        let run = |field_rate: f64, fps: f64, speeds: &dyn Fn(usize) -> f64, n: usize, new: bool| -> Vec<f64> {
            let field = 1.0 / field_rate;
            let display = 1.0 / fps;
            let (mut s1, mut s2, mut s3) = (vec![0.0f64; n_dots], vec![0.0f64; n_dots], vec![0.0f64; n_dots]);
            let (mut ts_dt, mut ts_wall) = (0.0f64, 0.0f64);
            let mut t = 0.0f64;
            let mut seen = Vec::with_capacity(n);
            for k in 0..n {
                let speed = speeds(k);
                let dt = display * speed;
                let exposure = (dt * speed.max(1e-7).powf(-SLOW_EXPOSURE as f64)).max(1e-6);
                let (held, te, gain) = if new {
                    let (h, te, g) = slow_look(speed as f32, 2.0, field_rate as f32);
                    (h as f64, te as f64, g as f64)
                } else {
                    // (v0.8.119–164: the drawn time against the real time, smoothed)
                    let w_new = 1.0 - (-display / 0.33f64).exp();
                    if ts_wall <= 0.0 {
                        (ts_dt, ts_wall) = (dt, display);
                    } else {
                        ts_dt += w_new * (dt - ts_dt);
                        ts_wall += w_new * (display - ts_wall);
                    }
                    let ts = ts_dt / ts_wall;
                    let q = ((ts - 0.85) / 0.15).clamp(0.0, 1.0);
                    (q * q * (3.0 - 2.0 * q), (0.5 * 2.0 / field_rate * ts).max(1e-6), 0.0)
                };
                let (x1, x2, x3) = ((-dt / t1).exp(), (-dt / t2).exp(), (-dt / te).exp());
                let mut sum = 0.0;
                for j in 0..n_dots {
                    // landings (energy 1) in [t, t + dt) at the dot's time in each field, as
                    // beam.comp splits them: emitted before the frame ends, stored, held in the eye
                    let phase = j as f64 / n_dots as f64;
                    let (mut dep, mut d1, mut d2, mut d3) = (0.0, 0.0, 0.0, 0.0);
                    let mut f0 = (t / field - phase).ceil();
                    while (f0 + phase) * field < t + dt {
                        let age = t + dt - (f0 + phase) * field;
                        let (a1, a2, a3) = ((-age / t1).exp(), (-age / t2).exp(), (-age / te).exp());
                        dep += w1 * (1.0 - a1) + (1.0 - w1) * (1.0 - a2);
                        d1 += w1 * a1;
                        d2 += (1.0 - w1) * a2;
                        d3 += w1 * eye_share(te, t1) * (a3 - a1) + (1.0 - w1) * eye_share(te, t2) * (a3 - a2);
                        f0 += 1.0;
                    }
                    // resolve.comp
                    let e = dep + s1[j] * (1.0 - x1) + s2[j] * (1.0 - x2);
                    let into_eye = s1[j] * eye_share(te, t1) * (x3 - x1) + s2[j] * eye_share(te, t2) * (x3 - x2) + d3;
                    let light = if new {
                        s3[j] = s3[j] * x3 + into_eye / te;
                        s3[j] * gain * (1.0 - held) + e / exposure * held
                    } else {
                        s3[j] = s3[j] * x3 + into_eye;
                        (s3[j] * (1.0 - held) + e * held) / exposure
                    };
                    s1[j] = s1[j] * x1 + d1;
                    s2[j] = s2[j] * x2 + d2;
                    sum += light;
                }
                t += dt;
                seen.push(sum / n_dots as f64);
            }
            seen
        };
        // 10-frame averages from `from`; the worst against the brighter of the level before
        // (frames 40–59) and the level at the end
        let worst = |v: &[f64], from: usize| -> f64 {
            let before = v[40..60].iter().sum::<f64>() / 20.0;
            let after = v[v.len() - 20..].iter().sum::<f64>() / 20.0;
            let top = before.max(after);
            v[from..].windows(10).map(|w| w.iter().sum::<f64>() / 10.0 / top).fold(0.0, f64::max)
        };
        // the speed slider's glide: a critically damped spring on log10 of the speed
        let glided = |to: f64, n: usize, change: usize| -> Vec<f64> {
            let (tau, dt) = (0.07f64, 1.0 / 59.94f64);
            let (mut pos, mut vel) = (0.0f64, 0.0f64);
            (0..n)
                .map(|k| {
                    let target = if k < change { 0.0 } else { to.log10() };
                    let (w, x) = (1.0 / tau, pos - target);
                    let e = (-w * dt).exp();
                    let c = vel + w * x;
                    pos = target + (x + c * dt) * e;
                    vel = (c - w * (x + c * dt)) * e;
                    10f64.powf(pos)
                })
                .collect()
        };
        let ntsc = 59.94;
        let n = 240;
        for to in [0.1, 0.01, 0.001] {
            let step = |k: usize| if k < 60 { 1.0 } else { to };
            let g = glided(to, n, 60);
            let glide = |k: usize| g[k];
            let (old, new) = (run(ntsc, ntsc, &step, n, false), run(ntsc, ntsc, &step, n, true));
            let (old_g, new_g) = (run(ntsc, ntsc, &glide, n, false), run(ntsc, ntsc, &glide, n, true));
            eprintln!(
                "1 → {to}: brightest 10 frames against the brighter steady level: step before {:.2}×, now {:.3}×; glided before {:.2}×, now {:.3}×",
                worst(&old, 55),
                worst(&new, 55),
                worst(&old_g, 55),
                worst(&new_g, 55)
            );
            assert!(worst(&old, 55) > 2.0, "the old arithmetic should flash at 1 → {to}");
            assert!(worst(&new, 55) < 1.05, "1 → {to} flashes: {:.3}×", worst(&new, 55));
            assert!(worst(&new_g, 55) < 1.05, "1 → {to} glided flashes: {:.3}×", worst(&new_g, 55));
        }
        // back up to real time
        let up = |k: usize| if k < 60 { 0.01 } else { 1.0 };
        let new_up = run(ntsc, ntsc, &up, n, true);
        assert!(worst(&new_up, 55) < 1.05, "0.01 → 1 overshoots: {:.3}×", worst(&new_up, 55));
        // below the eye's 1 µs floor its light shows as before (held ÷ the exposure, NTSC):
        // brighter by the floor over the unclamped time constant
        for s in [1e-4f32, 1e-5, 1e-6] {
            let (_, te, gain) = slow_look(s, 2.0, ntsc as f32);
            let dt = s / ntsc as f32;
            let old = te / (dt * s.powf(-SLOW_EXPOSURE));
            assert!((gain / old - 1.0).abs() < 1e-4, "{s}: {gain} against {old}");
        }
        // PAL, two frames a field: gliding down to 0.5 (the eye takes over below 0.85)
        let g = glided(0.5, n, 60);
        let glide = |k: usize| g[k];
        let (old, new) = (run(50.0, 100.0, &glide, n, false), run(50.0, 100.0, &glide, n, true));
        eprintln!("PAL 1 → 0.5 glided: before {:.2}×, now {:.3}×", worst(&old, 55), worst(&new, 55));
        assert!(worst(&new, 55) < 1.05, "PAL 1 → 0.5 brightens: {:.3}×", worst(&new, 55));
    }
}

/// One acceleration structure and its backing buffer.
pub struct Accel {
    pub handle: vk::AccelerationStructureKHR,
    pub buf: Buf,
}

impl Accel {
    /// The structure's device address (for a top level's instances).
    pub fn address(&self, gpu: &Gpu) -> u64 {
        unsafe { gpu.accel.get_acceleration_structure_device_address(&vk::AccelerationStructureDeviceAddressInfoKHR::default().acceleration_structure(self.handle)) }
    }

    pub fn destroy(self, gpu: &Gpu) {
        unsafe { gpu.accel.destroy_acceleration_structure(self.handle, None) };
        self.buf.destroy(gpu);
    }
}

/// A bottom level of opaque triangles (NTSC Synth's tube camera, DECISIONS 300; waits for the
/// GPU).
pub fn accel_triangles(gpu: &Gpu, vertices: &[[f32; 3]], indices: &[u32]) -> Accel {
    build_mesh(gpu, &Mesh { vertices: vertices.to_vec(), indices: indices.to_vec() })
}

/// A top level over bottom levels, each with its custom index and mask, untransformed, culling
/// off (waits for the GPU).
pub fn accel_instances(gpu: &Gpu, blas: &[(&Accel, u32, u8)]) -> Accel {
    let identity = vk::TransformMatrixKHR { matrix: [1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0] };
    let inst: Vec<vk::AccelerationStructureInstanceKHR> = blas
        .iter()
        .map(|&(b, custom, mask)| vk::AccelerationStructureInstanceKHR {
            transform: identity,
            instance_custom_index_and_mask: vk::Packed24_8::new(custom, mask),
            instance_shader_binding_table_record_offset_and_flags: vk::Packed24_8::new(0, vk::GeometryInstanceFlagsKHR::TRIANGLE_FACING_CULL_DISABLE.as_raw() as u8),
            acceleration_structure_reference: vk::AccelerationStructureReferenceKHR { device_handle: b.address(gpu) },
        })
        .collect();
    let bytes = unsafe { std::slice::from_raw_parts(inst.as_ptr() as *const u8, inst.len() * std::mem::size_of::<vk::AccelerationStructureInstanceKHR>()) };
    let ib = Buf::with_data(gpu, bytes, vk::BufferUsageFlags::ACCELERATION_STRUCTURE_BUILD_INPUT_READ_ONLY_KHR);
    let data = vk::AccelerationStructureGeometryInstancesDataKHR::default().data(vk::DeviceOrHostAddressConstKHR { device_address: ib.addr });
    let geom = vk::AccelerationStructureGeometryKHR::default()
        .geometry_type(vk::GeometryTypeKHR::INSTANCES)
        .geometry(vk::AccelerationStructureGeometryDataKHR { instances: data });
    let a = build_any(gpu, vk::AccelerationStructureTypeKHR::TOP_LEVEL, geom, inst.len() as u32, vk::BuildAccelerationStructureFlagsKHR::PREFER_FAST_TRACE);
    ib.destroy(gpu);
    a
}

struct Tube {
    dots: Buf,
    dot_shown: Buf,
    /// Per slot, where exact coverage sees it and its clamped half-sizes (binding 85).
    slot_seen: Buf,
    light_avg: Buf,
    light_ring: Buf,
    big_slots: Buf,
    /// Each slot's glow, written by emit.comp for the camera pass (`glow_rec`, binding 78).
    glow_rec: Buf,
    attrs: Buf,
    state: Buf,
    deposit: Buf,
    landed: Buf,
    slot_err: Buf,
    land_cache: Buf,
    plane_t: Buf,
    plane_now: Buf,
    plane_rough: Buf,
    vert_light: Buf,
    vert_t: Buf,
    screen_cells: Buf,
    lip_ids: Buf,
    lip_slot: Buf,
    lip_t: Buf,
    lip_now: Buf,
    lip_points: u32,
    scatter_t: Buf,
    scatter_now: Buf,
    magnet_s: Buf,
    magnet_r: Buf,
    slot_bins: Buf,
    dot_acc: Buf,
    dot_lit: Buf,
    slot_turn: Buf,
    screen_own: Buf,
    lip_view: Buf,
    wall_t: Buf,
    wall_now: Buf,
    wall_mean: Buf,
    plane_walls: Buf,
    stage: Stage,
    bounds: [[f32; 3]; 2],
    lit_vertices: u32,
    accels: Vec<Accel>,
    tlas: Accel,
    dot_count: u32,
    cols: u32,
    rows: u32,
    interior_offset: u32,
    shell_offset: u32,
    bake: Buf,
    corners: Buf,
    cab: [[f32; 4]; 5],
    /// Half width and height of the panel's opening, and its corner radius.
    opening: [f32; 3],
    /// The power key: centre x and y, the smaller of its half width and half height (the
    /// symbol's scale), and its face's height (`cabinet::power_button`).
    button: [f32; 4],
    /// A box around all of the set.
    set_box: [[f32; 3]; 2],
}

/// One job of measuring light, done a slice per frame, one whole pass after another.
#[derive(Clone, Copy, Default)]
struct Slice {
    cursor: u32,
    passes: u32,
    from: u32,
    count: u32,
}

impl Slice {
    /// Picks this frame's slice. Stays inside one pass, so its samples all count alike.
    fn advance(&mut self, items: u32, total: u32, passes: u32) {
        self.count = 0;
        if self.passes >= passes || items == 0 {
            return;
        }
        self.from = self.cursor;
        self.count = items.min(total - self.cursor);
        self.cursor += self.count;
        if self.cursor >= total {
            self.cursor = 0;
            self.passes += 1;
        }
    }
    fn done(&self, passes: u32) -> bool {
        self.passes >= passes
    }
    fn uniform(&self, total: u32) -> [f32; 4] {
        [self.from as f32, self.count as f32, total as f32, self.passes as f32]
    }
}

struct Target {
    film: Buf,
    history: Buf,
    bloom: Buf,
    /// How much of the sun or lamp each pixel sees.
    shade: Buf,
    frost: Buf,
    frost_r: Buf,
    frost_hist: Buf,
    /// The room's shading at half resolution, one entry per two by two pixels (`room_half`).
    room_half: Buf,
    /// Size and offset in vec4s of each level behind frosted plastic.
    frost_levels: Vec<(u32, u32, u32)>,
    frost_off: [[u32; 4]; 2],
    /// Size and float offset of each glare level.
    levels: Vec<(u32, u32, u32)>,
    image: vk::Image,
    memory: vk::DeviceMemory,
    view: vk::ImageView,
    width: u32,
    height: u32,
    /// Room upscaled: the room pass's light, depth and motion at render size, the upscaled room
    /// and the screen's coverage at full size. One pixel each while the room isn't upscaled.
    room_in: UpscaleImage,
    room_depth: UpscaleImage,
    room_motion: UpscaleImage,
    room_out: UpscaleImage,
    cover: UpscaleImage,
    /// Render size of the room pass, when the room is upscaled.
    room_size: Option<(u32, u32)>,
}

pub struct CrtRenderer {
    uniforms: Buf,
    samples: Buf,
    spot_j: Buf,
    /// Where every eighth sample lands on the mask, beside `spot_j`, for each strip's true length.
    spot_land: Buf,
    ray_counts: Buf,
    sound_paths: Buf,
    sound_echoes: Buf,
    sound_echo_read: Buf,
    sound_due: Buf,
    /// Millimetres sound has travelled, and what the last frame's pass cost.
    sound_clock: u32,
    sound_ms: f32,
    /// Share of the path places in use.
    sound_alive: f32,
    sound_places: u32,
    sound_ir: Buf,
    sound_read: Buf,
    sound_direct: Buf,
    sound_images: Buf,
    sound_images_read: Buf,
    sound_spikes: Buf,
    wave_field: Buf,
    wave_in: Buf,
    wave_out: Buf,
    wave_steps: u32,
    wave_ran: u32,
    wave_turn: u32,
    wave_grid: usize,
    wave_dt: f32,
    wave_clear: bool,
    wave_ears: Option<[[f32; 3]; 2]>,
    wave_key: Option<(usize, bool)>,
    wave_heard: Vec<[f32; 2]>,
    ear_place: Option<[f32; 3]>,
    ear_speed: [f32; 3],
    travel_true: f32,
    travel_used: f32,
    travel_speed: f32,
    head_table: Buf,
    head_lookup: Buf,
    head_loaded: Option<(usize, u32)>,
    head_lead: f32,
    head_rate: f32,
    early_ir: Buf,
    early_read: Buf,
    early_frames: u32,
    early_spread: u32,
    sound_window: u32,
    frame_dt: f32,
    early_ready: bool,
    early_out: Option<Vec<f32>>,
    rest_mean: Buf,
    wave_low: Buf,
    sound_kept: Buf,
    /// Where the ears were last frame, and frames left to count as moving.
    ears_seen: Option<[f32; 3]>,
    ears_settle: u32,
    wave_read: Buf,
    wave_chan: Buf,
    wave_filter: Buf,
    /// Which head and grid the solver's ears are filtered for.
    wave_filtered: Option<(usize, usize)>,
    /// Filters being made, for that head and grid.
    wave_making: Option<((usize, usize), std::sync::mpsc::Receiver<Vec<f32>>)>,
    /// Where the next step's harmonics go.
    wave_ring: u32,
    /// The sphere around the head last frame.
    wave_sphere: Option<Vec<[f32; 4]>>,
    cab_pattern: Buf,
    cab_field: Buf,
    cab_out: Buf,
    cab_ready: bool,
    sound_list: bool,
    /// Where the rays start, and whether reflections are exact. A change clears what is in flight.
    sound_key: Option<(bool, bool, u32, bool, u32, bool, bool)>,
    /// New paths per speaker per frame, steered to the ray budget.
    sound_emit: f32,
    sound_frames: u32,
    sound_copied: u32,
    sound_was_on: bool,
    sound_reset: bool,
    sound_used: f64,
    sound_out: Option<SoundReading>,
    sound_open: [[f32; 8]; 4],
    sound_exact: Vec<crt_audio::ir::Arrival>,
    heat: Buf,
    heat_dep: Buf,
    map_dep: Buf,
    map_val: Buf,
    ds_layout: vk::DescriptorSetLayout,
    layout: vk::PipelineLayout,
    pool: vk::DescriptorPool,
    set: vk::DescriptorSet,
    pipes: [vk::Pipeline; 19],
    query: vk::QueryPool,
    /// How long the shaders took to compile at start.
    pub shader_seconds: f32,
    /// Names of the GPU steps timed in the frame just recorded, and their smoothed times.
    prof_labels: Vec<&'static str>,
    prof_ms: Vec<(&'static str, f32)>,
    /// Command buffers the last frame was cut into.
    chunks: u32,
    /// The last timed frame, unsmoothed: each pass, and the GPU work in each command buffer.
    frame_ms: Vec<(&'static str, f32)>,
    chunk_ms: Vec<f32>,
    /// From the frame's first timestamp to its last, gaps included, ms.
    span_ms: f32,
    ts_period: f32,
    pub timings: FrameTimings,
    tube: Option<Tube>,
    target: Option<Target>,
    frame: u32,
    history_reset: bool,
    /// Last camera, to notice movement, and frames it has stayed there.
    last_camera: Option<CamKey>,
    /// Still shading kept (`STILL_REUSE_FROM`): the settings last frame, to see any change.
    last_live: Option<LiveParams>,
    /// A wake asked for by the host: every pixel is shaded in full again (`wake`).
    wake_all: bool,
    /// Boxes where the scene may change, and the frames each stays awake (`wake_region`).
    wake_boxes: Vec<([f32; 3], [f32; 3], u32)>,
    /// Whether the last frame kept still shading, for the profile readout.
    pub still_reuse: bool,
    /// Copies of the output for a host that reads it on the CPU, in flight or ready.
    readback: Vec<ReadSlot>,
    /// NTSC Synth's second camera (DECISIONS 299), while it has a picture size.
    second: Option<SecondView>,
    /// The camera pass's switches this frame, its specialised pipelines, and one being compiled.
    spec_key: SpecKey,
    spec: Vec<(SpecKey, vk::Pipeline)>,
    spec_compiling: Option<(SpecKey, std::thread::JoinHandle<vk::Pipeline>)>,
    spec_retired: Vec<(u32, vk::Pipeline)>,
    /// The room's sound went to the second queue's command buffer last frame, and the labels
    /// of its timestamps; its GPU time, ms.
    async_used: bool,
    async_labels: Vec<&'static str>,
    async_ms: f32,
    /// Frames since anything that changes the room's shading last changed.
    reuse_still: u32,
    /// Room at half resolution this frame (`LiveParams::half_res_room`).
    half_room: bool,
    /// GPU work per command buffer when the frame is split, ms.
    split_ms: f32,
    /// Measure camera parts: the camera pass leaves this part out (0: none). See camera.comp `ON`.
    pub measure_part: u32,
    /// Room upscaled: the render size asked for (`set_room_upscale`).
    room_upscale: Option<(u32, u32)>,
    /// The screen's coverage is written (`set_screen_cover`).
    cover_on: bool,
    /// The room is upscaled this frame: an upscaler was passed and the images are there.
    upscaling: bool,
    /// The upscaler's history no longer fits (new images, a cut).
    upscale_reset: bool,
    /// Frames since the upscaler started, for its sample pattern.
    upscale_frame: u32,
    /// Last frame's camera for the upscaler: position, right, up, forward, focal length in render pixels.
    upscale_prev: Option<([f32; 3], [f32; 3], [f32; 3], [f32; 3], f32)>,
    /// This frame's camera for the upscaler, filled with the globals.
    upscale_cam: UpscaleCamera,
    still_frames: u32,
    /// (v0.8.119) The tube time (s) each frame in the eye's ring drew, by its slot.
    eye_dt: [f32; EYE_FRAMES_MAX as usize],
    ray_capacity: f64,
    /// The share of the measured rays another user of the GPU takes (NTSC Synth's tube camera,
    /// DECISIONS 300): this renderer's frames plan with the rest.
    rays_taken: f64,
    /// How far each measuring job has got.
    plane_screen: Slice,
    vertex_screen: Slice,
    plane_light: Slice,
    vertex_light: Slice,
    screen_own: Slice,
    lip_view: Slice,
    wall_screen: Slice,
    wall_own: Slice,
    lip_rough: f32,
    light_round: u32,
    /// Share of its ray allowance the measuring after the bake may use, from GPU time.
    pace: f32,
    lip_screen: Slice,
    /// What the camera metered last frame, and the exposure that follows it.
    meter: f32,
    macro_gain: f32,
    scatter: Slice,
    /// Where the magnet was when its shielding was last traced, and whether the mask
    /// may still hold any of its field.
    magnet_key: Option<[f32; 3]>,
    magnet_left: bool,
    run_magnet: bool,
    trace_magnet: bool,
    clear_magnet: bool,
    /// Field last used for the flights to each slot, and how many more frames to fly them.
    /// The mask takes up a field over several frames, so flights go on for a while.
    turn_key: Option<[f32; 4]>,
    turn_frames: u32,
    run_turns: bool,
    was_degaussing: bool,
    /// When the bake began, and how far it has got.
    bake_start: Option<std::time::Instant>,
    bake: f32,
    bake_limit: f64,
    /// Shadow rays per pixel, kept to what the budget allows.
    shadow_rays: u32,
    run_shadows: bool,
    light_key: (u32, f32, f32, bool, f32, [f32; 3]),
    /// Frosted plastic was on screen last frame, and so the pass that blurs it runs.
    saw_frost: bool,
    run_frost: bool,
    front_clear: bool,
    /// Last frame's camera: position with focal length, then its axes.
    prev_cam: [[f32; 4]; 4],
    lamp_time: f64,
    to_srgb: Mat3,
    /// Spectral tables for the floor and walls, and the light they were made for.
    spectral: Option<(u32, spectrum::Response, spectrum::Response)>,
    /// Lumens per deposit unit, per phosphor band.
    lum_weights: Vec3,
}

const PIPE_BEAM: usize = 0;
const PIPE_RESOLVE: usize = 1;
const PIPE_EMIT: usize = 2;
const PIPE_CAMERA: usize = 3;
const PIPE_GATHER: usize = 4;
const PIPE_GLARE: usize = 5;
const PIPE_LAND: usize = 6;
const PIPE_STAGE: usize = 7;
const PIPE_HALATION: usize = 8;
const PIPE_RAYBENCH: usize = 9;
const PIPE_STAGE_LIGHT: usize = 10;
const PIPE_SCATTER: usize = 11;
const PIPE_MAGNET: usize = 12;
const PIPE_FROST: usize = 13;
const PIPE_SOUND: usize = 14;
const PIPE_WAVE: usize = 15;
const PIPE_ARRIVE: usize = 16;
const PIPE_CABINET: usize = 17;
const PIPE_WAVE_EARS: usize = 18;

/// Push constants of glare.comp.
#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct GlarePush {
    mode: u32,
    src: u32,
    dst: u32,
    sw: u32,
    sh: u32,
    dw: u32,
    dh: u32,
    amount: f32,
}

/// Linear Rec.709 primaries from CIE XYZ.
const XYZ_TO_709: [[f32; 3]; 3] = [
    [3.2406, -0.9689, 0.0557],
    [-1.5372, 1.8758, -0.2040],
    [-0.4986, 0.0415, 1.0570],
];

/// Consumer TVs of the period were set well above D65, about 9300 K.
const WHITE: [f32; 2] = [0.283, 0.298];

fn xyz(c: [f32; 2]) -> Vec3 {
    Vec3::new(c[0] / c[1], 1.0, (1.0 - c[0] - c[1]) / c[1])
}

/// Sun direction and strength, sun colour and sky colour for a time of day. Low sun
/// passes through more air, which takes the blue out, so dawn and sunset run warm.
fn daylight(hour: f32, azimuth: f32) -> (Vec3, f32, Vec3, Vec3) {
    let day = ((hour - 6.0) / 13.0 * std::f32::consts::PI).sin();
    let elevation = (day * 62.0_f32).to_radians();
    let az = azimuth.to_radians();
    let sun = Vec3::new(-elevation.cos() * az.cos(), elevation.sin(), elevation.cos() * az.sin()).normalize();
    let height = day.clamp(0.0, 1.0);
    let warm = (1.0 - height).powf(2.5);
    let colour = Vec3::new(1.0, 0.95, 0.88).lerp(Vec3::new(1.0, 0.42, 0.13), warm);
    let sky = Vec3::new(0.84, 0.9, 1.0).lerp(Vec3::new(0.95, 0.55, 0.42), warm) * (0.03 + 0.62 * height.powf(0.6));
    let night = ((day + 0.12) / 0.12).clamp(0.0, 1.0);
    (sun, if day > 0.0 { 1.15 * height.powf(0.5) } else { 0.0 }, colour, (sky * night + Vec3::new(0.002, 0.0025, 0.005)) * 0.7)
}

fn spec_rows(m: [[f32; 3]; 3]) -> [[f32; 4]; 3] {
    m.map(|c| [c[0], c[1], c[2], 0.0])
}

/// The phosphor primaries are worked out from the modelled emission spectra, not taken
/// from the nominal P22 table. The nominal table equals the Rec.709 primaries, which made
/// each phosphor exactly a display primary. Measured tubes do not sit there: pigmented
/// Y2O2S:Eu red lies toward orange of 709 red, and ZnS:Ag blue toward violet of 709 blue.
fn colour_setup() -> (Mat3, Vec3) {
    let p = [0, 1, 2].map(spectrum::chromaticity);
    let m = Mat3::from_cols(xyz(p[0]), xyz(p[1]), xyz(p[2]));
    // Luminance share of each band needed to make the white point at equal drive.
    let y = m.inverse() * xyz(WHITE);
    let to_709 = Mat3::from_cols_array_2d(&XYZ_TO_709);
    (to_709 * m, y / (y.x + y.y + y.z))
}

/// The compiled compute shaders and what they are bound through. Compiling needs only the
/// device, so a host can run it on another thread and keep its window alive: the first
/// start after a shader change takes many seconds.
pub struct Shaders {
    ds_layout: vk::DescriptorSetLayout,
    layout: vk::PipelineLayout,
    pipes: [vk::Pipeline; 19],
    seconds: f32,
}

/// Every binding of the one descriptor set layout, with its type.
const BINDINGS: [(u32, vk::DescriptorType); 85] = [
    (0, vk::DescriptorType::UNIFORM_BUFFER),
    (1, vk::DescriptorType::ACCELERATION_STRUCTURE_KHR),
    (2, vk::DescriptorType::STORAGE_BUFFER),
    (3, vk::DescriptorType::STORAGE_BUFFER),
    (4, vk::DescriptorType::STORAGE_BUFFER),
    (5, vk::DescriptorType::STORAGE_BUFFER),
    (6, vk::DescriptorType::STORAGE_BUFFER),
    (7, vk::DescriptorType::STORAGE_BUFFER),
    (8, vk::DescriptorType::STORAGE_BUFFER),
    (9, vk::DescriptorType::STORAGE_BUFFER),
    (10, vk::DescriptorType::STORAGE_BUFFER),
    (11, vk::DescriptorType::STORAGE_BUFFER),
    (12, vk::DescriptorType::STORAGE_IMAGE),
    (13, vk::DescriptorType::STORAGE_BUFFER),
    (15, vk::DescriptorType::STORAGE_BUFFER),
    (16, vk::DescriptorType::STORAGE_BUFFER),
    (17, vk::DescriptorType::STORAGE_BUFFER),
    (18, vk::DescriptorType::STORAGE_BUFFER),
    (19, vk::DescriptorType::STORAGE_BUFFER),
    (20, vk::DescriptorType::STORAGE_BUFFER),
    (21, vk::DescriptorType::STORAGE_BUFFER),
    (22, vk::DescriptorType::STORAGE_BUFFER),
    (23, vk::DescriptorType::STORAGE_BUFFER),
    (24, vk::DescriptorType::STORAGE_BUFFER),
    (25, vk::DescriptorType::STORAGE_BUFFER),
    (26, vk::DescriptorType::STORAGE_BUFFER),
    (27, vk::DescriptorType::STORAGE_BUFFER),
    (28, vk::DescriptorType::STORAGE_BUFFER),
    (29, vk::DescriptorType::STORAGE_BUFFER),
    (30, vk::DescriptorType::STORAGE_BUFFER),
    (31, vk::DescriptorType::STORAGE_BUFFER),
    (32, vk::DescriptorType::STORAGE_BUFFER),
    (33, vk::DescriptorType::STORAGE_BUFFER),
    (34, vk::DescriptorType::STORAGE_BUFFER),
    (35, vk::DescriptorType::STORAGE_BUFFER),
    (36, vk::DescriptorType::STORAGE_BUFFER),
    (37, vk::DescriptorType::STORAGE_BUFFER),
    (38, vk::DescriptorType::STORAGE_BUFFER),
    (39, vk::DescriptorType::STORAGE_BUFFER),
    (40, vk::DescriptorType::STORAGE_BUFFER),
    (41, vk::DescriptorType::STORAGE_BUFFER),
    (42, vk::DescriptorType::STORAGE_BUFFER),
    (43, vk::DescriptorType::STORAGE_BUFFER),
    (44, vk::DescriptorType::STORAGE_BUFFER),
    (45, vk::DescriptorType::STORAGE_BUFFER),
    (46, vk::DescriptorType::STORAGE_BUFFER),
    (47, vk::DescriptorType::STORAGE_BUFFER),
    (48, vk::DescriptorType::STORAGE_BUFFER),
    (49, vk::DescriptorType::STORAGE_BUFFER),
    (50, vk::DescriptorType::STORAGE_BUFFER),
    (51, vk::DescriptorType::STORAGE_BUFFER),
    (52, vk::DescriptorType::STORAGE_BUFFER),
    (53, vk::DescriptorType::STORAGE_BUFFER),
    (54, vk::DescriptorType::STORAGE_BUFFER),
    (55, vk::DescriptorType::STORAGE_BUFFER),
    (56, vk::DescriptorType::STORAGE_BUFFER),
    (57, vk::DescriptorType::STORAGE_BUFFER),
    (58, vk::DescriptorType::STORAGE_BUFFER),
    (59, vk::DescriptorType::STORAGE_BUFFER),
    (60, vk::DescriptorType::STORAGE_BUFFER),
    (61, vk::DescriptorType::STORAGE_BUFFER),
    (62, vk::DescriptorType::STORAGE_BUFFER),
    (63, vk::DescriptorType::STORAGE_BUFFER),
    (64, vk::DescriptorType::STORAGE_BUFFER),
    (65, vk::DescriptorType::STORAGE_BUFFER),
    (66, vk::DescriptorType::STORAGE_BUFFER),
    (67, vk::DescriptorType::STORAGE_BUFFER),
    (68, vk::DescriptorType::STORAGE_BUFFER),
    (69, vk::DescriptorType::STORAGE_BUFFER),
    (70, vk::DescriptorType::STORAGE_BUFFER),
    (71, vk::DescriptorType::STORAGE_BUFFER),
    (72, vk::DescriptorType::STORAGE_BUFFER),
    (73, vk::DescriptorType::STORAGE_BUFFER),
    (74, vk::DescriptorType::STORAGE_BUFFER),
    (75, vk::DescriptorType::STORAGE_BUFFER),
    (76, vk::DescriptorType::STORAGE_BUFFER),
    (77, vk::DescriptorType::STORAGE_BUFFER),
    (78, vk::DescriptorType::STORAGE_BUFFER),
    (79, vk::DescriptorType::STORAGE_BUFFER),
    (80, vk::DescriptorType::STORAGE_IMAGE),
    (81, vk::DescriptorType::STORAGE_IMAGE),
    (82, vk::DescriptorType::STORAGE_IMAGE),
    (83, vk::DescriptorType::STORAGE_IMAGE),
    (84, vk::DescriptorType::STORAGE_IMAGE),
    (85, vk::DescriptorType::STORAGE_BUFFER),
];

/// Bindings that belong to a view (its uniforms and its picture's buffers and images): a second
/// camera's set has its own; every other binding is the main set's (NTSC Synth, DECISIONS 299).
const VIEW_BINDINGS: [u32; 15] = [0, 6, 8, 12, 15, 27, 47, 48, 49, 79, 80, 81, 82, 83, 84];

impl Shaders {
    pub fn compile(d: &ash::Device) -> Self {
        unsafe {
            let kinds = BINDINGS;
            let binds: Vec<_> = kinds
                .iter()
                .map(|&(b, t)| {
                    vk::DescriptorSetLayoutBinding::default()
                        .binding(b)
                        .descriptor_type(t)
                        .descriptor_count(1)
                        .stage_flags(vk::ShaderStageFlags::COMPUTE)
                })
                .collect();
            let ds_layout = d
                .create_descriptor_set_layout(&vk::DescriptorSetLayoutCreateInfo::default().bindings(&binds), None)
                .unwrap();
            let push = [vk::PushConstantRange::default().stage_flags(vk::ShaderStageFlags::COMPUTE).size(32)];
            let layouts = [ds_layout];
            let layout = d
                .create_pipeline_layout(
                    &vk::PipelineLayoutCreateInfo::default().set_layouts(&layouts).push_constant_ranges(&push),
                    None,
                )
                .unwrap();
            let module = |bytes: &[u8]| {
                let words = ash::util::read_spv(&mut std::io::Cursor::new(bytes)).unwrap();
                d.create_shader_module(&vk::ShaderModuleCreateInfo::default().code(&words), None).unwrap()
            };
            let codes: [&[u8]; 19] = [
                spv!("beam"), spv!("resolve"), spv!("emit"), spv!("camera"), spv!("gather"), spv!("glare"), spv!("land"), spv!("stage"), spv!("halation"), spv!("raybench"), spv!("stage_light"), spv!("scatter"), spv!("magnet"), spv!("frost"), spv!("sound"), spv!("wave"), spv!("arrive"), spv!("cabinet"), spv!("wave_ears"),
            ];
            let modules: Vec<_> = codes.iter().map(|b| module(b)).collect();
            // Each on its own thread: the first start after a shader change compiles them
            // all, and the slowest alone would otherwise hold up every other.
            let compiling = std::time::Instant::now();
            let p: Vec<vk::Pipeline> = std::thread::scope(|scope| {
                let jobs: Vec<_> = modules
                    .iter()
                    .map(|&m| {
                        scope.spawn(move || {
                            crate::os::set_thread(crate::os::Priority::Lowest);
                            let info = vk::ComputePipelineCreateInfo::default().layout(layout).stage(
                                vk::PipelineShaderStageCreateInfo::default()
                                    .stage(vk::ShaderStageFlags::COMPUTE)
                                    .module(m)
                                    .name(c"main"),
                            );
                            d.create_compute_pipelines(vk::PipelineCache::null(), &[info], None).map_err(|e| e.1).unwrap()[0]
                        })
                    })
                    .collect();
                jobs.into_iter().map(|j| j.join().unwrap()).collect()
            });
            let shader_seconds = compiling.elapsed().as_secs_f32();
            for m in modules {
                d.destroy_shader_module(m, None);
            }
            let pipes: [vk::Pipeline; 19] = p.try_into().unwrap();
            Self { ds_layout, layout, pipes, seconds: shader_seconds }
        }
    }
}

impl CrtRenderer {
    pub fn new(gpu: &Gpu) -> Self {
        Self::with_shaders(gpu, Shaders::compile(&gpu.device))
    }

    /// As `new`, with shaders compiled beforehand.
    pub fn with_shaders(gpu: &Gpu, shaders: Shaders) -> Self {
        unsafe {
            let d = &gpu.device;
            let storage = vk::BufferUsageFlags::STORAGE_BUFFER;
            let uniforms = Buf::new(gpu, std::mem::size_of::<Globals>() as u64, vk::BufferUsageFlags::UNIFORM_BUFFER, true);
            let samples = Buf::new(gpu, MAX_SAMPLES * std::mem::size_of::<BeamSample>() as u64, storage, true);
            let ray_counts = Buf::new(gpu, 64, storage, true);
            let sound_paths = Buf::new(gpu, SOUND_PATHS as u64 * 2 * 96, storage, false);
            let sound_echoes = Buf::new(gpu, SOUND_ECHO_BYTES, storage, false);
            let sound_spikes = Buf::new(gpu, SOUND_SPIKES as u64 * 4, storage, true);
            let wave_field = Buf::new(gpu, WAVE_CELLS * 8, storage, false);
            let wave_in = Buf::new(gpu, WAVE_STEPS as u64 * 8, storage, true);
            let wave_out = Buf::readback(gpu, WAVE_STEPS as u64 * 8, storage);
            let head_table = Buf::new(gpu, 1400 * 2 * 4 * crt_audio::hrtf::FILTER_TAPS as u64 * 4, storage, false);
            let head_lookup = Buf::new(gpu, (6 * crt_audio::hrtf::LOOKUP * crt_audio::hrtf::LOOKUP * 4) as u64, storage, false);
            let early_ir = Buf::new(gpu, EARLY_LEN as u64 * 16, storage, false);
            let early_read = Buf::readback(gpu, EARLY_LEN as u64 * 16, storage);
            let rest_mean = Buf::new(gpu, SOUND_CELLS as u64 * 32, storage, false);
            let wave_low = Buf::new(gpu, WAVE_CELLS * 8, storage, false);
            use crt_audio::solver_ears as ears;
            let sound_kept = Buf::new(gpu, SOUND_FIXED_PATHS as u64 * 16, storage, false);
            let wave_read = Buf::new(gpu, ((ears::POINTS * 3 + 2) * 16) as u64, storage, true);
            let wave_chan = Buf::new(gpu, (ears::RING * ears::CHANNELS * 4) as u64, storage, false);
            let wave_filter = Buf::new(gpu, (ears::CHANNELS * 2 * ears::TAPS * 4) as u64, storage, true);
            let cab_pattern = Buf::new(gpu, (crt_audio::speaker::PATTERN_ROWS * crt_audio::speaker::PATTERN_ROUND * 32) as u64, storage, true);
            let cab_field = Buf::new(gpu, CAB_SIZE[0] as u64 * CAB_SIZE[1] as u64 * CAB_SIZE[2] as u64 * 8, storage, false);
            let cab_out = Buf::readback(gpu, (crt_audio::speaker::PATTERN_STEPS * crt_audio::speaker::PATTERN_ROWS * crt_audio::speaker::PATTERN_ROUND * 4) as u64, storage);
            let sound_echo_read = Buf::readback(gpu, SOUND_ECHO_BYTES, storage);
            let sound_due = Buf::new(gpu, SOUND_PATHS as u64 * 2 * 4, storage, false);
            let sound_ir = Buf::new(gpu, SOUND_IR_WORDS as u64 * 4, storage, false);
            let sound_read = Buf::readback(gpu, SOUND_IR_WORDS as u64 * 4, storage);
            let sound_direct = Buf::new(gpu, 32 * 4, storage, true);
            let sound_images = Buf::new(gpu, SOUND_SLOTS as u64 * 48, storage, false);
            let sound_images_read = Buf::readback(gpu, SOUND_LISTED as u64 * 48, storage);
            let spot_j = Buf::new(gpu, MAX_SAMPLES.div_ceil(8) * 3 * 16 + 48, storage, false);
            let spot_land = Buf::new(gpu, MAX_SAMPLES.div_ceil(8) * 3 * 16 + 48, storage, false);
            let heat = Buf::new(gpu, HEAT_CELLS * 4, storage, false);
            let heat_dep = Buf::new(gpu, HEAT_CELLS * 4, storage, false);
            let map_dep = Buf::new(gpu, MAP_CELLS * 12, storage, false);
            let map_val = Buf::new(gpu, MAP_CELLS * 12 + (HAL_CELLS + LOW_CELLS) * 12, storage, false);
            gpu.one_shot(|cmd| {
                for b in [&heat, &heat_dep, &map_dep, &map_val] {
                    d.cmd_fill_buffer(cmd, b.buffer, 0, vk::WHOLE_SIZE, 0);
                }
            });

            let Shaders { ds_layout, layout, pipes: p, seconds: shader_seconds } = shaders;
            let layouts = [ds_layout];
            let sizes = [
                vk::DescriptorPoolSize::default().ty(vk::DescriptorType::UNIFORM_BUFFER).descriptor_count(1),
                vk::DescriptorPoolSize::default().ty(vk::DescriptorType::STORAGE_BUFFER).descriptor_count(64),
                vk::DescriptorPoolSize::default().ty(vk::DescriptorType::ACCELERATION_STRUCTURE_KHR).descriptor_count(1),
                vk::DescriptorPoolSize::default().ty(vk::DescriptorType::STORAGE_IMAGE).descriptor_count(6),
            ];
            let pool = d
                .create_descriptor_pool(&vk::DescriptorPoolCreateInfo::default().max_sets(1).pool_sizes(&sizes), None)
                .unwrap();
            let set = d
                .allocate_descriptor_sets(&vk::DescriptorSetAllocateInfo::default().descriptor_pool(pool).set_layouts(&layouts))
                .unwrap()[0];


            let query = d
                .create_query_pool(
                    &vk::QueryPoolCreateInfo::default().query_type(vk::QueryType::TIMESTAMP).query_count(PROF_FIRST + PROF_MAX + ASYNC_Q),
                    None,
                )
                .unwrap();
            let ts_period = gpu.instance.get_physical_device_properties(gpu.physical).limits.timestamp_period;
            let (to_srgb, lum_weights) = colour_setup();
            let r = Self {
                uniforms,
                samples,
                spot_j,
                spot_land,
                ray_counts,
                sound_paths,
                sound_echoes,
                sound_spikes,
                wave_field,
                wave_in,
                wave_out,
                wave_steps: 0,
                wave_ran: 0,
                wave_turn: 0,
                wave_grid: 1,
                wave_dt: 0.0,
                wave_clear: true,
                wave_ears: None,
                wave_key: None,
                wave_heard: Vec::new(),
                ear_place: None,
                ear_speed: [0.0; 3],
                travel_true: 0.0,
                travel_used: 0.0,
                travel_speed: 0.0,
                head_table,
                head_lookup,
                head_loaded: None,
                head_lead: 0.0,
                head_rate: 48_000.0,
                early_ir,
                early_read,
                early_frames: 0,
                early_spread: EARLY_FRAMES,
                sound_window: SOUND_WINDOW,
                frame_dt: 1.0 / 60.0,
                early_ready: false,
                early_out: None,
                rest_mean,
                wave_low,
                sound_kept,
                ears_seen: None,
                ears_settle: 0,
                wave_read,
                wave_chan,
                wave_filter,
                wave_filtered: None,
                wave_making: None,
                wave_ring: 0,
                wave_sphere: None,
                cab_pattern,
                cab_field,
                cab_out,
                cab_ready: false,
                sound_list: false,
                sound_echo_read,
                sound_due,
                sound_clock: 1,
                sound_ms: 0.0,
                sound_alive: 0.0,
                sound_places: 8192,
                sound_ir,
                sound_read,
                sound_direct,
                sound_images,
                sound_images_read,
                sound_key: None,
                sound_emit: 0.0,
                sound_frames: 0,
                sound_copied: 0,
                sound_was_on: false,
                sound_reset: true,
                sound_used: 0.0,
                sound_out: None,
                sound_open: [[1.0; 8]; 4],
                sound_exact: Vec::new(),
                heat,
                heat_dep,
                map_dep,
                map_val,
                ds_layout,
                layout,
                pool,
                set,
                pipes: p,
                query,
                shader_seconds,
                prof_labels: Vec::new(),
                prof_ms: Vec::new(),
                chunks: 1,
                frame_ms: Vec::new(),
                chunk_ms: Vec::new(),
                span_ms: 0.0,
                ts_period,
                timings: FrameTimings::default(),
                tube: None,
                target: None,
                frame: 0,
                history_reset: true,
                last_camera: None,
                last_live: None,
                wake_all: false,
                wake_boxes: Vec::new(),
                still_reuse: false,
                readback: Vec::new(),
                second: None,
                spec_key: SpecKey([0; 6]),
                spec: Vec::new(),
                spec_compiling: None,
                spec_retired: Vec::new(),
                async_used: false,
                async_labels: Vec::new(),
                async_ms: 0.0,
                reuse_still: 0,
                half_room: false,
                split_ms: SPLIT_MS,
                measure_part: 0,
                room_upscale: None,
                cover_on: false,
                upscaling: false,
                upscale_reset: true,
                upscale_frame: 0,
                upscale_prev: None,
                upscale_cam: UpscaleCamera::default(),
                still_frames: 0,
                eye_dt: [0.0; EYE_FRAMES_MAX as usize],
                ray_capacity: 0.0,
                rays_taken: 0.0,
                plane_screen: Slice::default(),
                vertex_screen: Slice::default(),
                plane_light: Slice::default(),
                vertex_light: Slice::default(),
                screen_own: Slice::default(),
                lip_view: Slice::default(),
                wall_screen: Slice::default(),
                wall_own: Slice::default(),
                lip_rough: -1.0,
                light_round: 0,
                pace: 0.1,
                lip_screen: Slice::default(),
                meter: 0.0,
                macro_gain: 1.0,
                scatter: Slice::default(),
                magnet_key: None,
                magnet_left: false,
                run_magnet: false,
                trace_magnet: false,
                clear_magnet: false,
                turn_key: None,
                turn_frames: 0,
                run_turns: false,
                was_degaussing: false,
                bake_start: None,
                bake: 0.0,
                bake_limit: BAKE_LIMIT,
                shadow_rays: 4,
                run_shadows: false,
                light_key: (0, 0.0, 0.0, true, 0.0, [0.0; 3]),
                saw_frost: false,
                run_frost: false,
                front_clear: false,
                prev_cam: [[0.0; 4]; 4],
                lamp_time: 0.0,
                to_srgb,
                spectral: None,
                lum_weights,
            };
            r.write_static_descriptors(gpu);
            r
        }
    }

    fn write_buffers(&self, gpu: &Gpu, list: &[(u32, vk::DescriptorType, &Buf)]) {
        write_set_buffers(gpu, self.set, list);
        // (the second camera's set shares every binding but its view's)
        if let Some(sv) = &self.second {
            let shared: Vec<_> = list.iter().copied().filter(|e| !VIEW_BINDINGS.contains(&e.0)).collect();
            write_set_buffers(gpu, sv.set, &shared);
        }
    }

    fn write_static_descriptors(&self, gpu: &Gpu) {
        let s = vk::DescriptorType::STORAGE_BUFFER;
        self.write_buffers(
            gpu,
            &[
                (0, vk::DescriptorType::UNIFORM_BUFFER, &self.uniforms),
                (5, s, &self.samples),
                (20, s, &self.spot_j),
                (77, s, &self.spot_land),
                (22, s, &self.ray_counts),
                (51, s, &self.sound_paths),
                (55, s, &self.sound_due),
                (56, s, &self.sound_echoes),
                (57, s, &self.sound_spikes),
                (58, s, &self.wave_field),
                (59, s, &self.wave_in),
                (60, s, &self.wave_out),
                (61, s, &self.head_table),
                (62, s, &self.head_lookup),
                (63, s, &self.early_ir),
                (64, s, &self.rest_mean),
                (65, s, &self.wave_low),
                (66, s, &self.cab_pattern),
                (67, s, &self.cab_field),
                (68, s, &self.cab_out),
                (69, s, &self.wave_read),
                (72, s, &self.sound_kept),
                (70, s, &self.wave_chan),
                (71, s, &self.wave_filter),
                (52, s, &self.sound_ir),
                (53, s, &self.sound_direct),
                (54, s, &self.sound_images),
                (10, s, &self.heat),
                (11, s, &self.heat_dep),
                (7, s, &self.map_dep),
                (13, s, &self.map_val),
            ],
        );
    }

    /// Builds the screen and ray tracing structures for this tube. Slow: runs
    /// the phosphor exposure and a GPU build. Call again after changing `TubeParams`.
    pub fn set_tube(&mut self, gpu: &Gpu, crt: &Crt, cabinet: &Cabinet) {
        unsafe {
            let _ = gpu.device.device_wait_idle();
        }
        if let Some(t) = self.tube.take() {
            destroy_tube(gpu, t);
        }
        let lattice = Lattice::build(&crt.tube, &crt.cal);
        let t = &crt.tube;
        let (outer, inner, bezel) = (mesh::glass_outer(t), mesh::glass_inner(t), mesh::bezel(t, cabinet));
        let (yoke_z, yoke_w) = (crt.cal.yoke.z_c as f32, crt.cal.yoke.w as f32);
        let interior = cabinet::interior(t, cabinet, yoke_z, yoke_w, crt.cal.z_lens as f32);
        let lay = cabinet::layout(t, cabinet);
        let stage = stage::build(&lay);
        let shell = cabinet::shell(t, cabinet, yoke_z, yoke_w);
        let mut attrs = bezel.corner_attributes();
        let interior_offset = attrs.len() as u32 / 3;
        attrs.extend(interior.mesh.corner_attributes());
        let shell_offset = attrs.len() as u32 / 3;
        attrs.extend(shell.mesh.corner_attributes());

        // One record per vertex for the baked light, one per corner to find it.
        let mut bake_data: Vec<[f32; 8]> = Vec::new();
        let mut corners: Vec<u32> = Vec::new();
        for (m, mats) in [(&bezel, &[][..]), (&interior.mesh, &interior.mats[..]), (&shell.mesh, &shell.mats[..])] {
            let base = bake_data.len() as u32;
            for (p, n) in m.vertices.iter().zip(m.vertex_normals()) {
                let n = n.normalize_or_zero();
                bake_data.push([p[0], p[1], p[2], 1.0, n.x, n.y, n.z, 1.0]);
            }
            for (i, &v) in m.indices.iter().enumerate() {
                let mat = mats.get(i / 3).copied().unwrap_or(cabinet::mat::PLASTIC) as u32;
                corners.push(((base + v) << 6) | mat);
            }
        }
        let lit_vertices = bake_data.len() as u32;
        let (mut low, mut high) = (Vec3::splat(f32::MAX), Vec3::splat(f32::MIN));
        for m in [&outer, &bezel, &interior.mesh, &shell.mesh] {
            for v in &m.vertices {
                low = low.min(Vec3::from(*v));
                high = high.max(Vec3::from(*v));
            }
        }

        let set_box = {
            let (mut low, mut high) = ([f32::MAX; 3], [f32::MIN; 3]);
            for m in [&outer, &bezel, &interior.mesh, &shell.mesh] {
                for v in &m.vertices {
                    for k in 0..3 {
                        low[k] = low[k].min(v[k] - 0.005);
                        high[k] = high[k].max(v[k] + 0.005);
                    }
                }
            }
            [low, high]
        };
        let wells = cabinet::screw_wells(&lay);
        let (gx, gy, gw, gh) = cabinet::grille(t, cabinet);
        let cab = [
            [lay.half_w, lay.top, lay.bottom, cabinet::seam_y(t, cabinet)],
            [gx, gy, gw, gh],
            [gy, t.glass_thickness + cabinet.lip_depth, lay.z_joint, lay.z_back],
            [lay.z_step, lay.wall, lay.z_neck_end + 0.012, wells.0],
            [wells.1, wells.2, t.width() * 0.5 - cabinet.overlap + cabinet.lip_flare, t.height() * 0.5 - cabinet.overlap + cabinet.lip_flare],
        ];

        let storage = vk::BufferUsageFlags::STORAGE_BUFFER;
        let n = lattice.dots.len() as u64;
        let dots = Buf::with_data(gpu, cast_slice(&lattice.dots), storage);
        let dot_shown = Buf::with_data(gpu, cast_slice(&lattice.shown), storage);
        // What exact coverage reads of each slot (`slot_seen`, binding 85): where it is seen, and its
        // half-width and half-height clamped and cut at the black border, worked out as camera.comp
        // did per pixel, in the same order. Height 0: nothing of it shows.
        let slot_seen: Vec<[f32; 4]> = {
            let (mz, mw) = (t.mask_pitch * t.slot_width * 0.5, t.slot_half_height());
            let edge_y = (t.height() * 0.5 - cabinet.overlap) - crt_core::params::BLACK_BORDER;
            lattice
                .dots
                .iter()
                .zip(&lattice.shown)
                .map(|(d, s)| {
                    if d.hu <= 0.0 {
                        return [0.0; 4];
                    }
                    let (x, mut y) = (d.c[0] + s[0], d.c[1] + s[1]);
                    let hu = d.hu.min(mz * 1.06);
                    let mut hv = d.hv.min(mw * 1.06);
                    let over_y = y.abs() + hv - edge_y;
                    if over_y > 0.0 {
                        if over_y >= 2.0 * hv {
                            return [0.0; 4];
                        }
                        y -= y.signum() * over_y * 0.5;
                        hv -= over_y * 0.5;
                    }
                    [x, y, hu, hv]
                })
                .collect()
        };
        let slot_seen = Buf::with_data(gpu, cast_slice(&slot_seen), storage);
        // Per slot, its light averaged over 50 ms, for what the camera pass gathers.
        let light_avg = Buf::with_data(gpu, cast_slice(&vec![[0.0f32; 2]; lattice.dots.len()]), storage);
        // Per slot, the last 8 frames' light, for the eye's persistence (resolve.comp).
        let light_ring = Buf::with_data(gpu, cast_slice(&vec![0.0f32; lattice.dots.len() * EYE_FRAMES_MAX as usize]), storage);
        // Per slot, the shape of a slot drawn by the camera pass up close. Zero: never written.
        let big_slots = Buf::with_data(gpu, cast_slice(&vec![[0.0f32; 4]; lattice.dots.len() * 4]), storage);
        let glow_rec = Buf::with_data(gpu, cast_slice(&vec![[-1.0f32; 4]; lattice.dots.len() * 4]), storage);
        let attrs_buf = Buf::with_data(gpu, cast_slice(&attrs), storage);
        let bake = Buf::with_data(gpu, cast_slice(&bake_data), storage);
        let corners = Buf::with_data(gpu, cast_slice(&corners), storage);
        let texels = (GRID * GRID) as u64;
        let plane_t = Buf::new(gpu, texels * SCREEN_NODES as u64 * 4, storage, false);
        let plane_now = Buf::new(gpu, texels * 32, storage, false);
        // What the plane sends back towards a rough reflection, per grid point (stage_light.comp).
        let plane_rough = Buf::new(gpu, (texels + 1) * 16, storage, false);
        let vert_light = Buf::new(gpu, bake_data.len() as u64 * 32, storage, false);
        let vert_t = Buf::new(gpu, bake_data.len() as u64 * 2 * (GROUP_NODES as u64 + 1) * 4, storage, false);
        let screen_cells = Buf::new(gpu, (SCREEN_NODES + GROUP_NODES + LIP_NODES) as u64 * 16, storage, false);
        // The lip: panel vertices around the opening, in front of the glass's edge.
        let (open_x, open_y) = (cab[4][2] + 0.018, cab[4][3] + 0.018);
        let (outer_kx, outer_ky) = (t.kx() / t.outer_flatness.max(0.2), t.ky() / t.outer_flatness.max(0.2));
        let mut lip_ids: Vec<u32> = Vec::new();
        let mut lip_slot = vec![0u32; bake_data.len()];
        for (i, p) in bezel.vertices.iter().enumerate() {
            let glass = t.glass_thickness - 0.5 * (outer_kx * p[0] * p[0] + outer_ky * p[1] * p[1]);
            if p[0].abs() < open_x && p[1].abs() < open_y && p[2] > glass - 0.006 {
                lip_ids.push(i as u32);
                lip_slot[i] = lip_ids.len() as u32;
            }
        }
        let lip_points = lip_ids.len() as u32;
        let lip_t = Buf::new(gpu, lip_points as u64 * (LIP_NODES + LIP_NEAR) as u64 * 16, storage, false);
        let lip_now = Buf::new(gpu, lip_points as u64 * 3 * 16, storage, false);
        let lip_view = Buf::new(gpu, lip_points as u64 * LIP_VIEW * 16, storage, false);
        let wall_t = Buf::new(gpu, WALL_CELLS as u64 * SCREEN_NODES as u64 * 4, storage, false);
        let wall_now = Buf::new(gpu, WALL_CELLS as u64 * 2 * 16, storage, false);
        let wall_mean = Buf::new(gpu, 10 * 16, storage, false);
        let plane_walls = Buf::new(gpu, (GRID * GRID) as u64 * 16, storage, false);
        let lip_ids = Buf::with_data(gpu, cast_slice(&lip_ids), storage);
        let scatter_t = Buf::new(gpu, (HAZE_CELLS * SCATTER_CELLS) as u64 * 4, storage, false);
        let scatter_now = Buf::new(gpu, (SCATTER_CELLS + HAZE_CELLS + HAZE_FINE_CELLS) as u64 * 4, storage, false);
        let magnet_s = Buf::new(gpu, MAGNET_CELLS as u64 * 4, storage, false);
        let magnet_r = Buf::new(gpu, KEPT_CELLS as u64 * 16, storage, false);
        let lip_slot = Buf::with_data(gpu, cast_slice(&lip_slot), storage);
        let state = Buf::new(gpu, n * 16, storage, false);
        let deposit = Buf::new(gpu, n * 16, storage, false);
        let landed = Buf::new(gpu, n * 16, storage, false);
        let slot_err = Buf::new(gpu, n * 12, storage, false);
        let land_cache = Buf::new(gpu, n * 32, storage, false);
        let slot_bins = Buf::new(gpu, n * 32, storage, false);
        let dot_acc = Buf::new(gpu, n * 52, storage, false);
        let dot_lit = Buf::new(gpu, n * 48, storage, false);
        let slot_turn = Buf::new(gpu, n / 3 * 16, storage, false);
        let screen_own = Buf::new(gpu, LIP_NODES as u64 * 16, storage, false);
        gpu.one_shot(|cmd| unsafe {
            for b in [&state, &deposit, &landed, &slot_err, &land_cache, &plane_t, &plane_now, &plane_rough, &vert_light, &vert_t, &screen_cells, &lip_t, &lip_now, &scatter_t, &scatter_now, &magnet_s, &magnet_r, &slot_bins, &dot_acc, &dot_lit, &slot_turn, &screen_own, &lip_view, &wall_t, &wall_now, &wall_mean, &plane_walls] {
                gpu.device.cmd_fill_buffer(cmd, b.buffer, 0, vk::WHOLE_SIZE, 0);
            }
        });

        let mut accels = Vec::new();
        accels.push(build_aabbs(gpu, &lattice.aabbs));
        for m in [&outer, &inner, &bezel, &interior.mesh, &shell.mesh, &stage.mesh] {
            accels.push(build_mesh(gpu, m));
        }
        accels.push(build_aabbs(gpu, &lattice.slot_aabbs));
        // Custom index tells the shaders what was hit.
        let tlas = build_tlas(gpu, &accels, self.front_clear);

        let s = vk::DescriptorType::STORAGE_BUFFER;
        self.write_buffers(gpu, &[(2, s, &dots), (73, s, &dot_shown), (85, s, &slot_seen), (50, s, &light_avg), (76, s, &light_ring), (74, s, &big_slots), (78, s, &glow_rec), (3, s, &state), (4, s, &deposit), (9, s, &attrs_buf), (16, s, &landed), (17, s, &slot_err), (18, s, &bake), (19, s, &corners), (21, s, &land_cache), (23, s, &plane_t), (24, s, &plane_now), (75, s, &plane_rough), (25, s, &vert_light), (26, s, &vert_t), (28, s, &screen_cells), (29, s, &lip_ids), (30, s, &lip_slot), (31, s, &lip_t), (32, s, &lip_now), (33, s, &scatter_t), (34, s, &scatter_now), (35, s, &magnet_s), (36, s, &magnet_r), (37, s, &slot_bins), (38, s, &dot_acc), (39, s, &dot_lit), (40, s, &slot_turn), (41, s, &screen_own), (42, s, &lip_view), (43, s, &wall_t), (44, s, &wall_now), (45, s, &wall_mean), (46, s, &plane_walls)]);
        self.write_tlas(gpu, tlas.handle);
        self.ray_capacity = self.measure_rays(gpu);
        self.plane_screen = Slice::default();
        self.vertex_screen = Slice::default();
        self.plane_light = Slice::default();
        self.vertex_light = Slice::default();
        self.screen_own = Slice::default();
        self.lip_view = Slice::default();
        self.wall_screen = Slice::default();
        self.wall_own = Slice::default();
        self.light_round = 0;
        self.lip_screen = Slice::default();
        self.scatter = Slice::default();
        self.bake_start = None;
        self.bake = 0.0;
        self.magnet_key = None;
        self.magnet_left = false;
        self.turn_key = None;
        self.tube = Some(Tube {
            dots,
            dot_shown,
            slot_seen,
            light_avg,
            light_ring,
            big_slots,
            glow_rec,
            attrs: attrs_buf,
            state,
            deposit,
            landed,
            slot_err,
            land_cache,
            plane_t,
            plane_now,
            plane_rough,
            vert_light,
            vert_t,
            screen_cells,
            lip_ids,
            lip_slot,
            lip_t,
            lip_now,
            lip_points,
            scatter_t,
            scatter_now,
            magnet_s,
            magnet_r,
            slot_bins,
            dot_acc,
            dot_lit,
            slot_turn,
            screen_own,
            lip_view,
            wall_t,
            wall_now,
            wall_mean,
            plane_walls,
            stage,
            bounds: [(low - Vec3::splat(0.01)).to_array(), (high + Vec3::splat(0.01)).to_array()],
            lit_vertices,
            accels,
            tlas,
            dot_count: n as u32,
            cols: lattice.cols,
            rows: lattice.rows,
            interior_offset,
            shell_offset,
            bake,
            corners,
            cab,
            opening: [t.width() * 0.5 - cabinet.overlap, t.height() * 0.5 - cabinet.overlap, (t.corner_radius - cabinet.overlap).max(0.004)],
            button: {
                let (x, y, hw, hh, top) = crt_core::cabinet::power_button(t, cabinet);
                [x, y, hw.min(hh), top]
            },
            set_box,
        });
        self.history_reset = true;
        if let Some(sv) = self.second.as_mut() {
            sv.last_camera = None;
        }
    }

    /// Why the still shading is or isn't kept: frames the settings and camera have held, frames
    /// the camera has held, and the share of the light's bake done.
    pub fn still_state(&self) -> (u32, u32, f32) {
        (self.reuse_still, self.still_frames, self.bake)
    }

    /// Wakes the still shading: every pixel is shaded in full again until the scene has held
    /// still for `STILL_REUSE_FROM` frames. Call it when something the camera pass shades has
    /// moved or changed in a way the renderer can't see in the settings or the camera.
    pub fn wake(&mut self) {
        self.wake_all = true;
    }

    /// Keeps every pixel whose camera ray crosses this box (world metres) shaded in full for the
    /// next `frames` frames, while the rest of the picture keeps its still shading: for something
    /// that moves in one part of the scene. Up to four boxes at a time; more wake everything.
    pub fn wake_region(&mut self, min: [f32; 3], max: [f32; 3], frames: u32) {
        if self.wake_boxes.len() >= 4 {
            self.wake_all = true;
        }
        self.wake_boxes.push((min, max, frames));
    }

    /// Replaces the measured ray rate. For tests on a slow software driver.
    pub fn set_ray_capacity(&mut self, rays_per_second: f64) {
        self.ray_capacity = rays_per_second;
        // A set capacity is for testing, where the bake must run to its end.
        self.bake_limit = f64::MAX;
    }

    /// The share (0 to 0.9) of the measured ray capacity another user of the GPU takes each frame
    /// (NTSC Synth's tube camera, DECISIONS 300); the frames' ray budgets plan with the rest.
    pub fn set_rays_taken(&mut self, share: f64) {
        self.rays_taken = share.clamp(0.0, 0.9);
    }

    /// Times batches of scattered rays until a batch takes long enough to trust.
    fn measure_rays(&self, gpu: &Gpu) -> f64 {
        let mut count: u32 = 1 << 16;
        let (mut best, mut spent, mut batches) = (0.0f64, 0.0f64, 0);
        loop {
            gpu.one_shot(|cmd| unsafe {
                let d = &gpu.device;
                d.cmd_reset_query_pool(cmd, self.query, 0, 2);
                d.cmd_bind_descriptor_sets(cmd, vk::PipelineBindPoint::COMPUTE, self.layout, 0, &[self.set], &[]);
                d.cmd_bind_pipeline(cmd, vk::PipelineBindPoint::COMPUTE, self.pipes[PIPE_RAYBENCH]);
                d.cmd_push_constants(cmd, self.layout, vk::ShaderStageFlags::COMPUTE, 0, &count.to_ne_bytes());
                d.cmd_write_timestamp(cmd, vk::PipelineStageFlags::COMPUTE_SHADER, self.query, 0);
                d.cmd_dispatch(cmd, count.div_ceil(64), 1, 1);
                d.cmd_write_timestamp(cmd, vk::PipelineStageFlags::COMPUTE_SHADER, self.query, 1);
            });
            let mut t = [0u64; 2];
            let ok = unsafe {
                gpu.device.get_query_pool_results(self.query, 0, &mut t, vk::QueryResultFlags::TYPE_64 | vk::QueryResultFlags::WAIT)
            };
            if ok.is_err() {
                return 0.0;
            }
            let seconds = t[1].wrapping_sub(t[0]) as f64 * self.ts_period as f64 * 1e-9;
            // An idle GPU starts at low clocks and takes a moment to rise, so one batch can read
            // far under what it can do. The rate is the best of many batches over a moment.
            if seconds > 0.012 || count >= 1 << 25 {
                best = best.max(count as f64 / seconds.max(1e-6));
                spent += seconds;
                batches += 1;
                if spent > 0.4 || batches >= 40 {
                    return best;
                }
            } else {
                count = count.saturating_mul(4);
            }
        }
    }

    pub fn phosphor_count(&self) -> u32 {
        self.tube.as_ref().map(|t| t.dot_count).unwrap_or(0)
    }

    /// Sets the render size. The output image is RGBA16F in linear scRGB units.
    pub fn resize(&mut self, gpu: &Gpu, width: u32, height: u32) {
        unsafe {
            let _ = gpu.device.device_wait_idle();
            for r in self.readback.drain(..) {
                r.destroy(gpu);
            }
            if let Some(t) = self.target.take() {
                destroy_target(gpu, t);
            }
            let t = make_target(gpu, width, height);
            write_target(gpu, self.set, &t, false);
            self.target = Some(t);
            self.history_reset = true;
        }
        self.build_upscale(gpu);
    }

    /// Room upscaled: the room pass runs at `render` size and an upscaler brings it to full size
    /// (`record_upscaled`). `None` shades the room at full size. Call between frames.
    pub fn set_room_upscale(&mut self, gpu: &Gpu, render: Option<(u32, u32)>) {
        if self.room_upscale != render {
            self.room_upscale = render;
            self.build_upscale(gpu);
        }
    }

    /// The render size of the room pass while the room is upscaled.
    pub fn room_upscale(&self) -> Option<(u32, u32)> {
        self.target.as_ref().and_then(|t| t.room_size)
    }

    /// Writes how much of each pixel the screen covers (`screen_cover`), for frame generation,
    /// which leaves the screen as drawn. Call between frames.
    pub fn set_screen_cover(&mut self, gpu: &Gpu, on: bool) {
        if self.cover_on != on {
            self.cover_on = on;
            self.build_upscale(gpu);
        }
    }

    /// The screen's coverage of each pixel (0 to 1, R32_SFLOAT, GENERAL layout), at full size,
    /// while `set_screen_cover` is on.
    pub fn screen_cover(&self) -> &UpscaleImage {
        &self.target.as_ref().expect("resize first").cover
    }

    /// The room pass's depth and motion, which frame generation reads too.
    pub fn room_depth_motion(&self) -> Option<(&UpscaleImage, &UpscaleImage)> {
        let t = self.target.as_ref()?;
        t.room_size.map(|_| (&t.room_depth, &t.room_motion))
    }

    /// Makes the upscaler's images for the current sizes, and points the shaders at them.
    fn build_upscale(&mut self, gpu: &Gpu) {
        let Some(t) = self.target.as_mut() else { return };
        unsafe {
            let _ = gpu.device.device_wait_idle();
        }
        let full = (t.width, t.height);
        let room = self.room_upscale.map(|(w, h)| (w.clamp(1, full.0), h.clamp(1, full.1)));
        let sampled = vk::ImageUsageFlags::SAMPLED;
        let fresh = [
            upscale_image(gpu, vk::Format::R16G16B16A16_SFLOAT, room.unwrap_or((1, 1)), sampled),
            upscale_image(gpu, vk::Format::R32_SFLOAT, room.unwrap_or((1, 1)), sampled),
            upscale_image(gpu, vk::Format::R16G16_SFLOAT, room.unwrap_or((1, 1)), sampled),
            upscale_image(gpu, vk::Format::R16G16B16A16_SFLOAT, room.map_or((1, 1), |_| full), sampled),
            upscale_image(gpu, vk::Format::R32_SFLOAT, if self.cover_on { full } else { (1, 1) }, sampled),
        ];
        let old = [
            std::mem::replace(&mut t.room_in, fresh[0]),
            std::mem::replace(&mut t.room_depth, fresh[1]),
            std::mem::replace(&mut t.room_motion, fresh[2]),
            std::mem::replace(&mut t.room_out, fresh[3]),
            std::mem::replace(&mut t.cover, fresh[4]),
        ];
        for i in old {
            destroy_upscale_image(gpu, i);
        }
        t.room_size = room;
        self.upscale_reset = true;
        let infos: Vec<[vk::DescriptorImageInfo; 1]> = fresh.iter().map(|i| [vk::DescriptorImageInfo::default().image_view(i.view).image_layout(vk::ImageLayout::GENERAL)]).collect();
        let writes: Vec<_> = infos
            .iter()
            .enumerate()
            .map(|(k, info)| vk::WriteDescriptorSet::default().dst_set(self.set).dst_binding(80 + k as u32).descriptor_type(vk::DescriptorType::STORAGE_IMAGE).image_info(info))
            .collect();
        unsafe { gpu.device.update_descriptor_sets(&writes, &[]) };
    }

    pub fn output_image(&self) -> vk::Image {
        self.target.as_ref().expect("resize first").image
    }
    pub fn output_view(&self) -> vk::ImageView {
        self.target.as_ref().expect("resize first").view
    }
    pub fn output_size(&self) -> (u32, u32) {
        let t = self.target.as_ref().expect("resize first");
        (t.width, t.height)
    }

    /// Clears phosphor energy and mask heat, as if the set had been off a while.
    pub fn clear_tube_state(&mut self, gpu: &Gpu) {
        if let Some(t) = &self.tube {
            gpu.one_shot(|cmd| unsafe {
                gpu.device.cmd_fill_buffer(cmd, t.state.buffer, 0, vk::WHOLE_SIZE, 0);
                gpu.device.cmd_fill_buffer(cmd, self.heat.buffer, 0, vk::WHOLE_SIZE, 0);
            });
        }
    }

    fn fill_globals(&mut self, crt: &Crt, inp: &RenderInput) -> u32 {
        let t = &crt.tube;
        let tube = self.tube.as_ref().expect("set_tube first");
        let tg = self.target.as_ref().expect("resize first");
        let live = inp.live;
        let (w, h) = (tg.width as f32, tg.height as f32);
        let (fwd, right, up) = inp.camera.basis();
        let f = h * 0.5 / (inp.camera.fov_y_deg.to_radians() * 0.5).tan();

        // Eye persistence. At full speed it is a plain sum of the last few frames:
        // equal weights mean light split across a frame boundary still adds up, and
        // the whole picture holds steady. The count follows the display rate, and
        // can be fractional so the window matches a whole number of fields.
        //
        // Slowed down, a window like that would hold each line flat for its whole
        // length, so it gives way to a decay that runs per phosphor from the moment
        // each line landed. It runs on real time, so simulated time shrinks it.
        //
        // (v0.8.119) The slowing is the tube time against the real time over the last third of
        // a second, not a frame's own: a frame the drive left short (the patch late) or one
        // catching up is no slow motion — taken as one, its eye window shrank to itself and
        // the screen flashed (owner: "flashing when there is lag/stutter", the same zoomed in,
        // where frames come late more). The window weighs each frame by the tube time it drew
        // (`eye_weights`), and the light it holds is per second of what it drew
        // (`RenderInput::exposure_time`): an uneven frame holds as much light as an even one.
        //
        // (v0.8.165) The slowing is the host's speed (`RenderInput::speed`), exact and at once:
        // a frame left short or catching up is still no slow motion, and a slow-down acts in the
        // frame it is made. Taken from the drawn time over a third of a second, the eye's time
        // constant followed a slow-down that long while the exposure (the host's, by the speed)
        // already had: the light the eye held from full speed showed by the slow exposure, up to
        // 45 times too bright (owner: "when we slow down time the entire screen flashes white").
        let time_scale = inp.speed.clamp(1e-7, 1.0);
        let field_rate = inp.timing.field_rate as f32;
        let (held, eye_tau, held_gain) = slow_look(time_scale, live.eye_fields, field_rate);
        let eye_slot = (self.frame % EYE_FRAMES_MAX as u32) as f32;
        self.eye_dt[eye_slot as usize] = inp.dt.max(0.0);
        // (the window: eye_fields fields of tube time, at full speed)
        let (eye_w, eye_n) = eye_weights(&self.eye_dt, eye_slot as usize, live.eye_fields / field_rate * time_scale.max(1.0), held);
        let eye_frames = eye_n as f32;
        // Frames average only while the camera holds still.
        let cam_key = inp.camera.key();
        // Any change of setting can change how the room is shaded, so it wakes everything, as
        // a move of the camera does.
        let settings_changed = self.last_live.as_ref() != Some(live);
        // (the second camera's still frames start again with the main view's, but for its own
        // moves: on a history reset or a change of the light)
        let mut reset_views = self.history_reset;
        if settings_changed {
            self.last_live = Some(live.clone());
        }
        let woken = std::mem::take(&mut self.wake_all);
        if self.history_reset || self.last_camera != Some(cam_key) || settings_changed || woken {
            self.reuse_still = 0;
        } else {
            self.reuse_still += 1;
        }
        if self.history_reset || self.last_camera != Some(cam_key) {
            self.still_frames = 0;
        } else {
            self.still_frames += 1;
        }
        self.last_camera = Some(cam_key);
        let seen = self.still_frames as f32 + 1.0;
        let room_blend = if live.edge_smoothing { (1.0 / seen).max(1.0 / 16.0) } else { 1.0 };
        let radical = |mut i: u32, base: u32| {
            let (mut f, mut r) = (1.0, 0.0);
            while i > 0 {
                f /= base as f32;
                r += f * (i % base) as f32;
                i /= base;
            }
            r
        };
        // Room upscaled: the picture pass draws at the pixel's middle and the room pass samples a
        // different place in its pixel each frame, which the upscaler is told.
        let jitter = if live.edge_smoothing && self.still_frames > 0 && !self.upscaling {
            let i = self.still_frames % 16 + 1;
            [radical(i, 2) - 0.5, radical(i, 3) - 0.5]
        } else {
            [0.0, 0.0]
        };
        let mut upscale = [[0.0f32; 4]; 5];
        if let (true, Some((rw, rh))) = (self.upscaling, tg.room_size) {
            // A phase count of 8 per render pixel per output pixel, as DLSS recommends.
            let phases = (8.0 * (w / rw as f32).powi(2)).ceil().max(8.0) as u32;
            let i = self.upscale_frame % phases + 1;
            self.upscale_frame = self.upscale_frame.wrapping_add(1);
            let offset = [radical(i, 2) - 0.5, radical(i, 3) - 0.5];
            let fr = f * rh as f32 / h;
            let now = (right.to_array(), up.to_array(), fwd.to_array());
            let pos = inp.camera.pos.to_array();
            let reset = std::mem::take(&mut self.upscale_reset) || self.upscale_prev.is_none();
            let (pp, pr, pu, pf, pfr) = if reset { (pos, now.0, now.1, now.2, fr) } else { self.upscale_prev.unwrap() };
            upscale = [
                [pp[0], pp[1], pp[2], 1.0],
                [pr[0], pr[1], pr[2], rw as f32],
                [pu[0], pu[1], pu[2], rh as f32],
                [pf[0], pf[1], pf[2], pfr],
                [offset[0], offset[1], fr, self.cover_on as u32 as f32],
            ];
            self.upscale_cam = UpscaleCamera {
                pos,
                right: now.0,
                up: now.1,
                fwd: now.2,
                prev_pos: pp,
                prev_right: pr,
                prev_up: pu,
                prev_fwd: pf,
                focal: fr,
                prev_focal: pfr,
                sample_offset: offset,
                near: UPSCALE_NEAR,
                reset,
            };
            self.upscale_prev = Some((pos, now.0, now.1, now.2, fr));
        } else {
            self.upscale_prev = None;
            upscale[4][3] = self.cover_on as u32 as f32;
        }
        self.history_reset = false;

        // What the sun or lamp may spend: whatever keeps the frame's total inside the
        // budget. The screen's light is only measured once, in the first seconds.
        let kind = match live.room_mode {
            RoomLight::Off => 0u32,
            RoomLight::Sun => 1,
            RoomLight::Lamp => 2,
        };
        self.run_frost = live.case_frost > 0.0 && self.saw_frost;
        let key = (kind, live.day_hour, live.sun_azimuth, live.room_walls, live.case_frost, live.case_colour);
        if key != self.light_key {
            self.light_key = key;
            self.plane_light = Slice::default();
            self.vertex_light = Slice::default();
            self.screen_own = Slice::default();
            self.wall_own = Slice::default();
            self.light_round = 0;
            self.still_frames = 0;
            self.reuse_still = 0;
            reset_views = true;
        }
        // Sound takes its share of the rays first, while it is playing.
        let sound_live = live.sound_on && live.sound_playing;
        let frame_rays = self.ray_capacity / 60.0 * if sound_live { 1.0 - SOUND_SHARE } else { 1.0 } * (1.0 - self.rays_taken);
        let others = self.timings.rays.saturating_sub(self.timings.light_rays) as f64;
        let allowance = (frame_rays * LIGHT_TOTAL_SHARE - others).max(frame_rays * 0.05);
        // Measured GPU time has the last word over ray counts.
        let tm = &self.timings;
        let gpu_ms = tm.beam_ms + tm.resolve_ms + tm.emit_ms + tm.maps_ms + tm.stage_ms + tm.camera_ms;
        if gpu_ms > GPU_HOLD_MS {
            self.pace = (self.pace * 0.6).max(0.005);
        } else if gpu_ms < GPU_GROW_MS {
            self.pace = (self.pace * 1.15).min(1.0);
        }
        // Shadow rays per pixel follow what last frame actually spent.
        self.run_shadows = kind != 0 && self.still_frames < SHADOW_FRAMES;
        if self.run_shadows && self.timings.light_rays > 0 {
            // The camera's own ray and the shell's now cost nothing here. Counted as the
            // separate pass they were, so the number of samples stays as it was.
            let pixels = self.target.as_ref().map_or(0.0, |t| t.width as f64 * t.height as f64);
            let spent = self.timings.light_rays as f64 * 2.0 + pixels;
            let each = spent / self.shadow_rays as f64;
            if spent > allowance || gpu_ms > GPU_HOLD_MS {
                self.shadow_rays = (self.shadow_rays - 1).max(2);
            } else if spent + each < allowance * 0.9 && gpu_ms < GPU_GROW_MS {
                self.shadow_rays = (self.shadow_rays + 1).min(12);
            }
        }
        let shadow_blend = 1.0 / (self.still_frames.min(SHADOW_FRAMES) + 1) as f32;
        let (grid_total, vertex_total) = (GRID * GRID, tube.lit_vertices);
        // Passes that fit this GPU's measured rays, split between the three jobs.
        let bake_rays = self.ray_capacity * BAKE_SECONDS * BAKE_SHARE;
        let fit = |rays: f64, each: f64, range: (u32, u32)| ((rays / each.max(1.0)) as u32).clamp(range.0, range.1);
        let plane_passes = fit(bake_rays * 0.45, grid_total as f64 * 28.0, PLANE_PASSES);
        let vertex_passes = fit(bake_rays * 0.3, vertex_total as f64 * 12.0, VERTEX_PASSES);
        let lip_passes = fit(bake_rays * 0.25, tube.lip_points as f64 * 120.0, LIP_PASSES);
        let started = *self.bake_start.get_or_insert_with(std::time::Instant::now);
        if started.elapsed().as_secs_f64() > self.bake_limit {
            self.plane_screen.passes = self.plane_screen.passes.max(plane_passes);
            self.vertex_screen.passes = self.vertex_screen.passes.max(vertex_passes);
            self.lip_screen.passes = self.lip_screen.passes.max(lip_passes);
        }
        let screen_rays = frame_rays * BAKE_SHARE;
        self.plane_screen.advance(((screen_rays * 0.6 / 26.0) as u32).max(64), grid_total, plane_passes);
        self.lip_screen.advance(((screen_rays * 0.4 / 114.0) as u32).max(16), tube.lip_points, lip_passes);
        let vertices_ok = self.plane_screen.done(plane_passes);
        self.vertex_screen.advance(if vertices_ok { ((screen_rays / 8.0) as u32).max(64) } else { 0 }, vertex_total, vertex_passes);
        let share = |s: &Slice, p: u32| s.passes.min(p) as f32 / p as f32;
        self.bake = (share(&self.plane_screen, plane_passes) * 0.45 + share(&self.vertex_screen, vertex_passes) * 0.3 + share(&self.lip_screen, lip_passes) * 0.25).min(1.0);
        // Still shading kept: only once everything that shades the room has held still, the
        // light's bake has finished, and the room is averaged over frames (edge smoothing) so
        // there is a kept picture to show. What is seen through frosted plastic keeps its own
        // (`frostHistory`), so those pixels are shaded as before.
        let still_reuse = live.edge_smoothing
            && !self.upscaling
            && self.reuse_still >= STILL_REUSE_FROM
            && self.still_frames >= STILL_REUSE_FROM
            && self.bake >= 0.999;
        self.still_reuse = still_reuse;
        self.half_room = live.half_res_room && !self.upscaling;
        // Boxes where the host says the scene may change: those pixels stay awake.
        self.wake_boxes.retain(|b| b.2 > 0);
        let (mut wake_min, mut wake_max) = (Vec::new(), Vec::new());
        for b in self.wake_boxes.iter_mut().take(4) {
            wake_min.push([b.0[0], b.0[1], b.0[2], 0.0]);
            wake_max.push([b.1[0], b.1[1], b.1[2], 0.0]);
            b.2 -= 1;
        }
        // The magnet: rays only when it moves. The mask keeps its field until degaussed.
        if live.magnet_on {
            self.magnet_left = true;
        }
        // Degaussing has finished and no magnet is left to hold the mask.
        self.clear_magnet = self.was_degaussing && !live.degaussing && !live.magnet_on && self.magnet_left;
        if self.clear_magnet {
            self.magnet_left = false;
        }
        self.was_degaussing = live.degaussing;
        let magnet_active = live.magnet_on || self.magnet_left;
        // A stray field too strong for one straight chord to the mask.
        let strong_field = glam::Vec3::from(live.earth_field).length() > 1.5e-4;
        // Close to the screen. Distance is to the nearest point of the glass.
        let (half_x, half_y) = (t.width() * 0.5, t.height() * 0.5);
        let c = inp.camera.pos;
        let nearest = glam::Vec3::new(c.x.clamp(-half_x, half_x), c.y.clamp(-half_y, half_y), 0.0);
        let px_per_m = f / (c - nearest).length().max(1e-3);
        let meter_near = t.mask_pitch * px_per_m > SHAPE_FROM_TRIAD_PX;
        // Behind the glass's face the phosphor can't be seen, so its shape isn't tracked and the
        // spot isn't thinned, however close the glass is. The camera still meters as before.
        let behind_glass = c.z < 0.0;
        let shape_near = meter_near && !behind_glass;
        // Spot size following the zoom: judged by a triad's size where the camera looks on the
        // screen, or at the nearest point of the glass when it looks away.
        let spot_sigma = if live.spot_follows_zoom && !behind_glass {
            let fwd = (inp.camera.target - c).normalize();
            let d = if fwd.z < -0.3 { (c.z / -fwd.z).max(1e-3) } else { (c - nearest).length().max(1e-3) };
            let triad_px = t.screen_pitch() * f / d;
            let k = ((triad_px.ln() - SPOT_WIDE_TRIAD_PX.ln()) / (SPOT_NARROW_TRIAD_PX.ln() - SPOT_WIDE_TRIAD_PX.ln())).clamp(0.0, 1.0);
            let k = k * k * (3.0 - 2.0 * k);
            live.spot_sigma * SPOT_NARROW_SHARE.powf(k)
        } else {
            live.spot_sigma
        };
        // The part of the screen in view. Only there is the lit shape tracked.
        let shape_box = {
            let fwd = (inp.camera.target - c).normalize();
            let reach = c.z / -fwd.z.min(-1e-3);
            let hit = c + fwd * reach;
            let side = 0.04 + reach.abs() * (inp.camera.fov_y_deg.to_radians() * 0.5).tan() / fwd.z.abs().max(0.25);
            let wide = side * tg.width as f32 / tg.height as f32;
            if fwd.z < -0.3 { [hit.x - wide, hit.y - side, hit.x + wide, hit.y + side] } else { [-9.0, -9.0, 9.0, 9.0] }
        };
        // NTSC Synth's second camera (DECISIONS 299): the lit shape is tracked where either
        // camera looks close up, so the second camera's picture has it too.
        let second_near = self.second.as_ref().and_then(|sv| sv.camera.map(|cam| view_near(t, &cam, sv.target.width, sv.target.height)));
        let (shape_near, shape_box) = match second_near {
            Some((true, b)) if shape_near => (true, [shape_box[0].min(b[0]), shape_box[1].min(b[1]), shape_box[2].max(b[2]), shape_box[3].max(b[3])]),
            Some((true, b)) => (true, b),
            _ => (shape_near, shape_box),
        };
        // Stopped down the way a macro photo is, only as far as what is in view needs,
        // so a bright patch keeps its colour and powder and a dim picture stays lit.
        let macro_share = ((t.mask_pitch * px_per_m - 6.0) / 14.0).clamp(0.0, 1.0);
        let metered = if self.meter > 0.0 { (MACRO_AIM / self.meter).clamp(MACRO_GAIN_MIN, 1.0) } else { 1.0 };
        let wanted = 1.0 + (metered - 1.0) * macro_share * macro_share * (3.0 - 2.0 * macro_share);
        self.macro_gain += (wanted - self.macro_gain) * 0.25;
        let macro_gain = self.macro_gain;
        self.run_magnet = magnet_active;
        self.trace_magnet = live.magnet_on && self.magnet_key != Some(live.magnet_pos);
        if self.trace_magnet {
            self.magnet_key = Some(live.magnet_pos);
        }
        let strength = if live.magnet_on { live.magnet_strength } else { 0.0 };
        let turn_key = [live.magnet_pos[0], live.magnet_pos[1], live.magnet_pos[2], strength];
        if self.turn_key != Some(turn_key) || live.degaussing {
            self.turn_key = Some(turn_key);
            self.turn_frames = TURN_FRAMES;
        }
        self.run_turns = magnet_active && self.turn_frames > 0;
        self.turn_frames = self.turn_frames.saturating_sub(1);
        // Electron scatter is measured only once it is asked for.
        let want_scatter = live.electron_scatter || live.show_scatter;
        // Not paced: one cell at a time would keep a thread busy for minutes, at a far higher
        // cost per frame than finishing it in a second.
        self.scatter.advance(if want_scatter { ((frame_rays * 0.25 / SCATTER_RAYS_PER_CELL) as u32).max(16) } else { 0 }, SCATTER_CELLS, SCATTER_PASSES);
        // Sky light, bounce and reflections for the sun or lamp, after the side each
        // vertex faces is known. These stop too, once measured.
        let ready = kind != 0 && self.vertex_screen.done(vertex_passes);
        let spare = (allowance * 0.5).max(frame_rays * 0.03) * self.pace as f64;
        // Round after round, so the light keeps bouncing between the plane and the set.
        // Each round reads what the last one measured on the other surface.
        let (plane_goal, vertex_goal) = (PLANE_LIGHT_PASSES + LIGHT_ROUND_PASSES * self.light_round, VERTEX_LIGHT_PASSES + LIGHT_ROUND_PASSES * self.light_round);
        self.plane_light.advance(if ready { ((spare / 5.0) as u32).max(64) } else { 0 }, grid_total, plane_goal);
        let bounce = ready && self.plane_light.done(plane_goal);
        self.vertex_light.advance(if bounce { ((spare / 5.0) as u32).max(64) } else { 0 }, vertex_total, vertex_goal);
        if self.vertex_light.done(vertex_goal) && self.light_round + 1 < LIGHT_ROUNDS {
            self.light_round += 1;
        }
        // What the lip sees depends on how wide the plastic spreads a reflection.
        if self.lip_rough != live.bezel_roughness {
            self.lip_rough = live.bezel_roughness;
            self.lip_view = Slice::default();
        }
        // What the lip sees, once its light from the screen is measured.
        let lip_ready = self.lip_screen.done(lip_passes);
        self.lip_view.advance(if lip_ready { ((frame_rays * 0.2 * self.pace as f64 / LIP_VIEW as f64) as u32).max(8) } else { 0 }, tube.lip_points, LIP_VIEW_PASSES);
        // The walls, after the plane they bounce light from, and paced like the rest.
        let walls_due = live.room_walls && vertices_ok;
        self.wall_screen.advance(if walls_due { ((frame_rays * 0.15 * self.pace as f64 / 48.0) as u32).max(32) } else { 0 }, WALL_CELLS, WALL_SCREEN_PASSES);
        self.wall_own.advance(if live.room_walls && bounce { ((spare / 10.0) as u32).max(64) } else { 0 }, WALL_CELLS, WALL_LIGHT_PASSES * (self.light_round + 1));
        // The screen's face picks up what the plane and set have measured so far.
        self.screen_own.advance(if bounce { LIP_NODES } else { 0 }, LIP_NODES, SCREEN_OWN_PASSES);
        // Lamp ripple, averaged across this frame, so slow motion shows the pulse.
        let omega = std::f64::consts::TAU * live.lamp_hz as f64;
        let (t0, t1) = (self.lamp_time, self.lamp_time + inp.dt as f64);
        self.lamp_time = t1 % 1000.0;
        let ripple = if inp.dt > 0.0 { ((omega * t0).cos() - (omega * t1).cos()) / (omega * inp.dt as f64) } else { (omega * t0).sin() };
        let level = match live.room_mode {
            RoomLight::Off => 0.0,
            RoomLight::Sun => live.room_light,
            RoomLight::Lamp => live.room_light * (1.0 + 0.12 * ripple as f32),
        };
        let (sun, sun_power, sun_colour, sky) = daylight(live.day_hour, live.sun_azimuth);
        // Black bodies for the lamp's filament and the sun. Worked out once per light,
        // as the integrals take milliseconds.
        let (floor_table, wall_table) = if live.spectral_table {
            if self.spectral.map_or(true, |t| t.0 != kind) {
                let kelvin = if kind == 2 { 2800.0 } else { 5800.0 };
                self.spectral = Some((kind, spectrum::response(stage::ALBEDO, kelvin), spectrum::response(stage::WALL_ALBEDO, kelvin)));
            }
            self.spectral.map(|t| (t.1, t.2)).unwrap()
        } else {
            (spectrum::Response::plain(stage::ALBEDO), spectrum::Response::plain(stage::WALL_ALBEDO))
        };
        let [box_min, box_max] = tube.bounds;
        let (lamp_pos, lamp_axis) = (tube.stage.lamp_pos, tube.stage.lamp_axis);
        let cal = &crt.cal;
        let sample_period = (1.0 / inp.timing.fs) as f32;
        let count = (inp.samples.len() as u64).min(MAX_SAMPLES) as u32;
        // Beam travel across the screen per sample of the stream clock, for the spot's motion blur.
        let travel = cal.raster_half.0 * 2.0 * live.h_size / (inp.timing.line_scan() * inp.timing.fs) as f32;

        // Lumens per deposit unit, band by band: charge x anode volts x phosphor efficacy.
        const LM_PER_BEAM_WATT: f32 = 35.0;
        let joules = live.peak_current * sample_period * t.anode_kv * 1000.0;
        let lm = self.lum_weights * (3.0 * LM_PER_BEAM_WATT * joules);

        let alpha = -(0.56_f32.powf(live.glass_tint.max(0.01))).ln() / t.glass_thickness;
        let persist = live.persistence.max(0.01);
        // Band: tau1, tau2, share of energy in each.
        let decay = |a: f32, b: f32, w: f32| [a * persist, b * persist, w, 1.0 - w];
        let conv = [live.static_convergence[0], live.static_convergence[1], tube.interior_offset as f32, tube.shell_offset as f32];
        let coat = t.map_half();
        let (outer_kx, outer_ky) = (t.kx() / t.outer_flatness.max(0.2), t.ky() / t.outer_flatness.max(0.2));
        let m = Mat4::from_mat3(self.to_srgb).to_cols_array_2d();

        let g = Globals {
            cam_pos: [inp.camera.pos.x, inp.camera.pos.y, inp.camera.pos.z, f],
            cam_right: [right.x, right.y, right.z, w],
            cam_up: [up.x, up.y, up.z, h],
            cam_fwd: [fwd.x, fwd.y, fwd.z, eye_slot],
            surf: [t.kx(), t.ky(), outer_kx, outer_ky],
            glass: [t.glass_thickness, t.glass_ior, alpha, live.bezel_roughness],
            mask: [t.mask_pitch, t.slot_pitch_y, t.mask_pitch * t.slot_width * 0.5, t.slot_half_height()],
            mask2: [t.q, t.phosphor_depth * 0.5, tube.cols as f32, tube.rows as f32],
            yoke: [cal.yoke.z_c as f32, cal.yoke.w as f32, cal.yoke.k_h as f32, cal.yoke.k_v as f32],
            yoke2: [cal.yoke.z_start() as f32, cal.yoke.z_end() as f32, cal.z_lens as f32, YOKE_STEPS as f32],
            gunx: [cal.guns[0].x as f32, cal.guns[1].x as f32, cal.guns[2].x as f32, 0.0],
            aim: [-t.q, cal.bh_peak, cal.bv_peak, if t.mask == MaskKind::Slot { 1.0 } else { 0.0 }],
            spot: [spot_sigma, live.spot_bloom, live.lens_sigma, live.peak_current],
            focus: [live.focus, live.dynamic_focus, if live.even_columns { 1.0 } else { 0.0 }, self.measure_part as f32],
            motion: [sample_period, travel, live.doming, count as f32],
            frame: [inp.dt, inp.exposure_time, self.frame as f32, (live.xray || live.show_scatter || live.show_magnet || (sound_live && (live.show_ears || live.show_sound || live.show_arrivals || live.show_echo_paths > 0))) as u32 as f32],
            decay_r: decay(0.9e-3, 4.0e-3, 0.97),
            decay_g: decay(0.12e-3, 3.0e-3, 0.93),
            decay_b: decay(0.08e-3, 2.0e-3, 0.96),
            phos: [
                if live.saturation > 0.0 { 90.0 / live.saturation } else { 0.0 },
                0.72,
                // (v0.8.165) the brightness the eye's held light shows at (`slow_look`)
                held_gain,
                0.0,
            ],
            lm: [lm.x, lm.y, lm.z, eye_tau],
            earth: [live.earth_field[0], live.earth_field[1], live.earth_field[2], 0.0],
            room: [1.0, live.reflections, live.exposure, held],
            bezel: [live.bezel_albedo[0], live.bezel_albedo[1], live.bezel_albedo[2], t.phosphor_fill * 0.75],
            conv,
            qgrade: [t.q_grade[0], t.q_grade[1], t.q_grade[2], t.q_grade[3]],
            misc: [t.q_grade[4], live.phosphor_scatter, eye_frames, live.glare],
            eye_w,
            maps: [coat.0, coat.1, live.screen_moire * 0.14, live.screen_wave_keep],
            cab0: tube.cab[0],
            cab1: tube.cab[1],
            cab2: tube.cab[2],
            cab3: tube.cab[3],
            cab4: tube.cab[4],
            feat0: [live.halation as u32 as f32, live.ray_reflection as u32 as f32, room_blend, 0.0],
            feat2: [live.electron_scatter as u32 as f32, shape_near as u32 as f32, macro_gain, live.xray_stops_on_mask as u32 as f32],
            feat3: [live.show_scatter as u32 as f32, if live.haze_calibrated { HAZE_CALIBRATED } else { 1.0 }, self.run_shadows as u32 as f32, live.xray as u32 as f32],
            yoke3: [cal.yoke.wound.is_some() as u32 as f32, t.q_grade[5], t.q_grade[6], t.q_grade[7]],
            yoke4: {
                let a = live.yoke_rotation.to_radians();
                [live.yoke_shift[0], live.yoke_shift[1], a.cos(), a.sin()]
            },
            wind: cal.yoke.wound.unwrap_or([[0.0; 4]; 48]),
            shape_box,
            mag0: [live.magnet_pos[0], live.magnet_pos[1], live.magnet_pos[2], if live.magnet_on { live.magnet_strength } else { 0.0 }],
            mag1: [(magnet_active || strong_field) as u32 as f32, live.degaussing as u32 as f32, live.show_magnet as u32 as f32, if magnet_active { 1.0 + inp.stats.anode_kv / 510.999 } else { 0.0 }],
            pass5: self.scatter.uniform(SCATTER_CELLS),
            pass6: self.screen_own.uniform(LIP_NODES),
            pass7: self.lip_view.uniform(tube.lip_points),
            pass8: self.wall_screen.uniform(WALL_CELLS),
            pass9: self.wall_own.uniform(WALL_CELLS),
            room2: [live.room_walls as u32 as f32, ROOM_HALF, ROOM_HEIGHT, 0.0],
            feat1: [
                jitter[0],
                jitter[1],
                live.edge_smoothing as u32 as f32,
                1.0 + (self.frame & 1) as f32,
            ],
            stage: [tube.stage.y, tube.stage.centre[0], tube.stage.centre[1], live.screen_light],
            albedo: [stage::ALBEDO[0], stage::ALBEDO[1], stage::ALBEDO[2], 0.0],
            pass0: self.plane_screen.uniform(grid_total),
            pass1: self.vertex_screen.uniform(vertex_total),
            pass2: self.plane_light.uniform(grid_total),
            pass3: self.vertex_light.uniform(vertex_total),
            pass4: self.lip_screen.uniform(tube.lip_points),
            light: [kind as f32, level, self.shadow_rays as f32, shadow_blend],
            lamp_pos: [lamp_pos.x, lamp_pos.y, lamp_pos.z, 0.0],
            lamp_axis: [lamp_axis.x, lamp_axis.y, lamp_axis.z, 0.0],
            sun: [sun.x, sun.y, sun.z, sun_power],
            sun_col: [sun_colour.x, sun_colour.y, sun_colour.z, live.screen_no_wide_waves as u32 as f32],
            sky: [sky.x, sky.y, sky.z, live.screen_wave_colour],
            box_min: [box_min[0], box_min[1], box_min[2], 0.0],
            box_max: [box_max[0], box_max[1], box_max[2], 0.0],
            spec_floor: spec_rows(floor_table.screen),
            spec_wall: spec_rows(wall_table.screen),
            own_floor: [floor_table.own[0], floor_table.own[1], floor_table.own[2], 0.0],
            own_wall: [wall_table.own[0], wall_table.own[1], wall_table.own[2], 0.0],
            case_col: [live.case_colour[0], live.case_colour[1], live.case_colour[2], live.case_frost],
            case2: [live.front_frosted as u32 as f32, CASE_HAZE * live.case_frost, self.run_frost as u32 as f32, if self.still_frames >= 32 { 2.0 } else { 1.0 }],
            frost_off: self.target.as_ref().map_or([[0; 4]; 2], |t| t.frost_off),
            frost_slot: {
                let pixels = self.target.as_ref().map_or(0, |t| t.width * t.height);
                let odd = self.frame & 1;
                [odd * pixels * 2, (1 - odd) * pixels * 2, 0, 0]
            },
            prev_pos: self.prev_cam[0],
            prev_right: self.prev_cam[1],
            prev_up: [self.prev_cam[2][0], self.prev_cam[2][1], self.prev_cam[2][2], (self.still_frames > 1) as u32 as f32],
            // The share each new frame takes behind the frost. Moving, all of it.
            prev_fwd: [self.prev_cam[3][0], self.prev_cam[3][1], self.prev_cam[3][2], if self.still_frames > 1 { (1.0 / self.still_frames as f32).max(0.25) } else { 1.0 }],
            screen_edge: [tube.opening[0], tube.opening[1], tube.opening[2], live.screen_edge_glow * SCREEN_EDGE_GLOW],
            sound: self.sound_globals(live, inp, sound_live),
            wave: self.wave_globals(live, inp),
            matte: [live.screen_matte, live.slot_glow, live.screen_exact_coverage as u32 as f32, live.subpixel_layout as f32],
            reuse: [still_reuse as u32 as f32, wake_min.len() as f32, self.half_room as u32 as f32, meter_near as u32 as f32],
            wake_min: std::array::from_fn(|i| wake_min.get(i).copied().unwrap_or([0.0; 4])),
            wake_max: std::array::from_fn(|i| wake_max.get(i).copied().unwrap_or([0.0; 4])),
            upscale,
            button: self.tube.as_ref().map_or([0.0; 4], |t| t.button),
            sound_leak: {
                let b = crt_audio::speaker::shell_leak(live.sound_leak_db);
                [[b[0], b[1], b[2], b[3]], [b[4], b[5], b[6], b[7]]]
            },
            sound_clock: [
                self.sound_clock,
                live.sound_points as u32 | (live.sound_gpu_rest as u32) << 4 | (live.sound_edges as u32) << 5 | (live.sound_reuse as u32) << 8 | (live.sound_leak as u32) << 11 | (self.ears_moving(live, &inp.camera) as u32) << 10 | (live.sound_path_roll as u32) << 9 | ((live.sound_cabinet_pattern && self.cab_ready) as u32) << 6 | (live.sound_oval as u32) << 7 | (live.sound_traced as u32) << 1 | (live.show_arrivals as u32) << 2 | (live.show_sound as u32) << 3,
                live.show_echo_paths,
                if live.sound_exact { live.sound_bounces } else { 0 },
            ],
            to_srgb: m,
        };
        self.uniforms.write(bytes_of(&g));
        // The camera pass's switches as they are this frame, for its specialised pipeline.
        self.spec_key = spec_key_of(&g);
        self.prev_cam = [g.cam_pos, g.cam_right, g.cam_up, g.cam_fwd];

        // NTSC Synth's second camera (DECISIONS 299): the same frame from its place, as a video
        // camera takes it — one field's light gathered (no eye persistence), its own still
        // frames and edge smoothing, no metering or macro stop-down, no debugging views, no
        // upscaling.
        if let Some(sv) = self.second.as_mut() {
            if let Some(cam) = sv.camera {
                let (w2, h2) = (sv.target.width as f32, sv.target.height as f32);
                let (fwd2, right2, up2) = cam.basis();
                let f2 = h2 * 0.5 / (cam.fov_y_deg.to_radians() * 0.5).tan();
                let key2 = cam.key();
                if reset_views || sv.last_camera != Some(key2) {
                    sv.still_frames = 0;
                } else {
                    sv.still_frames += 1;
                }
                sv.last_camera = Some(key2);
                let room_blend2 = if live.edge_smoothing { (1.0 / (sv.still_frames as f32 + 1.0)).max(1.0 / 16.0) } else { 1.0 };
                let jitter2 = if live.edge_smoothing && sv.still_frames > 0 {
                    let i = sv.still_frames % 16 + 1;
                    [radical(i, 2) - 0.5, radical(i, 3) - 0.5]
                } else {
                    [0.0, 0.0]
                };
                // one field's light: the frames of a field, each by the tube time it drew
                let k = ((time_scale - 0.85) / 0.15).clamp(0.0, 1.0);
                let held2 = k * k * (3.0 - 2.0 * k);
                let (eye_w2, eye_n2) = eye_weights(&self.eye_dt, eye_slot as usize, 1.0 / field_rate * time_scale.max(1.0), held2);
                let still_reuse2 = live.edge_smoothing && self.reuse_still >= STILL_REUSE_FROM && sv.still_frames >= STILL_REUSE_FROM && self.bake >= 0.999;
                let mut g2 = g;
                g2.cam_pos = [cam.pos.x, cam.pos.y, cam.pos.z, f2];
                g2.cam_right = [right2.x, right2.y, right2.z, w2];
                g2.cam_up = [up2.x, up2.y, up2.z, h2];
                g2.cam_fwd = [fwd2.x, fwd2.y, fwd2.z, eye_slot];
                g2.lm[3] = (0.5 / field_rate * time_scale).max(1e-6);
                g2.room[3] = held2;
                g2.misc[2] = eye_n2 as f32;
                g2.eye_w = eye_w2;
                // (v0.8.119) The picture is light per second, the screen's as the room's: the
                // window weighs its frames by the tube time they drew and each frame's light is
                // per second of it (`exposure_time`). It holds one field's light per field time
                // whatever the frames drew; the tube camera divides by 1. (v0.8.112–118 it held
                // what the frames drew, ÷ by the drawn time — a frame's light was per display
                // period, so uneven frames still flashed.)
                sv.light_fields = 1.0;
                g2.room[0] = sv.light_fields;
                g2.frame[3] = 0.0;
                g2.feat0[2] = room_blend2;
                g2.feat1[0] = jitter2[0];
                g2.feat1[1] = jitter2[1];
                g2.feat2[2] = 1.0;
                g2.reuse[0] = still_reuse2 as u32 as f32;
                g2.reuse[3] = 0.0;
                g2.case2[3] = if sv.still_frames >= 32 { 2.0 } else { 1.0 };
                // (its own shadow rays: traced while it has just moved, then kept)
                g2.feat3[2] = (g.light[0] != 0.0 && sv.still_frames < SHADOW_FRAMES) as u32 as f32;
                g2.light[3] = 1.0 / (sv.still_frames.min(SHADOW_FRAMES) + 1) as f32;
                g2.frost_off = sv.target.frost_off;
                g2.frost_slot = {
                    let pixels = sv.target.width * sv.target.height;
                    let odd = self.frame & 1;
                    [odd * pixels * 2, (1 - odd) * pixels * 2, 0, 0]
                };
                let pc = sv.prev_cam;
                g2.prev_pos = pc[0];
                g2.prev_right = pc[1];
                g2.prev_up = [pc[2][0], pc[2][1], pc[2][2], (sv.still_frames > 1) as u32 as f32];
                g2.prev_fwd = [pc[3][0], pc[3][1], pc[3][2], if sv.still_frames > 1 { (1.0 / sv.still_frames as f32).max(0.25) } else { 1.0 }];
                g2.upscale = [[0.0; 4]; 5];
                sv.uniforms.write(bytes_of(&g2));
                sv.spec_key = spec_key_of(&g2);
                sv.prev_cam = [g2.cam_pos, g2.cam_right, g2.cam_up, g2.cam_fwd];
            }
        }
        count
    }

    /// Records one tube frame into `cmd`. The caller submits it. Read the
    /// result through `output_view` afterwards; the image stays in GENERAL layout.
    pub fn record(&mut self, gpu: &Gpu, cmd: vk::CommandBuffer, crt: &Crt, inp: &RenderInput) {
        self.record_upscaled(gpu, cmd, crt, inp, None);
    }

    /// As `record`, with the room brought to full size by `upscaler` while `set_room_upscale`
    /// is on. The screen is always drawn at full size.
    pub fn record_upscaled(&mut self, gpu: &Gpu, cmd: vk::CommandBuffer, crt: &Crt, inp: &RenderInput, upscaler: Option<&mut dyn RoomUpscaler>) {
        self.record_frame(gpu, cmd, crt, inp, upscaler, None, None);
    }

    /// As `record_upscaled`, cutting the frame into command buffers of about `SPLIT_MS` of GPU
    /// work each (by last frame's timings), long passes into bands, so another process's GPU
    /// work and presents can run between them. `split` ends the command buffer it is given,
    /// submits it, and returns a new one, begun; the renderer binds its own state again. Without
    /// `split` the whole frame goes into `cmd`.
    pub fn record_frame(
        &mut self,
        gpu: &Gpu,
        cmd: vk::CommandBuffer,
        crt: &Crt,
        inp: &RenderInput,
        mut upscaler: Option<&mut dyn RoomUpscaler>,
        split: Option<&mut dyn FnMut(vk::CommandBuffer) -> vk::CommandBuffer>,
        async_cmd: Option<vk::CommandBuffer>,
    ) -> vk::CommandBuffer {
        let cur = std::cell::Cell::new(cmd);
        self.upscaling = upscaler.is_some() && self.target.as_ref().is_some_and(|t| t.room_size.is_some());
        self.collect_sound();
        let count = self.fill_globals(crt, inp);
        self.samples.write(cast_slice(&inp.samples[..count as usize]));
        self.frame = self.frame.wrapping_add(1);
        let camera_pipe = self.camera_pipeline(gpu);
        let tube = self.tube.as_ref().unwrap();
        let tg = self.target.as_ref().unwrap();
        let d = &gpu.device;
        let groups = |n: u32, size: u32| n.div_ceil(size).max(1);
        unsafe {
            d.cmd_reset_query_pool(cur.get(), self.query, 0, PROF_FIRST + PROF_MAX);
            d.cmd_write_timestamp(cur.get(), vk::PipelineStageFlags::TOP_OF_PIPE, self.query, 0);
            let query = self.query;
            let prof: RefCell<Vec<&'static str>> = RefCell::new(Vec::with_capacity(PROF_MAX as usize));
            // While recording into the second queue's command buffer: its own timestamps, no cuts.
            let on_async = Cell::new(false);
            let async_labels: RefCell<Vec<&'static str>> = RefCell::new(Vec::new());
            let stamp_at = |stage: vk::PipelineStageFlags, label: &'static str| {
                if on_async.get() {
                    let mut l = async_labels.borrow_mut();
                    if (l.len() as u32) < ASYNC_Q - 1 {
                        d.cmd_write_timestamp(cur.get(), stage, query, PROF_FIRST + PROF_MAX + 1 + l.len() as u32);
                        l.push(label);
                    }
                    return;
                }
                let mut prof = prof.borrow_mut();
                if prof.len() < PROF_MAX as usize {
                    d.cmd_write_timestamp(cur.get(), stage, query, PROF_FIRST + prof.len() as u32);
                    prof.push(label);
                }
            };
            let stamp = |label: &'static str| stamp_at(vk::PipelineStageFlags::COMPUTE_SHADER, label);
            d.cmd_fill_buffer(cur.get(), tg.film.buffer, 0, vk::WHOLE_SIZE, 0);
            // (NTSC Synth's second camera's film too; DECISIONS 299)
            let second = self.second.as_ref().filter(|sv| sv.camera.is_some());
            if let Some(sv) = second {
                d.cmd_fill_buffer(cur.get(), sv.target.film.buffer, 0, vk::WHOLE_SIZE, 0);
            }
            d.cmd_fill_buffer(cur.get(), self.map_dep.buffer, 0, vk::WHOLE_SIZE, 0);
            d.cmd_fill_buffer(cur.get(), self.ray_counts.buffer, 0, vk::WHOLE_SIZE, 0);
            d.cmd_bind_descriptor_sets(cur.get(), vk::PipelineBindPoint::COMPUTE, self.layout, 0, &[self.set], &[]);
            let barrier = |_: vk::CommandBuffer| {
                let b = [vk::MemoryBarrier::default()
                    .src_access_mask(vk::AccessFlags::SHADER_WRITE | vk::AccessFlags::TRANSFER_WRITE)
                    .dst_access_mask(vk::AccessFlags::SHADER_READ | vk::AccessFlags::SHADER_WRITE)];
                d.cmd_pipeline_barrier(
                    cur.get(),
                    vk::PipelineStageFlags::COMPUTE_SHADER | vk::PipelineStageFlags::TRANSFER,
                    vk::PipelineStageFlags::COMPUTE_SHADER,
                    vk::DependencyFlags::empty(),
                    &b,
                    &[],
                    &[],
                );
            };
            let stage = vk::PipelineStageFlags::COMPUTE_SHADER;
            // Splitting. Each pass is costed by last frame's timing; a command buffer is closed and
            // submitted before it would pass SPLIT_MS, and a pass longer than that runs in bands.
            let (layout, split_ms) = (self.layout, self.split_ms);
            // The descriptor set bound: the main view's, or the second camera's for its passes.
            let set = Cell::new(self.set);
            let est_of = self.prof_ms.clone();
            let est = |label: &str| est_of.iter().find(|p| p.0 == label).map_or(0.0, |p| p.1);
            let split = RefCell::new(split);
            let splitting = split.borrow().is_some();
            let acc = Cell::new(0.0f32);
            let chunks = Cell::new(1u32);
            let pipe = Cell::new(vk::Pipeline::null());
            let bind = |p: vk::Pipeline| {
                pipe.set(p);
                d.cmd_bind_pipeline(cur.get(), vk::PipelineBindPoint::COMPUTE, p);
            };
            let cut = || {
                let mut f = split.borrow_mut();
                let Some(f) = f.as_mut() else { return };
                if chunks.get() >= SPLIT_MAX {
                    return;
                }
                let next = f(cur.get());
                cur.set(next);
                chunks.set(chunks.get() + 1);
                acc.set(0.0);
                // From the end of the last chunk to the start of this one: other work, or idle.
                stamp_at(vk::PipelineStageFlags::TOP_OF_PIPE, GAP_LABEL);
                d.cmd_bind_descriptor_sets(next, vk::PipelineBindPoint::COMPUTE, layout, 0, &[set.get()], &[]);
                if pipe.get() != vk::Pipeline::null() {
                    d.cmd_bind_pipeline(next, vk::PipelineBindPoint::COMPUTE, pipe.get());
                }
                barrier(next);
            };
            let budget = |ms: f32| {
                if on_async.get() {
                    return;
                }
                if acc.get() > 0.0 && acc.get() + ms > split_ms {
                    cut();
                }
                acc.set(acc.get() + ms);
            };
            let bands = |ms: f32| if splitting { ((ms / split_ms).ceil() as u32).clamp(1, 32) } else { 1 };
            // A one-dimensional pass in chunks of whole groups of 64; push constants mode, first id.
            let chunked = |mode: u32, total: u32, ms: f32| {
                let all = groups(total, 64);
                let per = all.div_ceil(bands(ms));
                let mut g0 = 0;
                while g0 < all {
                    let k = per.min(all - g0);
                    budget(ms * k as f32 / all as f32);
                    d.cmd_push_constants(cur.get(), layout, vk::ShaderStageFlags::COMPUTE, 0, bytes_of(&[mode, g0 * 64]));
                    d.cmd_dispatch(cur.get(), k, 1, 1);
                    g0 += k;
                }
            };
            // A picture pass in bands of rows; push constants mode, first row.
            let banded = |mode: u32, w: u32, h: u32, ms: f32| {
                let rows = h.div_ceil(16);
                let per = rows.div_ceil(bands(ms));
                let mut r = 0;
                while r < rows {
                    let k = per.min(rows - r);
                    budget(ms * k as f32 / rows as f32);
                    d.cmd_push_constants(cur.get(), layout, vk::ShaderStageFlags::COMPUTE, 0, bytes_of(&[mode, r * 16]));
                    d.cmd_dispatch(cur.get(), w.div_ceil(16), k, 1);
                    r += k;
                }
            };
            barrier(cur.get());
            if self.clear_magnet {
                d.cmd_fill_buffer(cur.get(), tube.magnet_r.buffer, 0, vk::WHOLE_SIZE, 0);
                barrier(cur.get());
            }
            if self.run_magnet {
                budget(est("magnet"));
                bind(self.pipes[PIPE_MAGNET]);
                if self.trace_magnet {
                    d.cmd_push_constants(cur.get(), self.layout, vk::ShaderStageFlags::COMPUTE, 0, &0u32.to_ne_bytes());
                    d.cmd_dispatch(cur.get(), groups(MAGNET_CELLS, 64), 1, 1);
                    barrier(cur.get());
                }
                d.cmd_push_constants(cur.get(), self.layout, vk::ShaderStageFlags::COMPUTE, 0, &1u32.to_ne_bytes());
                d.cmd_dispatch(cur.get(), groups(KEPT_CELLS, 64), 1, 1);
                barrier(cur.get());
                if self.run_turns {
                    d.cmd_push_constants(cur.get(), self.layout, vk::ShaderStageFlags::COMPUTE, 0, &3u32.to_ne_bytes());
                    d.cmd_dispatch(cur.get(), groups(tube.dot_count / 3, 64), 1, 1);
                    barrier(cur.get());
                }
                stamp("magnet");
            }
            bind(self.pipes[PIPE_BEAM]);
            chunked(1, count.div_ceil(8) * 3, est("beam: flights"));
            barrier(cur.get());
            stamp("beam: flights");
            chunked(0, count * 3, est("beam: samples"));
            barrier(cur.get());
            stamp("beam: samples");
            if inp.live.show_magnet {
                bind(self.pipes[PIPE_MAGNET]);
                d.cmd_push_constants(cur.get(), self.layout, vk::ShaderStageFlags::COMPUTE, 0, &2u32.to_ne_bytes());
                d.cmd_dispatch(cur.get(), 1, 1, 1);
                barrier(cur.get());
            }
            budget(est("land"));
            bind(self.pipes[PIPE_LAND]);
            d.cmd_dispatch(cur.get(), groups(tube.dot_count, 256), 1, 1);
            barrier(cur.get());
            stamp("land");
            d.cmd_write_timestamp(cur.get(), stage, self.query, 1);

            budget(est("resolve"));
            bind(self.pipes[PIPE_RESOLVE]);
            d.cmd_push_constants(cur.get(), self.layout, vk::ShaderStageFlags::COMPUTE, 0, &0u32.to_ne_bytes());
            d.cmd_dispatch(cur.get(), groups(tube.dot_count, 256), 1, 1);
            barrier(cur.get());
            stamp("resolve");
            budget(est("heat"));
            d.cmd_push_constants(cur.get(), self.layout, vk::ShaderStageFlags::COMPUTE, 0, &1u32.to_ne_bytes());
            d.cmd_dispatch(cur.get(), groups(HEAT_CELLS as u32, 256), 1, 1);
            barrier(cur.get());
            stamp("heat");
            d.cmd_write_timestamp(cur.get(), stage, self.query, 2);

            budget(est("emit"));
            bind(self.pipes[PIPE_EMIT]);
            d.cmd_dispatch(cur.get(), groups(tube.dot_count, 256), 1, 1);
            stamp("emit");
            d.cmd_write_timestamp(cur.get(), stage, self.query, 3);

            // The screen light map feeds every surface, so it always runs.
            budget(est("gather"));
            bind(self.pipes[PIPE_GATHER]);
            d.cmd_push_constants(cur.get(), self.layout, vk::ShaderStageFlags::COMPUTE, 0, &0u32.to_ne_bytes());
            d.cmd_dispatch(cur.get(), groups(MAP_CELLS as u32, 256), 1, 1);
            barrier(cur.get());
            stamp("gather");
            let want_halation = inp.live.halation;
            if want_halation {
                d.cmd_push_constants(cur.get(), self.layout, vk::ShaderStageFlags::COMPUTE, 0, &1u32.to_ne_bytes());
                d.cmd_dispatch(cur.get(), groups(LOW_CELLS as u32, 256), 1, 1);
                barrier(cur.get());
            }
            if want_halation {
                budget(est("halation"));
                bind(self.pipes[PIPE_HALATION]);
                d.cmd_dispatch(cur.get(), groups(HAL_CELLS as u32, 32), 1, 1);
                barrier(cur.get());
                stamp("halation");
            }
            d.cmd_write_timestamp(cur.get(), stage, self.query, 4);
            // Measuring jobs, each only until it is done.
            let jobs = [(0u32, self.plane_screen.count), (1, self.vertex_screen.count), (2, self.plane_light.count), (3, self.vertex_light.count), (5, self.screen_own.count), (6, self.lip_view.count), (7, self.wall_screen.count), (8, self.wall_own.count), (4, self.lip_screen.count)];
            if jobs.iter().any(|j| j.1 > 0) {
                bind(self.pipes[PIPE_STAGE]);
                let each = est("bake jobs") / jobs.iter().filter(|j| j.1 > 0).count() as f32;
                for (mode, count) in jobs {
                    if count > 0 {
                        budget(each);
                        d.cmd_push_constants(cur.get(), self.layout, vk::ShaderStageFlags::COMPUTE, 0, &mode.to_ne_bytes());
                        d.cmd_dispatch(cur.get(), groups(count, 64), 1, 1);
                        barrier(cur.get());
                    }
                }
            }
            stamp("bake jobs");
            // This moment's picture onto what was measured. No rays.
            bind(self.pipes[PIPE_STAGE_LIGHT]);
            for (mode, count) in [(0u32, SCREEN_NODES + LIP_NODES), (3, GROUP_NODES), (5, if inp.live.room_walls { WALL_CELLS } else { 0 }), (6, if inp.live.room_walls { 5 } else { 0 }), (1, GRID * GRID), (7, 1), (2, tube.lit_vertices), (4, tube.lip_points)] {
                let label = ["light: screen nodes", "light: plane", "light: set", "light: coarse nodes", "light: lip", "light: walls", "light: wall means", "light: room lobe"][mode as usize];
                budget(est(label));
                d.cmd_push_constants(cur.get(), self.layout, vk::ShaderStageFlags::COMPUTE, 0, &mode.to_ne_bytes());
                d.cmd_dispatch(cur.get(), groups(count, 64), 1, 1);
                barrier(cur.get());
                stamp(label);
            }
            // Scattered electrons: this frame's picture through what was measured.
            if inp.live.electron_scatter || inp.live.show_scatter {
                bind(self.pipes[PIPE_SCATTER]);
                let (source, spread) = (est("haze: source") / 2.0, est("haze: spread") / 3.0);
                let pass = |mode: u32, count: u32| {
                    if count > 0 {
                        budget(if mode < 2 { source } else { spread });
                        d.cmd_push_constants(cur.get(), self.layout, vk::ShaderStageFlags::COMPUTE, 0, &mode.to_ne_bytes());
                        d.cmd_dispatch(cur.get(), groups(count, 16), 1, 1);
                        barrier(cur.get());
                    }
                };
                pass(0, self.scatter.count);
                pass(1, SCATTER_CELLS);
                stamp("haze: source");
                pass(2, if inp.live.electron_scatter { HAZE_CELLS } else { 0 });
                pass(4, if inp.live.electron_scatter { HAZE_FINE_CELLS } else { 0 });
                pass(3, if inp.live.show_scatter { 288 } else { 0 });
                stamp("haze: spread");
            }
            // Sound in the room. Its paths stay in flight from frame to frame. Nothing else in the
            // frame reads what it writes (but its debugging views), so with a second queue it runs
            // there, beside the frame's other work.
            let sound_views = inp.live.show_ears || inp.live.show_sound || inp.live.show_arrivals || inp.live.show_echo_paths > 0;
            let (main_cmd, main_pipe) = (cur.get(), pipe.get());
            self.async_used = false;
            if inp.live.sound_on && inp.live.sound_playing {
                if let (Some(a), false) = (async_cmd, sound_views) {
                    self.async_used = true;
                    on_async.set(true);
                    cur.set(a);
                    d.cmd_reset_query_pool(a, query, PROF_FIRST + PROF_MAX, ASYNC_Q);
                    d.cmd_write_timestamp(a, vk::PipelineStageFlags::TOP_OF_PIPE, query, PROF_FIRST + PROF_MAX);
                    d.cmd_bind_descriptor_sets(a, vk::PipelineBindPoint::COMPUTE, layout, 0, &[set.get()], &[]);
                }
                bind(self.pipes[PIPE_SOUND]);
                if self.sound_reset {
                    self.sound_reset = false;
                    d.cmd_fill_buffer(cur.get(), self.sound_due.buffer, 0, vk::WHOLE_SIZE, 0);
                    d.cmd_fill_buffer(cur.get(), self.sound_echoes.buffer, 0, 16, 0);
                    d.cmd_fill_buffer(cur.get(), self.sound_ir.buffer, 0, vk::WHOLE_SIZE, 0);
                    d.cmd_fill_buffer(cur.get(), self.rest_mean.buffer, 0, vk::WHOLE_SIZE, 0);
                    d.cmd_fill_buffer(cur.get(), self.sound_kept.buffer, 0, vk::WHOLE_SIZE, 0);
                    self.sound_frames = 0;
                }
                d.cmd_fill_buffer(cur.get(), self.sound_direct.buffer, 0, vk::WHOLE_SIZE, 0);
                barrier(cur.get());
                let each = est("sound rays") / SOUND_PASSES;
                let pass = |mode: u32, count: u32| {
                    budget(each);
                    d.cmd_push_constants(cur.get(), self.layout, vk::ShaderStageFlags::COMPUTE, 0, &mode.to_ne_bytes());
                    d.cmd_dispatch(cur.get(), groups(count, 64), 1, 1);
                    barrier(cur.get());
                };
                pass(0, self.sound_places);
                pass(1, 256);
                pass(3, SOUND_IMAGES + SOUND_POINTS);
                pass(5, SOUND_FIXED_PATHS);
                pass(7, SOUND_EDGES);
                pass(8, SOUND_LEAKS);
                if self.sound_frames + 1 >= self.sound_window {
                    pass(6, SOUND_CELLS);
                }
                pass(4, 4096);
                // The ears, then a spike for each direction of each speaker, then the rays.
                if inp.live.show_sound {
                    pass(2, 1 + SOUND_SPIKES + 2048);
                } else if inp.live.show_arrivals {
                    pass(2, 1 + SOUND_SPIKES);
                } else if inp.live.show_ears || inp.live.show_echo_paths > 0 {
                    pass(2, 1);
                }
                stamp("sound rays");
                if self.head_loaded.is_some() {
                    budget(est("sound head filter"));
                    bind(self.pipes[PIPE_ARRIVE]);
                    // A slow GPU gets a new set half as often, for half the work each frame.
                    let filter_ms = self.prof_ms.iter().find(|p| p.0 == "sound head filter").map_or(0.0, |p| p.1);
                    if self.early_frames == 0 {
                        let frames = self.frames_in(EARLY_SECONDS).max(EARLY_FRAMES);
                        self.early_spread = if filter_ms * (self.early_spread as f32 / frames as f32) > 2.0 { 2 * frames } else { frames };
                    }
                    let slice = self.early_frames | self.early_spread << 8;
                    d.cmd_push_constants(cur.get(), self.layout, vk::ShaderStageFlags::COMPUTE, 0, &slice.to_ne_bytes());
                    d.cmd_dispatch(cur.get(), SOUND_SLOTS.div_ceil(32), 1, 1);
                    barrier(cur.get());
                    self.early_frames += 1;
                    if self.early_frames >= self.early_spread {
                        self.early_frames = 0;
                        let copy = [vk::BufferCopy::default().size(self.early_ir.size)];
                        d.cmd_copy_buffer(cur.get(), self.early_ir.buffer, self.early_read.buffer, &copy);
                        d.cmd_fill_buffer(cur.get(), self.early_ir.buffer, 0, vk::WHOLE_SIZE, 0);
                        barrier(cur.get());
                        self.early_ready = true;
                    }
                    stamp("sound head filter");
                }
                if inp.live.sound_wave && self.wave_steps > 0 {
                    bind(self.pipes[PIPE_WAVE]);
                    if std::mem::take(&mut self.wave_clear) {
                        d.cmd_fill_buffer(cur.get(), self.wave_field.buffer, 0, vk::WHOLE_SIZE, 0);
                        d.cmd_fill_buffer(cur.get(), self.wave_low.buffer, 0, vk::WHOLE_SIZE, 0);
                        d.cmd_fill_buffer(cur.get(), self.wave_chan.buffer, 0, vk::WHOLE_SIZE, 0);
                        barrier(cur.get());
                    }
                    let (nx, ny, nz) = self.wave_size();
                    let each = est("wave solver") / self.wave_steps as f32;
                    for step in 0..self.wave_steps {
                        budget(each);
                        let mode = step << 1 | self.wave_turn;
                        self.wave_turn ^= 1;
                        d.cmd_push_constants(cur.get(), self.layout, vk::ShaderStageFlags::COMPUTE, 0, &mode.to_ne_bytes());
                        d.cmd_dispatch(cur.get(), nx.div_ceil(8), ny.div_ceil(4), nz.div_ceil(8));
                        barrier(cur.get());
                    }
                    if self.wave_listening(inp.live) {
                        bind(self.pipes[PIPE_WAVE_EARS]);
                        d.cmd_push_constants(cur.get(), self.layout, vk::ShaderStageFlags::COMPUTE, 0, &self.wave_steps.to_ne_bytes());
                        d.cmd_dispatch(cur.get(), (self.wave_steps * 2).div_ceil(32), 1, 1);
                        barrier(cur.get());
                        self.wave_ring = (self.wave_ring + self.wave_steps) % crt_audio::solver_ears::RING as u32;
                    }
                    self.wave_ran = self.wave_steps;
                    self.wave_steps = 0;
                    stamp("wave solver");
                }
                self.sound_frames += 1;
                if self.sound_frames >= self.sound_window {
                    let copy = [vk::BufferCopy::default().size(self.sound_ir.size)];
                    d.cmd_copy_buffer(cur.get(), self.sound_ir.buffer, self.sound_read.buffer, &copy);
                    if self.sound_list {
                        let copy = [vk::BufferCopy::default().size(self.sound_images_read.size)];
                        d.cmd_copy_buffer(cur.get(), self.sound_images.buffer, self.sound_images_read.buffer, &copy);
                    }
                    let copy = [vk::BufferCopy::default().size(self.sound_echoes.size)];
                    d.cmd_copy_buffer(cur.get(), self.sound_echoes.buffer, self.sound_echo_read.buffer, &copy);
                    d.cmd_fill_buffer(cur.get(), self.sound_echoes.buffer, 0, 16, 0);
                    d.cmd_fill_buffer(cur.get(), self.sound_ir.buffer, 0, vk::WHOLE_SIZE, 0);
                    barrier(cur.get());
                    self.sound_copied = self.sound_frames;
                    self.sound_frames = 0;
                }
                if on_async.get() {
                    // What the CPU reads back is ready for it when the frame's fence is.
                    let mem = [vk::MemoryBarrier::default().src_access_mask(vk::AccessFlags::MEMORY_WRITE).dst_access_mask(vk::AccessFlags::HOST_READ)];
                    d.cmd_pipeline_barrier(cur.get(), vk::PipelineStageFlags::ALL_COMMANDS, vk::PipelineStageFlags::HOST, vk::DependencyFlags::empty(), &mem, &[], &[]);
                    on_async.set(false);
                    cur.set(main_cmd);
                    pipe.set(main_pipe);
                }
            }
            d.cmd_write_timestamp(cur.get(), stage, self.query, 5);
            bind(camera_pipe);
            // Room upscaled: the room at render size, then the upscaler, then the picture pass.
            // When the upscaler fails, the picture pass shades the room itself this frame (mode 3).
            let mut picture_mode = 0u32;
            if let (true, Some((rw, rh)), Some(up)) = (self.upscaling, tg.room_size, upscaler.as_deref_mut()) {
                banded(2, rw, rh, est("camera: room"));
                barrier(cur.get());
                stamp("camera: room");
                budget(est("upscale"));
                let frame = UpscaleFrame { color: &tg.room_in, depth: &tg.room_depth, motion: &tg.room_motion, output: &tg.room_out, camera: self.upscale_cam };
                if !up.upscale(cur.get(), &frame) {
                    self.upscale_reset = true;
                    picture_mode = 3;
                }
                // The upscaler leaves its own bindings behind.
                d.cmd_bind_descriptor_sets(cur.get(), vk::PipelineBindPoint::COMPUTE, self.layout, 0, &[self.set], &[]);
                bind(camera_pipe);
                barrier(cur.get());
                stamp("upscale");
            }
            // Room at half resolution: first the room is shaded once per two by two pixels,
            // then the full pass takes it where a pixel sees the same surface.
            if self.half_room {
                banded(1, tg.width.div_ceil(2), tg.height.div_ceil(2), est("camera: half room"));
                barrier(cur.get());
                stamp("camera: half room");
            }
            banded(picture_mode, tg.width, tg.height, est("camera"));
            barrier(cur.get());
            stamp("camera");
            if self.run_frost {
                bind(self.pipes[PIPE_FROST]);
                let each = est("frost") / FROST_LEVELS as f32;
                let pass = |p: GlarePush, w: u32, h: u32| {
                    budget(each);
                    d.cmd_push_constants(cur.get(), self.layout, vk::ShaderStageFlags::COMPUTE, 0, bytes_of(&p));
                    d.cmd_dispatch(cur.get(), w.div_ceil(16), h.div_ceil(16), 1);
                    barrier(cur.get());
                };
                let lv = &tg.frost_levels;
                for k in 1..FROST_LEVELS {
                    let (s, t) = (lv[k - 1], lv[k]);
                    pass(GlarePush { mode: 0, src: s.2, dst: t.2, sw: s.0, sh: s.1, dw: t.0, dh: t.1, amount: 0.0 }, t.0, t.1);
                }
                pass(GlarePush { mode: 1, src: 0, dst: 0, sw: 0, sh: 0, dw: tg.width, dh: tg.height, amount: 0.0 }, tg.width, tg.height);
                stamp("frost");
            }

            // Glare pyramid: down through the levels, up again with each wider
            // level adding on, then back onto the sharp picture.
            bind(self.pipes[PIPE_GLARE]);
            let each = est("glare") / (2 * GLARE_LEVELS - 2) as f32;
            let glare = |p: GlarePush, w: u32, h: u32| {
                budget(each);
                d.cmd_push_constants(cur.get(), self.layout, vk::ShaderStageFlags::COMPUTE, 0, bytes_of(&p));
                d.cmd_dispatch(cur.get(), w.div_ceil(16), h.div_ceil(16), 1);
                barrier(cur.get());
            };
            let lv = &tg.levels;
            for k in 1..GLARE_LEVELS {
                let (s, t) = (lv[k - 1], lv[k]);
                glare(GlarePush { mode: 0, src: s.2, dst: t.2, sw: s.0, sh: s.1, dw: t.0, dh: t.1, amount: 0.0 }, t.0, t.1);
            }
            for k in (1..GLARE_LEVELS - 1).rev() {
                let (s, t) = (lv[k + 1], lv[k]);
                glare(GlarePush { mode: 1, src: s.2, dst: t.2, sw: s.0, sh: s.1, dw: t.0, dh: t.1, amount: 0.72 }, t.0, t.1);
            }
            let (s, t) = (lv[1], lv[0]);
            glare(GlarePush { mode: 2, src: s.2, dst: t.2, sw: s.0, sh: s.1, dw: t.0, dh: t.1, amount: inp.live.glare }, t.0, t.1);
            stamp("glare");
            d.cmd_write_timestamp(cur.get(), vk::PipelineStageFlags::BOTTOM_OF_PIPE, self.query, 6);

            // NTSC Synth's second camera (DECISIONS 299): the same tube light from its place. Its
            // emit puts the phosphors' light on its film (the per-slot records the main view's
            // camera pass has already read are written again for it), then its camera, frost
            // and glare passes, all through its own descriptor set. After the frame's last
            // timestamp, so the CRT's own timings stay the main view's; its passes are in the
            // profile as "camera 2".
            if let Some(sv) = second {
                let t2 = &sv.target;
                set.set(sv.set);
                d.cmd_bind_descriptor_sets(cur.get(), vk::PipelineBindPoint::COMPUTE, layout, 0, &[sv.set], &[]);
                budget(est("camera 2: emit"));
                bind(self.pipes[PIPE_EMIT]);
                d.cmd_dispatch(cur.get(), groups(tube.dot_count, 256), 1, 1);
                barrier(cur.get());
                stamp("camera 2: emit");
                // (the main view's specialised pipeline when the switches agree, else the general one)
                bind(if sv.spec_key == self.spec_key { camera_pipe } else { self.pipes[PIPE_CAMERA] });
                if self.half_room {
                    banded(1, t2.width.div_ceil(2), t2.height.div_ceil(2), est("camera 2: half room"));
                    barrier(cur.get());
                    stamp("camera 2: half room");
                }
                banded(0, t2.width, t2.height, est("camera 2"));
                barrier(cur.get());
                stamp("camera 2");
                let push = |p: GlarePush, w: u32, h: u32, ms: f32| {
                    budget(ms);
                    d.cmd_push_constants(cur.get(), layout, vk::ShaderStageFlags::COMPUTE, 0, bytes_of(&p));
                    d.cmd_dispatch(cur.get(), w.div_ceil(16), h.div_ceil(16), 1);
                    barrier(cur.get());
                };
                if self.run_frost {
                    bind(self.pipes[PIPE_FROST]);
                    let each = est("camera 2: frost") / FROST_LEVELS as f32;
                    let lv = &t2.frost_levels;
                    for k in 1..FROST_LEVELS {
                        let (s, t) = (lv[k - 1], lv[k]);
                        push(GlarePush { mode: 0, src: s.2, dst: t.2, sw: s.0, sh: s.1, dw: t.0, dh: t.1, amount: 0.0 }, t.0, t.1, each);
                    }
                    push(GlarePush { mode: 1, src: 0, dst: 0, sw: 0, sh: 0, dw: t2.width, dh: t2.height, amount: 0.0 }, t2.width, t2.height, each);
                    stamp("camera 2: frost");
                }
                bind(self.pipes[PIPE_GLARE]);
                let each = est("camera 2: glare") / (2 * GLARE_LEVELS - 2) as f32;
                let lv = &t2.levels;
                for k in 1..GLARE_LEVELS {
                    let (s, t) = (lv[k - 1], lv[k]);
                    push(GlarePush { mode: 0, src: s.2, dst: t.2, sw: s.0, sh: s.1, dw: t.0, dh: t.1, amount: 0.0 }, t.0, t.1, each);
                }
                for k in (1..GLARE_LEVELS - 1).rev() {
                    let (s, t) = (lv[k + 1], lv[k]);
                    push(GlarePush { mode: 1, src: s.2, dst: t.2, sw: s.0, sh: s.1, dw: t.0, dh: t.1, amount: 0.72 }, t.0, t.1, each);
                }
                let (s, t) = (lv[1], lv[0]);
                push(GlarePush { mode: 2, src: s.2, dst: t.2, sw: s.0, sh: s.1, dw: t.0, dh: t.1, amount: inp.live.glare }, t.0, t.1, each);
                stamp("camera 2: glare");
            }
            self.prof_labels = prof.into_inner();
            self.async_labels = async_labels.into_inner();
            self.chunks = chunks.get();
        }
        cur.get()
    }

    fn write_tlas(&self, gpu: &Gpu, handle: vk::AccelerationStructureKHR) {
        for set in std::iter::once(self.set).chain(self.second.as_ref().map(|sv| sv.set)) {
            let handles = [handle];
            let mut info = vk::WriteDescriptorSetAccelerationStructureKHR::default().acceleration_structures(&handles);
            let mut w = vk::WriteDescriptorSet::default()
                .dst_set(set)
                .dst_binding(1)
                .descriptor_type(vk::DescriptorType::ACCELERATION_STRUCTURE_KHR)
                .push_next(&mut info);
            w.descriptor_count = 1;
            unsafe { gpu.device.update_descriptor_sets(&[w], &[]) };
        }
    }

    /// Makes the front panel see-through or solid. Call between frames. Only the top of the
    /// acceleration structure changes, so this is quick.
    pub fn set_front_clear(&mut self, gpu: &Gpu, on: bool) {
        if self.front_clear == on {
            return;
        }
        self.front_clear = on;
        let Some(t) = self.tube.as_mut() else { return };
        unsafe {
            let _ = gpu.device.device_wait_idle();
            let fresh = build_tlas(gpu, &t.accels, on);
            let old = std::mem::replace(&mut t.tlas, fresh);
            gpu.accel.destroy_acceleration_structure(old.handle, None);
            old.buf.destroy(gpu);
        }
        let handle = self.tube.as_ref().unwrap().tlas.handle;
        self.write_tlas(gpu, handle);
    }

    /// Time of each GPU step, in ms, smoothed, in the order they run.
    pub fn profile(&self) -> &[(&'static str, f32)] {
        &self.prof_ms
    }

    /// The camera pass's pipeline for this frame's switches: a specialised one when it is ready,
    /// the generic one meanwhile, while the specialised one compiles on a lowest-priority thread.
    fn camera_pipeline(&mut self, gpu: &Gpu) -> vk::Pipeline {
        if self.spec_compiling.as_ref().is_some_and(|c| c.1.is_finished()) {
            let (key, job) = self.spec_compiling.take().unwrap();
            let p = job.join().unwrap();
            if self.spec.len() >= SPEC_KEEP {
                // A host may still have frames in flight that use it: destroyed a few frames on.
                let (_, old) = self.spec.remove(0);
                self.spec_retired.push((self.frame, old));
            }
            self.spec.push((key, p));
        }
        let frame = self.frame;
        self.spec_retired.retain(|&(at, p)| {
            let done = frame.wrapping_sub(at) > 4;
            if done {
                unsafe { gpu.device.destroy_pipeline(p, None) };
            }
            !done
        });
        let key = self.spec_key;
        if let Some(p) = self.spec.iter().find(|s| s.0 == key) {
            return p.1;
        }
        if self.spec_compiling.is_none() {
            let (device, layout) = (gpu.device.clone(), self.layout);
            let job = crate::os::spawn("crt camera variant", crate::os::Priority::Lowest, move || unsafe {
                let words = ash::util::read_spv(&mut std::io::Cursor::new(spv!("camera"))).unwrap();
                let m = device.create_shader_module(&vk::ShaderModuleCreateInfo::default().code(&words), None).unwrap();
                let values: Vec<i32> = std::iter::once(1).chain(key.0).collect();
                let entries: Vec<vk::SpecializationMapEntry> = (0..values.len() as u32).map(|i| vk::SpecializationMapEntry { constant_id: i, offset: i * 4, size: 4 }).collect();
                let spec = vk::SpecializationInfo::default().map_entries(&entries).data(bytemuck::cast_slice(&values));
                let info = vk::ComputePipelineCreateInfo::default()
                    .layout(layout)
                    .stage(vk::PipelineShaderStageCreateInfo::default().stage(vk::ShaderStageFlags::COMPUTE).module(m).name(c"main").specialization_info(&spec));
                let p = device.create_compute_pipelines(vk::PipelineCache::null(), &[info], None).map_err(|e| e.1).unwrap()[0];
                device.destroy_shader_module(m, None);
                p
            });
            self.spec_compiling = Some((key, job));
        }
        self.pipes[PIPE_CAMERA]
    }

    /// GPU work per command buffer when `record_frame` splits the frame, ms (0.25 to 4; 1.5 by
    /// default). Smaller pieces let other processes' GPU work in sooner. The picture is the same.
    pub fn set_split_ms(&mut self, ms: f32) {
        self.split_ms = ms.clamp(0.25, 4.0);
    }

    /// The last timed frame, unsmoothed, pass by pass; a banded pass is one entry.
    pub fn frame_profile(&self) -> &[(&'static str, f32)] {
        &self.frame_ms
    }

    /// GPU work in each command buffer of the last timed frame, ms. One entry when not split.
    pub fn chunk_times(&self) -> &[f32] {
        &self.chunk_ms
    }

    /// The last timed frame from its first GPU timestamp to its last, gaps between
    /// submissions included, ms.
    pub fn gpu_span_ms(&self) -> f32 {
        self.span_ms
    }

    /// Whether the last recorded frame put the room's sound into the second queue's command
    /// buffer, which must then be submitted, and waited for before the frame's last submission.
    pub fn async_used(&self) -> bool {
        self.async_used
    }

    /// GPU time of the last timed frame's work on the second queue, ms (not in `chunk_times`).
    pub fn async_ms(&self) -> f32 {
        self.async_ms
    }

    /// Command buffers the last recorded frame used.
    pub fn chunks(&self) -> u32 {
        self.chunks
    }

    /// Reads the GPU timers of the last finished frame.
    /// Reads what last frame's sound pass finished.
    fn collect_sound(&mut self) {
        self.wave_heard.clear();
        if self.wave_ran > 0 {
            let n = self.wave_ran as usize;
            let raw = unsafe { std::slice::from_raw_parts(self.wave_out.mapped as *const [f32; 2], n) };
            self.wave_heard.extend_from_slice(raw);
            self.wave_ran = 0;
        }
        let words = self.sound_direct.mapped as *const u32;
        for (p, pair) in self.sound_open.iter_mut().enumerate() {
            for (b, v) in pair.iter_mut().enumerate() {
                *v = unsafe { *words.add(p * 8 + b) } as f32 / 8.0;
            }
        }
        if std::mem::take(&mut self.early_ready) {
            let raw = unsafe { std::slice::from_raw_parts(self.early_read.mapped as *const i32, EARLY_LEN * 4) };
            self.early_out = Some(raw.iter().map(|v| *v as f32 / EARLY_SCALE).collect());
        }
        if self.sound_copied > 0 {
            let raw = unsafe { std::slice::from_raw_parts(self.sound_images_read.mapped as *const f32, if self.sound_list { SOUND_LISTED as usize * 12 } else { 0 }) };
            self.sound_exact.clear();
            for (i, r) in raw.chunks_exact(12).enumerate() {
                if r[3] > 0.0 {
                    // Which room of mirror images this is gives the number of bounces.
                    let images = SOUND_IMAGES as usize;
                    let k = i % (images / 2);
                    let across = |n: usize| (n as i32 - 3).unsigned_abs();
                    let up = ((k / 7) % 23) as i32 - 11;
                    self.sound_exact.push(crt_audio::ir::Arrival {
                        speaker: if i < images {
                            i / (images / 2)
                        } else if i < images + SOUND_POINTS as usize {
                            (i - images) / (SOUND_POINTS as usize / 2)
                        } else {
                            (i - images - SOUND_POINTS as usize) / (SOUND_FIXED as usize / 2)
                        },
                        direction: [r[0], r[1], r[2]],
                        metres: r[3],
                        energy: [r[4], r[5], r[6], r[7], r[8], r[9], r[10], r[11]],
                        bounces: if i < images {
                            (across(k % 7) + across(k / 161) + up.unsigned_abs()) as u8
                        } else if i < images + SOUND_POINTS as usize {
                            crt_audio::ir::SCATTER_POINT
                        } else {
                            crt_audio::ir::SCATTER_PATH
                        },
                    });
                }
            }
            let all = unsafe { std::slice::from_raw_parts(self.sound_read.mapped as *const u32, SOUND_IR_WORDS as usize) };
            let words = self.sound_echo_read.mapped as *const u32;
            let count = (unsafe { *words } as usize).min(SOUND_ECHOES);
            let raw = unsafe { std::slice::from_raw_parts((self.sound_echo_read.mapped as *const f32).add(4), count * 12) };
            let echoes = raw
                .chunks_exact(12)
                .map(|r| {
                    let right = r[3] >= 1000.0;
                    crt_audio::ir::Arrival {
                        speaker: right as usize,
                        direction: [r[0], r[1], r[2]],
                        metres: if right { r[3] - 1000.0 } else { r[3] },
                        energy: [r[4], r[5], r[6], r[7], r[8], r[9], r[10], r[11]],
                        bounces: 0,
                    }
                })
                .collect();
            self.sound_out = Some(SoundReading { field: all.to_vec(), echoes, frames: self.sound_copied, arrivals: self.sound_exact.clone() });
            self.sound_copied = 0;
        }
    }

    /// The latest echogram, once per reading.
    /// The room the sound is in, as low and high corners. The walls may be off.
    fn room_box(&self) -> Option<([f32; 3], [f32; 3])> {
        self.tube.as_ref().map(|t| {
            let (cx, cz) = (t.stage.centre[0], t.stage.centre[1]);
            ([cx - ROOM_HALF, t.stage.y, cz - ROOM_HALF], [cx + ROOM_HALF, t.stage.y + ROOM_HEIGHT, cz + ROOM_HALF])
        })
    }

    /// Metres of travel the sound is held behind or ahead of the true distance, for
    /// `Listening::offset`. Direction and level follow the camera at once. Only the time the sound
    /// takes to arrive changes slowly, because that is what a camera's speed turns into a bend
    /// in pitch. Every early arrival shifts by the same amount, so the echoes keep their true
    /// spacing from the direct sound.
    pub fn sound_offset(&self) -> f32 {
        self.travel_used - self.travel_true
    }

    /// Frames in this much time at the present frame rate. Sound work goes by time, not by
    /// frames, or a high frame rate would only mean more of it for the CPU.
    fn frames_in(&self, seconds: f32) -> u32 {
        (seconds / self.frame_dt.max(1e-3)).round().clamp(1.0, 60.0) as u32
    }

    /// Moves the slow parts of the sound on by one frame: the solver's ears, whose bass can't
    /// be placed by ear anyway, and the sound's travel time.
    fn glide_ears(&mut self, live: &LiveParams, camera: &Camera, dt: f32) {
        let goal = self.sound_listener(live, camera).centre;
        let limit = live.sound_ear_speed.max(0.05);
        if let Some(speakers) = self.speakers() {
            let far = |s: [f32; 3]| (0..3).map(|k| (s[k] - goal[k]).powi(2)).sum::<f32>().sqrt();
            self.travel_true = 0.5 * (far(speakers[0]) + far(speakers[1]));
            if self.ear_place.is_none() {
                self.travel_used = self.travel_true;
            }
            let want = ((self.travel_true - self.travel_used) / 0.25).clamp(-limit, limit);
            self.travel_speed += (want - self.travel_speed) * (1.0 - (-dt / 0.12).exp());
            self.travel_used += self.travel_speed * dt;
        }
        let Some(place) = self.ear_place else {
            self.ear_place = Some(goal);
            return;
        };
        let to = [0, 1, 2].map(|k| goal[k] - place[k]);
        let far = (to[0] * to[0] + to[1] * to[1] + to[2] * to[2]).sqrt();
        // Slows down over the last quarter of a second, and takes a moment to get going.
        let speed = (far / 0.25).min(limit);
        let share = 1.0 - (-dt / 0.12).exp();
        let mut v = self.ear_speed;
        let mut p = place;
        for k in 0..3 {
            let want = if far > 1e-5 { to[k] / far * speed } else { 0.0 };
            v[k] += (want - v[k]) * share;
            p[k] += v[k] * dt;
        }
        self.ear_speed = v;
        self.ear_place = Some(p);
    }

    /// The listener. The camera can pull back through the walls, but ears can't leave the room:
    /// they stop just inside it, or no sound could find them there.
    pub fn sound_listener(&self, live: &LiveParams, camera: &Camera) -> crt_audio::head::Head {
        let mut head = sound_head(live, camera);
        if let Some((low, high)) = self.room_box() {
            const INSIDE: f32 = 0.1;
            head.centre[1] = head.centre[1].max(low[1] + INSIDE);
            if live.room_walls {
                head.centre[1] = head.centre[1].min(high[1] - INSIDE);
                for k in [0, 2] {
                    head.centre[k] = head.centre[k].clamp(low[k] + INSIDE, high[k] - INSIDE);
                }
            }
        }
        head
    }

    /// Loads a head's filters for the GPU. Slow: only when the head or the output rate changes.
    pub fn sound_load_head(&mut self, gpu: &Gpu, heads: &crt_audio::hrtf::Heads, set: usize, rate: f32) {
        if self.head_loaded == Some((set, rate.to_bits())) {
            return;
        }
        let (table, lookup) = heads.filter_table(set, rate);
        let storage = vk::BufferUsageFlags::STORAGE_BUFFER;
        for (data, target) in [(bytemuck::cast_slice::<f32, u8>(&table), &self.head_table), (bytemuck::cast_slice::<u32, u8>(&lookup), &self.head_lookup)] {
            let staging = Buf::new(gpu, data.len() as u64, storage | vk::BufferUsageFlags::TRANSFER_SRC, true);
            unsafe { std::ptr::copy_nonoverlapping(data.as_ptr(), staging.mapped, data.len()) };
            gpu.one_shot(|cmd| unsafe {
                let copy = [vk::BufferCopy::default().size(data.len() as u64)];
                gpu.device.cmd_copy_buffer(cmd, staging.buffer, target.buffer, &copy);
            });
            staging.destroy(gpu);
        }
        self.head_loaded = Some((set, rate.to_bits()));
        self.head_lead = heads.lead;
        self.head_rate = rate;
    }

    /// Solves the cabinet's pattern, once. A short pulse on a fine grid: well under a second.
    pub fn sound_load_cabinet(&mut self, gpu: &Gpu) {
        if self.cab_ready {
            return;
        }
        let Some(t) = &self.tube else { return };
        let (low, high) = (t.set_box[0], t.set_box[1]);
        let centre = [0, 1, 2].map(|k| 0.5 * (low[k] + high[k]));
        let at = |v: f32, k: usize| (((v - centre[k]) / CAB_CELL).round() as i32) + CAB_SIZE[k] as i32 / 2;
        let lo = [0, 1, 2].map(|k| at(low[k], k));
        let hi = [0, 1, 2].map(|k| at(high[k], k));
        // The left speaker, in the first air in front of the box.
        let speaker = self.speakers().map_or([0.0; 3], |s| s[0]);
        let s = [at(speaker[0], 0), at(speaker[1], 1), hi[2]];
        let source = s[0] + CAB_SIZE[0] as i32 * (s[1] + CAB_SIZE[1] as i32 * s[2]);
        let (nx, ny, nz) = (CAB_SIZE[0].div_ceil(8), CAB_SIZE[1].div_ceil(4), CAB_SIZE[2].div_ceil(8));
        let steps = crt_audio::speaker::PATTERN_STEPS;
        gpu.one_shot(|cmd| unsafe {
            let d = &gpu.device;
            d.cmd_bind_descriptor_sets(cmd, vk::PipelineBindPoint::COMPUTE, self.layout, 0, &[self.set], &[]);
            d.cmd_bind_pipeline(cmd, vk::PipelineBindPoint::COMPUTE, self.pipes[PIPE_CABINET]);
            d.cmd_fill_buffer(cmd, self.cab_field.buffer, 0, vk::WHOLE_SIZE, 0);
            let b = [vk::MemoryBarrier::default().src_access_mask(vk::AccessFlags::SHADER_WRITE | vk::AccessFlags::TRANSFER_WRITE).dst_access_mask(vk::AccessFlags::SHADER_READ | vk::AccessFlags::SHADER_WRITE)];
            for step in 0..steps as i32 {
                d.cmd_pipeline_barrier(cmd, vk::PipelineStageFlags::COMPUTE_SHADER | vk::PipelineStageFlags::TRANSFER, vk::PipelineStageFlags::COMPUTE_SHADER, vk::DependencyFlags::empty(), &b, &[], &[]);
                let push = [lo[0], lo[1], lo[2], step, hi[0], hi[1], hi[2], source];
                d.cmd_push_constants(cmd, self.layout, vk::ShaderStageFlags::COMPUTE, 0, bytemuck::cast_slice(&push));
                d.cmd_dispatch(cmd, nx, ny, nz);
            }
        });
        let count = crt_audio::speaker::PATTERN_ROWS * crt_audio::speaker::PATTERN_ROUND;
        let heard = unsafe { std::slice::from_raw_parts(self.cab_out.mapped as *const f32, steps * count) };
        let pattern = crt_audio::speaker::cabinet_pattern(heard, steps);
        if std::env::var("CRT_PATTERN").is_ok() {
            for row in 0..crt_audio::speaker::PATTERN_ROWS {
                println!("pattern row {row}: 500 Hz {:.1} dB, 1 kHz {:.1} dB", 10.0 * pattern[row * crt_audio::speaker::PATTERN_ROUND][3].log10(), 10.0 * pattern[row * crt_audio::speaker::PATTERN_ROUND][4].log10());
            }
        }
        unsafe { std::ptr::copy_nonoverlapping(pattern.as_ptr() as *const f32, self.cab_pattern.mapped as *mut f32, count * 8) };
        self.cab_ready = true;
    }

    /// A new set of early responses from the GPU, four in a row, when there is one.
    pub fn take_early(&mut self) -> Option<Vec<f32>> {
        self.early_out.take()
    }

    /// Makes the filters from the solver's sphere to the ears, if the head or grid changed. This
    /// takes a tenth of a second, so it happens beside the render thread, and meanwhile the solver
    /// is heard by its plain ears.
    pub fn wave_load_ears(&mut self, heads: &std::sync::Arc<crt_audio::hrtf::Heads>, set: usize, rate: f32) {
        if let Some((want, ready)) = &self.wave_making {
            let Ok(filters) = ready.try_recv() else { return };
            unsafe { std::ptr::copy_nonoverlapping(filters.as_ptr(), self.wave_filter.mapped as *mut f32, filters.len()) };
            self.wave_filtered = Some(*want);
            self.wave_making = None;
        }
        if self.wave_filtered == Some((set, self.wave_grid)) || self.wave_dt <= 0.0 {
            return;
        }
        let (send, ready) = std::sync::mpsc::channel();
        let (heads, step_rate) = (heads.clone(), 1.0 / self.wave_dt);
        crate::os::spawn("crt ear filters", crate::os::Priority::BelowNormal, move || {
            let _ = send.send(crt_audio::solver_ears::filters(&heads, set, rate, step_rate));
        });
        self.wave_making = Some(((set, self.wave_grid), ready));
    }

    /// Whether the ears have moved in the last half second. Asked once a frame.
    fn ears_moving(&mut self, live: &LiveParams, camera: &Camera) -> bool {
        let now = self.sound_listener(live, camera).centre;
        let was = self.ears_seen.replace(now).unwrap_or(now);
        let moved = (0..3).any(|k| (now[k] - was[k]).abs() > 2e-4);
        self.ears_settle = if moved { 30 } else { self.ears_settle.saturating_sub(1) };
        self.ears_settle > 0
    }

    /// Whether the solver's ears are ready for these settings.
    pub fn wave_ears_ready(&self, live: &LiveParams) -> bool {
        self.wave_listening(live)
    }

    /// Whether the solver is heard through the head now.
    fn wave_listening(&self, live: &LiveParams) -> bool {
        live.sound_wave_head && self.wave_filtered == Some((live.sound_head_set, self.wave_grid))
    }

    /// The solver's grid in cells.
    fn wave_size(&self) -> (u32, u32, u32) {
        let dx = crt_audio::bass::cell_size(self.wave_grid, ROOM_HEIGHT);
        let across = (2.0 * ROOM_HALF / dx).round() as u32;
        (across, crt_audio::bass::GRIDS[self.wave_grid].cells_up, across)
    }

    /// Gives the solver this frame's low signal, one sample a step, each `dt` seconds long.
    pub fn wave_feed(&mut self, samples: &[[f32; 2]], grid: usize, dt: f32) {
        let n = samples.len().min(WAVE_STEPS as usize);
        if grid != self.wave_grid {
            self.wave_grid = grid;
            self.wave_clear = true;
        }
        self.wave_dt = dt;
        self.wave_steps = n as u32;
        unsafe { std::ptr::copy_nonoverlapping(samples.as_ptr() as *const f32, self.wave_in.mapped as *mut f32, n * 2) };
    }

    /// What the ears heard in the solver's last frame.
    pub fn wave_take(&mut self) -> &[[f32; 2]] {
        &self.wave_heard
    }

    /// Fills the solver's uniforms. See wave.comp for what each one is.
    fn wave_globals(&mut self, live: &LiveParams, inp: &RenderInput) -> [[f32; 4]; 12] {
        let mut w = [[0.0; 4]; 12];
        w[9] = [self.head_rate, self.head_lead, 0.25, self.sound_window as f32];
        self.sound_list = live.show_arrivals || live.show_sound_graphs;
        let Some((low, _)) = self.room_box() else { return w };
        let key = Some((self.wave_grid, live.room_walls));
        if key != self.wave_key {
            self.wave_key = key;
            self.wave_clear = true;
        }
        let (nx, ny, nz) = self.wave_size();
        let dx = crt_audio::bass::cell_size(self.wave_grid, ROOM_HEIGHT);
        let c = crt_audio::head::SPEED_OF_SOUND;
        let dt = self.wave_dt.max(1e-6);
        let lambda = c * dt / dx;
        // Centred on the room, which the whole number of cells fits to within a few millimetres.
        let corner = [
            low[0] + ROOM_HALF - nx as f32 * dx * 0.5,
            low[1],
            low[2] + ROOM_HALF - nz as f32 * dx * 0.5,
        ];
        let mut head = self.sound_listener(live, &inp.camera);
        if let Some(p) = self.ear_place {
            head.centre = p;
        }
        let ears = [0, 1].map(|e| {
            let a = head.ear_axis(e);
            [0, 1, 2].map(|k| head.centre[k] + a[k] * head.radius)
        });
        let was = self.wave_ears.replace(ears).unwrap_or(ears);
        if self.wave_listening(live) {
            // The sphere around the head, turned with it.
            use crt_audio::solver_ears as e;
            let mut now: Vec<[f32; 4]> = e::points().iter().map(|p| {
                let k = |i: usize| head.centre[i] + e::RADIUS * (head.front[i] * p[0] - head.right[i] * p[1] + head.up[i] * p[2]);
                [k(0), k(1), k(2), 0.0]
            }).collect();
            now.push([head.centre[0], head.centre[1], head.centre[2], 0.0]);
            let old = self.wave_sphere.replace(now.clone()).unwrap_or_else(|| now.clone());
            let mut all = Vec::with_capacity(e::POINTS * 3 + 2);
            all.extend_from_slice(&now[..e::POINTS]);
            all.extend_from_slice(&old[..e::POINTS]);
            all.push(now[e::POINTS]);
            all.push(old[e::POINTS]);
            all.extend(e::weights());
            unsafe { std::ptr::copy_nonoverlapping(all.as_ptr() as *const f32, self.wave_read.mapped as *mut f32, all.len() * 4) };
        }
        let at = |p: f32, k: usize| (p - corner[k]) / dx;
        let (mut lo, mut hi) = ([0.0f32; 3], [0.0f32; 3]);
        if let Some(t) = &self.tube {
            for k in 0..3 {
                lo[k] = at(t.set_box[0][k], k).round();
                hi[k] = at(t.set_box[1][k], k).round().max(lo[k] + 1.0);
            }
        }
        let source = |p: [f32; 3]| {
            let mut i = [0, 1, 2].map(|k| at(p[k], k).floor());
            // In the first air in front of the set.
            if (0..3).all(|k| i[k] >= lo[k] && i[k] < hi[k]) {
                i[2] = hi[2];
            }
            i[0] + nx as f32 * (i[1] + ny as f32 * i[2])
        };
        let (left, right) = self.speakers().map_or((0.0, 0.0), |s| (source(s[0]), source(s[1])));
        // Absorption in the low bands, as in surfaceOf in sound.comp, at each boundary face.
        let soft = live.sound_softness;
        let absorb = |a0: f32, a1: f32, soft: f32| {
            let mean = 0.5 * (a0 + (1.0 - a0) * 0.10 * soft + a1 + (1.0 - a1) * 0.15 * soft);
            lambda * mean / 8.0 * 0.5
        };
        let (mut floor, mut wall, mut ceiling) = (absorb(0.15, 0.15, soft), absorb(0.02, 0.02, soft), absorb(0.25, 0.25, soft * 0.3));
        if live.sound_wave_walls {
            // Each surface's absorption above and below a split at 125 Hz, from the same tables.
            let upper = |a: f32, soft: f32| lambda * (a + (1.0 - a) * 0.25 * soft) / 8.0 * 0.5;
            let (f, w_, c_) = (upper(0.11, soft), upper(0.02, soft), upper(0.10, soft * 0.3));
            w[10] = [wall - w_, floor - f, ceiling - c_, 0.0];
            w[11] = [1.0, 1.0 - (-2.0 * std::f32::consts::PI * 125.0 * dt).exp(), 0.0, 0.0];
            floor = f;
            wall = w_;
            ceiling = c_;
        }
        // A point source of this strength gives a pressure of one at one metre.
        let strength = (c * dt).powi(2) / dx.powi(3) * 4.0 * std::f32::consts::PI;
        let (wall, ceiling) = if live.room_walls { (wall, ceiling) } else { (lambda * 0.5, lambda * 0.5) };
        if self.wave_listening(live) {
            w[11][2] = 1.0;
            w[11][3] = self.wave_ring as f32;
        }
        w[0] = [nx as f32, ny as f32, nz as f32, lambda * lambda];
        w[1] = [corner[0], corner[1], corner[2], dx];
        w[2] = [ears[0][0], ears[0][1], ears[0][2], strength];
        w[3] = [ears[1][0], ears[1][1], ears[1][2], wall];
        w[4] = [was[0][0], was[0][1], was[0][2], floor];
        w[5] = [was[1][0], was[1][1], was[1][2], ceiling];
        w[6] = [lo[0], lo[1], lo[2], self.wave_steps as f32];
        w[7] = [hi[0], hi[1], hi[2], 0.0];
        w[8] = [left, right, (nx * ny * nz) as f32, self.sound_offset()];
        w
    }

    /// How long each direction's spike is, from `SoundView`, for "Show where sound arrives from".
    pub fn set_sound_spikes(&mut self, spikes: &[f32]) {
        let n = spikes.len().min(SOUND_SPIKES as usize);
        unsafe { std::ptr::copy_nonoverlapping(spikes.as_ptr(), self.sound_spikes.mapped as *mut f32, n) };
    }

    /// Sound paths in flight now.
    pub fn sound_in_flight(&self) -> u32 {
        (self.sound_alive * self.sound_places as f32) as u32
    }

    pub fn take_sound(&mut self) -> Option<SoundReading> {
        self.sound_out.take()
    }

    /// How much of each band gets past obstacles, for each speaker and ear.
    pub fn sound_open(&self) -> [[f32; 8]; 4] {
        self.sound_open
    }

    /// The exact mirror reflections, as of last frame.
    pub fn sound_arrivals(&self) -> &[crt_audio::ir::Arrival] {
        &self.sound_exact
    }

    /// Where the speakers are.
    pub fn speakers(&self) -> Option<[[f32; 3]; 2]> {
        self.tube.as_ref().map(|t| {
            // Just in front of the box around the set, so rays between the room and a speaker
            // in front of the set never need tracing through it.
            let (x, y, z) = (t.cab[1][0], t.cab[1][1], t.set_box[1][2] + 0.002);
            [[-x, y, z], [x, y, z]]
        })
    }

    /// Forgets all the sound in flight, after the tube or the room changes.
    pub fn reset_sound(&mut self) {
        self.sound_reset = true;
    }

    /// Steers the number of new paths to the ray budget, and fills the sound uniforms.
    fn sound_globals(&mut self, live: &LiveParams, inp: &RenderInput, on: bool) -> [[f32; 4]; 10] {
        self.glide_ears(live, &inp.camera, inp.wall_dt.clamp(0.0, 0.1));
        self.frame_dt += (inp.wall_dt - self.frame_dt) * 0.05;
        if self.sound_frames == 0 {
            self.sound_window = self.frames_in(SOUND_SECONDS).max(SOUND_WINDOW);
        }
        let key = Some((live.sound_from_ears, live.sound_exact, live.sound_bounces, live.sound_traced, live.sound_echo_share.to_bits(), live.sound_points, live.sound_gpu_rest));
        if on != self.sound_was_on || key != self.sound_key {
            self.sound_was_on = on;
            self.sound_key = key;
            self.sound_reset = true;
            self.sound_emit = 0.0;
        }
        // Steered to its share of the frame's time. The rays are a small part of what it costs,
        // because most never come near the set. A test can ask for a fixed number instead.
        let fixed = live.sound_rays as f64;
        let most = if fixed > 0.0 { (fixed / 330.0) as f32 } else { (SOUND_PATHS as f32 * 2.0 / 60.0).max(8.0) };
        self.sound_ms = self.prof_ms.iter().find(|p| p.0 == "sound rays").map_or(0.0, |p| p.1);
        if self.sound_emit <= 0.0 {
            self.sound_emit = if fixed > 0.0 { most } else { most * 0.05 };
            self.sound_used = 0.0;
        } else if fixed <= 0.0 && self.sound_ms > 0.0 {
            let wanted = SOUND_MS / self.sound_ms;
            // Down quickly when over, up gently.
            self.sound_emit *= if wanted < 0.8 { 0.97 } else { 1.0 + 0.01 * (wanted - 1.0).clamp(-1.0, 1.0) };
        }
        self.sound_emit = self.sound_emit.clamp(4.0, most);
        let head = self.sound_listener(live, &inp.camera);
        let air = crt_audio::bands::air_rates();
        let (sx, sy, sz) = self.tube.as_ref().map_or((0.0, 0.0, 0.0), |t| (t.cab[1][0], t.cab[1][1], t.set_box[1][2] + 0.002));
        let (l, r) = (head.ear_axis(0), head.ear_axis(1));
        let emit = self.sound_emit.floor();
        let speed = crt_audio::head::SPEED_OF_SOUND * inp.wall_dt.min(1.0 / 15.0);
        self.sound_clock = self.sound_clock.wrapping_add((speed * 1000.0) as u32);
        // Each empty place starts a path with this chance.
        self.sound_alive = self.timings.sound_paths as f32 / 4096.0;
        // Only as many places as these paths will need are looked at each frame.
        let places = ((emit * 180.0).max(8192.0) as u32).div_ceil(4096).min(SOUND_PATHS * 2 / 4096) * 4096;
        self.sound_places = places;
        let empty = places as f32 * (1.0 - self.sound_alive).max(0.01);
        let chance = emit * if live.sound_from_ears { 1.0 } else { 2.0 } / empty;
        let (low, high) = self.tube.as_ref().map_or(([0.0; 3], [0.0; 3]), |t| (t.set_box[0], t.set_box[1]));
        [
            [head.centre[0], head.centre[1], head.centre[2], head.radius],
            [r[0], r[1], r[2], speed],
            [l[0], l[1], l[2], emit],
            [head.front[0], head.front[1], head.front[2], 0.5 / emit * 1e-6],
            [sx, sy, sz, SOUND_LISTEN_RADIUS],
            [air[0], air[1], air[2], air[3]],
            [air[4], air[5], air[6], air[7]],
            [(places / 2) as f32, live.sound_softness, live.sound_from_ears as u32 as f32, live.sound_exact as u32 as f32],
            [low[0], low[1], low[2], chance],
            [high[0], high[1], high[2], live.sound_echo_share],
        ]
    }

    pub fn read_timings(&mut self, gpu: &Gpu) -> FrameTimings {
        // Nothing has been timed before the first frame.
        if self.prof_labels.is_empty() {
            return self.timings;
        }
        let mut t = vec![0u64; PROF_FIRST as usize + self.prof_labels.len()];
        let ok = unsafe { gpu.device.get_query_pool_results(self.query, 0, &mut t, vk::QueryResultFlags::TYPE_64) };
        if ok.is_ok() {
            let first = PROF_FIRST as usize;
            // A pass cut into bands has several stamps under one label; they add up. Chunks are
            // the work between the gaps where other submissions could run.
            self.frame_ms.clear();
            self.chunk_ms.clear();
            let mut chunk = 0.0;
            for (i, &label) in self.prof_labels.iter().enumerate() {
                let from = if i == 0 { t[0] } else { t[first + i - 1] };
                let ms = (t[first + i] as i64 - from as i64).max(0) as f32 * self.ts_period * 1e-6;
                match self.frame_ms.iter_mut().find(|p| p.0 == label) {
                    Some(p) => p.1 += ms,
                    None => self.frame_ms.push((label, ms)),
                }
                if label == GAP_LABEL {
                    self.chunk_ms.push(chunk);
                    chunk = 0.0;
                } else {
                    chunk += ms;
                }
            }
            self.chunk_ms.push(chunk);
            // The second queue's work, alongside the rest.
            self.async_ms = 0.0;
            let n = self.async_labels.len();
            if n > 0 {
                let mut a = vec![0u64; n + 1];
                let got = unsafe { gpu.device.get_query_pool_results(self.query, PROF_FIRST + PROF_MAX, &mut a, vk::QueryResultFlags::TYPE_64) };
                if got.is_ok() {
                    for (i, &label) in self.async_labels.iter().enumerate() {
                        let ms = (a[i + 1] as i64 - a[i] as i64).max(0) as f32 * self.ts_period * 1e-6;
                        self.async_ms += ms;
                        match self.frame_ms.iter_mut().find(|p| p.0 == label) {
                            Some(p) => p.1 += ms,
                            None => self.frame_ms.push((label, ms)),
                        }
                    }
                }
            }
            let same = self.prof_ms.len() == self.frame_ms.len() && self.prof_ms.iter().zip(&self.frame_ms).all(|(a, b)| a.0 == b.0);
            if !same {
                self.prof_ms = self.frame_ms.clone();
            }
            for (p, f) in self.prof_ms.iter_mut().zip(&self.frame_ms) {
                p.1 += (f.1 - p.1) * 0.05;
            }
            let ms = |a: usize, b: usize| t[b].wrapping_sub(t[a]) as f32 * self.ts_period * 1e-6;
            self.span_ms = ms(0, 6);
            self.timings = FrameTimings {
                beam_ms: ms(0, 1),
                resolve_ms: ms(1, 2),
                emit_ms: ms(2, 3),
                maps_ms: ms(3, 4),
                stage_ms: ms(4, 5),
                bake: self.bake,
                camera_ms: ms(5, 6),
                rays: 0,
                light_rays: 0,
                ray_split: [0; 7],
                ray_capacity: self.ray_capacity,
                sound_rays: 0,
                sound_paths: 0,
            };
            let counts: &[u32] = unsafe { std::slice::from_raw_parts(self.ray_counts.mapped as *const u32, 7) };
            let (w, h) = self.target.as_ref().map(|t| (t.width as u64, t.height as u64)).unwrap_or((0, 0));
            let metered = unsafe { *(self.ray_counts.mapped as *const u32).add(8) };
            self.meter = metered as f32 / 32.0 / (w * h).max(1) as f32;
            // One camera ray per pixel, plus everything the passes counted.
            self.timings.sound_rays = unsafe { *(self.ray_counts.mapped as *const u32).add(10) } as u64;
            self.timings.sound_paths = unsafe { *(self.ray_counts.mapped as *const u32).add(13) } as u64;
            self.timings.rays = w * h + counts.iter().map(|&c| c as u64).sum::<u64>() + self.timings.sound_rays;
            self.timings.light_rays = counts[4] as u64;
            self.timings.ray_split.copy_from_slice(counts);
            self.saw_frost = unsafe { *(self.ray_counts.mapped as *const u32).add(9) } != 0;
        }
        self.timings
    }

    /// Light of every phosphor volume in the last frame, lumens. For diagnostics.
    pub fn read_phosphor_light(&self, gpu: &Gpu) -> Vec<f32> {
        let t = self.tube.as_ref().unwrap();
        let n = t.dot_count as usize;
        let host = Buf::new(gpu, n as u64 * 16, vk::BufferUsageFlags::empty(), true);
        gpu.one_shot(|cmd| unsafe {
            gpu.device.cmd_copy_buffer(cmd, t.state.buffer, host.buffer, &[vk::BufferCopy::default().size(n as u64 * 16)]);
        });
        let raw: &[f32] = unsafe { std::slice::from_raw_parts(host.mapped as *const f32, n * 4) };
        let out = raw.chunks(4).map(|c| c[0]).collect();
        host.destroy(gpu);
        out
    }

    /// Copies the output image to memory as RGBA16F. For headless use.
    /// Records a copy of this frame's output into a CPU-visible buffer, for a host that draws
    /// with another API. Call it after `record_frame`, on the command buffer it returned. Nothing
    /// waits: the copy runs with the frame, and `take_readback` hands it over once the GPU has
    /// finished it, normally a frame later. Up to `READBACK_SLOTS` copies can be in flight; when
    /// all are, this frame is not copied and false comes back.
    pub fn record_readback(&mut self, gpu: &Gpu, cmd: vk::CommandBuffer) -> bool {
        let t = self.target.as_ref().expect("resize first");
        record_copy(gpu, cmd, t, &mut self.readback)
    }

    /// The oldest finished copy from `record_readback`, if one is ready: `f` gets its RGBA16F
    /// texels (scRGB, linear, 1.0 = 80 cd/m2), row by row with no padding, and the size. Never
    /// waits. Returns whether a copy was handed over.
    pub fn take_readback(&mut self, gpu: &Gpu, f: impl FnOnce(&[u16], u32, u32)) -> bool {
        take_copy(gpu, &mut self.readback, f)
    }

    /// NTSC Synth's second camera (DECISIONS 299): its picture at `size`, or none. Makes or drops
    /// its target and descriptor set, so it waits for the GPU: call between frames, after
    /// `set_tube`, only when the size changes.
    pub fn set_second_view(&mut self, gpu: &Gpu, size: Option<(u32, u32)>) {
        if self.second.as_ref().map(|sv| (sv.target.width, sv.target.height)) == size {
            return;
        }
        unsafe {
            let _ = gpu.device.device_wait_idle();
        }
        let camera = self.second.as_ref().and_then(|sv| sv.camera);
        if let Some(sv) = self.second.take() {
            sv.destroy(gpu);
        }
        let Some((w, h)) = size else { return };
        unsafe {
            let d = &gpu.device;
            let count = |ty: vk::DescriptorType| BINDINGS.iter().filter(|b| b.1 == ty).count() as u32;
            let sizes: Vec<_> = [vk::DescriptorType::UNIFORM_BUFFER, vk::DescriptorType::STORAGE_BUFFER, vk::DescriptorType::ACCELERATION_STRUCTURE_KHR, vk::DescriptorType::STORAGE_IMAGE]
                .iter()
                .map(|&ty| vk::DescriptorPoolSize::default().ty(ty).descriptor_count(count(ty)))
                .collect();
            let pool = d.create_descriptor_pool(&vk::DescriptorPoolCreateInfo::default().max_sets(1).pool_sizes(&sizes), None).unwrap();
            let layouts = [self.ds_layout];
            let set = d.allocate_descriptor_sets(&vk::DescriptorSetAllocateInfo::default().descriptor_pool(pool).set_layouts(&layouts)).unwrap()[0];
            // every binding but the view's as the main set has it; later writes are mirrored
            // (`write_buffers`, `write_tlas`)
            let copies: Vec<_> = BINDINGS
                .iter()
                .filter(|b| !VIEW_BINDINGS.contains(&b.0))
                .map(|b| vk::CopyDescriptorSet::default().src_set(self.set).src_binding(b.0).dst_set(set).dst_binding(b.0).descriptor_count(1))
                .collect();
            d.update_descriptor_sets(&[], &copies);
            let uniforms = Buf::new(gpu, std::mem::size_of::<Globals>() as u64, vk::BufferUsageFlags::UNIFORM_BUFFER, true);
            write_set_buffers(gpu, set, &[(0, vk::DescriptorType::UNIFORM_BUFFER, &uniforms)]);
            let target = make_target(gpu, w, h);
            write_target(gpu, set, &target, true);
            self.second = Some(SecondView { pool, set, uniforms, target, readback: Vec::new(), camera, last_camera: None, still_frames: 0, prev_cam: [[0.0; 4]; 4], spec_key: self.spec_key, light_fields: 1.0 });
        }
    }

    /// Where the second camera is for the coming frames (None: not drawn). Without a second
    /// view (`set_second_view`) nothing happens.
    pub fn set_second_camera(&mut self, camera: Option<Camera>) {
        if let Some(sv) = self.second.as_mut() {
            sv.camera = camera;
        }
    }

    /// The second camera's picture (image, view, size; GENERAL layout, RGBA16F, linear light),
    /// while it has one: for NTSC Synth's tube camera, which reads it on the GPU after the frame
    /// (DECISIONS 300).
    pub fn second_output(&self) -> Option<(vk::Image, vk::ImageView, (u32, u32))> {
        self.second.as_ref().map(|sv| (sv.target.image, sv.target.view, (sv.target.width, sv.target.height)))
    }

    /// How many fields' light the second camera's last picture holds (1 at the field rate; more
    /// for a late frame that drew more): its pictures over this are the light of one field.
    pub fn second_light_fields(&self) -> f32 {
        self.second.as_ref().map_or(1.0, |sv| sv.light_fields)
    }

    /// Whether the second camera draws this frame (it has a view and a camera).
    pub fn second_drawn(&self) -> bool {
        self.second.as_ref().is_some_and(|sv| sv.camera.is_some())
    }

    /// The second camera's picture size, while it has one.
    pub fn second_size(&self) -> Option<(u32, u32)> {
        self.second.as_ref().map(|sv| (sv.target.width, sv.target.height))
    }

    /// As `record_readback`, for the second camera's picture (false: none drawn, or no slot free).
    pub fn record_second_readback(&mut self, gpu: &Gpu, cmd: vk::CommandBuffer) -> bool {
        match self.second.as_mut() {
            Some(sv) if sv.camera.is_some() => record_copy(gpu, cmd, &sv.target, &mut sv.readback),
            _ => false,
        }
    }

    /// As `take_readback`, for the second camera's picture.
    pub fn take_second_readback(&mut self, gpu: &Gpu, f: impl FnOnce(&[u16], u32, u32)) -> bool {
        match self.second.as_mut() {
            Some(sv) => take_copy(gpu, &mut sv.readback, f),
            None => false,
        }
    }

    /// Reads the output back on the spot. It waits for the GPU to go idle: for tests and
    /// screenshots only, never in a running host (use `record_readback`).
    pub fn read_output(&self, gpu: &Gpu) -> Vec<f32> {
        let t = self.target.as_ref().unwrap();
        let size = t.width as u64 * t.height as u64 * 8;
        let host = Buf::new(gpu, size, vk::BufferUsageFlags::empty(), true);
        gpu.one_shot(|cmd| unsafe {
            let d = &gpu.device;
            image_barrier(d, cmd, t.image, vk::ImageLayout::GENERAL, vk::ImageLayout::GENERAL);
            let r = vk::BufferImageCopy::default()
                .image_subresource(vk::ImageSubresourceLayers {
                    aspect_mask: vk::ImageAspectFlags::COLOR,
                    mip_level: 0,
                    base_array_layer: 0,
                    layer_count: 1,
                })
                .image_extent(vk::Extent3D { width: t.width, height: t.height, depth: 1 });
            d.cmd_copy_image_to_buffer(cmd, t.image, vk::ImageLayout::GENERAL, host.buffer, &[r]);
        });
        let half: &[u16] = unsafe { std::slice::from_raw_parts(host.mapped as *const u16, size as usize / 2) };
        let out = half.iter().map(|&h| half_to_f32(h)).collect();
        host.destroy(gpu);
        out
    }

    pub fn destroy(&mut self, gpu: &Gpu) {
        unsafe {
            let d = &gpu.device;
            let _ = d.device_wait_idle();
            if let Some(t) = self.tube.take() {
                destroy_tube(gpu, t);
            }
            if let Some(t) = self.target.take() {
                destroy_target(gpu, t);
            }
            for p in self.pipes {
                d.destroy_pipeline(p, None);
            }
            for r in self.readback.drain(..) {
                r.destroy(gpu);
            }
            if let Some(sv) = self.second.take() {
                sv.destroy(gpu);
            }
            if let Some((_, job)) = self.spec_compiling.take() {
                d.destroy_pipeline(job.join().unwrap(), None);
            }
            for p in self.spec.drain(..).map(|s| s.1).chain(self.spec_retired.drain(..).map(|r| r.1)) {
                d.destroy_pipeline(p, None);
            }
            d.destroy_query_pool(self.query, None);
            d.destroy_descriptor_pool(self.pool, None);
            d.destroy_pipeline_layout(self.layout, None);
            d.destroy_descriptor_set_layout(self.ds_layout, None);
            for b in [&self.sound_kept, &self.sound_paths, &self.wave_low, &self.wave_read, &self.wave_chan, &self.wave_filter, &self.cab_pattern, &self.cab_field, &self.cab_out, &self.sound_images_read, &self.head_table, &self.head_lookup, &self.early_ir, &self.early_read, &self.rest_mean, &self.wave_field, &self.wave_in, &self.wave_out, &self.sound_spikes, &self.sound_echoes, &self.sound_echo_read, &self.sound_due, &self.sound_ir, &self.sound_read, &self.sound_direct, &self.sound_images, &self.uniforms, &self.samples, &self.spot_j, &self.spot_land, &self.ray_counts, &self.heat, &self.heat_dep, &self.map_dep, &self.map_val] {
                b.destroy(gpu);
            }
        }
    }
}

/// The camera pass's switches a specialised pipeline is made for: the measured part, the
/// debugging views, exact coverage or subpixels, frost, the light, upscaling.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct SpecKey([i32; 6]);
/// Specialised camera pipelines kept.
const SPEC_KEEP: usize = 8;

/// The camera pass's switches in a frame's globals.
fn spec_key_of(g: &Globals) -> SpecKey {
    SpecKey([
        (g.focus[3] + 0.5) as i32,
        (g.frame[3] > 0.5) as i32,
        !(g.matte[2] < 0.5 && g.matte[3] < 0.5) as i32,
        (g.case_col[3] > 0.0) as i32,
        g.light[0] as i32,
        (g.upscale[0][3] > 0.5) as i32,
    ])
}

/// Whether a camera looks at the screen close up enough for the lit shape to be tracked, and
/// the part of the screen it sees (as `fill_globals` works it out for the main view).
fn view_near(t: &crt_core::params::TubeParams, cam: &Camera, width: u32, height: u32) -> (bool, [f32; 4]) {
    let f = height as f32 * 0.5 / (cam.fov_y_deg.to_radians() * 0.5).tan();
    let (half_x, half_y) = (t.width() * 0.5, t.height() * 0.5);
    let c = cam.pos;
    let nearest = glam::Vec3::new(c.x.clamp(-half_x, half_x), c.y.clamp(-half_y, half_y), 0.0);
    let px_per_m = f / (c - nearest).length().max(1e-3);
    let near = t.mask_pitch * px_per_m > SHAPE_FROM_TRIAD_PX && c.z >= 0.0;
    let fwd = (cam.target - c).normalize();
    let reach = c.z / -fwd.z.min(-1e-3);
    let hit = c + fwd * reach;
    let side = 0.04 + reach.abs() * (cam.fov_y_deg.to_radians() * 0.5).tan() / fwd.z.abs().max(0.25);
    let wide = side * width as f32 / height as f32;
    (near, if fwd.z < -0.3 { [hit.x - wide, hit.y - side, hit.x + wide, hit.y + side] } else { [-9.0, -9.0, 9.0, 9.0] })
}

/// NTSC Synth's second camera (DECISIONS 299): its own picture of the same room and tube. After
/// the main view's passes, the emit, camera, frost and glare passes run again with its globals
/// and its target, through its own descriptor set (the main set's bindings but its view's). Its
/// picture goes to the host by readback.
struct SecondView {
    pool: vk::DescriptorPool,
    set: vk::DescriptorSet,
    uniforms: Buf,
    target: Target,
    readback: Vec<ReadSlot>,
    /// Where it is this frame (None: not drawn).
    camera: Option<Camera>,
    last_camera: Option<CamKey>,
    still_frames: u32,
    prev_cam: [[f32; 4]; 4],
    spec_key: SpecKey,
    /// How many fields' light its last picture holds per field time (NTSC Synth's tube camera
    /// divides by it, DECISIONS 300m, 300o): 1 since v0.8.119 — the picture is light per second.
    light_fields: f32,
}

impl SecondView {
    fn destroy(self, gpu: &Gpu) {
        for r in self.readback {
            r.destroy(gpu);
        }
        destroy_target(gpu, self.target);
        self.uniforms.destroy(gpu);
        unsafe { gpu.device.destroy_descriptor_pool(self.pool, None) };
    }
}

/// Copies of the output that can be in flight at once: one being written, one being read, one spare.
pub const READBACK_SLOTS: usize = 3;

/// One copy of the output for the CPU.
struct ReadSlot {
    buf: Buf,
    /// Set by the GPU when the copy is done.
    event: vk::Event,
    size: (u32, u32),
    /// Recorded order, and whether it holds a copy not yet taken.
    order: u64,
    busy: bool,
}

impl ReadSlot {
    fn destroy(self, gpu: &Gpu) {
        unsafe { gpu.device.destroy_event(self.event, None) };
        self.buf.destroy(gpu);
    }
}

fn half_to_f32(h: u16) -> f32 {
    let s = if h & 0x8000 != 0 { -1.0 } else { 1.0 };
    let e = ((h >> 10) & 0x1f) as i32;
    let m = (h & 0x3ff) as f32;
    s * match e {
        0 => m * 2f32.powi(-24),
        31 => f32::INFINITY,
        _ => (1.0 + m / 1024.0) * 2f32.powi(e - 15),
    }
}

fn colour_range() -> vk::ImageSubresourceRange {
    vk::ImageSubresourceRange {
        aspect_mask: vk::ImageAspectFlags::COLOR,
        base_mip_level: 0,
        level_count: 1,
        base_array_layer: 0,
        layer_count: 1,
    }
}

/// A storage image for the room upscaler, made in GENERAL layout.
fn upscale_image(gpu: &Gpu, format: vk::Format, size: (u32, u32), usage: vk::ImageUsageFlags) -> UpscaleImage {
    unsafe {
        let d = &gpu.device;
        let usage = usage | vk::ImageUsageFlags::STORAGE;
        let image = d
            .create_image(
                &vk::ImageCreateInfo::default()
                    .image_type(vk::ImageType::TYPE_2D)
                    .format(format)
                    .extent(vk::Extent3D { width: size.0.max(1), height: size.1.max(1), depth: 1 })
                    .mip_levels(1)
                    .array_layers(1)
                    .samples(vk::SampleCountFlags::TYPE_1)
                    .usage(usage),
                None,
            )
            .unwrap();
        let req = d.get_image_memory_requirements(image);
        let memory = d
            .allocate_memory(
                &vk::MemoryAllocateInfo::default()
                    .allocation_size(req.size)
                    .memory_type_index(gpu.memory_type(req.memory_type_bits, vk::MemoryPropertyFlags::DEVICE_LOCAL)),
                None,
            )
            .unwrap();
        d.bind_image_memory(image, memory, 0).unwrap();
        let view = d
            .create_image_view(
                &vk::ImageViewCreateInfo::default().image(image).view_type(vk::ImageViewType::TYPE_2D).format(format).subresource_range(colour_range()),
                None,
            )
            .unwrap();
        gpu.one_shot(|cmd| image_barrier(d, cmd, image, vk::ImageLayout::UNDEFINED, vk::ImageLayout::GENERAL));
        UpscaleImage { image, view, memory, format, size: (size.0.max(1), size.1.max(1)), usage }
    }
}

fn destroy_upscale_image(gpu: &Gpu, i: UpscaleImage) {
    unsafe {
        gpu.device.destroy_image_view(i.view, None);
        gpu.device.destroy_image(i.image, None);
        gpu.device.free_memory(i.memory, None);
    }
}

/// Full memory barrier on an image, with an optional layout change.
pub fn image_barrier(d: &ash::Device, cmd: vk::CommandBuffer, image: vk::Image, old: vk::ImageLayout, new: vk::ImageLayout) {
    let b = [vk::ImageMemoryBarrier::default()
        .image(image)
        .old_layout(old)
        .new_layout(new)
        .src_access_mask(vk::AccessFlags::MEMORY_WRITE)
        .dst_access_mask(vk::AccessFlags::MEMORY_READ | vk::AccessFlags::MEMORY_WRITE)
        .subresource_range(colour_range())];
    unsafe {
        d.cmd_pipeline_barrier(
            cmd,
            vk::PipelineStageFlags::ALL_COMMANDS,
            vk::PipelineStageFlags::ALL_COMMANDS,
            vk::DependencyFlags::empty(),
            &[],
            &[],
            &b,
        );
    }
}

/// Records a copy of a target's output into a free CPU-visible slot (`record_readback`).
fn record_copy(gpu: &Gpu, cmd: vk::CommandBuffer, t: &Target, slots: &mut Vec<ReadSlot>) -> bool {
    let (w, h) = (t.width, t.height);
    if slots.len() < READBACK_SLOTS {
        let buf = Buf::readback(gpu, w as u64 * h as u64 * 8, vk::BufferUsageFlags::empty());
        let event = unsafe { gpu.device.create_event(&vk::EventCreateInfo::default(), None).unwrap() };
        slots.push(ReadSlot { buf, event, size: (w, h), order: 0, busy: false });
    }
    let next = slots.iter().map(|r| r.order).max().unwrap_or(0) + 1;
    let Some(slot) = slots.iter_mut().find(|r| !r.busy) else { return false };
    slot.busy = true;
    slot.order = next;
    let d = &gpu.device;
    unsafe {
        // The frame's last writes to the output, then the copy, then the host may read.
        let mem = |src, dst| [vk::MemoryBarrier::default().src_access_mask(src).dst_access_mask(dst)];
        d.cmd_pipeline_barrier(cmd, vk::PipelineStageFlags::ALL_COMMANDS, vk::PipelineStageFlags::TRANSFER, vk::DependencyFlags::empty(), &mem(vk::AccessFlags::MEMORY_WRITE, vk::AccessFlags::TRANSFER_READ), &[], &[]);
        let r = vk::BufferImageCopy::default()
            .image_subresource(vk::ImageSubresourceLayers { aspect_mask: vk::ImageAspectFlags::COLOR, mip_level: 0, base_array_layer: 0, layer_count: 1 })
            .image_extent(vk::Extent3D { width: w, height: h, depth: 1 });
        d.cmd_copy_image_to_buffer(cmd, t.image, vk::ImageLayout::GENERAL, slot.buf.buffer, &[r]);
        d.cmd_pipeline_barrier(cmd, vk::PipelineStageFlags::TRANSFER, vk::PipelineStageFlags::HOST, vk::DependencyFlags::empty(), &mem(vk::AccessFlags::TRANSFER_WRITE, vk::AccessFlags::HOST_READ), &[], &[]);
        d.cmd_set_event(cmd, slot.event, vk::PipelineStageFlags::TRANSFER);
    }
    true
}

/// Hands over the oldest finished copy of `slots` (`take_readback`).
fn take_copy(gpu: &Gpu, slots: &mut [ReadSlot], f: impl FnOnce(&[u16], u32, u32)) -> bool {
    let Some(slot) = slots.iter_mut().filter(|r| r.busy).min_by_key(|r| r.order) else { return false };
    let d = &gpu.device;
    if !unsafe { d.get_event_status(slot.event) }.unwrap_or(false) {
        return false;
    }
    let (w, h) = slot.size;
    let texels = unsafe { std::slice::from_raw_parts(slot.buf.mapped as *const u16, w as usize * h as usize * 4) };
    f(texels, w, h);
    unsafe { d.reset_event(slot.event).unwrap() };
    slot.busy = false;
    true
}

/// A view's picture buffers and output image at a size, cleared (NTSC Synth: out of `resize`,
/// for the second camera too; DECISIONS 299).
unsafe fn make_target(gpu: &Gpu, width: u32, height: u32) -> Target {
    let d = &gpu.device;
    let bytes = width as u64 * height as u64 * 12;
    let storage = vk::BufferUsageFlags::STORAGE_BUFFER;
    let film = Buf::new(gpu, bytes, storage, false);
    // The eye's frames, a plane marking which pixels see the glass, then the
    // running average that smooths the model's edges.
    let history = Buf::new(gpu, bytes * EYE_FRAMES_MAX + bytes / 3 + bytes, storage, false);
    let mut levels = vec![(width, height, 0u32)];
    for k in 1..GLARE_LEVELS {
        let (w, h, off) = levels[k - 1];
        levels.push(((w / 2).max(2), (h / 2).max(2), off + w * h * 3));
    }
    let shade = Buf::new(gpu, width as u64 * height as u64 * 12, storage, false);
    // What lies behind frosted plastic, as a pyramid, and how far each pixel spread.
    let mut frost_levels = vec![(width, height, 0u32)];
    for k in 1..FROST_LEVELS {
        let (w, h, off) = frost_levels[k - 1];
        frost_levels.push(((width >> k).max(2), (height >> k).max(2), off + w * h));
    }
    let mut frost_off = [[0u32; 4]; 2];
    for (k, l) in frost_levels.iter().enumerate() {
        frost_off[k / 4][k % 4] = l.2;
    }
    let (lw, lh, last) = frost_levels[FROST_LEVELS - 1];
    let frost = Buf::new(gpu, (last + lw * lh) as u64 * 16, storage, false);
    let frost_r = Buf::new(gpu, width as u64 * height as u64 * 4, storage, false);
    let frost_hist = Buf::new(gpu, width as u64 * height as u64 * 4 * 16, storage, false);
    let room_half = Buf::new(gpu, (width as u64).div_ceil(2) * (height as u64).div_ceil(2) * 32, storage, false);
    let (lw, lh, loff) = levels[GLARE_LEVELS - 1];
    let bloom = Buf::new(gpu, (loff + lw * lh * 3) as u64 * 4, storage, false);
    let image = d
        .create_image(
            &vk::ImageCreateInfo::default()
                .image_type(vk::ImageType::TYPE_2D)
                .format(vk::Format::R16G16B16A16_SFLOAT)
                .extent(vk::Extent3D { width, height, depth: 1 })
                .mip_levels(1)
                .array_layers(1)
                .samples(vk::SampleCountFlags::TYPE_1)
                .usage(vk::ImageUsageFlags::STORAGE | vk::ImageUsageFlags::SAMPLED | vk::ImageUsageFlags::TRANSFER_SRC),
            None,
        )
        .unwrap();
    let req = d.get_image_memory_requirements(image);
    let memory = d
        .allocate_memory(
            &vk::MemoryAllocateInfo::default()
                .allocation_size(req.size)
                .memory_type_index(gpu.memory_type(req.memory_type_bits, vk::MemoryPropertyFlags::DEVICE_LOCAL)),
            None,
        )
        .unwrap();
    d.bind_image_memory(image, memory, 0).unwrap();
    let view = d
        .create_image_view(
            &vk::ImageViewCreateInfo::default()
                .image(image)
                .view_type(vk::ImageViewType::TYPE_2D)
                .format(vk::Format::R16G16B16A16_SFLOAT)
                .subresource_range(colour_range()),
            None,
        )
        .unwrap();
    gpu.one_shot(|cmd| {
        d.cmd_fill_buffer(cmd, history.buffer, 0, vk::WHOLE_SIZE, 0);
        d.cmd_fill_buffer(cmd, shade.buffer, 0, vk::WHOLE_SIZE, 0);
        d.cmd_fill_buffer(cmd, frost_hist.buffer, 0, vk::WHOLE_SIZE, 0);
        d.cmd_fill_buffer(cmd, room_half.buffer, 0, vk::WHOLE_SIZE, 0);
        image_barrier(d, cmd, image, vk::ImageLayout::UNDEFINED, vk::ImageLayout::GENERAL);
    });
    let one = |f| upscale_image(gpu, f, (1, 1), vk::ImageUsageFlags::SAMPLED);
    let (room_in, room_depth, room_motion, room_out, cover) = (
        one(vk::Format::R16G16B16A16_SFLOAT),
        one(vk::Format::R32_SFLOAT),
        one(vk::Format::R16G16_SFLOAT),
        one(vk::Format::R16G16B16A16_SFLOAT),
        one(vk::Format::R32_SFLOAT),
    );
    Target {
        film, history, bloom, shade, frost, frost_r, frost_hist, room_half, frost_levels, frost_off, levels, image, memory, view, width, height,
        room_in, room_depth, room_motion, room_out, cover, room_size: None,
    }
}

/// Points a descriptor set's view bindings at a target: its buffers and output image, and with
/// `upscale` its upscaler images too (the main set's come from `build_upscale`).
unsafe fn write_target(gpu: &Gpu, set: vk::DescriptorSet, t: &Target, upscale: bool) {
    let s = vk::DescriptorType::STORAGE_BUFFER;
    write_set_buffers(gpu, set, &[(6, s, &t.film), (8, s, &t.history), (15, s, &t.bloom), (27, s, &t.shade), (47, s, &t.frost), (48, s, &t.frost_r), (49, s, &t.frost_hist), (79, s, &t.room_half)]);
    let mut views = vec![(12u32, t.view)];
    if upscale {
        for (k, i) in [t.room_in, t.room_depth, t.room_motion, t.room_out, t.cover].iter().enumerate() {
            views.push((80 + k as u32, i.view));
        }
    }
    for (binding, view) in views {
        let info = [vk::DescriptorImageInfo::default().image_view(view).image_layout(vk::ImageLayout::GENERAL)];
        gpu.device.update_descriptor_sets(&[vk::WriteDescriptorSet::default().dst_set(set).dst_binding(binding).descriptor_type(vk::DescriptorType::STORAGE_IMAGE).image_info(&info)], &[]);
    }
}

/// Writes buffers into bindings of a descriptor set.
fn write_set_buffers(gpu: &Gpu, set: vk::DescriptorSet, list: &[(u32, vk::DescriptorType, &Buf)]) {
    unsafe {
        for &(binding, ty, buf) in list {
            let info = [vk::DescriptorBufferInfo::default().buffer(buf.buffer).range(vk::WHOLE_SIZE)];
            let w = vk::WriteDescriptorSet::default().dst_set(set).dst_binding(binding).descriptor_type(ty).buffer_info(&info);
            gpu.device.update_descriptor_sets(&[w], &[]);
        }
    }
}

fn destroy_target(gpu: &Gpu, t: Target) {
    for i in [t.room_in, t.room_depth, t.room_motion, t.room_out, t.cover] {
        destroy_upscale_image(gpu, i);
    }
    t.film.destroy(gpu);
    t.history.destroy(gpu);
    t.bloom.destroy(gpu);
    t.shade.destroy(gpu);
    t.frost.destroy(gpu);
    t.frost_r.destroy(gpu);
    t.frost_hist.destroy(gpu);
    t.room_half.destroy(gpu);
    unsafe {
        gpu.device.destroy_image_view(t.view, None);
        gpu.device.destroy_image(t.image, None);
        gpu.device.free_memory(t.memory, None);
    }
}

fn destroy_tube(gpu: &Gpu, t: Tube) {
    unsafe {
        gpu.accel.destroy_acceleration_structure(t.tlas.handle, None);
        t.tlas.buf.destroy(gpu);
        for a in &t.accels {
            gpu.accel.destroy_acceleration_structure(a.handle, None);
            a.buf.destroy(gpu);
        }
    }
    t.dots.destroy(gpu);
    t.dot_shown.destroy(gpu);
    t.slot_seen.destroy(gpu);
    t.light_avg.destroy(gpu);
    t.light_ring.destroy(gpu);
    t.big_slots.destroy(gpu);
    t.glow_rec.destroy(gpu);
    t.attrs.destroy(gpu);
    t.state.destroy(gpu);
    t.deposit.destroy(gpu);
    t.landed.destroy(gpu);
    t.slot_err.destroy(gpu);
    t.land_cache.destroy(gpu);
    t.plane_t.destroy(gpu);
    t.plane_now.destroy(gpu);
    t.plane_rough.destroy(gpu);
    t.vert_light.destroy(gpu);
    t.vert_t.destroy(gpu);
    t.screen_cells.destroy(gpu);
    t.lip_ids.destroy(gpu);
    t.lip_slot.destroy(gpu);
    t.lip_t.destroy(gpu);
    t.lip_now.destroy(gpu);
    t.scatter_t.destroy(gpu);
    t.scatter_now.destroy(gpu);
    t.magnet_s.destroy(gpu);
    t.magnet_r.destroy(gpu);
    t.slot_bins.destroy(gpu);
    t.dot_acc.destroy(gpu);
    t.dot_lit.destroy(gpu);
    t.slot_turn.destroy(gpu);
    t.screen_own.destroy(gpu);
    t.lip_view.destroy(gpu);
    t.wall_t.destroy(gpu);
    t.wall_now.destroy(gpu);
    t.wall_mean.destroy(gpu);
    t.plane_walls.destroy(gpu);
    t.bake.destroy(gpu);
    t.corners.destroy(gpu);
}

fn build_any(
    gpu: &Gpu,
    ty: vk::AccelerationStructureTypeKHR,
    geom: vk::AccelerationStructureGeometryKHR,
    prims: u32,
    flags: vk::BuildAccelerationStructureFlagsKHR,
) -> Accel {
    unsafe {
        let geoms = [geom];
        let mut info = vk::AccelerationStructureBuildGeometryInfoKHR::default()
            .ty(ty)
            .flags(flags)
            .mode(vk::BuildAccelerationStructureModeKHR::BUILD)
            .geometries(&geoms);
        let mut sizes = vk::AccelerationStructureBuildSizesInfoKHR::default();
        gpu.accel.get_acceleration_structure_build_sizes(
            vk::AccelerationStructureBuildTypeKHR::DEVICE,
            &info,
            &[prims],
            &mut sizes,
        );
        let buf = Buf::new(gpu, sizes.acceleration_structure_size, vk::BufferUsageFlags::ACCELERATION_STRUCTURE_STORAGE_KHR, false);
        let handle = gpu
            .accel
            .create_acceleration_structure(
                &vk::AccelerationStructureCreateInfoKHR::default()
                    .buffer(buf.buffer)
                    .size(sizes.acceleration_structure_size)
                    .ty(ty),
                None,
            )
            .unwrap();
        let scratch = Buf::new(gpu, sizes.build_scratch_size + 256, vk::BufferUsageFlags::STORAGE_BUFFER, false);
        info = info.dst_acceleration_structure(handle).scratch_data(vk::DeviceOrHostAddressKHR {
            device_address: (scratch.addr + 255) & !255,
        });
        let range = [vk::AccelerationStructureBuildRangeInfoKHR::default().primitive_count(prims)];
        gpu.one_shot(|cmd| {
            gpu.accel.cmd_build_acceleration_structures(cmd, &[info], &[&range]);
        });
        scratch.destroy(gpu);
        Accel { handle, buf }
    }
}

fn build_mesh(gpu: &Gpu, m: &Mesh) -> Accel {
    let usage = vk::BufferUsageFlags::ACCELERATION_STRUCTURE_BUILD_INPUT_READ_ONLY_KHR;
    let v = Buf::with_data(gpu, cast_slice(&m.vertices), usage);
    let i = Buf::with_data(gpu, cast_slice(&m.indices), usage);
    let tri = vk::AccelerationStructureGeometryTrianglesDataKHR::default()
        .vertex_format(vk::Format::R32G32B32_SFLOAT)
        .vertex_data(vk::DeviceOrHostAddressConstKHR { device_address: v.addr })
        .vertex_stride(12)
        .max_vertex(m.vertices.len() as u32 - 1)
        .index_type(vk::IndexType::UINT32)
        .index_data(vk::DeviceOrHostAddressConstKHR { device_address: i.addr });
    let geom = vk::AccelerationStructureGeometryKHR::default()
        .geometry_type(vk::GeometryTypeKHR::TRIANGLES)
        .flags(vk::GeometryFlagsKHR::OPAQUE)
        .geometry(vk::AccelerationStructureGeometryDataKHR { triangles: tri });
    let a = build_any(
        gpu,
        vk::AccelerationStructureTypeKHR::BOTTOM_LEVEL,
        geom,
        m.indices.len() as u32 / 3,
        vk::BuildAccelerationStructureFlagsKHR::PREFER_FAST_TRACE,
    );
    v.destroy(gpu);
    i.destroy(gpu);
    a
}

fn build_aabbs(gpu: &Gpu, boxes: &[[f32; 6]]) -> Accel {
    let usage = vk::BufferUsageFlags::ACCELERATION_STRUCTURE_BUILD_INPUT_READ_ONLY_KHR;
    let b = Buf::with_data(gpu, cast_slice(boxes), usage);
    let data = vk::AccelerationStructureGeometryAabbsDataKHR::default()
        .data(vk::DeviceOrHostAddressConstKHR { device_address: b.addr })
        .stride(24);
    let geom = vk::AccelerationStructureGeometryKHR::default()
        .geometry_type(vk::GeometryTypeKHR::AABBS)
        .geometry(vk::AccelerationStructureGeometryDataKHR { aabbs: data });
    let a = build_any(
        gpu,
        vk::AccelerationStructureTypeKHR::BOTTOM_LEVEL,
        geom,
        boxes.len() as u32,
        vk::BuildAccelerationStructureFlagsKHR::PREFER_FAST_TRACE,
    );
    b.destroy(gpu);
    a
}

/// Custom index and mask of each instance. The index tells the shaders what was hit.
const INSTANCES: [(u32, u32); 8] = [(7, 0x04), (0, 0x08), (1, 0x10), (2, 0x20), (3, 0x40), (4, 0x80), (5, 0x01), (8, 0x02)];

fn build_tlas(gpu: &Gpu, blas: &[Accel], front_clear: bool) -> Accel {
    let identity = vk::TransformMatrixKHR {
        matrix: [1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0],
    };
    let inst: Vec<vk::AccelerationStructureInstanceKHR> = blas
        .iter()
        .zip(&INSTANCES)
        .map(|(b, &(custom, mask))| {
            let addr = unsafe {
                gpu.accel.get_acceleration_structure_device_address(
                    &vk::AccelerationStructureDeviceAddressInfoKHR::default().acceleration_structure(b.handle),
                )
            };
            vk::AccelerationStructureInstanceKHR {
                transform: identity,
                instance_custom_index_and_mask: vk::Packed24_8::new(custom, mask as u8),
                // The clear shell doesn't stop a camera ray, so one ray can pass through all
                // its walls. Rays that ask for opaque hits still see it as solid.
                instance_shader_binding_table_record_offset_and_flags: vk::Packed24_8::new(
                    0,
                    (vk::GeometryInstanceFlagsKHR::TRIANGLE_FACING_CULL_DISABLE.as_raw()
                        | if custom == 4 || (custom == 2 && front_clear) { vk::GeometryInstanceFlagsKHR::FORCE_NO_OPAQUE.as_raw() } else { 0 }) as u8,
                ),
                acceleration_structure_reference: vk::AccelerationStructureReferenceKHR { device_handle: addr },
            }
        })
        .collect();
    let bytes = unsafe {
        std::slice::from_raw_parts(inst.as_ptr() as *const u8, inst.len() * std::mem::size_of::<vk::AccelerationStructureInstanceKHR>())
    };
    let ib = Buf::with_data(gpu, bytes, vk::BufferUsageFlags::ACCELERATION_STRUCTURE_BUILD_INPUT_READ_ONLY_KHR);
    let data = vk::AccelerationStructureGeometryInstancesDataKHR::default()
        .data(vk::DeviceOrHostAddressConstKHR { device_address: ib.addr });
    let geom = vk::AccelerationStructureGeometryKHR::default()
        .geometry_type(vk::GeometryTypeKHR::INSTANCES)
        .geometry(vk::AccelerationStructureGeometryDataKHR { instances: data });
    let a = build_any(
        gpu,
        vk::AccelerationStructureTypeKHR::TOP_LEVEL,
        geom,
        inst.len() as u32,
        vk::BuildAccelerationStructureFlagsKHR::PREFER_FAST_TRACE,
    );
    ib.destroy(gpu);
    a
}
