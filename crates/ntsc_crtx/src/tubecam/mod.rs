//! The CRTX camera's pickup tubes (v0.8.109, DECISIONS 300): Saticon and
//! vidicon, 2/3" and 1", three of them (R, G, B) behind the virtual camera's
//! lens. The lens is not simulated: its picture is the light on the
//! faceplate. Inside the tube: the light through the faceplate and the
//! layer (RTX rays: halation, the mesh's and electrodes' reflections), the
//! photoconductive layer storing charge, and the electron beam reading it
//! (electrons traced through the tube's fields with the Boris integrator).
//!
//! The parts:
//! - `spec`: the four tubes' datasheet values and what is fitted to them;
//! - `fields`, `trace`: the fields and the electrons (CPU, at setup);
//! - `prep`: a tube set up on a thread of its own, kept for the session;
//! - `target`: the layer's reference model (CPU, for the tests);
//! - `optics`: the tube's surfaces for the rays;
//! - `gpu`: the camera's frame on the GPU (`shaders/`): the rays, the target
//!   read by the beam, the debug view drawn into the CRTX picture.
//!
//! The patch's "CRTX camera" source asks for a tube (`REQUEST`); the CRTX
//! tube thread scans the target on a clock that runs with the time the CRT
//! draws and hands the fields it read back (`FIELDS`); the source's camera
//! electronics make the video of them.

pub mod fields;
pub mod gpu;
pub mod optics;
pub mod plane;
pub mod prep;
pub mod spec;
pub mod target;
pub mod trace;

use spec::{Kind, Size};
use std::collections::VecDeque;
use std::sync::{Arc, Mutex};
use std::time::Instant;

/// How the camera scans: the patch's raster (the standard's line timing,
/// its picture rows and the 720 samples of a row).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ScanGeom {
    pub field_rate: f64,
    /// Line period, the active line's length and where it starts in the
    /// line (s).
    pub t_line: f64,
    pub t_active: f64,
    pub h_front: f64,
    /// From each field's start (the first in time, the second) to its first
    /// picture line's start (s).
    pub line_off: [f64; 2],
    /// Picture rows of a frame, and which rows each field reads: field f
    /// reads rows `row_parity[f]`, `row_parity[f]` + 2, …
    pub rows: u32,
    pub row_parity: [u32; 2],
    /// Samples of an active line.
    pub samples: u32,
}

impl Default for ScanGeom {
    fn default() -> Self {
        // NTSC: 525 lines, 59.94 fields, 486 rows, 720 samples
        let t_line = 1.0 / 15_734.264;
        ScanGeom { field_rate: 59.94, t_line, t_active: 52.66e-6, h_front: 9.2e-6, line_off: [20.0 * t_line, 19.5 * t_line], rows: 486, row_parity: [1, 0], samples: 720 }
    }
}

/// What the patch's "CRTX camera" source asks of the tube camera.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Request {
    pub kind: Kind,
    pub size: Size,
    /// Target (signal plate) voltage (V; the Saticon's is fixed at its
    /// rating).
    pub v_target: f64,
    /// Beam current against the rated (×).
    pub beam: f64,
    /// Focus coil current against best focus (×).
    pub focus: f64,
    /// Bias light (nA of signal current over the scanned area).
    pub bias_na: f64,
    /// Faceplate temperature (°C).
    pub temp_c: f64,
    /// The lens's f-number and transmission.
    pub f_number: f64,
    /// Share of the GPU's measured ray capacity for the tube's optics (at
    /// most 0.5).
    pub ray_share: f64,
    /// Target elements per picture row (1–3).
    pub detail: u32,
    pub scan: ScanGeom,
}

impl Default for Request {
    fn default() -> Self {
        Request { kind: Kind::Saticon, size: Size::TwoThirds, v_target: 50.0, beam: 1.0, focus: 1.0, bias_na: 5.0, temp_c: 30.0, f_number: 2.0, ray_share: 0.5, detail: 2, scan: ScanGeom::default() }
    }
}

/// The lens's transmission (assumed: a zoom lens of the period, coated).
pub const LENS_T: f64 = 0.85;

/// The source's request and when it was made (a request older than a
/// second is no request: the source is gone).
pub static REQUEST: Mutex<Option<(Request, Instant)>> = Mutex::new(None);

/// The request, while it is fresh.
pub fn request() -> Option<Request> {
    REQUEST.lock().unwrap().filter(|(_, at)| at.elapsed().as_secs_f64() < 1.0).map(|(r, _)| r)
}

/// One field the beam read: the three tubes' signal currents.
pub struct Scanned {
    /// The camera's field number (its clock × the field rate), and which of
    /// the frame's two fields it is.
    pub n: u64,
    pub field: u32,
    pub lines: u32,
    pub samples: u32,
    /// Signal current (A) while the beam read each sample: R, G, B tubes,
    /// each lines × samples.
    pub current: Vec<f32>,
    /// What read it.
    pub req: Request,
    /// Mean dark current while read (A), per tube, for the black set.
    pub dark: [f64; 3],
    pub at: Instant,
}

/// The newest fields read, oldest first.
pub struct Feed {
    pub list: VecDeque<Arc<Scanned>>,
    pub seq: u64,
}

/// Fields kept: four frames' (the source sends the camera's frames in
/// order with one in reserve, so it may be two behind the newest).
pub const KEPT: usize = 8;

pub static FIELDS: Mutex<Feed> = Mutex::new(Feed { list: VecDeque::new(), seq: 0 });

impl Feed {
    pub fn put(&mut self, s: Scanned) {
        if self.list.len() >= KEPT {
            self.list.pop_front();
        }
        self.seq += 1;
        self.list.push_back(Arc::new(s));
    }

    pub fn clear(&mut self) {
        self.list.clear();
    }
}

/// The debug view: what of the tube camera to draw into the CRTX picture,
/// at true size where it is (CRTX tab).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Debug {
    pub on: bool,
    /// The tube shown (0 R, 1 G, 2 B): its recorded rays.
    pub tube: usize,
    /// The camera (lens, its view's corner rays), the tube's glass,
    /// electrodes and coils, the electrons' paths, the light's rays.
    pub camera: bool,
    pub tube_parts: bool,
    pub electrons: bool,
    pub rays: bool,
}

impl Default for Debug {
    fn default() -> Self {
        Debug { on: false, tube: 1, camera: true, tube_parts: true, electrons: true, rays: true }
    }
}

/// What the tube camera is doing, for the CRTX tab.
#[derive(Clone, Debug, Default)]
pub struct Status {
    /// Running (fields being read), or why not.
    pub running: bool,
    pub note: String,
    /// The tube's setup: its name, the focus field found (G), the spot's
    /// sigma at the centre (µm), the gun's crossover fitted (µm), seconds the
    /// setup took.
    pub tube: String,
    pub focus_gauss: f64,
    pub spot_um: f64,
    pub crossover_um: f64,
    pub setup_s: f32,
    /// Target elements (each tube) and rays this frame (all three), rays a
    /// cell, and per band the share of the light the layer takes at once and
    /// in all (direct, total).
    pub elements: (u32, u32),
    pub rays: u64,
    pub rays_per_cell: u32,
    pub absorbed: [[f32; 2]; 3],
    pub fields: u64,
    /// Last frame's GPU time (ms): the optics, the target, the debug view.
    pub gpu_ms: [f32; 3],
    /// The lens's f-number now (the auto iris's, when it is on).
    pub f_number: f64,
}

pub static STATUS: Mutex<Status> = Mutex::new(Status {
    running: false,
    note: String::new(),
    tube: String::new(),
    focus_gauss: 0.0,
    spot_um: 0.0,
    crossover_um: 0.0,
    setup_s: 0.0,
    elements: (0, 0),
    rays: 0,
    rays_per_cell: 0,
    absorbed: [[0.0; 2]; 3],
    fields: 0,
    gpu_ms: [0.0; 3],
    f_number: 0.0,
});
