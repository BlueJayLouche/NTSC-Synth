//! Video feedback (a camera pointed at the monitor that shows it), echo
//! trails, the drop shadow / border / outline generator of character
//! generators, and picture in picture.
//!
//! * **Video feedback**: what the studio trick does — the camera's picture
//!   goes to a monitor, the camera films that monitor. Each pass is one (or
//!   more) frames late and goes through the camera's view: zoom (zoomed out:
//!   the monitor seen inside itself, an infinite tunnel; zoomed in: it grows
//!   out of the frame), roll (spirals), pan and the viewing angle (yaw /
//!   pitch: the monitor seen at a slant, a keystoned picture — the tunnel
//!   curls away to one side), focus (each pass softer), the monitor's and
//!   camera's gain / contrast / black level / colour (a hue turn per pass:
//!   rainbow tunnels), noise. Outside the monitor the camera sees the room
//!   (a level). The input is mixed onto the monitor (add, mix, key over,
//!   lighten). Gain above 1 blooms to white, below 1 the tunnel fades.
//! * **Echo trails**: a recursive video delay — every `delay` frames an echo
//!   of the picture, each one `decay` dimmer, optionally moved, zoomed,
//!   turned and hue-shifted (streaming, rainbow trails), combined by
//!   lighten (the classic trail), add or mix; only parts above a brightness
//!   key echo.
//! * **Drop shadow / border / outline**: for text or any keyed picture: a
//!   key (a matte input, or the fill's brightness) gets a border (an
//!   outline grown around it, soft-edged), a drop shadow (offset, blurred),
//!   or an extruded 3D shadow, over a background input (or black); outline
//!   only leaves the fill out. Out 4: the combined key.

use super::compsim::{decode_raw, Loop, LoopCfg};
use super::digital::{picfx_with, Blur, Effect, FxCtx, Img};
use super::{hash01, turn_rad, Phase};
use crate::patch::{port, Category, Module, Port};
use crate::stage::Param;
use crate::standard::Standard;
use rayon::prelude::*;

const ASPECT: f32 = 4.0 / 3.0;
const OUT3: [Port; 3] = [port("r", "R"), port("g", "G"), port("b", "B")];

#[inline(always)]
fn luma(c: [f32; 3]) -> f32 {
    0.299 * c[0] + 0.587 * c[1] + 0.114 * c[2]
}

/// HSL (hue in turns) → RGB.
fn hsl(h: f32, s: f32, l: f32) -> [f32; 3] {
    let h = h - h.floor();
    let c = (1.0 - (2.0 * l - 1.0).abs()) * s.clamp(0.0, 1.0);
    let f = |n: f32| {
        let k = (n + h * 12.0) % 12.0;
        l - c * 0.5 * (k - 3.0).min(9.0 - k).clamp(-1.0, 1.0)
    };
    [f(0.0), f(8.0), f(4.0)]
}

/// A colour turned around the grey axis by the angle whose (sin, cos) is
/// `cs` and its saturation scaled by `sat` (in Y, I, Q).
#[inline(always)]
fn hue_sat(c: [f32; 3], cs: (f32, f32), sat: f32) -> [f32; 3] {
    let y = luma(c);
    let i = 0.596 * c[0] - 0.274 * c[1] - 0.322 * c[2];
    let q = 0.211 * c[0] - 0.523 * c[1] + 0.312 * c[2];
    let (s, co) = cs;
    let (i2, q2) = (sat * (co * i - s * q), sat * (s * i + co * q));
    [y + 0.956 * i2 + 0.621 * q2, y - 0.272 * i2 - 0.647 * q2, y - 1.106 * i2 + 1.703 * q2]
}

// ---------------------------------------------------------------------------
// Video feedback
// ---------------------------------------------------------------------------

const MIX: &[&str] = &["Add", "Mix (crossfade)", "Key over (input's bright parts)", "Lighten (max)"];

struct Feedback {
    /// The monitor's last frames (newest last), R, G, B.
    ring: Vec<[Vec<f32>; 3]>,
    cam: [Vec<f32>; 3],
    blur: Blur,
    tmp: Vec<f32>,
    /// Roll travelled by the roll speed (°, integrated frame by frame: a
    /// new speed turns on from the current angle).
    roll_ph: Phase,
    /// Dirty mode: the composite round trip of each pass.
    lp: Loop,
    /// (tests: no standard given)
    std_fb: Option<Standard>,
}

// parameter indices
const F_MIX: usize = 0;
const F_IN: usize = 1;
const F_GAIN: usize = 2;
const F_DELAY: usize = 3;
const F_ZOOM: usize = 4;
const F_ROLL: usize = 5;
const F_SPIN: usize = 6;
const F_X: usize = 7;
const F_Y: usize = 8;
const F_YAW: usize = 9;
const F_PITCH: usize = 10;
const F_FLIP: usize = 11;
const F_FOCUS: usize = 12;
const F_SHARP: usize = 13;
const F_HUE: usize = 14;
const F_SAT: usize = 15;
const F_CONTRAST: usize = 16;
const F_BLACK: usize = 17;
const F_NOISE: usize = 18;
const F_ROOM: usize = 19;
const F_KEY: usize = 20;
const F_DIRTY: usize = 21;
const F_DEC: usize = 22;
const F_CBW: usize = 23;
const F_YBW: usize = 24;
const F_CNZ: usize = 25;
const F_PERR: usize = 26;
/// The composite input (whole lines with burst; see `compsim`).
const IN_COMP: usize = 4;

impl Effect for Feedback {
    fn run(&mut self, img: &mut Img, p: &[f32], cx: &FxCtx) {
        let (w, h) = (img.w, img.h);
        let n = w * h;
        let delay = (p[F_DELAY] + 0.5).clamp(1.0, 8.0) as usize;
        if cx.trig || self.ring.first().is_some_and(|f| f[0].len() != n) {
            self.ring.clear();
        }
        while self.ring.len() < delay {
            self.ring.insert(0, [vec![0.0; n], vec![0.0; n], vec![0.0; n]]);
        }
        while self.ring.len() > delay {
            self.ring.remove(0);
        }
        // ((v0.8.159) the standard borrowed, not cloned each frame: the same one)
        if cx.std.is_none() && self.std_fb.is_none() {
            self.std_fb = Some(Standard::new(crate::standard::System::NtscM));
        }
        let std: &Standard = match (cx.std, &self.std_fb) {
            (Some(s), _) => s,
            (None, Some(s)) => s,
            (None, None) => unreachable!(),
        };
        // 0. a composite input, when patched, is the input (decoded by the
        //    mixer: burst-locked); it replaces R, G, B
        if let Some(raw) = &cx.raw {
            decode_raw(raw, IN_COMP, std, cx.line_of_row, w, h, &mut img.c);
        }
        // 1. the camera's view of the monitor (the frame `delay` ago)
        let zoom = p[F_ZOOM].max(0.01);
        let roll = p[F_ROLL].to_radians() + turn_rad(self.roll_ph.at(cx.frame, p[F_SPIN], 1.0 / cx.frame_rate.max(1.0)));
        let (rs, rc) = roll.sin_cos();
        let (px, py) = (p[F_X], p[F_Y]);
        let (ky, kp) = ((p[F_YAW].to_radians()).tan() * 0.5, (p[F_PITCH].to_radians()).tan() * 0.5);
        let flip = p[F_FLIP] >= 0.5;
        let room = p[F_ROOM].max(0.0);
        let src = &self.ring[0];
        for c in self.cam.iter_mut() {
            c.resize(n, 0.0);
        }
        {
            // (v0.8.159) the column's horizontal place (`xc`: its own expressions — centre,
            // flip, aspect) once per column for the frame, the row's (`yc`) once per row,
            // instead of per pixel (two divisions): the same values
            let xcs: Vec<f32> = (0..w)
                .map(|x| {
                    let mut cxp = (x as f32 + 0.5) / w as f32 - 0.5;
                    if flip {
                        cxp = -cxp;
                    }
                    cxp * ASPECT
                })
                .collect();
            let xcs = &xcs;
            let [c0, c1, c2] = &mut self.cam;
            c0.par_chunks_mut(w).zip(c1.par_chunks_mut(w)).zip(c2.par_chunks_mut(w)).enumerate().for_each(|(y, ((r0, r1), r2))| {
                let yc = (y as f32 + 0.5) / h as f32 - 0.5;
                for (x, &xc) in xcs.iter().enumerate() {
                    // camera picture → monitor surface: pan, roll, zoom,
                    // then the slant (a homography: x / (1 + a·x + b·y))
                    let (xr, yr) = ((rc * xc + rs * yc) / zoom, (-rs * xc + rc * yc) / zoom);
                    let d = 1.0 + ky * xr + kp * yr;
                    let (xm, ym) = if d > 0.05 { (xr / d - px * ASPECT * 0.5, yr / d - py * 0.5) } else { (1e9, 1e9) };
                    let (u, v) = (xm / ASPECT + 0.5, ym + 0.5);
                    let o = if (0.0..=1.0).contains(&u) && (0.0..=1.0).contains(&v) {
                        let (fx, fy) = (u * w as f32 - 0.5, v * h as f32 - 0.5);
                        bilinear3(src, w, h, fx, fy)
                    } else {
                        [room; 3]
                    };
                    r0[x] = o[0];
                    r1[x] = o[1];
                    r2[x] = o[2];
                }
            });
        }
        // 2. focus / sharpness
        let (focus, sharp) = (p[F_FOCUS].max(0.0), p[F_SHARP].max(0.0));
        if focus > 0.3 || sharp > 0.0 {
            for c in 0..3 {
                self.tmp.clear();
                self.tmp.extend_from_slice(&self.cam[c]);
                let sig = if focus > 0.3 { focus } else { 1.0 };
                self.blur.gauss(&mut self.tmp, w, h, sig, sig);
                let (cam, bl) = (&mut self.cam[c], &self.tmp);
                cam.par_iter_mut().zip(bl.par_iter()).with_min_len(8192).for_each(|(v, &b)| {
                    let soft = if focus > 0.3 { b } else { *v };
                    *v = soft + sharp * (soft - b);
                });
            }
        }
        // 2b. dirty: the camera's picture goes out as composite and through
        //     the monitor's decoder (one round trip per pass)
        if p[F_DIRTY] >= 0.5 {
            let cfg = LoopCfg { chroma_bw: p[F_CBW] as f64 * 1e6, luma_bw: p[F_YBW] as f64 * 1e6, comb: p[F_DEC] >= 0.5, noise: p[F_CNZ].max(0.0), phase_err: p[F_PERR].to_radians() };
            self.lp.run(&mut self.cam, w, h, std, cx.line_of_row, cx.frame, &cfg);
        }
        // 3. the camera / monitor chain, the input onto the monitor
        let (gain, inl, mix) = (p[F_GAIN], p[F_IN], (p[F_MIX] + 0.5) as usize);
        let hue = p[F_HUE].to_radians().sin_cos();
        let (sat, con, blk, noise, key) = (p[F_SAT], p[F_CONTRAST], p[F_BLACK], p[F_NOISE].max(0.0), p[F_KEY]);
        let frame = cx.frame;
        let newest = self.ring.remove(0);
        let mut out = newest;
        {
            // (v0.8.159) the planes as rows zipped (no index checks), the loop written once per
            // mix mode (`pass!` with the mode's own expression inlined: its `match` taken out of
            // the loop): each pixel's arithmetic the same, in the same order
            let cam = &self.cam;
            let [o0, o1, o2] = &mut out;
            let [i0, i1, i2] = &img.c;
            macro_rules! pass {
                ($onto:expr) => {{
                let onto = $onto;
                o0.par_chunks_mut(w)
                    .zip(o1.par_chunks_mut(w))
                    .zip(o2.par_chunks_mut(w))
                    .zip(cam[0].par_chunks(w).zip(cam[1].par_chunks(w)).zip(cam[2].par_chunks(w)))
                    .zip(i0.par_chunks(w).zip(i1.par_chunks(w)).zip(i2.par_chunks(w)))
                    .enumerate()
                    .for_each(|(y, ((((a, b), c), ((k0, k1), k2)), ((j0, j1), j2)))| {
                        let row = (a.iter_mut().zip(b.iter_mut()).zip(c.iter_mut())).zip(k0.iter().zip(k1).zip(k2)).zip(j0.iter().zip(j1).zip(j2));
                        for (x, ((((a, b), c), ((&c0, &c1), &c2)), ((&n0, &n1), &n2))) in row.enumerate() {
                            let i = y * w + x;
                            let mut v = [c0, c1, c2];
                            if hue.0 != 0.0 || sat != 1.0 {
                                v = hue_sat(v, hue, sat);
                            }
                            for k in v.iter_mut() {
                                *k = ((*k - 0.5) * con + 0.5 + blk) * gain;
                            }
                            if noise > 0.0 {
                                let nz = noise * (hash01((frame << 32) ^ i as u64) - 0.5);
                                for k in v.iter_mut() {
                                    *k += nz;
                                }
                            }
                            let inp = [n0 * inl, n1 * inl, n2 * inl];
                            let m = onto(inp, v);
                            // the monitor clips (black and peak white)
                            *a = m[0].clamp(0.0, 1.0);
                            *b = m[1].clamp(0.0, 1.0);
                            *c = m[2].clamp(0.0, 1.0);
                        }
                    });
                }};
            }
            match mix {
                1 => pass!(|inp: [f32; 3], v: [f32; 3]| [0.5 * (inp[0] + v[0]), 0.5 * (inp[1] + v[1]), 0.5 * (inp[2] + v[2])]),
                2 => pass!(|inp: [f32; 3], v: [f32; 3]| {
                    let k = ((luma(inp) - key) * 10.0 + 0.5).clamp(0.0, 1.0);
                    [v[0] + k * (inp[0] - v[0]), v[1] + k * (inp[1] - v[1]), v[2] + k * (inp[2] - v[2])]
                }),
                3 => pass!(|inp: [f32; 3], v: [f32; 3]| [inp[0].max(v[0]), inp[1].max(v[1]), inp[2].max(v[2])]),
                _ => pass!(|inp: [f32; 3], v: [f32; 3]| [inp[0] + v[0], inp[1] + v[1], inp[2] + v[2]]),
            }
        }
        for c in 0..3 {
            img.c[c].copy_from_slice(&out[c]);
        }
        self.ring.push(out);
    }
    fn reset(&mut self) {
        self.ring.clear();
    }
}

/// Bilinear read of three planes at pixel (x, y) (centres at integers),
/// edges clamped.
#[inline(always)]
fn bilinear3(src: &[Vec<f32>; 3], w: usize, h: usize, x: f32, y: f32) -> [f32; 3] {
    let x = x.clamp(0.0, (w - 1) as f32);
    let y = y.clamp(0.0, (h - 1) as f32);
    let (x0, y0) = (x as usize, y as usize);
    let (x1, y1) = ((x0 + 1).min(w - 1), (y0 + 1).min(h - 1));
    let (fx, fy) = (x - x0 as f32, y - y0 as f32);
    let mut o = [0f32; 3];
    for (c, v) in o.iter_mut().enumerate() {
        // ((v0.8.159) the two rows sliced once: the same four samples)
        let p = &src[c];
        let (r0, r1) = (&p[y0 * w..][..w], &p[y1 * w..][..w]);
        let a = r0[x0] + fx * (r0[x1] - r0[x0]);
        let b = r1[x0] + fx * (r1[x1] - r1[x0]);
        *v = a + fy * (b - a);
    }
    o
}

fn feedback() -> Box<dyn Module> {
    picfx_with(
        "feedback",
        Category::Motion,
        "Video feedback: a camera filming the monitor that shows its own picture. Camera: Zoom (below 1: the monitor seen inside itself — an infinite tunnel; above 1: it grows out of the frame), Roll / Spin (spirals), X / Y (pan: the tunnel drifts), Yaw / Pitch (the camera's angle to the screen: the monitor seen at a slant, the tunnel curls away), Flip (mirror), Focus (each pass softer: glowing), Sharpness. The chain per pass: Hue shift (rainbow tunnels), Saturation, Contrast, Black level, Gain (above 1 blooms to white, below 1 fades), Noise. Room: what the camera sees around the monitor. Delay: frames per pass. The input onto the monitor: add, mix, key over (its parts brighter than Key), or lighten; Input level. Clear (rising edge): the monitor goes black. Composite in: a composite signal as the input (decoded locked to its burst; replaces R, G, B). Dirty: the loop goes through composite video each pass — the camera's encoder (colour bandwidth), the cable (luma bandwidth, noise), the monitor's decoder (notch: cross-colour and dot crawl; or line comb) with a phase error (NTSC: the hue turns every pass; PAL: colour fades instead) — so the picture degrades as it goes down the tunnel.",
        &[port("r", "R"), port("g", "G"), port("b", "B"), port("trig", "Clear"), port("comp", "Composite in")],
        &OUT3,
        vec![
            Param::choice("mix", "Input onto monitor", MIX, 3),
            Param::float("in", "Input level", 0.0, 2.0, 1.0, "×"),
            Param::float("gain", "Gain", 0.0, 2.0, 0.92, "×"),
            Param::int("delay", "Delay", 1, 8, 1),
            Param::log("zoom", "Camera zoom", 0.25, 4.0, 0.9, "×").in_group("Camera"),
            Param::float("roll", "Camera roll", -180.0, 180.0, 4.0, "°").in_group("Camera"),
            Param::float("spin", "Roll speed", -360.0, 360.0, 0.0, "°/s").in_group("Camera"),
            Param::float("x", "Camera X (pan)", -1.0, 1.0, 0.0, "").in_group("Camera"),
            Param::float("y", "Camera Y (tilt)", -1.0, 1.0, 0.0, "").in_group("Camera"),
            Param::float("yaw", "Camera angle: yaw", -60.0, 60.0, 0.0, "°").in_group("Camera"),
            Param::float("pitch", "Camera angle: pitch", -60.0, 60.0, 0.0, "°").in_group("Camera"),
            Param::toggle("flip", "Flip (mirror)", false).in_group("Camera"),
            Param::float("focus", "Defocus", 0.0, 8.0, 0.0, "px").in_group("Camera"),
            Param::float("sharp", "Sharpness", 0.0, 3.0, 0.0, "").in_group("Camera"),
            Param::float("hue", "Hue shift per pass", -180.0, 180.0, 0.0, "°").in_group("Monitor / camera"),
            Param::float("sat", "Saturation per pass", 0.0, 2.0, 1.0, "×").in_group("Monitor / camera"),
            Param::float("con", "Contrast", 0.0, 3.0, 1.0, "×").in_group("Monitor / camera"),
            Param::float("blk", "Black level", -0.3, 0.3, 0.0, "").in_group("Monitor / camera"),
            Param::float("noise", "Noise", 0.0, 0.3, 0.0, "").in_group("Monitor / camera"),
            Param::float("room", "Room (around the monitor)", 0.0, 1.0, 0.0, "").in_group("Monitor / camera"),
            Param::float("key", "Key (key over)", 0.0, 1.0, 0.3, ""),
            Param::toggle("dirty", "Dirty (composite loop)", false).in_group("Dirty"),
            Param::choice("dec", "Monitor decoder", &["Notch (cheap set)", "Line comb"], 0).in_group("Dirty"),
            Param::float("cbw", "Chroma bandwidth", 0.2, 2.0, 0.8, "MHz").in_group("Dirty"),
            Param::float("ybw", "Luma bandwidth", 1.0, 6.0, 3.0, "MHz").in_group("Dirty"),
            Param::float("cnoise", "Composite noise", 0.0, 0.2, 0.02, "").in_group("Dirty"),
            Param::float("perr", "Decoder phase error", -30.0, 30.0, 3.0, "°").in_group("Dirty"),
        ],
        Box::new(Feedback { ring: Vec::new(), cam: Default::default(), blur: Blur::new(), tmp: Vec::new(), roll_ph: Phase::default(), lp: Loop::default(), std_fb: None }),
    )
}

// ---------------------------------------------------------------------------
// Echo trails
// ---------------------------------------------------------------------------

const ECHO_MODES: &[&str] = &["Lighten (max)", "Add", "Mix", "Behind (echoes under the picture)"];

/// Output frames stored at 16 bits (0…1.6) to keep a long delay small.
const Q: f32 = 40000.0;

struct Echo {
    ring: Vec<[Vec<u16>; 3]>,
    prev: [Vec<f32>; 3],
}

impl Effect for Echo {
    fn run(&mut self, img: &mut Img, p: &[f32], cx: &FxCtx) {
        let (w, h) = (img.w, img.h);
        let n = w * h;
        let (delay, decay, mode, key, inl) = ((p[0] + 0.5).clamp(1.0, 30.0) as usize, p[1].clamp(0.0, 1.0), (p[2] + 0.5) as usize, p[3], p[4]);
        let (dx, dy, zoom, rot, hue) = (p[5], p[6], p[7].max(0.01), p[8].to_radians(), p[9].to_radians());
        if cx.trig || self.ring.first().is_some_and(|f| f[0].len() != n) {
            self.ring.clear();
        }
        while self.ring.len() < delay {
            self.ring.insert(0, [vec![0; n], vec![0; n], vec![0; n]]);
        }
        while self.ring.len() > delay {
            self.ring.remove(0);
        }
        // the frame `delay` ago, moved / zoomed / turned (about the centre)
        let old = &self.ring[0];
        for c in self.prev.iter_mut() {
            c.resize(n, 0.0);
        }
        let moved = dx != 0.0 || dy != 0.0 || zoom != 1.0 || rot != 0.0;
        let (rs, rc) = rot.sin_cos();
        let hcs = hue.sin_cos();
        let shue = hue != 0.0;
        {
            let [p0, p1, p2] = &mut self.prev;
            p0.par_chunks_mut(w).zip(p1.par_chunks_mut(w)).zip(p2.par_chunks_mut(w)).enumerate().for_each(|(y, ((a, b), c))| {
                for x in 0..w {
                    let v = if moved {
                        // where this pixel was in the older frame
                        // (in picture heights: the pixels are not square)
                        let xh = (x as f32 - w as f32 * 0.5 - dx) / zoom * ASPECT / w as f32;
                        let yh = (y as f32 - h as f32 * 0.5 - dy) / zoom / h as f32;
                        let (xr, yr) = (rc * xh + rs * yh, -rs * xh + rc * yh);
                        let (fx, fy) = (xr * w as f32 / ASPECT + w as f32 * 0.5, yr * h as f32 + h as f32 * 0.5);
                        if fx < -0.5 || fy < -0.5 || fx > w as f32 - 0.5 || fy > h as f32 - 0.5 {
                            [0.0; 3]
                        } else {
                            let (fx, fy) = (fx.clamp(0.0, (w - 1) as f32), fy.clamp(0.0, (h - 1) as f32));
                            let (x0, y0) = (fx as usize, fy as usize);
                            let (x1, y1) = ((x0 + 1).min(w - 1), (y0 + 1).min(h - 1));
                            let (tx, ty) = (fx - x0 as f32, fy - y0 as f32);
                            let mut o = [0.0f32; 3];
                            for (k, ov) in o.iter_mut().enumerate() {
                                let pl = &old[k];
                                let g = |xx: usize, yy: usize| pl[yy * w + xx] as f32 / Q;
                                let a = g(x0, y0) + tx * (g(x1, y0) - g(x0, y0));
                                let bb = g(x0, y1) + tx * (g(x1, y1) - g(x0, y1));
                                *ov = a + ty * (bb - a);
                            }
                            o
                        }
                    } else {
                        let i = y * w + x;
                        [old[0][i] as f32 / Q, old[1][i] as f32 / Q, old[2][i] as f32 / Q]
                    };
                    let v = if shue { hue_sat(v, hcs, 1.0) } else { v };
                    a[x] = v[0] * decay;
                    b[x] = v[1] * decay;
                    c[x] = v[2] * decay;
                }
            });
        }
        // combine: the (keyed) picture with the echoes
        let mut newest = self.ring.remove(0);
        {
            let prev = &self.prev;
            let [c0, c1, c2] = &mut img.c;
            let [n0, n1, n2] = &mut newest;
            c0.par_iter_mut()
                .zip(c1.par_iter_mut())
                .zip(c2.par_iter_mut())
                .zip(n0.par_iter_mut())
                .zip(n1.par_iter_mut())
                .zip(n2.par_iter_mut())
                .enumerate()
                .with_min_len(4096)
                .for_each(|(i, (((((a, b), c), q0), q1), q2))| {
                    let inp = [*a * inl, *b * inl, *c * inl];
                    let e = [prev[0][i], prev[1][i], prev[2][i]];
                    // only the parts brighter than the key make echoes
                    let kin = if key > 0.0 { ((luma(inp) - key) * 12.0 + 0.5).clamp(0.0, 1.0) } else { 1.0 };
                    let src = [inp[0] * kin, inp[1] * kin, inp[2] * kin];
                    let o = match mode {
                        1 => [src[0] + e[0], src[1] + e[1], src[2] + e[2]],
                        2 => [0.5 * (src[0] + e[0]), 0.5 * (src[1] + e[1]), 0.5 * (src[2] + e[2])],
                        3 => {
                            // echoes behind: the picture where it is (keyed),
                            // the echoes elsewhere
                            [src[0] + (1.0 - kin) * e[0], src[1] + (1.0 - kin) * e[1], src[2] + (1.0 - kin) * e[2]]
                        }
                        _ => [src[0].max(e[0]), src[1].max(e[1]), src[2].max(e[2])],
                    };
                    let st = |v: f32| (v.clamp(0.0, 1.6) * Q) as u16;
                    *q0 = st(o[0]);
                    *q1 = st(o[1]);
                    *q2 = st(o[2]);
                    // what is shown: the picture itself stays whole (the key
                    // only limits what echoes)
                    let show = |k: usize| if mode == 3 { o[k] } else { o[k].max(inp[k] * (1.0 - kin)) };
                    *a = show(0);
                    *b = show(1);
                    *c = show(2);
                });
        }
        self.ring.push(newest);
    }
    fn reset(&mut self) {
        self.ring.clear();
    }
}

fn echo() -> Box<dyn Module> {
    picfx_with(
        "echo",
        Category::Motion,
        "Echo trails (a recursive video delay): every Delay frames an echo of the picture, each one Decay times the last — moving things leave a trail of copies. Each echo can be moved (X / Y, px), zoomed, turned and hue-shifted (streaming, spiralling, rainbow trails). Combined by lighten (the classic trail), add, mix, or behind (echoes only where the picture is not). Key: only the parts brighter than this make echoes (0 = all). Input level. Clear (rising edge): forget the echoes.",
        &[port("r", "R"), port("g", "G"), port("b", "B"), port("trig", "Clear")],
        &OUT3,
        vec![
            Param::int("delay", "Delay", 1, 30, 3),
            Param::float("decay", "Decay", 0.0, 1.0, 0.8, ""),
            Param::choice("mode", "Combine", ECHO_MODES, 0),
            Param::float("key", "Key", 0.0, 1.0, 0.0, ""),
            Param::float("in", "Input level", 0.0, 2.0, 1.0, "×"),
            Param::float("dx", "Move X per echo", -40.0, 40.0, 0.0, "px").in_group("Per echo"),
            Param::float("dy", "Move Y per echo", -40.0, 40.0, 0.0, "px").in_group("Per echo"),
            Param::log("zoom", "Zoom per echo", 0.5, 2.0, 1.0, "×").in_group("Per echo"),
            Param::float("rot", "Turn per echo", -45.0, 45.0, 0.0, "°").in_group("Per echo"),
            Param::float("hue", "Hue per echo", -180.0, 180.0, 0.0, "°").in_group("Per echo"),
        ],
        Box::new(Echo { ring: Vec::new(), prev: Default::default() }),
    )
}

// ---------------------------------------------------------------------------
// Drop shadow / border / outline
// ---------------------------------------------------------------------------

const SH_MODES: &[&str] = &["Drop shadow", "Border (outline around)", "Shadow + border", "Outline only (no fill)", "Extruded (3D) shadow"];
const SH_KEY: &[&str] = &["Fill brightness", "Matte input", "Fill's brightest channel"];

struct Shadow {
    key: Vec<f32>,
    grow: Vec<f32>,
    sh: Vec<f32>,
    blur: Blur,
    /// (v0.8.159) the moved shape's scratch, kept between frames (was a new `Vec` each
    /// frame): `shift` writes every value of it before anything reads it
    tmp: Vec<f32>,
}

/// `src` moved by (dx, dy) pixels (bilinear; outside: 0) into `dst`.
fn shift(src: &[f32], dst: &mut Vec<f32>, w: usize, h: usize, dx: f32, dy: f32) {
    dst.resize(w * h, 0.0);
    dst.par_chunks_mut(w).enumerate().for_each(|(y, row)| {
        for (x, v) in row.iter_mut().enumerate() {
            let (fx, fy) = (x as f32 - dx, y as f32 - dy);
            if fx < 0.0 || fy < 0.0 || fx > (w - 1) as f32 || fy > (h - 1) as f32 {
                *v = 0.0;
                continue;
            }
            let (x0, y0) = (fx as usize, fy as usize);
            let (x1, y1) = ((x0 + 1).min(w - 1), (y0 + 1).min(h - 1));
            let (tx, ty) = (fx - x0 as f32, fy - y0 as f32);
            let a = src[y0 * w + x0] + tx * (src[y0 * w + x1] - src[y0 * w + x0]);
            let b = src[y1 * w + x0] + tx * (src[y1 * w + x1] - src[y1 * w + x0]);
            *v = a + ty * (b - a);
        }
    });
}

impl Effect for Shadow {
    fn run(&mut self, img: &mut Img, p: &[f32], _cx: &FxCtx) {
        let (w, h) = (img.w, img.h);
        let n = w * h;
        let (mode, ksrc, thr, ksoft) = ((p[0] + 0.5) as usize, (p[1] + 0.5) as usize, p[2], p[3].max(1e-3));
        let (bwid, bsoft) = (p[4].max(0.0), p[5].max(0.0));
        let bcol = hsl(p[6] / 360.0, p[7], p[8]);
        let (sx, sy, ssoft, sop) = (p[9], p[10], p[11].max(0.0), p[12].clamp(0.0, 1.0));
        let scol = hsl(p[13] / 360.0, p[14], p[15]);
        let steps = (p[16] + 0.5).clamp(1.0, 64.0) as usize;
        // the key: the matte input, or the fill's brightness / brightest channel
        // ((v0.8.159) the matte borrowed, not copied: the same values)
        let matte: Option<&[f32]> = img.ext.first().filter(|m| m.len() == n).map(|m| &m[..]);
        self.key.resize(n, 0.0);
        {
            let [r, g, b] = &img.c;
            let mt = matte;
            self.key.par_iter_mut().enumerate().with_min_len(8192).for_each(|(i, k)| {
                let v = match (ksrc, mt) {
                    (1, Some(m)) => m[i],
                    (2, _) => r[i].max(g[i]).max(b[i]),
                    _ => 0.299 * r[i] + 0.587 * g[i] + 0.114 * b[i],
                };
                *k = ((v - thr) / ksoft + 0.5).clamp(0.0, 1.0);
            });
        }
        // the border: the key grown by `bwid` px (blurred to that radius and
        // cut low: round corners), softened
        let want_border = matches!(mode, 1..=3);
        if want_border && bwid > 0.0 {
            self.grow.clear();
            self.grow.extend_from_slice(&self.key);
            self.blur.gauss(&mut self.grow, w, h, bwid * 0.6, bwid * 0.6);
            // a blurred edge falls to ~0.03 at ≈ 1.9σ ≈ bwid outside
            let (lo, hi) = (0.03, 0.03 + 0.25 * (1.0 + bsoft));
            self.grow.par_iter_mut().with_min_len(8192).for_each(|v| *v = ((*v - lo) / (hi - lo)).clamp(0.0, 1.0));
            if bsoft > 0.3 {
                self.blur.gauss(&mut self.grow, w, h, bsoft, bsoft);
            }
            // never less than the key itself
            let k = &self.key;
            self.grow.par_iter_mut().zip(k.par_iter()).with_min_len(8192).for_each(|(g, &k)| *g = g.max(k));
        } else {
            self.grow.clear();
            self.grow.extend_from_slice(&self.key);
        }
        // the shadow: the (grown) shape moved and blurred; extruded: many
        // steps along the way, the nearest on top
        let want_shadow = matches!(mode, 0 | 2 | 4);
        self.sh.clear();
        self.sh.resize(n, 0.0);
        let mut ext_col: Vec<f32> = Vec::new();
        if want_shadow {
            // ((v0.8.159) the grown shape borrowed, not copied — nothing writes `grow` here —
            // and the scratch kept in the struct)
            let base = &self.grow;
            let tmp = &mut self.tmp;
            if mode == 4 {
                // extrusion: shapes from far to near, each step's colour from
                // the shadow colour (far) to the border colour (near)
                ext_col.resize(n * 3, 0.0);
                for s in (1..=steps).rev() {
                    let f = s as f32 / steps as f32;
                    shift(base, tmp, w, h, sx * f, sy * f);
                    let c = [scol[0] + (1.0 - f) * (bcol[0] - scol[0]), scol[1] + (1.0 - f) * (bcol[1] - scol[1]), scol[2] + (1.0 - f) * (bcol[2] - scol[2])];
                    let sh = &mut self.sh;
                    sh.par_iter_mut().zip(ext_col.par_chunks_mut(3)).zip(tmp.par_iter()).with_min_len(8192).for_each(|((a, col), &k)| {
                        if k > 0.0 {
                            // over what is behind
                            for j in 0..3 {
                                col[j] = c[j] * k + col[j] * (1.0 - k);
                            }
                            *a = k + *a * (1.0 - k);
                        }
                    });
                }
            } else {
                shift(base, tmp, w, h, sx, sy);
                if ssoft > 0.3 {
                    self.blur.gauss(tmp, w, h, ssoft, ssoft);
                }
                self.sh.copy_from_slice(tmp);
            }
        }
        // composite: background, shadow, border, fill
        // ((v0.8.159) the background planes borrowed, not copied: the same values)
        let bg: Option<[&[f32]; 3]> = if img.ext.len() >= 4 && img.ext[1..4].iter().all(|v| v.len() == n) { Some([&img.ext[1][..], &img.ext[2][..], &img.ext[3][..]]) } else { None };
        img.aux.resize(n, 0.0);
        let (key, grow, sh) = (&self.key, &self.grow, &self.sh);
        let ec = &ext_col;
        let [c0, c1, c2] = &mut img.c;
        c0.par_iter_mut()
            .zip(c1.par_iter_mut())
            .zip(c2.par_iter_mut())
            .zip(img.aux.par_iter_mut())
            .enumerate()
            .with_min_len(4096)
            .for_each(|(i, (((r, g), b), ko))| {
                let fill = [*r, *g, *b];
                let mut o = match &bg {
                    Some(bg) => [bg[0][i], bg[1][i], bg[2][i]],
                    None => [0.0; 3],
                };
                let mut alpha = 0.0f32;
                if want_shadow {
                    let (a, col) = if mode == 4 { (sh[i], [ec[3 * i], ec[3 * i + 1], ec[3 * i + 2]]) } else { (sh[i] * sop, scol) };
                    for j in 0..3 {
                        o[j] += a * (col[j] - o[j]);
                    }
                    alpha = alpha.max(a);
                }
                if want_border {
                    let a = grow[i];
                    for j in 0..3 {
                        o[j] += a * (bcol[j] - o[j]);
                    }
                    alpha = alpha.max(a);
                }
                let k = key[i];
                if mode == 3 {
                    // outline only: the border's ring, the inside open
                    let ring = (grow[i] - k).max(0.0);
                    let bgc = match &bg {
                        Some(bg) => [bg[0][i], bg[1][i], bg[2][i]],
                        None => [0.0; 3],
                    };
                    for j in 0..3 {
                        o[j] = bgc[j] + ring * (bcol[j] - bgc[j]);
                    }
                    alpha = ring;
                } else {
                    for j in 0..3 {
                        o[j] += k * (fill[j] - o[j]);
                    }
                    alpha = alpha.max(k);
                }
                *r = o[0];
                *g = o[1];
                *b = o[2];
                *ko = alpha;
            });
    }
}

// ---------------------------------------------------------------------------
// Picture in picture
// ---------------------------------------------------------------------------

const PIP_SHAPES: &[&str] = &["Rectangle", "Rounded rectangle", "Ellipse", "Diamond"];

/// Picture in picture (a vision mixer's PinP / DVE inset, after the Sony /
/// Roland PinP controls): the inset picture scaled to Size, placed with its
/// centre at X / Y, stretched (Aspect), cropped from each edge (the box
/// shrinks: the picture is not rescaled), its content zoomed / moved inside
/// the box (View), shaped (rectangle, rounded, ellipse, diamond), with a
/// border outside the box, a drop shadow and an opacity. Anti-aliased edges
/// (Edge softness). Out 4: the inset's key (box + border).
struct Pip;

/// Signed distance (picture-height units, < 0 inside) of (x, y) from a box
/// of half sizes (hx, hy) centred at 0: shape 0 rectangle, 1 rounded
/// (corner radius `rad`), 2 ellipse (approximate), 3 diamond.
#[inline(always)]
fn shape_sd(shape: usize, x: f32, y: f32, hx: f32, hy: f32, rad: f32) -> f32 {
    let (ax, ay) = (x.abs(), y.abs());
    match shape {
        1 => {
            let r = rad.min(hx).min(hy).max(0.0);
            let (qx, qy) = (ax - hx + r, ay - hy + r);
            let out = (qx.max(0.0).powi(2) + qy.max(0.0).powi(2)).sqrt();
            out + qx.max(qy).min(0.0) - r
        }
        2 => {
            // scaled to a unit circle, back by the local scale
            let (u, v) = (ax / hx.max(1e-6), ay / hy.max(1e-6));
            let k = (u * u + v * v).sqrt();
            let g = ((u / hx.max(1e-6)).powi(2) + (v / hy.max(1e-6)).powi(2)).sqrt().max(1e-6) / k.max(1e-6);
            (k - 1.0) / g
        }
        3 => {
            let n = (hx * hx + hy * hy).sqrt().max(1e-6);
            (ax * hy + ay * hx - hx * hy) / n
        }
        _ => {
            let (qx, qy) = (ax - hx, ay - hy);
            (qx.max(0.0).powi(2) + qy.max(0.0).powi(2)).sqrt() + qx.max(qy).min(0.0)
        }
    }
}

impl Effect for Pip {
    fn run(&mut self, img: &mut Img, p: &[f32], cx: &FxCtx) {
        let (w, h) = (img.w, img.h);
        let n = w * h;
        let hf = h as f32;
        let (size, px, py, asp) = (p[0].max(0.0), p[1], p[2], p[3].max(0.05));
        let (cl, cr, ct, cb) = (p[4].clamp(0.0, 0.49), p[5].clamp(0.0, 0.49), p[6].clamp(0.0, 0.49), p[7].clamp(0.0, 0.49));
        let (vz, vx, vy) = (p[8].max(0.05), p[9], p[10]);
        let (shape, rad, soft) = (super::lumafx::ix(p[11]).min(PIP_SHAPES.len() - 1), p[12].max(0.0), p[13].max(0.01) / hf);
        let (bw, bcol) = (p[14].max(0.0) / hf, hsl(p[15] / 360.0, p[16], p[17]));
        let (sx, sy, ssoft, sop) = (p[18] / hf, p[19] / hf, p[20].max(0.0) / hf, p[21].clamp(0.0, 1.0));
        let (scol, opac) = (hsl(p[22] / 360.0, p[23], p[24]), p[25].clamp(0.0, 1.0));
        // the scaled inset picture (height `size`, width size × 4:3 ×
        // aspect), its centre; the box: that picture minus the crops
        let (iw, ih) = (size * ASPECT * asp, size);
        let (x0, y0) = (px * ASPECT - iw * 0.5, py - ih * 0.5);
        let (bx0, bx1, by0, by1) = (x0 + cl * iw, x0 + (1.0 - cr) * iw, y0 + ct * ih, y0 + (1.0 - cb) * ih);
        let (bcx, bcy, hx, hy) = (0.5 * (bx0 + bx1), 0.5 * (by0 + by1), 0.5 * (bx1 - bx0).max(0.0), 0.5 * (by1 - by0).max(0.0));
        let rad_u = rad * hx.min(hy);
        // coverage of a distance with an edge `e` wide (0.5 at the edge)
        let cov = |d: f32, e: f32| (0.5 - d / e.max(1e-6)).clamp(0.0, 1.0);
        let inset: Option<[&Vec<f32>; 3]> = if img.ext.len() >= 3 && img.ext[..3].iter().all(|e| e.len() == n) { Some([&img.ext[0], &img.ext[1], &img.ext[2]]) } else { None };
        let aux_used = cx.aux_used;
        let mut key = if aux_used { vec![0.0f32; n] } else { Vec::new() };
        {
            let [c0, c1, c2] = &mut img.c;
            let kp = if aux_used { Some(&mut key) } else { None };
            let body = |y: usize, (r, g, b): (&mut [f32], &mut [f32], &mut [f32]), kr: Option<&mut [f32]>| {
                let yy = (y as f32 + 0.5) / hf;
                let mut kr = kr;
                for x in 0..w {
                    let xx = (x as f32 + 0.5) / w as f32 * ASPECT;
                    let d = shape_sd(shape, xx - bcx, yy - bcy, hx, hy, rad_u);
                    let a_box = if hx > 0.0 && hy > 0.0 { cov(d, soft) } else { 0.0 };
                    let a_all = if hx > 0.0 && hy > 0.0 { cov(d - bw, soft) } else { 0.0 };
                    let mut o = [r[x], g[x], b[x]];
                    // shadow: the box + border moved, softened, under it
                    if sop > 0.0 && hx > 0.0 {
                        let ds = shape_sd(shape, xx - bcx - sx, yy - bcy - sy, hx, hy, rad_u) - bw;
                        let a_sh = cov(ds, soft + 2.0 * ssoft) * sop * opac * (1.0 - a_all);
                        for k in 0..3 {
                            o[k] += a_sh * (scol[k] - o[k]);
                        }
                    }
                    if a_all > 0.0 {
                        // border (outside the box), then the picture
                        let ab = (a_all - a_box) * opac;
                        for k in 0..3 {
                            o[k] += ab * (bcol[k] - o[k]);
                        }
                        if a_box > 0.0 {
                            let u = (xx - x0) / iw.max(1e-6);
                            let v = (yy - y0) / ih.max(1e-6);
                            // View: the content zoomed about the centre, moved
                            let (cu, cv) = (0.5 + (u - 0.5) / vz + vx, 0.5 + (v - 0.5) / vz + vy);
                            let src = match inset {
                                Some(pl) if (0.0..=1.0).contains(&cu) && (0.0..=1.0).contains(&cv) => {
                                    let (fx, fy) = (cu * w as f32 - 0.5, cv * hf - 0.5);
                                    [bilinear(pl[0], w, h, fx, fy), bilinear(pl[1], w, h, fx, fy), bilinear(pl[2], w, h, fx, fy)]
                                }
                                _ => [0.0; 3],
                            };
                            let a = a_box * opac;
                            for k in 0..3 {
                                o[k] += a * (src[k] - o[k]);
                            }
                        }
                    }
                    r[x] = o[0];
                    g[x] = o[1];
                    b[x] = o[2];
                    if let Some(k) = kr.as_deref_mut() {
                        k[x] = a_all * opac;
                    }
                }
            };
            match kp {
                Some(k) => c0.par_chunks_mut(w).zip(c1.par_chunks_mut(w)).zip(c2.par_chunks_mut(w)).zip(k.par_chunks_mut(w)).enumerate().for_each(|(y, (((r, g), b), kr))| body(y, (r, g, b), Some(kr))),
                None => c0.par_chunks_mut(w).zip(c1.par_chunks_mut(w)).zip(c2.par_chunks_mut(w)).enumerate().for_each(|(y, ((r, g), b))| body(y, (r, g, b), None)),
            }
        }
        if aux_used {
            img.aux = key;
        }
    }
}

/// Bilinear read of one plane at pixel (x, y) (centres at integers), edges
/// clamped.
#[inline(always)]
fn bilinear(p: &[f32], w: usize, h: usize, x: f32, y: f32) -> f32 {
    let x = x.clamp(0.0, (w - 1) as f32);
    let y = y.clamp(0.0, (h - 1) as f32);
    let (x0, y0) = (x as usize, y as usize);
    let (x1, y1) = ((x0 + 1).min(w - 1), (y0 + 1).min(h - 1));
    let (fx, fy) = (x - x0 as f32, y - y0 as f32);
    let a = p[y0 * w + x0] + fx * (p[y0 * w + x1] - p[y0 * w + x0]);
    let b = p[y1 * w + x0] + fx * (p[y1 * w + x1] - p[y1 * w + x0]);
    a + fy * (b - a)
}

fn pip() -> Box<dyn Module> {
    picfx_with(
        "pip",
        Category::Mix,
        "Picture in picture (a vision mixer's PinP inset): the Inset picture over the Background. Size (inset height / picture height), X / Y (its centre, 0…1), Aspect (stretch). Crop left / right / top / bottom (the box shrinks, the picture stays put, as on a mixer). View zoom / X / Y: the inset's content zoomed and moved inside its box. Shape: rectangle, rounded (Corner), ellipse, diamond; Edge softness. Border: width (px, outside the box) and colour. Shadow: X / Y (px), softness, opacity, colour. Opacity: the whole inset. Out 4: the inset's key (box + border).",
        &[port("r", "BG R"), port("g", "BG G"), port("b", "BG B"), port("ir", "Inset R"), port("ig", "Inset G"), port("ib", "Inset B")],
        &[port("r", "R"), port("g", "G"), port("b", "B"), port("k", "Key")],
        vec![
            Param::float("size", "Size", 0.0, 1.0, 0.35, "").in_group("Position"),
            Param::float("x", "X (centre)", -0.5, 1.5, 0.72, "").in_group("Position"),
            Param::float("y", "Y (centre)", -0.5, 1.5, 0.28, "").in_group("Position"),
            Param::log("aspect", "Aspect", 0.25, 4.0, 1.0, "").in_group("Position"),
            Param::float("crop_l", "Crop left", 0.0, 0.49, 0.0, "").in_group("Crop"),
            Param::float("crop_r", "Crop right", 0.0, 0.49, 0.0, "").in_group("Crop"),
            Param::float("crop_t", "Crop top", 0.0, 0.49, 0.0, "").in_group("Crop"),
            Param::float("crop_b", "Crop bottom", 0.0, 0.49, 0.0, "").in_group("Crop"),
            Param::log("vzoom", "View zoom", 1.0, 8.0, 1.0, "×").in_group("View"),
            Param::float("vx", "View X", -0.5, 0.5, 0.0, "").in_group("View"),
            Param::float("vy", "View Y", -0.5, 0.5, 0.0, "").in_group("View"),
            Param::choice("shape", "Shape", PIP_SHAPES, 0).in_group("Shape"),
            Param::float("corner", "Corner radius", 0.0, 1.0, 0.25, "").in_group("Shape"),
            Param::float("esoft", "Edge softness", 0.0, 10.0, 0.8, "px").in_group("Shape"),
            Param::float("bw", "Border width", 0.0, 30.0, 3.0, "px").in_group("Border"),
            Param::float("bh", "Border hue", 0.0, 360.0, 0.0, "°").in_group("Border"),
            Param::float("bs", "Border saturation", 0.0, 1.0, 0.0, "").in_group("Border"),
            Param::float("bl", "Border lightness", 0.0, 1.0, 0.9, "").in_group("Border"),
            Param::float("sx", "Shadow X", -60.0, 60.0, 8.0, "px").in_group("Shadow"),
            Param::float("sy", "Shadow Y", -60.0, 60.0, 6.0, "px").in_group("Shadow"),
            Param::float("ssoft", "Shadow softness", 0.0, 20.0, 4.0, "px").in_group("Shadow"),
            Param::float("sop", "Shadow opacity", 0.0, 1.0, 0.5, "").in_group("Shadow"),
            Param::float("sh", "Shadow hue", 0.0, 360.0, 0.0, "°").in_group("Shadow"),
            Param::float("ss", "Shadow saturation", 0.0, 1.0, 0.0, "").in_group("Shadow"),
            Param::float("sl", "Shadow lightness", 0.0, 1.0, 0.0, "").in_group("Shadow"),
            Param::float("opac", "Opacity", 0.0, 1.0, 1.0, ""),
        ],
        Box::new(Pip),
    )
}

fn shadow() -> Box<dyn Module> {
    picfx_with(
        "shadow",
        Category::Motion,
        "Drop shadow / border / outline (a character generator's edge effects) for text or any keyed picture. The key: the fill's brightness (above Threshold, Softness), the Matte input, or the fill's brightest channel. Modes: drop shadow (moved X / Y px, softness, opacity, colour), border (an outline grown Width px around the shape, soft edge, colour), shadow + border, outline only (the ring alone, the inside open), extruded 3D shadow (Steps copies along X / Y from the shadow colour to the border colour). Background: the BG inputs, else black. Out 4: the combined key.",
        &[port("r", "Fill R"), port("g", "Fill G"), port("b", "Fill B"), port("matte", "Matte"), port("bgr", "BG R"), port("bgg", "BG G"), port("bgb", "BG B")],
        &[port("r", "R"), port("g", "G"), port("b", "B"), port("k", "Key")],
        vec![
            Param::choice("mode", "Mode", SH_MODES, 2),
            Param::choice("ksrc", "Key from", SH_KEY, 0),
            Param::float("thr", "Threshold", 0.0, 1.0, 0.3, ""),
            Param::float("ksoft", "Key softness", 0.001, 0.5, 0.08, ""),
            Param::float("bw", "Border width", 0.0, 30.0, 3.0, "px").in_group("Border"),
            Param::float("bsoft", "Border softness", 0.0, 10.0, 0.5, "px").in_group("Border"),
            Param::float("bh", "Border hue", 0.0, 360.0, 50.0, "°").in_group("Border"),
            Param::float("bs", "Border saturation", 0.0, 1.0, 0.9, "").in_group("Border"),
            Param::float("bl", "Border lightness", 0.0, 1.0, 0.5, "").in_group("Border"),
            Param::float("sx", "Shadow X", -60.0, 60.0, 6.0, "px").in_group("Shadow"),
            Param::float("sy", "Shadow Y", -60.0, 60.0, 5.0, "px").in_group("Shadow"),
            Param::float("ssoft", "Shadow softness", 0.0, 20.0, 3.0, "px").in_group("Shadow"),
            Param::float("sop", "Shadow opacity", 0.0, 1.0, 0.8, "").in_group("Shadow"),
            Param::float("sh", "Shadow hue", 0.0, 360.0, 0.0, "°").in_group("Shadow"),
            Param::float("ss", "Shadow saturation", 0.0, 1.0, 0.0, "").in_group("Shadow"),
            Param::float("sl", "Shadow lightness", 0.0, 1.0, 0.0, "").in_group("Shadow"),
            Param::int("steps", "Extrude steps", 1, 64, 16).in_group("Shadow"),
        ],
        Box::new(Shadow { key: Vec::new(), grow: Vec::new(), sh: Vec::new(), blur: Blur::new(), tmp: Vec::new() }),
    )
}

/// The Motion modules of this file: (id, browser name). (Picture in
/// picture is listed with the Mix modules in `modules`.)
pub fn list() -> Vec<(&'static str, &'static str)> {
    vec![("feedback", "Video feedback (camera + monitor)"), ("echo", "Echo trails"), ("shadow", "Drop shadow / border / outline")]
}

/// Make a module of this file by id (None: not one of them).
pub fn make(kind: &str, _std: &Standard) -> Option<Box<dyn Module>> {
    Some(match kind {
        "feedback" => feedback(),
        "echo" => echo(),
        "shadow" => shadow(),
        "pip" => pip(),
        _ => return None,
    })
}

/// The browser's RGB badges (see `modules::rgb_io`): (RGB in, RGB out),
/// None for ids not of this file.
pub fn rgb_io(id: &str) -> Option<(bool, bool)> {
    match id {
        "feedback" | "echo" | "shadow" | "pip" => Some((true, true)),
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The inset lands in its box (centre X / Y, size), the border around
    /// it, the background elsewhere; crop shrinks the box, not the picture.
    #[test]
    fn pip_places_the_inset() {
        let (w, h) = (160, 120);
        let mut im = Img::new(w, h);
        for c in 0..3 {
            im.c[c].iter_mut().for_each(|v| *v = 0.2);
        }
        // inset: a horizontal ramp in red, green 0.8
        let ramp: Vec<f32> = (0..w * h).map(|i| (i % w) as f32 / w as f32).collect();
        im.ext = vec![ramp, vec![0.8; w * h], vec![0.0; w * h]];
        let mut p: Vec<f32> = pip_defaults();
        p[0] = 0.5; // size
        p[1] = 0.5; // x
        p[2] = 0.5; // y
        p[14] = 4.0; // border px
        p[21] = 0.0; // no shadow
        let mut fx = Pip;
        let mut a = im.clone();
        fx.run(&mut a, &p, &FxCtx::plain(0, false));
        let at = |im: &Img, x: usize, y: usize, c: usize| im.c[c][y * w + x];
        // centre: the inset's middle (ramp 0.5), corner: background
        assert!((at(&a, w / 2, h / 2, 0) - 0.5).abs() < 0.03 && (at(&a, w / 2, h / 2, 1) - 0.8).abs() < 0.01);
        assert!((at(&a, 2, 2, 0) - 0.2).abs() < 1e-6);
        // box 0.5 high: rows 30…90; the border just outside (white-ish)
        assert!(at(&a, w / 2, 28, 1) > 0.85, "border {}", at(&a, w / 2, 28, 1));
        assert!((at(&a, w / 2, 20, 1) - 0.2).abs() < 1e-6);
        // crop the left half: the left part is background, the right part
        // still shows the same place of the picture
        p[4] = 0.4;
        let mut b = im.clone();
        fx.run(&mut b, &p, &FxCtx::plain(0, false));
        assert!((at(&b, w / 2 - 20, h / 2, 1) - 0.2).abs() < 1e-6);
        assert!((at(&b, w / 2 + 10, h / 2, 0) - at(&a, w / 2 + 10, h / 2, 0)).abs() < 1e-6);
    }

    fn pip_defaults() -> Vec<f32> {
        let m = pip();
        m.params().0.iter().map(|q| q.value).collect()
    }

    fn img_with_square(w: usize, h: usize, x0: usize, y0: usize, s: usize, v: f32) -> Img {
        let mut im = Img::new(w, h);
        for y in y0..y0 + s {
            for x in x0..x0 + s {
                for c in 0..3 {
                    im.c[c][y * w + x] = v;
                }
            }
        }
        im
    }

    /// Zoomed-out feedback: the square shows again smaller (a tunnel), and
    /// gain < 1 fades the copies.
    #[test]
    fn feedback_makes_a_tunnel() {
        let (w, h) = (96, 72);
        let mut fx = Feedback { ring: Vec::new(), cam: Default::default(), blur: Blur::new(), tmp: Vec::new(), roll_ph: Phase::default(), lp: Loop::default(), std_fb: None };
        let mut p = vec![0.0f32; 27];
        p[F_MIX] = 3.0;
        p[F_IN] = 1.0;
        p[F_GAIN] = 0.9;
        p[F_DELAY] = 1.0;
        p[F_ZOOM] = 0.5;
        p[F_SAT] = 1.0;
        p[F_CONTRAST] = 1.0;
        let mut last = Img::new(w, h);
        for f in 0..6 {
            // a ring frame: white border, black inside
            let mut im = Img::new(w, h);
            for y in 0..h {
                for x in 0..w {
                    if x < 4 || y < 4 || x >= w - 4 || y >= h - 4 {
                        for c in 0..3 {
                            im.c[c][y * w + x] = 1.0;
                        }
                    }
                }
            }
            fx.run(&mut im, &p, &FxCtx::plain(f, false));
            last = im;
        }
        // half size copy of the border: at x ≈ w/4, row h/2
        let at = |x: usize, y: usize| last.c[0][y * w + x];
        assert!(at(w / 4 + 1, h / 2) > 0.5, "inner copy missing: {}", at(w / 4 + 1, h / 2));
        assert!(at(w / 4 + 1, h / 2) < 0.95, "copy not faded");
        assert!(at(w / 2, h / 2) < 0.3);
        // dirty: the same loop through composite each pass — a coloured
        // ring comes back different (band-limited, hue turned), finite
        let run = |dirty: bool| {
            let mut fx = Feedback { ring: Vec::new(), cam: Default::default(), blur: Blur::new(), tmp: Vec::new(), roll_ph: Phase::default(), lp: Loop::default(), std_fb: None };
            let mut q = p.clone();
            q[F_DIRTY] = if dirty { 1.0 } else { 0.0 };
            q[F_CBW] = 0.8;
            q[F_YBW] = 3.0;
            q[F_PERR] = 20.0;
            let mut out = Img::new(w, h);
            for f in 0..6 {
                let mut im = Img::new(w, h);
                for y in 0..h {
                    for x in 0..w {
                        if x < 8 || y < 8 || x >= w - 8 || y >= h - 8 {
                            im.c[0][y * w + x] = 0.9;
                            im.c[1][y * w + x] = 0.2;
                            im.c[2][y * w + x] = 0.1;
                        }
                    }
                }
                fx.run(&mut im, &q, &FxCtx::plain(f, false));
                out = im;
            }
            out
        };
        let (a, b) = (run(false), run(true));
        assert!(b.c.iter().all(|c| c.iter().all(|v| v.is_finite())));
        let diff: f32 = (0..3).map(|c| a.c[c].iter().zip(&b.c[c]).map(|(x, y)| (x - y).abs()).sum::<f32>()).sum::<f32>() / (3 * w * h) as f32;
        assert!(diff > 0.01, "dirty made no difference ({diff})");
    }

    /// Echo: a moving square leaves copies behind, each dimmer.
    #[test]
    fn echo_leaves_copies() {
        let (w, h) = (120, 40);
        let mut fx = Echo { ring: Vec::new(), prev: Default::default() };
        let p = [1.0, 0.7, 0.0, 0.0, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0];
        let mut last = Img::new(w, h);
        for f in 0..8 {
            let mut im = img_with_square(w, h, 10 + 10 * f, 15, 6, 1.0);
            fx.run(&mut im, &p, &FxCtx::plain(f as u64, false));
            last = im;
        }
        let at = |x: usize| last.c[1][18 * w + x];
        let (now, one, two) = (at(83), at(73), at(63));
        assert!((now - 1.0).abs() < 1e-3, "{now}");
        assert!((one - 0.7).abs() < 0.01, "{one}");
        assert!((two - 0.49).abs() < 0.01, "{two}");
    }

    /// Border: light around the shape; outline only: the inside empty;
    /// drop shadow: dark offset copy over a bright background.
    #[test]
    fn border_outline_and_shadow() {
        let (w, h) = (80, 60);
        let p = |mode: f32| vec![mode, 0.0, 0.3, 0.05, 3.0, 0.0, 50.0, 0.9, 0.5, 6.0, 5.0, 0.0, 1.0, 0.0, 0.0, 0.0, 8.0];
        let mut fx = Shadow { key: Vec::new(), grow: Vec::new(), sh: Vec::new(), blur: Blur::new(), tmp: Vec::new() };
        let mut im = img_with_square(w, h, 30, 20, 20, 1.0);
        fx.run(&mut im, &p(1.0), &FxCtx::plain(0, false));
        // a pixel 2 px left of the square: border colour (yellowish)
        let i = 30 * w + 28;
        assert!(im.c[0][i] > 0.5 && im.c[2][i] < 0.3, "border {:?}", (im.c[0][i], im.c[1][i], im.c[2][i]));
        assert!(im.c[0][30 * w + 40] > 0.99, "fill lost");
        let mut ol = img_with_square(w, h, 30, 20, 20, 1.0);
        fx.run(&mut ol, &p(3.0), &FxCtx::plain(0, false));
        assert!(ol.c[0][30 * w + 40] < 0.05, "outline: inside not open");
        assert!(ol.c[0][30 * w + 28] > 0.5, "outline missing");
        // drop shadow over a white background
        let mut sh = img_with_square(w, h, 30, 20, 20, 1.0);
        sh.ext = vec![Vec::new(), vec![1.0; w * h], vec![1.0; w * h], vec![1.0; w * h]];
        fx.run(&mut sh, &p(0.0), &FxCtx::plain(0, false));
        // below-right of the square (inside the moved copy): dark
        let j = (20 + 20 + 2) * w + (30 + 20 + 3);
        assert!(sh.c[1][j] < 0.4, "no shadow: {}", sh.c[1][j]);
        assert!(sh.c[1][5 * w + 5] > 0.99, "background lost");
    }
}
