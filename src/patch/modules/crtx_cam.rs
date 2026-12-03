//! CRTX camera (v0.8.108 and v0.8.109, DECISIONS 299 and 300): the CRTX
//! virtual camera as a source of R, G, B — the room and the TV as that
//! camera sees them, for video feedback (CRTX camera → Encoder → the TV
//! CRTX shows → …).
//!
//! The virtual camera (CRTX tab, "Virtual camera") is the lens: its picture
//! is linear light (scRGB, 1.0 = 80 cd/m²), a picture each tube frame. The
//! pickup behind it:
//!
//! - Saticon or vidicon (v0.8.109): three tubes (R, G, B) of the size
//!   chosen, simulated in CRTX (`ntsc_crtx::tubecam`): the light through
//!   each faceplate (RTX rays: halation, the mesh's and electrodes' flare),
//!   the photoconductive layer storing it, the beam (its electrons traced
//!   through the tube's fields) reading it line by line on the CRT stream's
//!   clock. The fields it reads come back as signal currents; this module is
//!   the camera's electronics: the head amplifier's noise (a FET's, after the
//!   Plumbicon's), the video bandwidth, black set, white balance, gain,
//!   aperture correction, gamma correction to Rec.709, white clip. An auto
//!   iris keeps the picture's level by the lens's f-number. Black while the
//!   tube is being set up (seconds, the first time), CRTX is closed or the
//!   virtual camera is off. The camera's frames (its fields 2m and 2m + 1,
//!   the first field's rows and the second's) go out each once and in order,
//!   one kept in reserve, as a frame synchroniser passes a camera's frames
//!   (v0.8.113: before, each frame took the newest field of each parity,
//!   so whenever the newest was a first field the frame showed the newer
//!   field first — the motion stepped back and forth — and fields were
//!   repeated or dropped as the patch's frames fell against the camera's).
//! - The lens picture (no tube, v0.8.108): each frame of the patch takes two
//!   of the virtual camera's pictures about a field apart (the older for the
//!   first field's rows), scaled by the exposure and gamma-encoded with the
//!   Rec.709 curve.
//!
//! Video in (v0.8.116): when patched, the camera films that video instead of
//! the room — a receiver decodes it (as the Decoder module does, one frame
//! late) and the picture stands in front of the lens as an image plane
//! filling the view, lit from within at "Video in: white" (a monitor's
//! light; the display's gamma 2.4 undone): the tubes' optics (the RTX rays
//! through the faceplates), targets and beams film it (`vcam::PLANE`; CRTX
//! must be open, the virtual camera need not be on); the lens picture is
//! that light, exposed and encoded.

use super::desc;
use crate::decoder::{decoder_params, Decoder};
use crate::dsp::Rng;
use crate::patch::{port, Category, Desc, Io, Module, Port, Raster};
use crate::stage::Block;
use crate::stage::{FieldImage, Param, ParamSet};
use crate::standard::{Scan, Standard};
use ntsc_crtx::tubecam::spec::{Kind, Photo, Size, Spec};
use ntsc_crtx::tubecam::{self, Request, ScanGeom, Scanned};
use ntsc_crtx::vcam::{Plane, Shot, FEED, PLANE};
use std::sync::{Arc, OnceLock};
use std::time::Instant;

const INS: [Port; 1] = [port("video", "Video in")];
const OUTS: [Port; 3] = [port("r", "R"), port("g", "G"), port("b", "B")];

const PICKUPS: &[&str] = &["Lens picture (no tube)", "Saticon (three tubes)", "Vidicon (three tubes)"];
const TUBE_SIZES: &[&str] = &["2/3\"", "1\""];
const DETAIL: &[&str] = &["1 element a row (fast)", "2 elements a row", "3 elements a row (fine)"];

pub struct CrtxCam {
    d: Desc,
    p: ParamSet,
    raster: Option<Raster>,
    s525: bool,
    field_s: f64,
    fields: [FieldImage; 2],
    /// The two pictures last used (held while no new ones come).
    used: Option<[Arc<Shot>; 2]>,
    /// The tubes' scan (the patch's raster), the scanned fields last made
    /// into the picture (their numbers), the camera frame last sent out
    /// (its fields 2m and 2m + 1), the noise.
    scan: ScanGeom,
    shown: [u64; 2],
    frame_out: Option<u64>,
    rng: Rng,
    salt: u64,
    /// The auto iris's f-number (its own: the patch sets the knobs from
    /// their nodes every frame; the Iris knob is where it starts and the
    /// manual setting).
    iris: f64,
    /// (v0.8.116) Video in: the receiver decoding it (made when patched), the
    /// picture's number, whether this module put a picture in front of the lens.
    dec: Option<Decoder>,
    plane_seq: u64,
    plane_on: bool,
}

impl CrtxCam {
    pub fn new(std: &Standard) -> Self {
        let d = Desc {
            frame_only: true,
            modulatable: false,
            ..desc(
                "crtx_cam",
                Category::Io,
                "The CRTX virtual camera's picture (CRTX tab → Virtual camera: on, then place it with the sliders) as R, G, B: the room and the TV as that camera sees them. Patch it into an Encoder and the TV CRTX shows, and point the camera at the screen: video feedback. Video in: the camera films that video instead (decoded, standing in front of the lens as a picture lit from within; CRTX open, the virtual camera need not be on). Each frame takes two of the camera's pictures a field apart (the two fields of an interlaced camera); the tubes' fields come as the camera's own frames, each once and in order. Exposure scales the light (stops); the output is gamma-encoded (Rec.709). The loop's delay is the receiver's queue to the tube (8 fields, more while the RTX sound plays: the picture waits for the sound) plus a frame or two. Black while CRTX is closed or the camera off.",
                &INS,
                &OUTS,
                None,
            )
        };
        let p = ParamSet::new(vec![
            Param::choice("pickup", "Pickup", PICKUPS, 1),
            Param::float("exposure", "Exposure (gain)", -8.0, 8.0, 0.0, "stops"),
            Param::log("plane_cd", "Video in: white", 10.0, 1000.0, 100.0, "cd/m²"),
            Param::choice("tube_size", "Tube size", TUBE_SIZES, 0).in_group("Tubes"),
            Param::log("iris", "Iris", 1.4, 22.0, 2.8, "f/").in_group("Tubes"),
            Param::toggle("auto_iris", "Auto iris", true).in_group("Tubes"),
            Param::float("target_v", "Target voltage (vidicon)", 10.0, 60.0, 30.0, "V").in_group("Tubes"),
            Param::float("beam", "Beam current", 0.25, 3.0, 1.0, "× rated").in_group("Tubes"),
            Param::float("focus", "Focus", 0.9, 1.1, 1.0, "× best").in_group("Tubes"),
            Param::float("bias", "Bias light", 0.0, 20.0, 5.0, "nA").in_group("Tubes"),
            Param::float("temp", "Faceplate temperature", 10.0, 60.0, 30.0, "°C").in_group("Tubes"),
            Param::float("rays", "RTX rays for the optics", 0.0, 50.0, 50.0, "% of the GPU").in_group("Tubes"),
            Param::choice("detail", "Target detail", DETAIL, 1).in_group("Tubes"),
            Param::toggle("noise", "Head-amplifier noise", true).in_group("Camera electronics"),
            Param::float("aperture", "Aperture correction", 0.0, 1.0, 0.5, "").in_group("Camera electronics"),
            Param::toggle("gamma", "Gamma correction (Rec.709)", true).in_group("Camera electronics"),
        ]);
        CrtxCam {
            d,
            p,
            raster: None,
            s525: true,
            field_s: 1.0 / std.field_rate,
            fields: [FieldImage::black(0, 0), FieldImage::black(0, 0)],
            used: None,
            scan: ScanGeom::default(),
            shown: [u64::MAX; 2],
            frame_out: None,
            rng: Rng(0xC0FF_EE15_7AB1_E001),
            salt: 0,
            iris: f64::NAN,
            dec: None,
            plane_seq: 0,
            plane_on: false,
        }
    }

    /// The tube camera's request from the parameters.
    fn request(&self, kind: Kind) -> Request {
        Request {
            kind,
            size: if self.p.idx("tube_size") == 0 { Size::TwoThirds } else { Size::One },
            v_target: self.p.get("target_v") as f64,
            beam: self.p.get("beam") as f64,
            focus: self.p.get("focus") as f64,
            bias_na: self.p.get("bias") as f64,
            temp_c: self.p.get("temp") as f64,
            f_number: if self.p.on("auto_iris") && self.iris.is_finite() { self.iris } else { self.p.get("iris") as f64 },
            ray_share: (self.p.get("rays") as f64 / 100.0).clamp(0.0, 0.5),
            detail: self.p.idx("detail") as u32 + 1,
            scan: self.scan,
        }
    }

    /// The camera frame for this frame of the patch: its fields 2m (the
    /// first field's rows) and 2m + 1 (the second's), of this tube. Each
    /// frame once and in order, the next after the last sent: one more
    /// waiting is kept in reserve (the patch's frames come a little early or
    /// late against the camera's: the reserve takes that up), more waiting
    /// are dropped down to one in reserve, none waiting sends the last again
    /// (a frame synchroniser: whole frames repeated or dropped only when the
    /// clocks part, as when the CRT skips its drive). The first frame, or
    /// after the camera started again (its numbers from 0): the newest.
    /// `Err(true)`: none of this tube's fields at all; `Err(false)`: no
    /// whole frame yet.
    fn pick_frame(&mut self, req: &Request) -> Result<[Arc<Scanned>; 2], bool> {
        let feed = tubecam::FIELDS.lock().unwrap();
        let mine: Vec<&Arc<Scanned>> = feed.list.iter().filter(|f| f.req.kind == req.kind && f.req.size == req.size).collect();
        if mine.is_empty() {
            return Err(true);
        }
        let field = |n: u64| mine.iter().find(|f| f.n == n).map(|f| (*f).clone());
        let frame = |m: u64| Some([field(2 * m)?, field(2 * m + 1)?]);
        let newest = mine.iter().filter(|f| f.n % 2 == 1 && field(f.n - 1).is_some()).map(|f| f.n / 2).max().ok_or(false)?;
        // (code for the hiccup log: 0 the next, 1 the last again, 2 the
        // newest, 3 + k: k frames dropped)
        let (m, code) = match self.frame_out {
            Some(last) if last <= newest => match newest - last {
                0 => (last, 1),
                1 | 2 => (last + 1, 0),
                d => (newest - 1, 3 + (d - 2)),
            },
            _ => (newest, 2),
        };
        let out = frame(m).or_else(|| frame(newest)).ok_or(false)?;
        self.frame_out = Some(out[0].n / 2);
        // (v0.8.123) each frame's pick into the hiccup recorder (its "vcam" rows): a repeat is a
        // frame the picture stands still
        crate::hiccup::rec(crate::hiccup::kind::VCAM, [out[0].n / 2, newest, code, crate::hiccup::dur_us(out[1].at.elapsed()), mine.len() as u64]);
        Ok(out)
    }

    /// (v0.8.116) Video in: when patched, a receiver decodes it (with its
    /// default settings: an ideal one, one frame late, as the Decoder module)
    /// and its picture goes in front of the lens (`vcam::PLANE`: linear light,
    /// the display's gamma 2.4 undone, white at the "Video in: white"
    /// luminance). The decoded frame's codes (RGBA, the raster's size) come
    /// back for the lens picture. Unpatched: the picture taken away.
    fn video_in(&mut self, io: &Io) -> Option<Vec<u8>> {
        let Some(v) = io.input(0) else {
            if self.plane_on {
                *PLANE.lock().unwrap() = None;
                self.plane_on = false;
            }
            self.dec = None;
            return None;
        };
        let (w, h) = self.raster.as_ref().map(|r| (r.width, r.height))?;
        if self.dec.as_ref().is_none_or(|d| d.std.system != io.std.system) {
            let mut d = Decoder::new(io.std.clone());
            d.set_params(&decoder_params());
            d.want_pair = true;
            self.dec = Some(d);
        }
        let dec = self.dec.as_mut().unwrap();
        let mut b = Block::new();
        b.video = v.iter().map(|&x| if x.is_finite() { x } else { 0.0 }).collect();
        dec.feed_block(&b);
        dec.fields_out.clear();
        let fr: &[u8] = if dec.pair_frame.len() >= w * h * 4 { &dec.pair_frame } else { &dec.frame };
        if fr.len() < w * h * 4 {
            return None;
        }
        let codes = fr[..w * h * 4].to_vec();
        let white = self.p.get("plane_cd") / 80.0;
        let lut: Vec<f32> = (0..256).map(|c| (c as f32 / 255.0).powf(2.4) * white).collect();
        let rgb: Vec<f32> = codes.chunks_exact(4).flat_map(|px| [lut[px[0] as usize], lut[px[1] as usize], lut[px[2] as usize]]).collect();
        self.plane_seq += 1;
        *PLANE.lock().unwrap() = Some(Arc::new(Plane { w: w as u32, h: h as u32, rgb, seq: self.plane_seq, at: Instant::now() }));
        self.plane_on = true;
        Some(codes)
    }

    /// The two pictures for this frame: the newest, and before it the newest
    /// at least most of a field older (the first field's).
    fn pick(&mut self) -> Option<[Arc<Shot>; 2]> {
        let feed = FEED.lock().unwrap();
        let Some(b) = feed.shots.back().cloned() else {
            self.used = None;
            return None;
        };
        if self.used.as_ref().is_some_and(|u| u[1].seq == b.seq) {
            // (v0.8.123) no new picture: the frame repeats (hiccup log)
            crate::hiccup::rec(crate::hiccup::kind::VCAM, [b.seq, self.used.as_ref().map_or(0, |u| u[0].seq), 1, crate::hiccup::dur_us(b.at.elapsed()), feed.shots.len() as u64]);
            return self.used.clone();
        }
        let a = feed
            .shots
            .iter()
            .rev()
            .find(|s| b.at.duration_since(s.at).as_secs_f64() >= 0.75 * self.field_s && (s.w, s.h) == (b.w, b.h))
            .or_else(|| feed.shots.iter().find(|s| (s.w, s.h) == (b.w, b.h)))
            .cloned()
            .unwrap_or_else(|| b.clone());
        crate::hiccup::rec(crate::hiccup::kind::VCAM, [b.seq, a.seq, 0, crate::hiccup::dur_us(b.at.elapsed()), feed.shots.len() as u64]);
        self.used = Some([a, b]);
        self.used.clone()
    }
}

/// The camera's electronics for one scanned field into the field image's
/// rows of that field: per tube, the head amplifier's noise on the signal
/// current, the video bandwidth, black set, white balance and gain (the
/// tube's rated white current = 1), aperture correction, gamma correction,
/// white clip. Returns the green channel's mean and near-peak level
/// (linear, for the auto iris).
fn electronics(f: &Scanned, img: &mut FieldImage, seed: u64, gain: f64, noise: bool, aperture: f32, gamma: bool) -> (f64, f64) {
    use rayon::prelude::*;
    let spec = Spec::get(f.req.kind, f.req.size);
    let (lines, samples) = (f.lines as usize, f.samples as usize);
    let fs = samples as f64 / f.req.scan.t_active;
    // the FET head amplifier (Philips Technical Review 27, 1966): its noise
    // voltage (200 Ω equivalent) across the input's 25 pF: a current noise
    // rising with frequency (the first difference of white noise, matched
    // below fs/2); the beam's shot noise
    const KT: f64 = 1.380_649e-23 * 300.0;
    const Q: f64 = 1.602_176_634e-19;
    let fet = (25e-12f64.powi(2) * 4.0 * KT * 200.0 * fs.powi(3) / 2.0).sqrt() as f32;
    let shot = (Q * fs) as f32;
    // white balance: the green tube's current for a white over each tube's
    // (the bands' shares of the light, through the layer's response)
    let wb = |k: usize| match spec.photo {
        Photo::Blocking { .. } => spec.band[1] / spec.band[k],
        Photo::Ohmic { gamma, .. } => (spec.band[1] / spec.band[k]).powf(gamma),
    };
    let tube_gamma = match spec.photo {
        Photo::Blocking { .. } => 1.0,
        Photo::Ohmic { gamma, .. } => gamma,
    };
    // the video bandwidth: a 2-pole Butterworth at 5.5 MHz
    let kk = (std::f64::consts::PI * (5.5e6 / fs).min(0.45)).tan();
    let norm = 1.0 / (1.0 + std::f64::consts::SQRT_2 * kk + kk * kk);
    let (b0, a1, a2) = ((kk * kk * norm) as f32, (2.0 * (kk * kk - 1.0) * norm) as f32, ((1.0 - std::f64::consts::SQRT_2 * kk + kk * kk) * norm) as f32);
    let scale = 2f64.powf(gain) / spec.white;
    let gains: [f32; 3] = std::array::from_fn(|k| (scale * wb(k)) as f32);
    let dark: [f32; 3] = std::array::from_fn(|k| f.dark[k] as f32);
    // each tube's lines in parallel (the noise of each line its own,
    // seeded by the field and the line)
    let mut lin = vec![0.0f32; 3 * lines * samples];
    lin.par_chunks_mut(samples).enumerate().for_each(|(row, out)| {
        let k = row / lines;
        let cur = &f.current[row * samples..(row + 1) * samples];
        let mut rng = Rng(crate::dsp::salted(seed, row as u64 + 1));
        let (mut x1, mut x2, mut y1, mut y2, mut prev) = (0.0f32, 0.0f32, 0.0f32, 0.0f32, 0.0f32);
        for (si, o) in out.iter_mut().enumerate() {
            let mut i = cur[si];
            if noise {
                let w = fet * gauss4(&mut rng);
                i += w - prev + (shot * i.max(0.0)).sqrt() * gauss4(&mut rng);
                prev = w;
            }
            let y = b0 * (i + 2.0 * x1 + x2) - a1 * y1 - a2 * y2;
            (x2, x1, y2, y1) = (x1, i, y1, y);
            *o = (y - dark[k]) * gains[k];
        }
    });
    // the gamma corrector: Rec.709 of the light (the tube's own gamma
    // undone), as a table
    let lut = Transfer::new(if gamma { Some(tube_gamma as f32) } else { None });
    // aperture correction (a cosine corrector each way: two samples across,
    // the field's lines above and below), the gamma, the clip: each of the
    // field's rows in parallel (a pair of picture rows, the field's one)
    let row_parity = f.req.scan.row_parity[f.field as usize] as usize;
    let w = img.w;
    let at = |k: usize, l: usize, si: usize| lin[(k * lines + l) * samples + si];
    let stats: Vec<(f64, Vec<f32>)> = img
        .rgb
        .par_chunks_mut(2 * w * 3)
        .enumerate()
        .map(|(l, pair)| {
            let mut sum = 0.0f64;
            let mut peak = Vec::new();
            if l >= lines || pair.len() < (row_parity + 1) * w * 3 {
                return (sum, peak);
            }
            let row = &mut pair[row_parity * w * 3..(row_parity + 1) * w * 3];
            let (up, down) = (l.saturating_sub(1), (l + 1).min(lines - 1));
            for k in 0..3 {
                for si in 0..samples.min(w) {
                    let x = at(k, l, si);
                    let hd = x - 0.5 * (at(k, l, si.saturating_sub(2)) + at(k, l, (si + 2).min(samples - 1)));
                    let vd = x - 0.5 * (at(k, up, si) + at(k, down, si));
                    let x = x + aperture * (hd + vd);
                    if k == 1 {
                        sum += x as f64;
                        if si % 4 == 0 && l % 4 == 0 {
                            peak.push(x);
                        }
                    }
                    row[si * 3 + k] = lut.at(x).clamp(-0.05, 1.1);
                }
            }
            (sum, peak)
        })
        .collect();
    let sum_g: f64 = stats.iter().map(|s| s.0).sum();
    let mut peak: Vec<f32> = stats.into_iter().flat_map(|s| s.1).collect();
    peak.sort_by(|a, b| a.total_cmp(b));
    let p98 = peak.get(peak.len() * 98 / 100).copied().unwrap_or(0.0) as f64;
    (sum_g / (lines * samples) as f64, p98)
}

/// A unit-variance Gaussian (Irwin–Hall of four, as `Rng::gauss`) from one
/// draw: its four 16-bit parts.
#[inline]
fn gauss4(rng: &mut Rng) -> f32 {
    let x = rng.next_u64();
    let s = (x & 0xFFFF) + ((x >> 16) & 0xFFFF) + ((x >> 32) & 0xFFFF) + (x >> 48);
    (s as f32 * (1.0 / 65536.0) - 2.0) * 1.732_050_8
}

/// The gamma corrector as a table: Rec.709 of x^(1/tube gamma) from 0 to
/// 1.25 (linear between entries; 4.5 x below 0, as the curve's toe; none:
/// x itself).
struct Transfer {
    table: Option<Vec<f32>>,
}

impl Transfer {
    const TOP: f32 = 1.25;
    const N: usize = 4096;

    fn new(tube_gamma: Option<f32>) -> Transfer {
        Transfer { table: tube_gamma.map(|g| (0..=Self::N).map(|i| oetf((i as f32 / Self::N as f32 * Self::TOP).powf(1.0 / g))).collect()) }
    }

    fn at(&self, x: f32) -> f32 {
        let Some(t) = &self.table else { return x };
        if x <= 0.0 {
            return 4.5 * x;
        }
        let p = (x / Self::TOP * Self::N as f32).min(Self::N as f32 - 1e-3);
        let i = p as usize;
        t[i] + (t[i + 1] - t[i]) * (p - i as f32)
    }
}

/// IEEE half to f32, through a table.
fn half_lut() -> &'static [f32] {
    static LUT: OnceLock<Vec<f32>> = OnceLock::new();
    LUT.get_or_init(|| {
        (0..=u16::MAX)
            .map(|h| {
                let s = if h & 0x8000 != 0 { -1.0 } else { 1.0 };
                let e = ((h >> 10) & 0x1f) as i32;
                let m = (h & 0x3ff) as f32;
                match e {
                    0 => s * m * 2f32.powi(-24),
                    31 => 0.0,
                    _ => s * (1.0 + m / 1024.0) * 2f32.powi(e - 15),
                }
            })
            .collect()
    })
}

/// The Rec.709 camera curve (continued above 1 for highlights).
fn oetf(l: f32) -> f32 {
    if l < 0.018 {
        4.5 * l.max(0.0)
    } else {
        1.099 * l.powf(0.45) - 0.099
    }
}

/// One shot's rows of one field into a field image (720 × height), bilinear,
/// linear light × `gain`, encoded. `rows`: which field's rows.
fn fill(img: &mut FieldImage, shot: &Shot, gain: f32, s525: bool, field: usize) {
    use rayon::prelude::*;
    let (w, h) = (img.w, img.h);
    let (sw, sh) = (shot.w as usize, shot.h as usize);
    let lut = half_lut();
    // (each output pixel's place in the shot, pixel centres matched)
    let xs: Vec<(usize, usize, f32)> = (0..w)
        .map(|x| {
            let u = ((x as f32 + 0.5) / w as f32 * sw as f32 - 0.5).clamp(0.0, (sw - 1) as f32);
            let x0 = u.floor() as usize;
            (x0, (x0 + 1).min(sw - 1), u - x0 as f32)
        })
        .collect();
    let tex = &shot.texels;
    img.rgb.par_chunks_mut(w * 3).enumerate().take(h).for_each(|(row, dst)| {
        if crate::encoder::row_field(s525, row) != field {
            return;
        }
        let v = ((row as f32 + 0.5) / h as f32 * sh as f32 - 0.5).clamp(0.0, (sh - 1) as f32);
        let y0 = v.floor() as usize;
        let (y1, fy) = ((y0 + 1).min(sh - 1), v - y0 as f32);
        for (x, &(x0, x1, fx)) in xs.iter().enumerate() {
            for c in 0..3 {
                let at = |xx: usize, yy: usize| lut[tex[(yy * sw + xx) * 4 + c] as usize];
                let top = at(x0, y0) + (at(x1, y0) - at(x0, y0)) * fx;
                let bot = at(x0, y1) + (at(x1, y1) - at(x0, y1)) * fx;
                dst[x * 3 + c] = oetf((top + (bot - top) * fy) * gain).min(4.0);
            }
        }
    });
}

impl Module for CrtxCam {
    fn desc(&self) -> &Desc {
        &self.d
    }
    fn params(&self) -> &ParamSet {
        &self.p
    }
    fn params_mut(&mut self) -> &mut ParamSet {
        &mut self.p
    }
    fn set_salt(&mut self, salt: u64) {
        self.salt = salt;
        self.rng = Rng(crate::dsp::salted(0xC0FF_EE15_7AB1_E001, salt));
    }
    fn reset(&mut self, std: &Standard) {
        let r = Raster::new(std);
        self.fields = [FieldImage::black(r.width, r.height), FieldImage::black(r.width, r.height)];
        self.s525 = std.scan == Scan::L525;
        self.field_s = 1.0 / std.field_rate;
        self.used = None;
        self.shown = [u64::MAX; 2];
        self.frame_out = None;
        // the tubes scan the patch's raster: its line timing, each field's
        // first picture line after the field starts, its rows, 720 samples
        let t_line = std.spl as f64 / std.fs;
        let mut line_off = [0.0; 2];
        let mut row_parity = [0u32; 2];
        for f in 0..2 {
            if let Some(row) = (0..r.height).find(|&row| crate::encoder::row_field(self.s525, row) == f) {
                row_parity[f] = (row % 2) as u32;
                let i = r.line_of_row[row];
                line_off[f] = ((i + r.lines - r.field_first[i]) % r.lines) as f64 * t_line;
            }
        }
        self.scan = ScanGeom { field_rate: std.field_rate, t_line, t_active: std.active_end - std.active_start, h_front: std.active_start, line_off, rows: r.height as u32, row_parity, samples: r.width as u32 };
        self.raster = Some(r);
    }
    fn process(&mut self, io: &mut Io) {
        // (v0.8.116) Video in: decoded and put in front of the lens
        let codes = self.video_in(io);
        let pickup = self.p.idx("pickup");
        if let (0, Some(codes)) = (pickup, codes.as_ref()) {
            // the lens picture of the picture in front of the lens: its light (the display's
            // gamma undone, at its white) exposed and encoded, a table of the 256 codes
            let gain = 2f32.powf(self.p.get("exposure"));
            let white = self.p.get("plane_cd") / 80.0;
            let lut: Vec<f32> = (0..256).map(|c| oetf((c as f32 / 255.0).powf(2.4) * white * gain).min(4.0)).collect();
            for f in self.fields.iter_mut() {
                for (d, px) in f.rgb.chunks_exact_mut(3).zip(codes.chunks_exact(4)) {
                    d[0] = lut[px[0] as usize];
                    d[1] = lut[px[1] as usize];
                    d[2] = lut[px[2] as usize];
                }
            }
        } else if pickup == 0 {
            let gain = 2f32.powf(self.p.get("exposure"));
            match self.pick() {
                Some([a, b]) if a.w > 0 && a.h > 0 => {
                    fill(&mut self.fields[0], &a, gain, self.s525, 0);
                    fill(&mut self.fields[1], &b, gain, self.s525, 1);
                }
                _ => {
                    for f in self.fields.iter_mut() {
                        f.rgb.fill(0.0);
                    }
                }
            }
        } else {
            // the tubes: ask CRTX for them, take the fields they read
            let req = self.request(if pickup == 1 { Kind::Saticon } else { Kind::Vidicon });
            *tubecam::REQUEST.lock().unwrap() = Some((req, Instant::now()));
            let picked = match self.pick_frame(&req) {
                Ok([a, b]) => [Some(a), Some(b)],
                Err(none) => {
                    if none {
                        for f in self.fields.iter_mut() {
                            f.rgb.fill(0.0);
                        }
                        self.shown = [u64::MAX; 2];
                        self.frame_out = None;
                    }
                    [None, None]
                }
            };
            let (noise, aperture, gamma) = (self.p.on("noise"), self.p.get("aperture"), self.p.on("gamma"));
            let gain = self.p.get("exposure") as f64;
            // the auto iris: the green's mean to 40 % of white, its near
            // peak under 100 %, by the f-number (the light goes as 1/N²), a
            // step each field read, about half a second (30 fields) to settle
            // (a servo iris; faster hunts with the feedback loop's delay).
            // Off: the knob's.
            let auto = self.p.on("auto_iris");
            if !auto || !self.iris.is_finite() {
                self.iris = self.p.get("iris") as f64;
            }
            for (fi, f) in picked.iter().enumerate() {
                let Some(f) = f else { continue };
                if self.shown[fi] == f.n {
                    continue;
                }
                self.shown[fi] = f.n;
                let seed = crate::dsp::salted(self.rng.0, f.n);
                let (mean, p98) = electronics(f, &mut self.fields[fi], seed, gain, noise, aperture, gamma);
                if auto {
                    let over = (mean / 0.4).max(p98 / 1.0).max(1e-3);
                    self.iris = (self.iris * over.powf(0.5 / 30.0)).clamp(1.4, 22.0);
                }
            }
        }
        let r = self.raster.as_ref().unwrap();
        if io.outs.len() == 3 && io.outs.iter().all(|o| o.len() == r.frame_len) {
            let [o0, o1, o2] = &mut io.outs[..] else { unreachable!() };
            r.rasterize_into(self.s525, [&self.fields[0], &self.fields[1]], [&mut o0[..], &mut o1[..], &mut o2[..]]);
        } else {
            let mut planes: [Vec<f32>; 3] = Default::default();
            r.rasterize(self.s525, [&self.fields[0], &self.fields[1]], &mut planes);
            for (o, p) in io.outs.iter_mut().zip(&planes) {
                let n = o.len().min(p.len());
                o[..n].copy_from_slice(&p[..n]);
            }
        }
    }
    fn as_any(&mut self) -> &mut dyn std::any::Any {
        self
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::standard::System;

    /// Two pictures a field apart: the older one's light in the first
    /// field's rows, the newer's in the second's, encoded (Rec.709), × the
    /// exposure; none: black.
    #[test]
    fn takes_two_pictures_into_the_two_fields() {
        let std = Standard::new(System::NtscM);
        let mut m = CrtxCam::new(&std);
        m.reset(&std);
        // (the lens picture itself, no tube)
        m.params_mut().set("pickup", 0.0);
        let half = |v: f32| -> u16 {
            // (exact for these values: 0.25 and 0.5)
            let e = v.log2().floor() as i32;
            (((e + 15) as u16) << 10) | (((v / 2f32.powi(e) - 1.0) * 1024.0) as u16)
        };
        let (w, h) = (8u32, 6u32);
        let shot = |v: f32| -> Vec<u16> { (0..w * h).flat_map(|_| [half(v), half(v), half(v), half(1.0)]).collect() };
        let t0 = std::time::Instant::now();
        {
            let mut f = FEED.lock().unwrap();
            f.clear();
            f.put(&shot(0.25), w, h);
            f.shots[0] = Arc::new(Shot { w, h, texels: shot(0.25), seq: f.seq, at: t0 });
            f.put(&shot(0.5), w, h);
            let s = f.seq;
            *f.shots.back_mut().unwrap() = Arc::new(Shot { w, h, texels: shot(0.5), seq: s, at: t0 + std::time::Duration::from_secs_f64(1.0 / 59.94) });
        }
        let r = Raster::new(&std);
        let mut outs = vec![vec![0.0f32; r.frame_len]; 3];
        let run = |m: &mut CrtxCam, outs: &mut Vec<Vec<f32>>| {
            let ins: Vec<Option<&[f32]>> = vec![];
            let mut audio = (Vec::new(), Vec::new());
            let pm = vec![crate::patch::PMod { sig: None, depth: 0.0 }; 1];
            let used = [true; 3];
            let n = r.frame_len;
            let mut io = Io { std: &std, r: &r, abs: 0, frame: 0, n, ins: &ins, outs: outs.iter_mut().map(|o| &mut o[..]).collect(), band_in: &[], band_out: Vec::new(), pm: &pm, audio: &mut audio, audio2: None, used: &used, native: None, t0: 0.0, hold: 1 };
            m.process(&mut io);
        };
        run(&mut m, &mut outs);
        // a picture row in the middle of each field
        let s525 = true;
        let mid = |field: usize| (100..200).find(|&row| crate::encoder::row_field(s525, row) == field).unwrap();
        let at = |outs: &Vec<Vec<f32>>, row: usize| outs[1][r.line_of_row[row] * r.spl + (r.act0 + r.act1) / 2];
        let (first, second) = (at(&outs, mid(0)), at(&outs, mid(1)));
        assert!((first - oetf(0.25)).abs() < 0.02, "first field {first} (want {})", oetf(0.25));
        assert!((second - oetf(0.5)).abs() < 0.02, "second field {second} (want {})", oetf(0.5));
        // + 1 stop
        m.params_mut().set("exposure", 1.0);
        run(&mut m, &mut outs);
        assert!((at(&outs, mid(0)) - oetf(0.5)).abs() < 0.02, "{}", at(&outs, mid(0)));
        // no pictures: black
        FEED.lock().unwrap().clear();
        run(&mut m, &mut outs);
        assert!(at(&outs, mid(0)).abs() < 1e-4 && at(&outs, mid(1)).abs() < 1e-4);
    }

    /// (v0.8.116) Video in: a grey picture encoded to composite, patched into the camera — the
    /// lens picture is that grey's light (decoded; the display's gamma undone, at the white
    /// luminance; exposed, Rec.709) and the picture stands in front of the lens (`PLANE`, the
    /// raster's size); unpatched, it goes.
    #[test]
    fn films_its_video_input() {
        let std = Standard::new(System::NtscM);
        let mut m = CrtxCam::new(&std);
        m.reset(&std);
        m.params_mut().set("pickup", 0.0);
        let r = Raster::new(&std);
        let (w, h) = (std.width, std.height);
        let mut e = crate::encoder::Encoder::new(std.clone());
        let ep = crate::encoder::encoder_params();
        let grey = FieldImage::from_rgb8(w, h, &vec![128u8; w * h * 3]);
        let mut block = Block::new();
        let mut outs = vec![vec![0.0f32; r.frame_len]; 3];
        let mut run = |m: &mut CrtxCam, outs: &mut Vec<Vec<f32>>, patched: bool| {
            e.encode_block([&grey, &grey], &mut block, &ep);
            let v = block.video.clone();
            let ins: Vec<Option<&[f32]>> = vec![patched.then_some(&v[..])];
            let mut audio = (Vec::new(), Vec::new());
            let pm = vec![crate::patch::PMod { sig: None, depth: 0.0 }; 2];
            let used = [true; 3];
            let mut io = Io { std: &std, r: &r, abs: 0, frame: 0, n: r.frame_len, ins: &ins, outs: outs.iter_mut().map(|o| &mut o[..]).collect(), band_in: &[], band_out: Vec::new(), pm: &pm, audio: &mut audio, audio2: None, used: &used, native: None, t0: 0.0, hold: 1 };
            m.process(&mut io);
        };
        for _ in 0..4 {
            run(&mut m, &mut outs, true);
        }
        let row = 240;
        let at = |outs: &Vec<Vec<f32>>, c: usize| outs[c][r.line_of_row[row] * r.spl + (r.act0 + r.act1) / 2];
        let want = oetf((128.0f32 / 255.0).powf(2.4) * 100.0 / 80.0);
        for c in 0..3 {
            assert!((at(&outs, c) - want).abs() < 0.03, "channel {c}: {} (want {want})", at(&outs, c));
        }
        {
            let p = PLANE.lock().unwrap().clone().expect("a picture in front of the lens");
            assert_eq!((p.w as usize, p.h as usize), (w, h));
            let mid = p.rgb[(h / 2 * w + w / 2) * 3];
            assert!((mid - (128.0f32 / 255.0).powf(2.4) * 1.25).abs() < 0.03, "{mid}");
        }
        run(&mut m, &mut outs, false);
        assert!(PLANE.lock().unwrap().is_none());
    }

    /// The camera's electronics on scanned fields: the tubes' rated white
    /// current (each tube's share of a white: the bands) on all three,
    /// white balanced, gives 100 % white (Rec.709 1.0) on R, G and B; the
    /// dark current alone gives black; the head amplifier's noise on white
    /// is a camera's (an SNR of 36–46 dB in the 5.5 MHz band).
    /// (The tests that use the tube camera's field feed, one at a time.)
    static FEED_TESTS: std::sync::Mutex<()> = std::sync::Mutex::new(());

    #[test]
    fn tube_fields_through_the_electronics() {
        let _one = FEED_TESTS.lock().unwrap_or_else(|e| e.into_inner());
        let std = Standard::new(System::NtscM);
        let mut m = CrtxCam::new(&std);
        m.reset(&std);
        for (k, v) in [("auto_iris", 0.0), ("aperture", 0.0), ("noise", 0.0), ("gamma", 1.0)] {
            m.params_mut().set(k, v);
        }
        let spec = Spec::get(Kind::Saticon, Size::TwoThirds);
        let req = m.request(Kind::Saticon);
        let (lines, samples) = (m.scan.rows / 2, m.scan.samples);
        let dark = 0.5e-9;
        let field = |n: u64, level: f64| {
            let mut current = Vec::new();
            for k in 0..3 {
                let i = (spec.white * level * spec.band[k] / spec.band[1] + dark) as f32;
                current.extend(std::iter::repeat_n(i, (lines * samples) as usize));
            }
            Scanned { n, field: (n % 2) as u32, lines, samples, current, req, dark: [dark; 3], at: Instant::now() }
        };
        let r = Raster::new(&std);
        let mut outs = vec![vec![0.0f32; r.frame_len]; 3];
        let run = |m: &mut CrtxCam, outs: &mut Vec<Vec<f32>>| {
            let ins: Vec<Option<&[f32]>> = vec![];
            let mut audio = (Vec::new(), Vec::new());
            let pm = vec![crate::patch::PMod { sig: None, depth: 0.0 }; 1];
            let used = [true; 3];
            let n = r.frame_len;
            let mut io = Io { std: &std, r: &r, abs: 0, frame: 0, n, ins: &ins, outs: outs.iter_mut().map(|o| &mut o[..]).collect(), band_in: &[], band_out: Vec::new(), pm: &pm, audio: &mut audio, audio2: None, used: &used, native: None, t0: 0.0, hold: 1 };
            m.process(&mut io);
        };
        let feed = |fields: [Scanned; 2]| {
            let mut f = tubecam::FIELDS.lock().unwrap();
            f.clear();
            for x in fields {
                f.put(x);
            }
        };
        // the middle of the picture, a row of each field
        let at = |outs: &Vec<Vec<f32>>, c: usize, row: usize, x: usize| outs[c][r.line_of_row[row] * r.spl + r.act0 + (r.act1 - r.act0) * x / 720];
        feed([field(10, 1.0), field(11, 1.0)]);
        run(&mut m, &mut outs);
        for c in 0..3 {
            for row in [200, 201] {
                let v = at(&outs, c, row, 360);
                assert!((v - 1.0).abs() < 0.01, "channel {c} row {row}: {v}");
            }
        }
        feed([field(12, 0.0), field(13, 0.0)]);
        run(&mut m, &mut outs);
        assert!(at(&outs, 1, 200, 360).abs() < 0.005, "{}", at(&outs, 1, 200, 360));
        // noise on white, linear (gamma off)
        m.params_mut().set("noise", 1.0);
        m.params_mut().set("gamma", 0.0);
        feed([field(14, 1.0), field(15, 1.0)]);
        run(&mut m, &mut outs);
        let vals: Vec<f64> = (100..380).flat_map(|row| (100..620).map(move |x| (row, x))).map(|(row, x)| at(&outs, 1, row, x) as f64).collect();
        let mean = vals.iter().sum::<f64>() / vals.len() as f64;
        let sd = (vals.iter().map(|v| (v - mean).powi(2)).sum::<f64>() / vals.len() as f64).sqrt();
        let snr = 20.0 * (mean / sd).log10();
        eprintln!("white {mean:.4}, noise {sd:.5} rms: SNR {snr:.1} dB");
        assert!((mean - 1.0).abs() < 0.01 && (36.0..46.0).contains(&snr), "{mean} {snr}");
        tubecam::FIELDS.lock().unwrap().clear();
    }

    /// The camera's frames go out as a camera gives them: fields 2m and
    /// 2m + 1 (the first field's rows, then the second's: never the newer
    /// first), each frame once and in order through the patch's frames
    /// coming early or late, one in reserve, a frame again only when none
    /// waits, down to one in reserve when many wait; the newest after the
    /// camera started again (v0.8.113: the hiccups and the motion stepping
    /// back and forth).
    #[test]
    fn sends_the_cameras_frames_in_order() {
        let _one = FEED_TESTS.lock().unwrap_or_else(|e| e.into_inner());
        let std = Standard::new(System::NtscM);
        let mut m = CrtxCam::new(&std);
        m.reset(&std);
        let req = m.request(Kind::Saticon);
        let put = |ns: std::ops::Range<u64>| {
            let mut f = tubecam::FIELDS.lock().unwrap();
            for n in ns {
                f.put(Scanned { n, field: (n % 2) as u32, lines: 1, samples: 1, current: vec![0.0; 3], req, dark: [0.0; 3], at: Instant::now() });
            }
        };
        let pick = |m: &mut CrtxCam| m.pick_frame(&req).map(|[a, b]| (a.n, b.n));
        tubecam::FIELDS.lock().unwrap().clear();
        assert_eq!(pick(&mut m), Err(true));
        // (only a first field: no whole frame yet)
        put(10..11);
        assert_eq!(pick(&mut m), Err(false));
        // the newest a first field: the whole frame before it
        put(11..13);
        assert_eq!(pick(&mut m), Ok((10, 11)));
        // a frame each time, early or late: each once, in order
        put(13..17);
        assert_eq!(pick(&mut m), Ok((12, 13)));
        assert_eq!(pick(&mut m), Ok((14, 15)));
        assert_eq!(pick(&mut m), Ok((14, 15)), "none waiting: the last again");
        put(17..21);
        assert_eq!(pick(&mut m), Ok((16, 17)));
        put(21..23);
        assert_eq!(pick(&mut m), Ok((18, 19)));
        assert_eq!(pick(&mut m), Ok((20, 21)));
        // fallen behind: on to one before the newest
        put(23..31);
        assert_eq!(pick(&mut m), Ok((26, 27)));
        assert_eq!(pick(&mut m), Ok((28, 29)));
        // the camera started again: its newest frame
        tubecam::FIELDS.lock().unwrap().clear();
        put(0..6);
        assert_eq!(pick(&mut m), Ok((4, 5)));
        tubecam::FIELDS.lock().unwrap().clear();
    }

    /// (Timing: the camera electronics for one field, and the whole
    /// module's frame with two new fields.)
    #[test]
    #[ignore]
    fn bench_electronics() {
        let std = Standard::new(System::NtscM);
        let mut m = CrtxCam::new(&std);
        m.reset(&std);
        let req = m.request(Kind::Saticon);
        let (lines, samples) = (m.scan.rows / 2, m.scan.samples);
        let rng = Rng(7);
        let current: Vec<f32> = (0..3 * lines * samples).map(|i| (0.1e-6 + 0.05e-6 * ((i % 97) as f64 / 97.0)) as f32).collect();
        let f = Scanned { n: 1, field: 1, lines, samples, current, req, dark: [5e-9; 3], at: Instant::now() };
        let mut img = FieldImage::black(720, 486);
        let t = Instant::now();
        for n in 0..10 {
            electronics(&f, &mut img, crate::dsp::salted(rng.0, n), 0.0, true, 0.5, true);
        }
        eprintln!("electronics: {:.2} ms a field", t.elapsed().as_secs_f64() * 100.0);
    }

    /// The auto iris keeps its own f-number (the patch sets every knob from
    /// its node each frame, so a knob it set would not hold): fields
    /// brighter than white close it, field after field, into the next
    /// request; the Iris knob stays where it was set; off, the knob's.
    #[test]
    fn auto_iris_holds_its_own_setting() {
        let _one = FEED_TESTS.lock().unwrap_or_else(|e| e.into_inner());
        let std = Standard::new(System::NtscM);
        let mut m = CrtxCam::new(&std);
        m.reset(&std);
        m.params_mut().set("noise", 0.0);
        let spec = Spec::get(Kind::Saticon, Size::TwoThirds);
        let (lines, samples) = (m.scan.rows / 2, m.scan.samples);
        let r = Raster::new(&std);
        let mut outs = vec![vec![0.0f32; r.frame_len]; 3];
        let mut n = 100u64;
        let mut run = |m: &mut CrtxCam, outs: &mut Vec<Vec<f32>>| {
            let req = m.request(Kind::Saticon);
            {
                let mut f = tubecam::FIELDS.lock().unwrap();
                for _ in 0..2 {
                    let current: Vec<f32> = (0..3).flat_map(|k| std::iter::repeat_n((2.0 * spec.white * spec.band[k] / spec.band[1]) as f32, (lines * samples) as usize)).collect();
                    f.put(Scanned { n, field: (n % 2) as u32, lines, samples, current, req, dark: [0.0; 3], at: Instant::now() });
                    n += 1;
                }
            }
            let ins: Vec<Option<&[f32]>> = vec![];
            let mut audio = (Vec::new(), Vec::new());
            let pm = vec![crate::patch::PMod { sig: None, depth: 0.0 }; 1];
            let used = [true; 3];
            let mut io = Io { std: &std, r: &r, abs: 0, frame: 0, n: r.frame_len, ins: &ins, outs: outs.iter_mut().map(|o| &mut o[..]).collect(), band_in: &[], band_out: Vec::new(), pm: &pm, audio: &mut audio, audio2: None, used: &used, native: None, t0: 0.0, hold: 1 };
            m.process(&mut io);
        };
        tubecam::FIELDS.lock().unwrap().clear();
        for _ in 0..10 {
            run(&mut m, &mut outs);
        }
        let shut = m.request(Kind::Saticon).f_number;
        assert!(shut > 4.0 && (m.p.get("iris") - 2.8).abs() < 1e-3, "auto f/{shut}, knob f/{}", m.p.get("iris"));
        m.params_mut().set("auto_iris", 0.0);
        run(&mut m, &mut outs);
        assert!((m.request(Kind::Saticon).f_number - 2.8).abs() < 1e-3);
        tubecam::FIELDS.lock().unwrap().clear();
    }
}
