//! The virtual camera (v0.8.108, DECISIONS 299): a second camera in the
//! CRTX room, placed and turned by sliders, drawn by the tube thread after
//! the view's own camera (`crt_gpu`'s second view: the same tube light, its
//! own picture). Its pictures go to the patch's "CRTX camera" source through
//! `FEED`, for video feedback: CRTX camera → Camera (tube / CCD) → … → the
//! TV CRTX shows.

use crt_gpu::Camera;
use glam::Vec3;
use std::collections::VecDeque;
use std::sync::{Arc, Mutex};
use std::time::Instant;

/// Where the virtual camera stands, where it looks, its lens and picture.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct VCam {
    pub on: bool,
    /// Position, metres: x to the right of the screen, y up, z out of the
    /// screen towards the viewer (the screen's centre is at 0, 0, 0; the
    /// view starts at 0, 0, 1.15).
    pub pos: [f32; 3],
    /// Pan (+ right), tilt (+ up), twist (+ clockwise as seen from behind
    /// the camera: the picture turns the other way), degrees. 0, 0, 0
    /// looks straight at the screen, level.
    pub pan: f32,
    pub tilt: f32,
    pub twist: f32,
    /// Vertical field of view, degrees (the zoom).
    pub fov: f32,
    /// Picture size, pixels (4:3, the TV picture's shape).
    pub size: (u32, u32),
}

impl Default for VCam {
    fn default() -> Self {
        VCam { on: false, pos: [0.0, 0.0, 1.0], pan: 0.0, tilt: 0.0, twist: 0.0, fov: 30.0, size: (640, 480) }
    }
}

/// The picture sizes offered (4:3).
pub const SIZES: [(u32, u32); 3] = [(320, 240), (640, 480), (960, 720)];

impl VCam {
    /// The direction it looks (unit): pan and tilt from straight at the
    /// screen (−z).
    pub fn forward(&self) -> Vec3 {
        let (p, t) = (self.pan.to_radians(), self.tilt.to_radians());
        Vec3::new(p.sin() * t.cos(), t.sin(), -p.cos() * t.cos())
    }

    /// The renderer's camera for it.
    pub fn camera(&self) -> Camera {
        let pos = Vec3::from(self.pos);
        Camera { pos, target: pos + self.forward(), fov_y_deg: self.fov, roll_deg: self.twist }
    }

    /// Put where a camera stands, looking where it looks (position, pan,
    /// tilt, field of view and roll taken from it).
    pub fn take_from(&mut self, c: &Camera) {
        let f = (c.target - c.pos).normalize_or(Vec3::NEG_Z);
        self.pos = c.pos.to_array();
        self.pan = f.x.atan2(-f.z).to_degrees();
        self.tilt = f.y.clamp(-1.0, 1.0).asin().to_degrees();
        self.twist = c.roll_deg;
        self.fov = c.fov_y_deg;
    }

    /// Turn to look at the screen's centre from where it stands.
    pub fn aim_at_screen(&mut self) {
        let c = Camera { pos: Vec3::from(self.pos), target: Vec3::ZERO, fov_y_deg: self.fov, roll_deg: self.twist };
        if Vec3::from(self.pos).length() > 1e-4 {
            self.take_from(&c);
        }
    }
}

/// The camera's motion as it follows its sliders (v0.8.109): critically
/// damped, time constant `FOLLOW_S`, pan and twist the short way round. The
/// sliders move in steps (a pixel of slider is millimetres, and the UI sends
/// them when it repaints, not each tube frame); the camera glides between
/// them as a camera on a fluid head does, at the tube's frame rate.
#[derive(Clone, Copy, Debug, Default)]
pub struct Follow {
    cur: [f32; 7],
    vel: [f32; 7],
    on: bool,
}

/// The follower's time constant (s).
pub const FOLLOW_S: f32 = 0.05;

impl Follow {
    fn pose(v: &VCam) -> [f32; 7] {
        [v.pos[0], v.pos[1], v.pos[2], v.pan, v.tilt, v.twist, v.fov]
    }

    /// The camera `dt` seconds on, towards `to` (from rest at `to` when it
    /// was off).
    pub fn step(&mut self, to: &VCam, dt: f32) -> VCam {
        let goal = Self::pose(to);
        if !self.on || !to.on {
            *self = Follow { cur: goal, vel: [0.0; 7], on: to.on };
            return *to;
        }
        let w = 1.0 / FOLLOW_S;
        let k = (-w * dt.max(0.0)).exp();
        for i in 0..7 {
            let mut e = self.cur[i] - goal[i];
            // (pan and twist: the short way round)
            if i == 3 || i == 5 {
                e = (e + 540.0).rem_euclid(360.0) - 180.0;
            }
            let v = self.vel[i];
            let e1 = (e + (v + w * e) * dt) * k;
            self.vel[i] = (v - w * (v + w * e) * dt) * k;
            self.cur[i] = goal[i] + e1;
        }
        let c = self.cur;
        VCam { pos: [c[0], c[1], c[2]], pan: c[3], tilt: c[4].clamp(-89.0, 89.0), twist: c[5], fov: c[6].clamp(1.0, 120.0), ..*to }
    }
}

/// One picture of the virtual camera: RGBA16F texels (scRGB, linear, 1.0
/// = 80 cd/m²), row by row from the top, and when the tube read it back.
pub struct Shot {
    pub w: u32,
    pub h: u32,
    pub texels: Vec<u16>,
    pub seq: u64,
    pub at: Instant,
}

/// The newest pictures, oldest first.
pub struct Feed {
    pub shots: VecDeque<Arc<Shot>>,
    pub seq: u64,
}

/// Pictures kept: enough for the two fields of a frame at four tube frames
/// a field, and one more.
pub const KEPT: usize = 9;

/// The virtual camera's pictures (the tube thread puts, the patch's "CRTX
/// camera" source takes).
pub static FEED: Mutex<Feed> = Mutex::new(Feed { shots: VecDeque::new(), seq: 0 });

/// (v0.8.116) A picture in front of the virtual camera's lens: the patch's CRTX camera module
/// puts its Video input here (decoded, linear light, scRGB: 1.0 = 80 cd/m²; RGB, row by row from
/// the top), and the tubes film it instead of the room and the TV (an image plane filling the
/// view, at the lens's focus, lit from within like a monitor). A picture older than half a
/// second counts as none (the module gone or its input unpatched).
pub struct Plane {
    pub w: u32,
    pub h: u32,
    pub rgb: Vec<f32>,
    pub seq: u64,
    pub at: Instant,
}

/// The picture in front of the lens (the patch's CRTX camera puts, the tube thread takes).
pub static PLANE: Mutex<Option<Arc<Plane>>> = Mutex::new(None);

/// The picture in front of the lens, if one came within half a second.
pub fn plane_now() -> Option<Arc<Plane>> {
    PLANE.lock().unwrap().as_ref().filter(|p| p.at.elapsed().as_secs_f64() < 0.5).cloned()
}

impl Feed {
    pub fn put(&mut self, texels: &[u16], w: u32, h: u32) {
        // (the oldest's buffer reused when no one holds it)
        let mut buf = match self.shots.len() >= KEPT {
            true => self.shots.pop_front().and_then(|s| Arc::try_unwrap(s).ok()).map(|s| s.texels).unwrap_or_default(),
            false => Vec::new(),
        };
        buf.clear();
        buf.extend_from_slice(texels);
        self.seq += 1;
        self.shots.push_back(Arc::new(Shot { w, h, texels: buf, seq: self.seq, at: Instant::now() }));
    }

    /// No pictures (the camera off, CRTX closed).
    pub fn clear(&mut self) {
        self.shots.clear();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The camera glides to where its sliders put it: no jump, no overshoot,
    /// no step faster than a critically damped glide allows, settled within
    /// a second; pan the short way round.
    #[test]
    fn follows_smoothly() {
        let mut f = Follow::default();
        let mut to = VCam { on: true, ..VCam::default() };
        let mut last = f.step(&to, 0.0);
        assert_eq!(last.pos, to.pos);
        to.pos[0] = 0.5;
        to.pan = 170.0;
        let dt = 1.0 / 240.0;
        // (the fastest a glide over 0.5 m goes: 0.5·w/e, w = 1/FOLLOW_S)
        let most = 0.5 / FOLLOW_S / std::f32::consts::E * dt * 1.05;
        for _ in 0..240 {
            let c = f.step(&to, dt);
            let dx = c.pos[0] - last.pos[0];
            assert!(dx >= -1e-6 && dx <= most, "{dx} {most}");
            assert!(c.pos[0] <= 0.5 + 1e-5 && c.pan <= 170.0 + 1e-3);
            last = c;
        }
        assert!((last.pos[0] - 0.5).abs() < 1e-3 && (last.pan - 170.0).abs() < 0.1);
        // 170° to −170°: through 180°, not through 0°
        to.pan = -170.0;
        let c = f.step(&to, 0.01);
        assert!(c.pan > 170.0 || c.pan < -170.0, "{}", c.pan);
        // off: where the sliders say at once
        to.on = false;
        assert_eq!(f.step(&to, 0.01).pan, -170.0);
    }
}
