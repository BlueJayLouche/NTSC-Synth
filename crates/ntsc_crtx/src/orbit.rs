//! The viewer's orbit camera, as the CRT Simulator's own app moves it
//! (`crt_app/src/app.rs`, `Orbit`): left drag turns around the focus, middle
//! drag turns where the camera stands, right drag pans, the wheel zooms by
//! the distance to the glass and then by the lens. Plus the power key's hit
//! test (a click on the set's power key switches it).

use crt_core::mesh::Cabinet;
use crt_core::TubeParams;
use crt_gpu::Camera;
use glam::Vec3;

/// Closest the camera may come to the glass (m).
const CAMERA_GAP: f32 = 0.003;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Orbit {
    pub focus: Vec3,
    pub yaw: f32,
    pub pitch: f32,
    pub dist: f32,
    pub fov: f32,
    /// Extra zoom of a longer lens, once the camera is at the glass.
    pub lens: f32,
}

impl Default for Orbit {
    /// The CRT app's start: square on, 1.15 m from the screen centre.
    fn default() -> Self {
        Orbit { focus: Vec3::ZERO, yaw: 0.0, pitch: 0.0, dist: 1.15, fov: 30.0, lens: 1.0 }
    }
}

impl Orbit {
    pub fn direction(&self) -> Vec3 {
        Vec3::new(self.yaw.sin() * self.pitch.cos(), self.pitch.sin(), self.yaw.cos() * self.pitch.cos())
    }

    pub fn camera(&self) -> Camera {
        Camera { pos: self.focus + self.direction() * self.dist, target: self.focus, fov_y_deg: self.fov / self.lens, roll_deg: 0.0 }
    }

    /// Distance at which the camera stops, just short of the glass in front of it.
    pub fn stop(&self, t: &TubeParams) -> f32 {
        let dir = self.direction();
        if dir.z < 0.1 {
            return 0.02;
        }
        ((t.z_out(self.focus.x, self.focus.y) - self.focus.z + CAMERA_GAP) / dir.z).max(0.003)
    }

    /// How much of the view axis is left between the stopped camera and the glass.
    pub fn gap(&self, t: &TubeParams) -> f32 {
        let along = self.direction().z;
        (self.stop(t) - if along < 0.1 { 0.0 } else { (t.z_out(self.focus.x, self.focus.y) - self.focus.z) / along }).max(1e-4)
    }

    /// One step of the wheel (> 0 in): each step scales the distance to the
    /// glass by the same share; at the stop the rest goes to the lens.
    pub fn zoom(&mut self, t: &TubeParams, amount: f32) {
        let (stop, gap) = (self.stop(t), self.gap(t));
        let step = 1.0 - amount.abs().min(0.9);
        if amount > 0.0 {
            let left = (self.dist - stop + gap) * step;
            if left > gap {
                self.dist = stop + left - gap;
            } else {
                self.dist = stop;
                self.lens = (self.lens * (gap / left).min(1.0 / step)).min(40.0);
            }
        } else if self.lens > 1.0 {
            self.lens = (self.lens * step).max(1.0);
        } else {
            self.dist = (stop + (self.dist - stop + gap) / step - gap).min(4.0);
        }
    }

    /// Left drag: turn round the focus (pixels moved).
    pub fn turn(&mut self, t: &TubeParams, dx: f32, dy: f32) {
        self.yaw -= dx * 0.004 / self.lens;
        self.pitch = (self.pitch + dy * 0.004 / self.lens).clamp(-1.4, 1.4);
        // turning close to the glass must not carry the camera into it
        self.dist = self.dist.max(self.stop(t));
    }

    /// Middle drag: turn where the camera stands (the focus moves).
    pub fn look(&mut self, dx: f32, dy: f32) {
        let pos = self.camera().pos;
        self.yaw -= dx * 0.004 / self.lens;
        self.pitch = (self.pitch + dy * 0.004 / self.lens).clamp(-1.4, 1.4);
        self.focus = pos - self.direction() * self.dist;
    }

    /// The camera's right and up axes, and metres per pixel of a drag.
    fn axes(&self) -> (Vec3, Vec3, f32) {
        let c = self.camera();
        let fwd = (c.target - c.pos).normalize();
        let right = fwd.cross(Vec3::Y).normalize();
        (right, right.cross(fwd), self.dist * 0.0012 / self.lens)
    }

    /// Right drag: pan.
    pub fn pan(&mut self, dx: f32, dy: f32) {
        let (right, up, s) = self.axes();
        self.focus += right * (-dx * s) + up * (dy * s);
    }

    /// Ctrl + left drag with the magnet on: move the magnet in the view plane.
    pub fn drag_point(&self, p: [f32; 3], dx: f32, dy: f32) -> [f32; 3] {
        let (right, up, s) = self.axes();
        let q = Vec3::from(p) + (right * dx - up * dy) * s;
        [q.x.clamp(-0.6, 0.6), q.y.clamp(-0.45, 0.45), q.z.clamp(-0.6, 0.4)]
    }

    /// True when the view point `at` (pixels from the view's top left, of a
    /// view `size` pixels) lands on the power key's face, seen from in front
    /// of the panel; the rays made as the renderer makes them.
    pub fn on_power_key(&self, size: (f32, f32), at: (f32, f32), t: &TubeParams, cab: &Cabinet) -> bool {
        let (w, h) = size;
        let cam = self.camera();
        let fwd = (cam.target - cam.pos).normalize();
        let right = fwd.cross(Vec3::Y).normalize();
        let up = right.cross(fwd);
        let f = h * 0.5 / (cam.fov_y_deg.to_radians() * 0.5).tan();
        let c = ((at.0 + 0.5 - w * 0.5) / f, (at.1 + 0.5 - h * 0.5) / f);
        let dir = (fwd + right * c.0 - up * c.1).normalize();
        let (x, y, hw, hh, top) = crt_core::cabinet::power_button(t, cab);
        if cam.pos.z <= top || dir.z >= 0.0 {
            return false;
        }
        let p = cam.pos + dir * ((top - cam.pos.z) / dir.z);
        (p.x - x).abs() <= hw && (p.y - y).abs() <= hh
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The wheel zooms in up to the glass and hands on to the lens; back
    /// out, the lens goes first (as the CRT app's camera).
    #[test]
    fn zoom_stops_at_the_glass_then_uses_the_lens() {
        let t = TubeParams::default();
        let mut o = Orbit::default();
        for _ in 0..200 {
            o.zoom(&t, 0.1);
        }
        assert!((o.dist - o.stop(&t)).abs() < 1e-4, "{} {}", o.dist, o.stop(&t));
        assert!(o.lens > 1.5, "{}", o.lens);
        for _ in 0..400 {
            o.zoom(&t, -0.1);
        }
        assert_eq!(o.lens, 1.0);
        assert!(o.dist > 3.9, "{}", o.dist);
    }

    /// The default view sees the power key below the screen's right side
    /// and nothing at the screen centre.
    #[test]
    fn power_key_hit_test() {
        let (t, c) = (TubeParams::default(), Cabinet::default());
        let o = Orbit::default();
        let size = (1200.0, 900.0);
        assert!(!o.on_power_key(size, (600.0, 450.0), &t, &c));
        // (the key's centre projected into the view)
        let (x, y, _, _, top) = crt_core::cabinet::power_button(&t, &c);
        let cam = o.camera();
        let f = size.1 * 0.5 / (cam.fov_y_deg.to_radians() * 0.5).tan();
        let d = cam.pos.z - top;
        let at = (size.0 * 0.5 + x / d * f - 0.5, size.1 * 0.5 - y / d * f - 0.5);
        assert!(o.on_power_key(size, at, &t, &c), "{at:?}");
    }
}
