//! Where the listener is. The head's acoustics are in [`crate::hrtf`].

use crate::bands::BANDS;
use crate::hrtf::HeadData;

/// Speed of sound in m/s, at 20 C.
pub const SPEED_OF_SOUND: f32 = 343.0;
/// A typical head radius in metres (Duda and Martens 1998).
pub const HEAD_RADIUS: f32 = 0.0875;
/// Angle of each ear behind the side of the head, in degrees, for drawing them.
pub const EAR_BEHIND_DEG: f32 = 10.0;

pub type V3 = [f32; 3];

fn add(a: V3, b: V3, k: f32) -> V3 {
    [a[0] + b[0] * k, a[1] + b[1] * k, a[2] + b[2] * k]
}
fn dot(a: V3, b: V3) -> f32 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn length(a: V3) -> f32 {
    dot(a, a).sqrt()
}
fn normal(a: V3) -> V3 {
    let l = length(a).max(1e-9);
    [a[0] / l, a[1] / l, a[2] / l]
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Head {
    /// Centre of the head.
    pub centre: V3,
    /// Unit vector out of the nose.
    pub front: V3,
    /// Unit vector out of the right side of the head.
    pub right: V3,
    /// Unit vector out of the top of the head.
    pub up: V3,
    pub radius: f32,
}

impl Head {
    /// A head at `centre`, turned `yaw` degrees to the left of looking down -z, tilted up by
    /// `pitch` degrees. `width` is the distance between the ears through the head.
    pub fn new(centre: V3, yaw: f32, pitch: f32, width: f32) -> Self {
        let (sy, cy) = yaw.to_radians().sin_cos();
        let (sp, cp) = pitch.to_radians().sin_cos();
        let front = [-sy * cp, sp, -cy * cp];
        let right = [cy, 0.0, -sy];
        let up = [right[1] * front[2] - right[2] * front[1], right[2] * front[0] - right[0] * front[2], right[0] * front[1] - right[1] * front[0]];
        Self { centre, front, right, up, radius: width * 0.5 }
    }

    /// Unit vector from the centre of the head to an ear. Ear 0 is left, 1 is right.
    pub fn ear_axis(&self, ear: usize) -> V3 {
        let (s, c) = (90.0 + EAR_BEHIND_DEG).to_radians().sin_cos();
        let side = if ear == 0 { -s } else { s };
        normal(add([self.right[0] * side, self.right[1] * side, self.right[2] * side], self.front, c))
    }

    /// A direction in the room, as the head sees it: x out of the nose, y to the left, z up.
    pub fn local(&self, v: V3) -> V3 {
        [dot(v, self.front), -dot(v, self.right), dot(v, self.up)]
    }
}

/// The straight path from one speaker to one ear, for this moment.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct DirectPath {
    /// Delay to the centre of the head in seconds. The head's own timing is in its responses.
    pub delay: f32,
    /// Pressure gain: 1 at one metre.
    pub gain: f32,
    /// Which measured direction, in which head.
    pub set: usize,
    pub direction: usize,
    /// The measured directions this path uses, with their shares.
    pub blend: [(usize, f32); 3],
    /// Share of the low and high bands that gets past what is in the way.
    pub low: f32,
    pub high: f32,
}

/// Under this distance the head filters, measured from farther away, are corrected.
const NEAR: f32 = 1.5;

/// The paths from speakers to ears. `open[pair][band]` is the share that gets through.
/// `blend` shares each path among the three nearest measured directions. `near` allows for each
/// ear's own distance and direction close to the head, which far measurements can't hold.
pub fn direct_paths(head: &Head, set: usize, data: &HeadData, speakers: [V3; 2], open: &[[f32; BANDS]; 4], blend: bool, near: bool) -> [DirectPath; 4] {
    std::array::from_fn(|pair| {
        let from = speakers[pair / 2];
        let rel = add(from, head.centre, -1.0);
        let d = length(rel).max(0.05);
        let (mut gain, mut toward) = (1.0 / d, normal(rel));
        if near && d < NEAR {
            let ear = add(head.centre, head.ear_axis(pair % 2), head.radius);
            let own = add(from, ear, -1.0);
            let e = length(own).max(0.02);
            let w = (NEAR - d) / (NEAR - 0.5);
            let w = w.clamp(0.0, 1.0);
            gain += (1.0 / e - gain) * w;
            toward = normal(add(toward, add(normal(own), toward, -1.0), w));
        }
        let local = head.local(toward);
        let direction = data.nearest(local);
        DirectPath {
            delay: d / SPEED_OF_SOUND,
            gain,
            set,
            direction,
            blend: if blend { data.nearest_three(local) } else { [(direction, 1.0), (0, 0.0), (0, 0.0)] },
            low: (open[pair][0] + open[pair][1] + open[pair][2] + open[pair][3]) * 0.25,
            high: (open[pair][4] + open[pair][5] + open[pair][6] + open[pair][7]) * 0.25,
        }
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_speaker_close_to_one_ear_is_louder_there() {
        let heads = crate::hrtf::Heads::load(48_000.0);
        let data = &heads.sets[0];
        let h = Head::new([0.0; 3], 0.0, 0.0, 0.175);
        let speakers = [[0.3, 0.0, 0.0], [0.3, 0.0, 0.0]];
        let open = [[1.0; 8]; 4];
        let far = direct_paths(&h, 0, data, speakers, &open, false, false);
        let near = direct_paths(&h, 0, data, speakers, &open, false, true);
        assert!((far[0].gain - far[1].gain).abs() < 1e-5, "without it both ears get the same gain");
        assert!(near[1].gain > near[0].gain * 1.4, "the near ear gains: {} {}", near[1].gain, near[0].gain);
        let shared = direct_paths(&h, 0, data, speakers, &open, true, false)[0].blend;
        assert!((shared.iter().map(|s| s.1).sum::<f32>() - 1.0).abs() < 1e-4);
        assert!(shared[0].1 >= shared[1].1 && shared[1].1 >= shared[2].1 && shared[2].1 > 0.0);
    }

    #[test]
    fn a_turned_head_sees_the_room_turned() {
        let h = Head::new([0.0; 3], 0.0, 0.0, 0.175);
        let l = h.local([0.0, 0.0, -1.0]);
        assert!((l[0] - 1.0).abs() < 1e-5, "ahead is out of the nose: {l:?}");
        let l = h.local([-1.0, 0.0, 0.0]);
        assert!((l[1] - 1.0).abs() < 1e-5, "looking down -z, -x is to the left: {l:?}");
        let l = h.local([0.0, 1.0, 0.0]);
        assert!((l[2] - 1.0).abs() < 1e-5, "{l:?}");
        // Turned 90 degrees left, the thing that was ahead is on the right.
        let t = Head::new([0.0; 3], 90.0, 0.0, 0.175);
        let l = t.local([0.0, 0.0, -1.0]);
        assert!((l[1] + 1.0).abs() < 1e-5, "{l:?}");
    }
}
