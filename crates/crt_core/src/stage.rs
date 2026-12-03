//! What the set stands on: one flat brown plane, and nothing else. The sun and the
//! lamp exist only as light. Neither has a model.
//!
//! `crt_gpu` keeps a grid of light samples over the plane. The grid is finest around
//! the set and stretches with distance, because the screen's light only changes
//! quickly close to the set.

use crate::cabinet::Layout;
use crate::mesh::Mesh;
use glam::Vec3;

/// Samples along each side of the plane's light grid.
pub const GRID: u32 = 384;
/// The screen's light is carried by a net of points with smooth overlapping weights,
/// not by separate cells. A small moving bright area then shifts its light continuously
/// from point to point. This many points on the net for the plane, 9 x 7.
pub const SCREEN_NODES: u32 = 63;
/// A coarser net, 4 x 3, enough for light bounced onto the set.
pub const GROUP_NODES: u32 = 12;
/// A finer net, 17 x 13, for the panel's lip, which sees the screen itself.
pub const LIP_NODES: u32 = 221;
/// Close to the glass the net is too coarse, so each lip point also keeps a 6 x 6 patch
/// of the screen right beside it.
pub const LIP_NEAR: u32 = 36;
/// How far the plane runs each way from the set, metres.
pub const PLANE_HALF: f32 = 40.0;
/// Brown, as a surface reflects it.
pub const ALBEDO: [f32; 3] = [0.42, 0.26, 0.17];
/// Colour of the plaster. Matches common.glsl.
pub const WALL_ALBEDO: [f32; 3] = [0.74, 0.70, 0.64];

#[derive(Clone, Default)]
pub struct Stage {
    pub mesh: Mesh,
    /// Height of the plane, under the cabinet's base.
    pub y: f32,
    /// Plane position under the middle of the light grid, x and z.
    pub centre: [f32; 2],
    pub lamp_pos: Vec3,
    pub lamp_axis: Vec3,
}

/// The plane under the set, and the lamp's place beside and behind the screen.
pub fn build(l: &Layout) -> Stage {
    let y = l.bottom - 0.004;
    let centre = [0.0, 0.5 * (l.z_back + 0.1)];
    let h = PLANE_HALF;
    let (cx, cz) = (centre[0], centre[1]);
    let mesh = Mesh {
        vertices: vec![[cx - h, y, cz - h], [cx - h, y, cz + h], [cx + h, y, cz + h], [cx + h, y, cz - h]],
        indices: vec![0, 1, 2, 0, 2, 3],
    };
    let z = l.z_back - 0.08;
    let lamp_pos = Vec3::new(-0.62, y + 0.46, z + 0.4);
    let lamp_axis = (Vec3::new(-0.12, y, z + 0.55) - lamp_pos).normalize();
    Stage { mesh, y, centre, lamp_pos, lamp_axis }
}

#[cfg(test)]
mod tests {
    use crate::cabinet::layout;
    use crate::mesh::Cabinet;
    use crate::params::TubeParams;

    /// The plane must lie under the whole set, face up, and be the only thing here.
    #[test]
    fn plane_is_under_the_set() {
        let l = layout(&TubeParams::default(), &Cabinet::default());
        let s = super::build(&l);
        assert!(s.y < l.bottom && s.y > l.bottom - 0.01);
        assert_eq!(s.mesh.indices.len(), 6);
        let v = |i: usize| glam::Vec3::from(s.mesh.vertices[s.mesh.indices[i] as usize]);
        assert!((v(1) - v(0)).cross(v(2) - v(0)).y > 0.0);
        assert!(s.lamp_pos.y > s.y && s.lamp_axis.y < 0.0);
    }
}
