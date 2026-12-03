//! Builds the phosphor screen. Each slot in the mask gets three small 3D
//! cells of red, green and blue phosphor stripe, placed where that gun's beam lands
//! after passing through that slot. That is the same result as the factory's
//! optical exposure through the mask.

use crate::electron::Calibration;
use crate::params::{MaskKind, TubeParams, COATED_MARGIN};
use bytemuck::{Pod, Zeroable};
use glam::Vec3;

/// One phosphor volume. Layout is shared with `common.glsl`.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, Pod, Zeroable)]
pub struct Dot {
    /// Volume centre.
    pub c: [f32; 3],
    /// 0 red, 1 green, 2 blue.
    pub color: u32,
    /// Half-width along the local horizontal tangent.
    pub hu: f32,
    /// Half-height along the local vertical tangent.
    pub hv: f32,
    /// Half-depth along the local normal.
    pub hd: f32,
    pub _pad: f32,
}

/// The whole screen.
pub struct Lattice {
    pub dots: Vec<Dot>,
    /// How far each volume is shown from where the beam meets it. See `build`.
    pub shown: Vec<[f32; 2]>,
    /// Axis-aligned bounds, six floats each, for the ray tracing structure.
    pub aabbs: Vec<[f32; 6]>,
    /// The same for the mask's open slots, one per slot, in slot order.
    pub slot_aabbs: Vec<[f32; 6]>,
    pub cols: u32,
    pub rows: u32,
}

/// Local frame of the screen surface at (x, y): tangent u, tangent v, normal.
pub fn frame(t: &TubeParams, x: f32, y: f32) -> (Vec3, Vec3, Vec3) {
    let n = Vec3::new(x * t.kx(), y * t.ky(), 1.0).normalize();
    let u = Vec3::Y.cross(n).normalize();
    let v = n.cross(u);
    (u, v, n)
}

impl Lattice {
    pub fn build(t: &TubeParams, cal: &Calibration) -> Self {
        let (hx, hy) = t.coated_half();
        let cols = (2.0 * hx / t.mask_pitch).ceil() as u32;
        let rows = (2.0 * hy / t.slot_pitch_y).ceil() as u32;
        let stagger = t.mask == MaskKind::Slot;
        // Stripes are continuous up the screen, so vertical cells join up. Only the
        // black matrix between stripes is printed. What looks like a gap between rows
        // is phosphor the mask's tie bars keep the electrons from.
        let hv = t.slot_pitch_y * 0.5;
        let hd = t.phosphor_depth * 0.5;
        let mut dots = Vec::with_capacity((cols * rows * 3) as usize);
        let mut shown = Vec::with_capacity((cols * rows * 3) as usize);
        // Where each triad is seen. The beam lands on a grid that a curved screen stretches
        // towards the sides, and the three guns land unevenly apart there, by a third by the edge.
        // Left at that, stripes go lopsided and no row or column runs parallel to the screen's
        // edge, so the black border crosses them in steps. A printed screen is even: so the light
        // comes from an even grid, with its outer stripes on the coated area's edge, and each
        // cell's charge still comes from where the beam really lands.
        let reach = |half: f32, at: &dyn Fn(f32) -> f32| {
            // How far out on the mask the middle of each side of the screen's edge lies.
            let (mut low, mut high) = (0.0, half);
            for _ in 0..30 {
                let mid = 0.5 * (low + high);
                if at(mid) < half { low = mid } else { high = mid }
            }
            low
        };
        let (show_x, show_y) = {
            let across = reach(hx, &|x| x + cal.landing[1].eval(x, 0.0).0);
            let up = reach(hy, &|y| y + cal.landing[1].eval(0.0, y).1);
            let columns = (2.0 * across / t.mask_pitch).round();
            (2.0 * hx / columns, 2.0 * hy / (2.0 * up / t.slot_pitch_y).round())
        };
        let hu_even = show_x / 3.0 * t.phosphor_fill * 0.5;
        let mut aabbs = Vec::with_capacity((cols * rows * 3) as usize);
        let mut slot_aabbs = Vec::with_capacity((cols * rows) as usize);
        let (slot_hx, slot_hy) = (t.mask_pitch * t.slot_width * 0.5, t.slot_half_height());
        for row in 0..rows {
            for col in 0..cols {
                let x = (col as f32 - cols as f32 * 0.5 + 0.5) * t.mask_pitch;
                let odd = stagger && col & 1 == 1;
                let y = (row as f32 - rows as f32 * 0.5 + 0.5 + if odd { 0.5 } else { 0.0 })
                    * t.slot_pitch_y;
                // Thick enough for the mask's curve and its thermal dome.
                let q = t.q * t.q_factor(x, y);
                let z = t.z_in(x, y) - q;
                slot_aabbs.push([x - slot_hx, y - slot_hy, z - 2.5e-4, x + slot_hx, y + slot_hy, z + 2.5e-4]);
                let d: [(f32, f32); 3] = std::array::from_fn(|g| cal.landing[g].eval(x, y));
                let hu = hu_even;
                let at_x = (col as f32 - cols as f32 * 0.5 + 0.5) * show_x;
                let at_y = (row as f32 - rows as f32 * 0.5 + 0.5 + if odd { 0.5 } else { 0.0 }) * show_y;
                // The black border goes around whole triads, so none is left with a colour
                // missing, and whole columns, so the sides are straight. Top and bottom stop at
                // one height: see `emit.comp`.
                let inside = at_x.abs() + show_x * 0.5 <= hx + 1e-6 && at_y.abs() - hv < hy && t.inside_face(at_x, at_y.clamp(-hy, hy), COATED_MARGIN);
                let side = if d[0].0 > d[2].0 { show_x / 3.0 } else { -show_x / 3.0 };
                for gun in 0..3u32 {
                    let (dx, dy) = d[gun as usize];
                    let (px, py) = (x + dx, y + dy);
                    shown.push([at_x + side * (1.0 - gun as f32) - px, at_y - py]);
                    let (u, v, n) = frame(t, px, py);
                    // The back of the volume meets the aluminium, the front meets the glass.
                    let c = Vec3::new(px, py, t.z_in(px, py)) - n * hd;
                    // Beyond the rounded face no phosphor is printed. The entry stays,
                    // because the shaders index volumes by slot, but it has no size.
                    let e = if inside { u.abs() * hu + v.abs() * hv + n.abs() * hd } else { Vec3::ZERO };
                    let (lo, hi) = (c - e, c + e);
                    dots.push(Dot { c: c.into(), color: gun, hu: if inside { hu } else { 0.0 }, hv, hd, _pad: 0.0 });
                    aabbs.push([lo.x, lo.y, lo.z, hi.x, hi.y, hi.z]);
                }
            }
        }
        Self { dots, shown, aabbs, slot_aabbs, cols, rows }
    }
}

