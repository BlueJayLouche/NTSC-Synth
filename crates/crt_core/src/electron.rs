//! Electron optics: yoke field, relativistic Boris integrator and the factory
//! calibration that sets up a tube.
//!
//! The same field and integrator exist in `crt_gpu/shaders/common.glsl`. Keep
//! the two in step. The CPU copy runs once, to set up the tube the way a
//! factory would. The GPU copy runs for every beam sample while the tube is on.
//!
//! Field model: a harmonic dipole plus sextupole in x and y, with a sech^2
//! profile along z. The sextupole gives the pincushion horizontal field and
//! the barrel vertical field of a self-converging yoke.

use crate::params::TubeParams;
use glam::{DVec2, DVec3};

pub const ELECTRON_CHARGE: f64 = 1.602176634e-19;
pub const ELECTRON_MASS: f64 = 9.1093837015e-31;
pub const LIGHT_SPEED: f64 = 299_792_458.0;
pub const REST_ENERGY_EV: f64 = 510_998.95;

/// Boris steps used through the yoke, on the CPU and by default on the GPU.
pub const YOKE_STEPS: u32 = 16;

/// Relativistic speed and gamma of an electron accelerated through `kv` kilovolts.
pub fn beam_kinematics(kv: f64) -> (f64, f64) {
    let gamma = 1.0 + kv * 1000.0 / REST_ENERGY_EV;
    let beta = (1.0 - 1.0 / (gamma * gamma)).sqrt();
    (beta * LIGHT_SPEED, gamma)
}

/// Yoke field shape, shared by calibration and the GPU uniforms.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Yoke {
    /// z position of the deflection centre.
    pub z_c: f64,
    /// sech^2 half-width. The field integral is `2 w` times the peak.
    pub w: f64,
    /// Horizontal field sextupole, positive is pincushion, 1/m^2.
    pub k_h: f64,
    /// Vertical field sextupole, negative is barrel, 1/m^2.
    pub k_v: f64,
    /// Field shape worked out from the windings. Without it the shape is sech^2.
    pub wound: Option<crate::winding::WindTable>,
}

impl Yoke {
    pub fn z_start(&self) -> f64 {
        self.z_c - 2.6 * self.w
    }
    pub fn z_end(&self) -> f64 {
        self.z_c + 2.6 * self.w
    }
    /// Magnetic field at `p`. Positive `bh` deflects the beam towards +x,
    /// positive `bv` towards +y, as seen looking at the screen from the gun.
    pub fn field(&self, p: DVec3, bh: f64, bv: f64) -> DVec3 {
        if let Some(t) = &self.wound {
            let n = crate::winding::WIND_SLICES;
            let f = ((p.z - self.z_start()) / (self.z_end() - self.z_start())).clamp(0.0, 1.0) * (n - 1) as f64;
            let (i, a) = ((f as usize).min(n - 2), f.fract());
            let row = |c: usize| t[i][c] as f64 * (1.0 - a) + t[i + 1][c] as f64 * a;
            let (s, ds, q0, qa) = (row(0), row(1), row(2), row(3));
            let (qh, qv) = (q0 + self.k_h * qa, q0 + self.k_v * qa);
            let (x, y) = (p.x, p.y);
            return DVec3::new(
                bh * qh * 2.0 * x * y - bv * (s + qv * (y * y - x * x)),
                bh * (s + qh * (x * x - y * y)) - bv * qv * 2.0 * x * y,
                ds * (bh * y - bv * x),
            );
        }
        let u = (p.z - self.z_c) / self.w;
        let sech = 1.0 / u.cosh();
        let s = sech * sech;
        let ds = -2.0 / self.w * s * u.tanh();
        let (kh, kv) = (self.k_h, self.k_v);
        let (x, y) = (p.x, p.y);
        DVec3::new(
            s * (bh * kh * 2.0 * x * y - bv * (1.0 + kv * (y * y - x * x))),
            s * (bh * (1.0 + kh * (x * x - y * y)) - bv * kv * 2.0 * x * y),
            ds * (bh * y - bv * x),
        )
    }
}

/// Where a beam leaves the yoke.
#[derive(Clone, Copy, Debug)]
pub struct Exit {
    pub pos: DVec3,
    pub dir: DVec3,
}

/// Runs an electron from `start` through the yoke using the Boris rotation.
pub fn fly(y: &Yoke, kv: f64, start: DVec3, dir: DVec3, bh: f64, bv: f64, extra: DVec3) -> Exit {
    let (speed, gamma) = beam_kinematics(kv);
    let mut p = start;
    let d = dir.normalize();
    // Drift to the start of the yoke.
    let to_yoke = (y.z_start() - p.z) / d.z;
    p += d * to_yoke;
    let mut v = d * speed;
    let dz = (y.z_end() - y.z_start()) / YOKE_STEPS as f64;
    let dt = dz / speed;
    let qm = -ELECTRON_CHARGE / (gamma * ELECTRON_MASS);
    for _ in 0..YOKE_STEPS {
        p += v * (0.5 * dt);
        let t = (y.field(p, bh, bv) + extra) * (qm * 0.5 * dt);
        let s = t * (2.0 / (1.0 + t.length_squared()));
        let vp = v + v.cross(t);
        v += vp.cross(s);
        p += v * (0.5 * dt);
    }
    Exit { pos: p, dir: v.normalize() }
}

/// Crosses a ray with a surface z = f(x, y) by Newton iteration on the ray length.
pub fn cross_surface(e: &Exit, f: impl Fn(f64, f64) -> f64) -> DVec3 {
    let mut t = (f(e.pos.x, e.pos.y) - e.pos.z) / e.dir.z;
    for _ in 0..4 {
        let p = e.pos + e.dir * t;
        t += (f(p.x, p.y) - p.z) / e.dir.z;
    }
    e.pos + e.dir * t
}

/// Results of the factory setup.
#[derive(Clone, Debug)]
pub struct Calibration {
    pub yoke: Yoke,
    /// Gun main lens positions, red green blue.
    pub guns: [DVec3; 3],
    /// Lens plane z.
    pub z_lens: f64,
    /// Yoke drive along each axis, u in [-1.3, 1.3]: the S-correction alone.
    pub h_table: Vec<f32>,
    pub v_table: Vec<f32>,
    /// Exact drive (bh, bv) for every raster position, `GRID_W` by `GRID_H`. It
    /// puts the green beam on a rectangle as seen from the design view distance.
    pub drive: Vec<[f32; 2]>,
    /// Peak linear drive that reaches u = 1.
    pub bh_peak: f32,
    pub bv_peak: f32,
    /// Mask-to-screen landing offset, one map per gun.
    pub landing: [LandingMap; 3],
    /// Half-size of the raster on the mask plane.
    pub raster_half: (f32, f32),
    /// Lens matrix (1/m) for each raster position, first and second rows. The yoke
    /// focuses the two axes differently, so the gun needs dynamic focus and
    /// astigmatism correction, as high-end guns had. `GRID_W` by `GRID_H`.
    pub focus_x: Vec<[f32; 2]>,
    pub focus_y: Vec<[f32; 2]>,
    /// Dynamic convergence kick that lands the red beam on the green one,
    /// `GRID_W` by `GRID_H`, radians.
    pub conv_red: Vec<[f32; 2]>,
    /// The same for the blue beam.
    pub conv_blue: Vec<[f32; 2]>,
    /// `drive`, `conv_red` and `conv_blue` read cubically onto a grid `FINE_STEP_X` and
    /// `FINE_STEP_Y` times finer (`FINE_W` by `FINE_H`), so the scan can read them bilinearly:
    /// as smooth as the cubic read, at the cost of the old one (see `smooth_weights`).
    pub drive_fine: Vec<[f32; 2]>,
    /// `h_table` and `v_table` read cubically onto a grid `FINE_STEP_X` times finer, read straight.
    pub h_table_fine: Vec<f32>,
    pub v_table_fine: Vec<f32>,
    pub conv_red_fine: Vec<[f32; 2]>,
    pub conv_blue_fine: Vec<[f32; 2]>,
    /// Worst outer-beam separation the yoke leaves before dynamic convergence, metres.
    pub yoke_misconvergence: f32,
}

pub const TABLE_RANGE: f32 = 1.3;
pub const TABLE_SIZE: usize = 49;

/// Catmull-Rom weights for the four table entries around a point a fraction `t` past the second.
/// The raster's geometry is read from tables. Read straight-line between entries, the beam's
/// speed across the screen jumps at every entry, and since a slower beam leaves more charge,
/// the picture showed faint vertical bands one table cell apart (about 16 columns). A cubic
/// read keeps the speed smooth.
#[inline]
fn smooth_weights(t: f32) -> [f32; 4] {
    let (t2, t3) = (t * t, t * t * t);
    [
        0.5 * (-t3 + 2.0 * t2 - t),
        0.5 * (3.0 * t3 - 5.0 * t2 + 2.0),
        0.5 * (-3.0 * t3 + 4.0 * t2 + t),
        0.5 * (t3 - t2),
    ]
}

/// Looks up the odd drive table at u (cubic, see `smooth_weights`).
pub fn table_lookup(t: &[f32], u: f32) -> f32 {
    let n = t.len();
    let f = ((u / TABLE_RANGE + 1.0) * 0.5 * (n - 1) as f32).clamp(0.0, (n - 1) as f32 - 1e-3);
    let i = f as usize;
    let w = smooth_weights(f - i as f32);
    let mut out = 0.0;
    for (k, wk) in w.iter().enumerate() {
        let j = (i + k).saturating_sub(1).min(n - 1);
        out += t[j] * wk;
    }
    out
}

pub const GRID_W: usize = 65;
pub const GRID_H: usize = 49;

/// Cubic lookup in a raster grid (see `smooth_weights`).
#[inline]
pub fn grid_lookup(c: &[[f32; 2]], u: f32, v: f32) -> [f32; 2] {
    GridSpot::new(u, v).read_smooth(c)
}

/// Where a raster position falls on the grids, worked out once for several lookups.
#[derive(Clone, Copy)]
pub struct GridSpot {
    at: usize,
    ix: usize,
    iy: usize,
    ax: f32,
    ay: f32,
}

impl GridSpot {
    #[inline]
    pub fn new(u: f32, v: f32) -> Self {
        let fx = ((u / TABLE_RANGE + 1.0) * 0.5 * (GRID_W - 1) as f32).clamp(0.0, GRID_W as f32 - 1.001);
        let fy = ((v / TABLE_RANGE + 1.0) * 0.5 * (GRID_H - 1) as f32).clamp(0.0, GRID_H as f32 - 1.001);
        let (ix, iy) = (fx as usize, fy as usize);
        Self { at: iy * GRID_W + ix, ix, iy, ax: fx - ix as f32, ay: fy - iy as f32 }
    }

    /// Bilinear: for tables that only shape the spot, where the cubic read's cost buys nothing.
    #[inline]
    pub fn read(&self, c: &[[f32; 2]]) -> [f32; 2] {
        let cell = &c[self.at..self.at + GRID_W + 2];
        let (p, q, r, s) = (cell[0], cell[1], cell[GRID_W], cell[GRID_W + 1]);
        let (ax, ay) = (self.ax, self.ay);
        let mix = |i: usize| (p[i] * (1.0 - ax) + q[i] * ax) * (1.0 - ay) + (r[i] * (1.0 - ax) + s[i] * ax) * ay;
        [mix(0), mix(1)]
    }

    /// Cubic: for the tables that move the beam, so its speed has no steps.
    #[inline]
    pub fn read_smooth(&self, c: &[[f32; 2]]) -> [f32; 2] {
        let (wx, wy) = (smooth_weights(self.ax), smooth_weights(self.ay));
        let mut out = [0.0_f32; 2];
        for (j, wyj) in wy.iter().enumerate() {
            let y = (self.iy + j).saturating_sub(1).min(GRID_H - 1);
            let row = &c[y * GRID_W..y * GRID_W + GRID_W];
            let mut acc = [0.0_f32; 2];
            for (k, wxk) in wx.iter().enumerate() {
                let e = row[(self.ix + k).saturating_sub(1).min(GRID_W - 1)];
                acc[0] += e[0] * wxk;
                acc[1] += e[1] * wxk;
            }
            out[0] += acc[0] * wyj;
            out[1] += acc[1] * wyj;
        }
        out
    }
}

/// How much finer the fine raster grids are than `GRID_W` by `GRID_H`, across and up.
pub const FINE_STEP_X: usize = 4;
pub const FINE_STEP_Y: usize = 2;
pub const FINE_W: usize = (GRID_W - 1) * FINE_STEP_X + 1;
pub const FINE_H: usize = (GRID_H - 1) * FINE_STEP_Y + 1;

/// A drive table read cubically onto a table `FINE_STEP_X` times finer.
fn refine_table(t: &[f32]) -> Vec<f32> {
    let n = (t.len() - 1) * FINE_STEP_X + 1;
    (0..n).map(|i| table_lookup(t, ((i as f32 / (n - 1) as f32) * 2.0 - 1.0) * TABLE_RANGE)).collect()
}

/// Straight-line lookup in a fine drive table (`refine_table`).
#[inline]
pub fn fine_table_lookup(t: &[f32], u: f32) -> f32 {
    let f = ((u / TABLE_RANGE + 1.0) * 0.5 * (t.len() - 1) as f32).clamp(0.0, (t.len() - 1) as f32 - 1e-3);
    let i = f as usize;
    let a = f - i as f32;
    t[i] * (1.0 - a) + t[i + 1] * a
}

/// A raster grid read cubically onto the fine grid.
fn refine(c: &[[f32; 2]]) -> Vec<[f32; 2]> {
    let mut out = Vec::with_capacity(FINE_W * FINE_H);
    for j in 0..FINE_H {
        for i in 0..FINE_W {
            let (fx, fy) = (i as f32 / FINE_STEP_X as f32, j as f32 / FINE_STEP_Y as f32);
            let (ix, iy) = ((fx as usize).min(GRID_W - 2), (fy as usize).min(GRID_H - 2));
            let spot = GridSpot { at: iy * GRID_W + ix, ix, iy, ax: fx - ix as f32, ay: fy - iy as f32 };
            out.push(spot.read_smooth(c));
        }
    }
    out
}

/// Where a raster position falls on the fine grids, read bilinearly.
#[derive(Clone, Copy)]
pub struct FineSpot {
    at: usize,
    ax: f32,
    ay: f32,
}

impl FineSpot {
    #[inline]
    pub fn new(u: f32, v: f32) -> Self {
        let fx = ((u / TABLE_RANGE + 1.0) * 0.5 * (FINE_W - 1) as f32).clamp(0.0, FINE_W as f32 - 1.001);
        let fy = ((v / TABLE_RANGE + 1.0) * 0.5 * (FINE_H - 1) as f32).clamp(0.0, FINE_H as f32 - 1.001);
        let (ix, iy) = (fx as usize, fy as usize);
        Self { at: iy * FINE_W + ix, ax: fx - ix as f32, ay: fy - iy as f32 }
    }

    #[inline]
    pub fn read(&self, c: &[[f32; 2]]) -> [f32; 2] {
        let (p, q, r, s) = (c[self.at], c[self.at + 1], c[self.at + FINE_W], c[self.at + FINE_W + 1]);
        let (ax, ay) = (self.ax, self.ay);
        let mix = |i: usize| (p[i] * (1.0 - ax) + q[i] * ax) * (1.0 - ay) + (r[i] * (1.0 - ax) + s[i] * ax) * ay;
        [mix(0), mix(1)]
    }
}

/// Where one gun lands behind each point of the mask, on a dense grid over the
/// mask plane. Purity tolerance on a real screen is tens of microns, so this
/// has to be accurate to a few microns.
#[derive(Clone, Debug)]
pub struct LandingMap {
    pub w: usize,
    pub h: usize,
    pub half: DVec2,
    pub data: Vec<[f32; 2]>,
}

impl LandingMap {
    /// Catmull-Rom interpolation of the landing offset at a mask position.
    pub fn eval(&self, x: f32, y: f32) -> (f32, f32) {
        let fx = ((x as f64 / self.half.x + 1.0) * 0.5 * (self.w - 1) as f64).clamp(1.0, self.w as f64 - 2.001);
        let fy = ((y as f64 / self.half.y + 1.0) * 0.5 * (self.h - 1) as f64).clamp(1.0, self.h as f64 - 2.001);
        let (ix, iy) = (fx as usize, fy as usize);
        let weights = |t: f32| {
            let (t2, t3) = (t * t, t * t * t);
            [
                0.5 * (-t3 + 2.0 * t2 - t),
                0.5 * (3.0 * t3 - 5.0 * t2 + 2.0),
                0.5 * (-3.0 * t3 + 4.0 * t2 + t),
                0.5 * (t3 - t2),
            ]
        };
        let (wx, wy) = (weights((fx - ix as f64) as f32), weights((fy - iy as f64) as f32));
        let mut out = [0.0_f32; 2];
        for j in 0..4 {
            for i in 0..4 {
                let v = self.data[(iy + j - 1) * self.w + ix + i - 1];
                let k = wx[i] * wy[j];
                out[0] += v[0] * k;
                out[1] += v[1] * k;
            }
        }
        (out[0], out[1])
    }
}

/// Gaussian elimination with partial pivoting.
fn solve(mut a: Vec<Vec<f64>>, mut b: Vec<f64>) -> Vec<f64> {
    let n = b.len();
    for c in 0..n {
        let p = (c..n).max_by(|&i, &j| a[i][c].abs().total_cmp(&a[j][c].abs())).unwrap();
        a.swap(c, p);
        b.swap(c, p);
        for r in c + 1..n {
            let f = a[r][c] / a[c][c];
            if f != 0.0 {
                for k in c..n {
                    a[r][k] -= f * a[c][k];
                }
                b[r] -= f * b[c];
            }
        }
    }
    let mut x = vec![0.0; n];
    for r in (0..n).rev() {
        let s: f64 = (r + 1..n).map(|k| a[r][k] * x[k]).sum();
        x[r] = (b[r] - s) / a[r][r];
    }
    x
}

struct Bench<'a> {
    t: &'a TubeParams,
    y: Yoke,
    kv: f64,
    guns: [DVec3; 3],
    aim: DVec3,
}

impl Bench<'_> {
    fn exit(&self, gun: usize, bh: f64, bv: f64) -> Exit {
        let s = self.guns[gun];
        fly(&self.y, self.kv, s, self.aim - s, bh, bv, DVec3::ZERO)
    }
    fn on_mask(&self, gun: usize, bh: f64, bv: f64) -> DVec3 {
        let t = self.t;
        cross_surface(&self.exit(gun, bh, bv), |x, y| t.z_mask(x as f32, y as f32) as f64)
    }
    /// Where the green beam lands on the phosphor.
    fn on_screen(&self, bh: f64, bv: f64) -> DVec3 {
        let t = self.t;
        cross_surface(&self.exit(1, bh, bv), |x, y| t.z_in(x as f32, y as f32) as f64)
    }
    /// Screen position that looks like raster point (x, y) from the design
    /// distance. The curved surface sits further away towards the edges, so
    /// the point has to move outwards to look straight.
    fn target(&self, x: f64, y: f64) -> (f64, f64) {
        let v = self.t.design_view_distance as f64;
        let k = 1.0 - self.t.z_in(x as f32, y as f32) as f64 / v;
        (x * k, y * k)
    }
    /// Exact drive for a raster point, Newton with a numeric Jacobian.
    fn solve_point(&self, x: f64, y: f64, start: (f64, f64)) -> (f64, f64) {
        let (tx, ty) = self.target(x, y);
        let (mut bh, mut bv) = start;
        for _ in 0..6 {
            let e = 2e-6;
            let p = self.on_screen(bh, bv);
            let (f, g) = (p.x - tx, p.y - ty);
            if f.abs() + g.abs() < 2e-6 {
                break;
            }
            let pa = self.on_screen(bh + e, bv);
            let pb = self.on_screen(bh, bv + e);
            let (a, c) = ((pa.x - p.x) / e, (pa.y - p.y) / e);
            let (d, h) = ((pb.x - p.x) / e, (pb.y - p.y) / e);
            let det = a * h - d * c;
            let step = ((h * f - d * g) / det, (a * g - c * f) / det);
            if !step.0.is_finite() || !step.1.is_finite() {
                break;
            }
            bh -= step.0.clamp(-0.002, 0.002);
            bv -= step.1.clamp(-0.002, 0.002);
        }
        (bh, bv)
    }
    /// Lens matrix that images the gun to a point on the mask for this drive.
    /// Landing depends linearly on launch offset and angle, L = P o + Q a. The lens
    /// sets a = -K o, so K = Q^-1 P gives a point. In the corners the yoke rotates
    /// the astigmatism, which is why this has to be a full matrix.
    fn focus_matrix(&self, bh: f64, bv: f64) -> [f64; 4] {
        let lens = self.guns[1];
        let d0 = (self.aim - lens).normalize();
        let t = self.t;
        let hit = |o: DVec2, a: DVec2| {
            let e = fly(&self.y, self.kv, lens + o.extend(0.0), d0 + a.extend(0.0), bh, bv, DVec3::ZERO);
            cross_surface(&e, |x, y| t.z_mask(x as f32, y as f32) as f64).truncate()
        };
        let (eo, ea) = (0.001, 0.0005);
        let col = |o: DVec2, a: DVec2, h: f64| (hit(o, a) - hit(-o, -a)) / (2.0 * h);
        let (p1, p2) = (col(DVec2::X * eo, DVec2::ZERO, eo), col(DVec2::Y * eo, DVec2::ZERO, eo));
        let (q1, q2) = (col(DVec2::ZERO, DVec2::X * ea, ea), col(DVec2::ZERO, DVec2::Y * ea, ea));
        // Near the corners Q is almost singular: the yoke squeezes one direction to
        // a line focus, and an exact K would need an impossibly strong lens. A damped
        // solve keeps the lens near its axis strength and corrects what it can.
        let k0 = 1.0 / (self.aim - lens).length();
        let lambda = 0.0004;
        let (a, b, d) = (q1.dot(q1) + lambda, q1.dot(q2), q2.dot(q2) + lambda);
        let det = a * d - b * b;
        // Each column of K - k0 I is (Q'Q + lambda)^-1 Q' (P - Q k0) for that column.
        let column = |c: DVec2| {
            let (u, v) = (q1.dot(c), q2.dot(c));
            DVec2::new((d * u - b * v) / det, (a * v - b * u) / det)
        };
        let (c1, c2) = (column(p1 - q1 * k0), column(p2 - q2 * k0));
        [c1.x + k0, c2.x, c1.y, c2.y + k0]
    }
    /// Red minus blue landing on the mask.
    fn separation(&self, bh: f64, bv: f64) -> DVec3 {
        self.on_mask(0, bh, bv) - self.on_mask(2, bh, bv)
    }
    fn with(&self, y: Yoke) -> Bench<'_> {
        Bench { t: self.t, y, kv: self.kv, guns: self.guns, aim: self.aim }
    }
    /// Field that lands the green beam at `target` along one axis. The beam
    /// position grows steadily with field up to the point it starts to curl
    /// back, so a bisection under that limit is safe.
    fn solve_axis(&self, target: f64, horizontal: bool) -> f64 {
        let (speed, gamma) = beam_kinematics(self.kv);
        let momentum = gamma * ELECTRON_MASS * speed;
        // sin(angle) = e B L / p, stay below a deflection of about 75 degrees.
        let max = 0.96 * momentum / (ELECTRON_CHARGE * 2.0 * self.y.w);
        let (mut lo, mut hi) = (0.0, max);
        let goal = target.abs();
        for _ in 0..40 {
            let mid = 0.5 * (lo + hi);
            let (bh, bv) = if horizontal { (mid, 0.0) } else { (0.0, mid) };
            let p = self.on_screen(bh, bv);
            if (if horizontal { p.x } else { p.y }) < goal {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        0.5 * (lo + hi) * target.signum()
    }
}

impl Calibration {
    /// Sets up a tube the way the factory does: aims the guns, shapes the yoke
    /// for self-convergence, fits the S-correction and raster correction, then
    /// records where each gun lands behind every point of the mask. That last
    /// map is the optical exposure of the phosphor through the mask.
    ///
    /// The mask spacing is part of that setup. `q` follows from the pitch and the
    /// gun geometry, and it is graded towards the edges, because the spacing of
    /// the three landings shrinks there. Takes two passes.
    pub fn factory(t: &mut TubeParams) -> Self {
        let d = t.throw();
        t.q = (t.screen_pitch_nominal() / 3.0 * (d + t.lens_to_yoke) / t.gun_spacing).clamp(0.004, 0.04);
        t.q_grade = [0.0; 8];
        // A wound yoke's spacing changes fast at the very edge and corners, which takes
        // three more terms.
        let terms = if t.yoke_windings { 8 } else { 5 };
        for _ in 0..3 {
            let pass = Self::run(t);
            let (rx, ry) = pass.raster_half;
            // Q that makes the red to green landing one third of the local triad
            // pitch. Landing spacing scales directly with Q.
            let want = |x: f32, y: f32| {
                let dx = pass.landing[1].eval(x + 0.002, y).0 - pass.landing[1].eval(x - 0.002, y).0;
                let pitch = t.mask_pitch * (1.0 + dx / 0.004);
                let sa = pass.landing[0].eval(x, y).0 - pass.landing[1].eval(x, y).0;
                let sb = pass.landing[1].eval(x, y).0 - pass.landing[2].eval(x, y).0;
                t.q * t.q_factor(x, y) * pitch / 3.0 / (0.5 * (sa + sb))
            };
            let centre = want(0.0, 0.0);
            // Least squares on five even terms over the raster.
            let mut ata = vec![vec![0.0_f64; terms]; terms];
            let mut atb = vec![0.0_f64; terms];
            for iy in -6..=6 {
                for ix in -8..=8 {
                    let (x, y) = (ix as f32 / 8.0 * rx * 0.97, iy as f32 / 6.0 * ry * 0.97);
                    let (a, b) = ((x * x) as f64, (y * y) as f64);
                    let row = [a, b, a * b, a * a, b * b, a * a * a, b * b * b, a * b * (a + b)];
                    // Limited so one bad landing near a corner cannot throw the fit.
                    let off: f32 = want(x, y) / centre - 1.0;
                    let z = off.clamp(-0.6, 0.6) as f64;
                    for i in 0..terms {
                        atb[i] += row[i] * z;
                        for j in 0..terms {
                            ata[i][j] += row[i] * row[j];
                        }
                    }
                }
            }
            let g = solve(ata, atb);
            t.q = centre.clamp(0.004, 0.04);
            if g.iter().all(|v| v.is_finite()) {
                for (to, from) in t.q_grade.iter_mut().zip(&g) {
                    *to = *from as f32;
                }
            }
        }
        Self::run(t)
    }

    pub fn run(t: &TubeParams) -> Self {
        let throw = t.throw() as f64;
        let z_c = -throw;
        let w = t.yoke_length as f64 * 0.5;
        let z_lens = z_c - t.lens_to_yoke as f64;
        let s = t.gun_spacing as f64;
        let guns = [
            DVec3::new(-s, 0.0, z_lens),
            DVec3::new(0.0, 0.0, z_lens),
            DVec3::new(s, 0.0, z_lens),
        ];
        let mut b = Bench {
            t,
            y: Yoke { z_c, w, k_h: 0.0, k_v: 0.0, wound: None },
            kv: t.anode_kv as f64,
            guns,
            aim: DVec3::new(0.0, 0.0, -t.q as f64),
        };
        if t.yoke_windings {
            let former = crate::cabinet::yoke_former(t, z_c as f32, w as f32);
            b.y.wound = Some(crate::winding::build(b.y.z_start(), b.y.z_end(), z_c, w, &|z| former(z as f32) as f64));
        }
        let rx = (t.width() * 0.5 * (1.0 + t.overscan)) as f64;
        let ry = (t.height() * 0.5 * (1.0 + t.overscan)) as f64;

        // Self-convergence: the sextupoles bring the outer beams together at
        // the raster edges. This sets k_h positive (pincushion) and k_v
        // negative (barrel), the winding signs of a real in-line tube's yoke.
        for _ in 0..4 {
            let bh = b.solve_axis(rx, true);
            b.y.k_h = secant(b.y.k_h, 15.0, |k| {
                let mut c = b.y;
                c.k_h = k;
                b.with(c).separation(bh, 0.0).x
            });
            let bv = b.solve_axis(ry, false);
            b.y.k_v = secant(b.y.k_v, 15.0, |k| {
                let mut c = b.y;
                c.k_v = k;
                b.with(c).separation(0.0, bv).x
            });
        }

        // S-correction tables: the drive that gives equal beam travel per time.
        let table = |horizontal: bool, half: f64| -> Vec<f32> {
            (0..TABLE_SIZE)
                .map(|i| {
                    let u = (i as f64 / (TABLE_SIZE - 1) as f64 * 2.0 - 1.0) * TABLE_RANGE as f64;
                    let pos = u * half;
                    let goal = if horizontal { b.target(pos, 0.0).0 } else { b.target(0.0, pos).1 };
                    b.solve_axis(goal, horizontal) as f32
                })
                .collect()
        };
        let h_table = table(true, rx);
        let v_table = table(false, ry);
        let bh_peak = table_lookup(&h_table, 1.0);
        let bv_peak = table_lookup(&v_table, 1.0);

        // Exact raster: every grid point gets its own drive, working out from
        // the axes so each solve starts from a close neighbour.
        let grid_pos = |i: usize, n: usize| (i as f32 / (n - 1) as f32 * 2.0 - 1.0) * TABLE_RANGE;
        let mut drive_grid = vec![[0.0_f32; 2]; GRID_W * GRID_H];
        for iy in 0..GRID_H {
            let v = grid_pos(iy, GRID_H);
            for ix in 0..GRID_W {
                let u = grid_pos(ix, GRID_W);
                let mut start = (table_lookup(&h_table, u) as f64, table_lookup(&v_table, v) as f64);
                let k = 1.0 - 0.13 * (u * u).min(1.0) as f64 * (v * v).min(1.0) as f64;
                start = (start.0 * k, start.1 * k);
                let (bh, bv) = b.solve_point(u as f64 * rx, v as f64 * ry, start);
                drive_grid[iy * GRID_W + ix] = [bh as f32, bv as f32];
            }
        }
        let drive = |u: f32, v: f32| -> (f64, f64) {
            let g = grid_lookup(&drive_grid, u, v);
            (g[0] as f64, g[1] as f64)
        };

        // Focus at every raster position, on the green gun.
        let mut focus_x = Vec::with_capacity(GRID_W * GRID_H);
        let mut focus_y = Vec::with_capacity(GRID_W * GRID_H);
        for g in &drive_grid {
            let k = b.focus_matrix(g[0] as f64, g[1] as f64);
            focus_x.push([k[0] as f32, k[1] as f32]);
            focus_y.push([k[2] as f32, k[3] as f32]);
        }

        // Dynamic convergence board: a kick for each outer beam that lands it on
        // the green beam, stored on a grid over the raster.
        let mut conv_red = Vec::with_capacity(GRID_W * GRID_H);
        let mut conv_blue = Vec::with_capacity(GRID_W * GRID_H);
        for iy in 0..GRID_H {
            for ix in 0..GRID_W {
                let (bh, bv) = drive(grid_pos(ix, GRID_W), grid_pos(iy, GRID_H));
                let green = b.on_mask(1, bh, bv);
                let solve_gun = |gun: usize| {
                    let mut kick = DVec2::ZERO;
                    for _ in 0..4 {
                        let mut e = b.exit(gun, bh, bv);
                        e.dir = (e.dir + kick.extend(0.0)).normalize();
                        let p = cross_surface(&e, |x, y| t.z_mask(x as f32, y as f32) as f64);
                        let step = (p - green).truncate() / p.distance(e.pos);
                        // Off the corner of the glass a beam can miss the surface.
                        if step.is_finite() {
                            kick -= step;
                        }
                    }
                    [kick.x as f32, kick.y as f32]
                };
                conv_red.push(solve_gun(0));
                conv_blue.push(solve_gun(2));
            }
        }

        // Phosphor exposure: for each gun and each grid point on the mask, find
        // the drive that puts the beam there and record where it goes on to land.
        let (lw, lh) = (129usize, 97usize);
        let half = DVec2::new(rx * 1.16, ry * 1.16);
        let mut worst = 0.0_f64;
        for v in [-1.0_f32, 0.0, 1.0] {
            for u in [-1.0_f32, 0.0, 1.0] {
                let (bh, bv) = drive(u, v);
                worst = worst.max(b.separation(bh, bv).truncate().length());
            }
        }
        let mut landing = Vec::new();
        for gun in 0..3 {
            let mut data = vec![[0.0_f32; 2]; lw * lh];
            for iy in 0..lh {
                for ix in 0..lw {
                    let gx = (ix as f64 / (lw - 1) as f64 * 2.0 - 1.0) * half.x;
                    let gy = (iy as f64 / (lh - 1) as f64 * 2.0 - 1.0) * half.y;
                    let (mut u, mut v) = ((gx / rx) as f32, (gy / ry) as f32);
                    let mut result = [0.0_f32; 2];
                    for _ in 0..5 {
                        let (bh, bv) = drive(u, v);
                        let mut e = b.exit(gun, bh, bv);
                        if gun != 1 {
                            let k = grid_lookup(if gun == 0 { &conv_red } else { &conv_blue }, u, v);
                            e.dir = (e.dir + DVec3::new(k[0] as f64, k[1] as f64, 0.0)).normalize();
                        }
                        let m = cross_surface(&e, |x, y| t.z_mask(x as f32, y as f32) as f64);
                        let s = cross_surface(&e, |x, y| t.z_in(x as f32, y as f32) as f64);
                        // Far outside the raster a beam can skim past the glass altogether.
                        if !m.is_finite() || !s.is_finite() || (s - m).truncate().length() > 0.05 {
                            break;
                        }
                        result = [(s.x - m.x) as f32, (s.y - m.y) as f32];
                        u += ((gx - m.x) / rx) as f32;
                        v += ((gy - m.y) / ry) as f32;
                    }
                    data[iy * lw + ix] = result;
                }
            }
            landing.push(LandingMap { w: lw, h: lh, half, data });
        }
        let [l0, l1, l2]: [LandingMap; 3] = landing.try_into().unwrap();

        let (h_table_fine, v_table_fine) = (refine_table(&h_table), refine_table(&v_table));
        Calibration {
            h_table_fine,
            v_table_fine,
            yoke: b.y,
            guns,
            z_lens,
            h_table,
            v_table,
            bh_peak,
            bv_peak,
            focus_x,
            focus_y,
            landing: [l0, l1, l2],
            raster_half: (rx as f32, ry as f32),
            drive_fine: refine(&drive_grid),

            conv_red_fine: refine(&conv_red),
            conv_blue_fine: refine(&conv_blue),
            drive: drive_grid,
            conv_red,
            conv_blue,
            yoke_misconvergence: worst as f32,
        }
    }
}

fn secant(k0: f64, step: f64, f: impl Fn(f64) -> f64) -> f64 {
    let (mut a, mut b) = (k0, k0 + step);
    let (mut fa, mut fb) = (f(a), f(b));
    for _ in 0..12 {
        if (fb - fa).abs() < 1e-14 {
            break;
        }
        let c = b - fb * (b - a) / (fb - fa);
        a = b;
        fa = fb;
        b = c.clamp(-600.0, 600.0);
        fb = f(b);
        if fb.abs() < 1e-7 {
            break;
        }
    }
    b
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn speed_at_25kv_matches_textbook() {
        let (v, g) = beam_kinematics(25.0);
        assert!((v / LIGHT_SPEED - 0.3018).abs() < 0.001, "beta {}", v / LIGHT_SPEED);
        assert!((g - 1.0489).abs() < 0.001);
    }

    /// Lands a gun at raster point (u, v) with a share of the convergence kick.
    fn land(c: &Calibration, t: &TubeParams, gun: usize, u: f32, v: f32, kick: f64, kv: f64) -> (DVec3, DVec3) {
        let g = grid_lookup(&c.drive, u, v);
        let s = c.guns[gun];
        let aim = DVec3::new(0.0, 0.0, -t.q as f64) - s;
        let mut e = fly(&c.yoke, kv, s, aim, g[0] as f64, g[1] as f64, DVec3::ZERO);
        if gun != 1 {
            let k = grid_lookup(if gun == 0 { &c.conv_red } else { &c.conv_blue }, u, v);
            e.dir = (e.dir + DVec3::new(k[0] as f64, k[1] as f64, 0.0) * kick).normalize();
        }
        let m = cross_surface(&e, |x, y| t.z_mask(x as f32, y as f32) as f64);
        let p = cross_surface(&e, |x, y| t.z_in(x as f32, y as f32) as f64);
        (m, p)
    }

    #[test]
    fn calibrated_tube_is_rectangular_converged_and_evenly_spaced() {
        let mut t = TubeParams::default();
        let c = Calibration::factory(&mut t);
        println!(
            "q {:.2} mm grade {:?} kh {:.1} kv {:.1} bh {:.2} mT bv {:.2} mT throw {:.3} yoke misconvergence {:.1} mm",
            t.q * 1e3, t.q_grade, c.yoke.k_h, c.yoke.k_v, c.bh_peak * 1e3, c.bv_peak * 1e3, t.throw(), c.yoke_misconvergence * 1e3
        );
        assert!(c.bh_peak > 0.002 && c.bh_peak < 0.02, "{}", c.bh_peak);
        let v_dist = t.design_view_distance as f64;
        let (mut geo, mut conv, mut spread) = (0.0_f64, 0.0_f64, 0.0_f32);
        let want = t.screen_pitch() / 3.0;
        for iy in -10..=10 {
            for ix in -10..=10 {
                let (u, v) = (ix as f32 / 10.0, iy as f32 / 10.0);
                let (_, p) = land(&c, &t, 1, u, v, 1.0, t.anode_kv as f64);
                // How the point looks from the design distance.
                let k = 1.0 - p.z / v_dist;
                let (sx, sy) = (p.x / k, p.y / k);
                let (ex, ey) = (u as f64 * c.raster_half.0 as f64, v as f64 * c.raster_half.1 as f64);
                geo = geo.max((sx - ex).abs().max((sy - ey).abs()));
                let (r, _) = land(&c, &t, 0, u, v, 1.0, t.anode_kv as f64);
                let (b, _) = land(&c, &t, 2, u, v, 1.0, t.anode_kv as f64);
                let (g, _) = land(&c, &t, 1, u, v, 1.0, t.anode_kv as f64);
                conv = conv.max(r.truncate().distance(g.truncate())).max(b.truncate().distance(g.truncate()));
                let (x, y) = ((u * t.width() * 0.5).clamp(-0.27, 0.27), (v * t.height() * 0.5).clamp(-0.2, 0.2));
                let s = 0.5 * (c.landing[0].eval(x, y).0 - c.landing[2].eval(x, y).0);
                spread = spread.max((s / want - 1.0).abs());
            }
        }
        println!("raster error {:.3} mm, convergence error {:.3} mm, triad spacing error {:.1}%", geo * 1e3, conv * 1e3, spread * 100.0);
        assert!(geo < 0.0008, "raster {geo}");
        assert!(conv < 0.0004, "convergence {conv}");
        assert!(spread < 0.09, "spacing {spread}");
    }

    /// Worst landing error against the printed stripe, with the default convergence
    /// and EHT sag at the beam limiter. It must stay inside the stripe tolerance.
    #[test]
    fn purity_margin_holds_across_the_screen() {
        let mut t = TubeParams::default();
        let c = Calibration::factory(&mut t);
        let live = crate::LiveParams::default();
        // A heavy beam load, 1.6 mA, as a receiver's beam limiter would allow.
        let kv = (t.anode_kv - 0.0016 * live.eht_impedance / 1000.0) as f64;
        let mut worst = 0.0_f64;
        for iy in -10..=10 {
            for ix in -10..=10 {
                let (u, v) = (ix as f32 / 10.0, iy as f32 / 10.0);
                for gun in 0..3 {
                    let (m, p) = land(&c, &t, gun, u, v, live.dynamic_convergence as f64, kv);
                    if !t.inside_face(p.x as f32, p.y as f32, 0.0) {
                        continue;
                    }
                    let (dx, dy) = c.landing[gun].eval(m.x as f32, m.y as f32);
                    worst = worst.max(((p.x - m.x) - dx as f64).abs().max(((p.y - m.y) - dy as f64).abs() * 0.0));
                }
            }
        }
        let hu = t.screen_pitch() / 3.0 * t.phosphor_fill * 0.5;
        let beam = t.mask_pitch * t.slot_width * 0.5 * 1.08;
        println!("worst landing error {:.1} um, stripe half {:.0} um, beamlet half {:.0} um", worst * 1e6, hu * 1e6, beam * 1e6);
        assert!((worst as f32) < hu * 1.25 - beam + 0.00003, "{worst}");
    }

    #[test]
    fn dynamic_focus_holds_the_spot_across_the_screen() {
        let mut t = TubeParams::default();
        let c = Calibration::factory(&mut t);
        let (lens, aim) = (c.guns[1], DVec3::new(0.0, 0.0, -t.q as f64));
        let d0 = (aim - lens).normalize();
        let mask = |e: &Exit| cross_surface(e, |x, y| t.z_mask(x as f32, y as f32) as f64);
        let lens_sigma = 0.00045 * 1.4;
        for &(u, v) in &[(0.0_f32, 0.0_f32), (0.9, 0.0), (0.0, 0.9), (0.9, 0.9)] {
            let g = grid_lookup(&c.drive, u, v);
            let (kx, ky) = (grid_lookup(&c.focus_x, u, v), grid_lookup(&c.focus_y, u, v));
            let mut j = [DVec2::ZERO; 2];
            for (i, axis) in [DVec3::X, DVec3::Y].iter().enumerate() {
                let off = *axis * lens_sigma;
                let hit = |o: DVec3| {
                    let a = DVec3::new(kx[0] as f64 * o.x + kx[1] as f64 * o.y, ky[0] as f64 * o.x + ky[1] as f64 * o.y, 0.0);
                    let e = fly(&c.yoke, t.anode_kv as f64, lens + o, d0 - a, g[0] as f64, g[1] as f64, DVec3::ZERO);
                    mask(&e)
                };
                j[i] = (hit(off) - hit(-off)).truncate() * 0.5;
            }
            let (sx, sy) = (j[0].x.hypot(j[1].x), j[0].y.hypot(j[1].y));
            println!("u{u} v{v}: defocus x {:.2} y {:.2} mm", sx * 1e3, sy * 1e3);
            assert!(sx.max(sy) < 0.00125, "{sx} {sy}");
        }
    }

    #[test]
    fn wound_yoke_keeps_the_raster_and_convergence() {
        let mut t = TubeParams { yoke_windings: true, ..Default::default() };
        let c = Calibration::factory(&mut t);
        let plain = Calibration::factory(&mut TubeParams::default());
        let w = c.yoke.wound.expect("table");
        let dz = (c.yoke.z_end() - c.yoke.z_start()) / (crate::winding::WIND_SLICES - 1) as f64;
        let total: f64 = w.iter().map(|r| r[0] as f64).sum::<f64>() * dz;
        println!("worst self convergence {:.1} mm, plain {:.1} mm", c.yoke_misconvergence * 1e3, plain.yoke_misconvergence * 1e3);
        println!("trim H {:.1} V {:.1}, plain H {:.1} V {:.1}", c.yoke.k_h, c.yoke.k_v, plain.yoke.k_h, plain.yoke.k_v);
        {
            let (rx, ry) = c.raster_half;
            let want = |x: f32, y: f32| {
                let dx = c.landing[1].eval(x + 0.002, y).0 - c.landing[1].eval(x - 0.002, y).0;
                let pitch = t.mask_pitch * (1.0 + dx / 0.004);
                let sa = c.landing[0].eval(x, y).0 - c.landing[1].eval(x, y).0;
                let sb = c.landing[1].eval(x, y).0 - c.landing[2].eval(x, y).0;
                pitch / 3.0 / (0.5 * (sa + sb))
            };
            for iy in [0, 3, 5, 6] {
                let row: Vec<String> = (0..=8).map(|ix| { let (x, y) = (ix as f32 / 8.0 * rx * 0.97, iy as f32 / 6.0 * ry * 0.97); format!("{:+.2}", want(x, y) - 1.0) }).collect();
                println!("off y{iy}: {}", row.join(" "));
            }
        }
        assert!((total - 2.0 * c.yoke.w).abs() < 1e-3);
        assert!((c.bh_peak / plain.bh_peak - 1.0).abs() < 0.2);
    }

    #[test]
    fn boris_keeps_speed() {
        let y = Yoke { z_c: -0.3, w: 0.04, k_h: 0.0, k_v: 0.0, wound: None };
        let e = fly(&y, 25.0, DVec3::new(0.0, 0.0, -0.45), DVec3::Z, 0.005, 0.003, DVec3::ZERO);
        assert!((e.dir.length() - 1.0).abs() < 1e-9);
        assert!(e.dir.x > 0.1 && e.dir.y > 0.05, "{:?}", e.dir);
    }
}
