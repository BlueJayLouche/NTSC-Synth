//! The RF module's scene as saved in the node's data (design E3): JSON with string keys for
//! every enum (materials, antenna types, feeds), `serde(default)` everywhere and unknown fields
//! kept (`extra`) so a patch saved by a later version loads and saves back without loss.
//!
//! `{"v": 1, "scene": {...}, "presets": [{"name", "scene"}], "cur": 0}`; an empty data string is
//! the default scene (`examples()[0]`). Coordinates in metres, x east, y north (the face draws
//! north up); azimuths in degrees counter-clockwise from +x.

use super::antenna::{Antenna, AntennaType, CustomPattern};
use super::physics::Material;
use super::scene::{Block, FacetChain, Region, Scene, Wall};
use super::V2;
use serde::{Deserialize, Serialize};
use serde_json::{Map, Value};

fn d_one() -> f64 {
    1.0
}
fn d_world() -> WorldJ {
    WorldJ { w: 160.0, h: 120.0, extra: Map::new() }
}
fn d_mat() -> String {
    "concrete".into()
}
fn d_t() -> f64 {
    0.2
}
fn d_type() -> String {
    "dipole".into()
}
fn d_role() -> String {
    "tx".into()
}
fn d_pol() -> String {
    "V".into()
}
fn d_feed() -> String {
    "v1".into()
}
fn d_dbm() -> f64 {
    // 100 mW: a low-power local transmitter (translators / LPTV: 1–100 W ERP; a
    // demonstration world is ~100 m across, so tens of dB less keeps levels typical)
    20.0
}
fn d_out() -> u32 {
    1
}
fn d_shape() -> String {
    "parabola".into()
}
fn d_metal() -> String {
    "metal".into()
}
fn d_t_sheet() -> f64 {
    0.01
}

/// The band top (Hz) assumed where the module's band is not known (the face before the first
/// channel, the inspector's warnings): the module's default band, 54 MHz + ×3 NTSC.
pub const DEFAULT_F_TOP: f64 = 54e6 + 3.0 * 14_318_181.818;

/// The node data.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Data {
    #[serde(default)]
    pub v: u32,
    #[serde(default)]
    pub scene: SceneJ,
    #[serde(default)]
    pub presets: Vec<PresetJ>,
    #[serde(default)]
    pub cur: usize,
    /// (P6, design C7) UNIX time (s) of the last edit made while dragging on the face: the
    /// module traces at its reduced "quality while dragging" until 0.3 s after it (an old time,
    /// as saved in a patch, is ignored). Not written when 0.
    #[serde(default, skip_serializing_if = "is_zero")]
    pub drag_t: f64,
    #[serde(flatten)]
    pub extra: Map<String, Value>,
}

fn is_zero(x: &f64) -> bool {
    *x == 0.0
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct PresetJ {
    #[serde(default)]
    pub name: String,
    #[serde(default)]
    pub scene: SceneJ,
    #[serde(flatten)]
    pub extra: Map<String, Value>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct WorldJ {
    #[serde(default)]
    pub w: f64,
    #[serde(default)]
    pub h: f64,
    #[serde(flatten)]
    pub extra: Map<String, Value>,
}

impl Default for WorldJ {
    fn default() -> Self {
        d_world()
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SceneJ {
    #[serde(default = "d_world")]
    pub world: WorldJ,
    #[serde(default)]
    pub walls: Vec<WallJ>,
    #[serde(default)]
    pub blocks: Vec<BlockJ>,
    #[serde(default)]
    pub regions: Vec<RegionJ>,
    #[serde(default)]
    pub ants: Vec<AntJ>,
    /// custom materials (a wall / block `mat` may name one)
    #[serde(default)]
    pub mats: Vec<MatJ>,
    /// T-junctions diffract (design B4: off)
    #[serde(default)]
    pub t_junctions: bool,
    /// (P5b) curved reflectors (facet chains, physical optics); not written when empty, so a
    /// scene without them saves as before
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub chains: Vec<ChainJ>,
    #[serde(flatten)]
    pub extra: Map<String, Value>,
}

impl Default for SceneJ {
    fn default() -> Self {
        SceneJ { world: d_world(), walls: Vec::new(), blocks: Vec::new(), regions: Vec::new(), ants: Vec::new(), mats: Vec::new(), t_junctions: false, chains: Vec::new(), extra: Map::new() }
    }
}

/// (P5b, owner I.11) A curved reflector: a chain of straight facets placed by a shape generator
/// (`shapes`): "parabola" (aperture, focal), "arc" (aperture, radius) or "poly" (the points
/// `pts`, world coordinates). `pos` is the vertex, `az` the direction the concave side faces
/// (degrees CCW from +x); `facets` 0 = the fewest with sag ≤ λ/16 at the band's top. Any
/// material of the list (`mat`, thickness `t`).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ChainJ {
    #[serde(default)]
    pub id: u32,
    #[serde(default = "d_shape")]
    pub shape: String,
    #[serde(default)]
    pub pos: [f64; 2],
    #[serde(default)]
    pub az: f64,
    /// width across the axis, m
    #[serde(default)]
    pub aperture: f64,
    /// parabola: focal length, m
    #[serde(default)]
    pub focal: f64,
    /// arc: radius, m
    #[serde(default)]
    pub radius: f64,
    #[serde(default)]
    pub facets: u32,
    /// poly: the chain's points (world, m)
    #[serde(default)]
    pub pts: Vec<[f64; 2]>,
    #[serde(default = "d_metal")]
    pub mat: String,
    #[serde(default = "d_t_sheet")]
    pub t: f64,
    #[serde(flatten)]
    pub extra: Map<String, Value>,
}

impl Default for ChainJ {
    fn default() -> Self {
        ChainJ { id: 0, shape: d_shape(), pos: [0.0; 2], az: 0.0, aperture: 0.0, focal: 0.0, radius: 0.0, facets: 0, pts: Vec::new(), mat: d_metal(), t: d_t_sheet(), extra: Map::new() }
    }
}

impl ChainJ {
    /// The chain's world points for a band whose top is `f_top` Hz.
    pub fn points(&self, f_top: f64, warn: &mut Vec<String>) -> Vec<V2> {
        super::shapes::chain_points(self.id, &self.shape, self.pos, self.az, self.aperture, self.focal, self.radius, self.facets, &self.pts, f_top, warn)
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct WallJ {
    #[serde(default)]
    pub id: u32,
    #[serde(default)]
    pub a: [f64; 2],
    #[serde(default)]
    pub b: [f64; 2],
    #[serde(default = "d_mat")]
    pub mat: String,
    /// thickness, m
    #[serde(default = "d_t")]
    pub t: f64,
    #[serde(flatten)]
    pub extra: Map<String, Value>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct BlockJ {
    #[serde(default)]
    pub id: u32,
    #[serde(default)]
    pub poly: Vec<[f64; 2]>,
    #[serde(default = "d_mat")]
    pub mat: String,
    #[serde(flatten)]
    pub extra: Map<String, Value>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct RegionJ {
    #[serde(default)]
    pub id: u32,
    #[serde(default)]
    pub poly: Vec<[f64; 2]>,
    /// attenuation along the crossed length, dB/m (vegetation at VHF: 0.02–0.1, ITU-R P.833)
    #[serde(default)]
    pub db_m: f64,
    #[serde(flatten)]
    pub extra: Map<String, Value>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct MatJ {
    #[serde(default)]
    pub name: String,
    #[serde(default = "d_one")]
    pub eps_r: f64,
    #[serde(default)]
    pub sigma: f64,
    #[serde(flatten)]
    pub extra: Map<String, Value>,
}

/// An antenna: a transmitter (`role` "tx", fed by `feed`) or a probe (`role` "rx", into the
/// output jack `out`).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct AntJ {
    #[serde(default)]
    pub id: u32,
    #[serde(default = "d_role")]
    pub role: String,
    /// "isotropic", "dipole", "yagi", "lpda", "corner", "array", "horn", "custom"
    #[serde(rename = "type", default = "d_type")]
    pub kind: String,
    #[serde(default)]
    pub pos: [f64; 2],
    /// azimuth of the main beam, degrees CCW from +x
    #[serde(default)]
    pub az: f64,
    /// polarisation: vertical only in this version (owner I.6); kept for later
    #[serde(default = "d_pol")]
    pub pol: String,
    /// design frequency, MHz (0 = auto: a TX its feed's carrier, a probe the band centre)
    #[serde(default)]
    pub f0: f64,
    /// type parameters (n, spacing, f_refl, f_dir, f_lo, f_hi, tau, sigma, z_feed, angle_deg,
    /// s, side, gap, steer_deg, weights, aperture, flare, throat, csv) and the feed system
    /// (z0, balun, eff, ld)
    #[serde(default)]
    pub p: Map<String, Value>,
    /// TX: "v1"–"v4" (built-in video modulator), "a1"–"a4" (sound), "b1"–"b4" (band cable)
    #[serde(default = "d_feed")]
    pub feed: String,
    /// TX power at the antenna terminals, dBm (a full-scale modulator: peak envelope = sync tip
    /// for negative AM TV; the antenna's gain comes on top, as ERP = P·G)
    #[serde(default = "d_dbm")]
    pub dbm: f64,
    /// TX on a band feed: amplifier gain between the cable and the antenna, dB
    #[serde(default)]
    pub amp_db: f64,
    /// TX phase, degrees (arrays on one feed)
    #[serde(default)]
    pub ph: f64,
    /// probe: output jack 1–4
    #[serde(default = "d_out")]
    pub out: u32,
    /// probe: gain after the antenna (LNA), dB
    #[serde(default)]
    pub gain: f64,
    #[serde(default)]
    pub name: String,
    #[serde(flatten)]
    pub extra: Map<String, Value>,
}

impl Default for AntJ {
    fn default() -> Self {
        AntJ { id: 0, role: d_role(), kind: d_type(), pos: [0.0; 2], az: 0.0, pol: d_pol(), f0: 0.0, p: Map::new(), feed: d_feed(), dbm: d_dbm(), amp_db: 0.0, ph: 0.0, out: 1, gain: 0.0, name: String::new(), extra: Map::new() }
    }
}

impl AntJ {
    pub fn is_tx(&self) -> bool {
        self.role != "rx"
    }
    /// Feed index: 0–3 video, 4–7 sound, 8–11 band; None = not a feed.
    pub fn feed_index(&self) -> Option<usize> {
        let f = self.feed.as_bytes();
        if f.len() != 2 || !(b'1'..=b'4').contains(&f[1]) {
            return None;
        }
        let k = (f[1] - b'1') as usize;
        match f[0] {
            b'v' => Some(k),
            b'a' => Some(4 + k),
            b'b' => Some(8 + k),
            _ => None,
        }
    }
    fn num(&self, k: &str, d: f64) -> f64 {
        self.p.get(k).and_then(|v| v.as_f64()).unwrap_or(d)
    }
    /// The physical antenna, designed at `f_design` Hz (from `f0`, or the auto frequency).
    pub fn antenna(&self, f_auto: f64) -> Result<Antenna, String> {
        let f0 = if self.f0 > 0.0 { self.f0 * 1e6 } else { f_auto };
        let mut a = match self.kind.as_str() {
            "isotropic" | "probe" => Antenna::isotropic(),
            "dipole" | "whip" => Antenna::dipole(f0),
            "yagi" => {
                let n = self.num("n", 4.0).round().clamp(2.0, 30.0) as usize;
                Antenna::new(AntennaType::Yagi { f0, n, spacing: self.num("spacing", 0.2), f_refl: self.num("f_refl", 0.95), f_dir: self.num("f_dir", 1.05) })
            }
            "lpda" => {
                let lo = self.num("f_lo", 54.0) * 1e6;
                let hi = self.num("f_hi", 108.0) * 1e6;
                Antenna::new(AntennaType::Lpda { f_lo: lo, f_hi: hi.max(lo * 1.05), tau: self.num("tau", 0.93), sigma: self.num("sigma", 0.12), z_feed: self.num("z_feed", 150.0) })
            }
            "corner" => Antenna::new(AntennaType::Corner { f0, angle_deg: self.num("angle_deg", 90.0), s: self.num("s", 0.35), side: self.num("side", 1.0), gap: self.num("gap", 0.1) }),
            "array" => {
                let n = self.num("n", 2.0).round().clamp(1.0, 64.0) as usize;
                let weights = self.p.get("weights").and_then(|w| w.as_array()).map(|w| w.iter().filter_map(|e| e.as_array().map(|x| (x.first().and_then(|v| v.as_f64()).unwrap_or(1.0), x.get(1).and_then(|v| v.as_f64()).unwrap_or(0.0)))).collect()).unwrap_or_default();
                Antenna::new(AntennaType::Array { f0, n, spacing: self.num("spacing", 0.5), steer_deg: self.num("steer_deg", 0.0), weights })
            }
            "horn" => Antenna::new(AntennaType::Horn { aperture: self.num("aperture", 6.0), flare: self.num("flare", 6.0), throat: self.num("throat", 3.0) }),
            "custom" => {
                let csv = self.p.get("csv").and_then(|v| v.as_str()).unwrap_or("");
                Antenna::new(AntennaType::Custom(CustomPattern::parse(csv)?))
            }
            k => return Err(format!("unknown antenna type \"{k}\"")),
        };
        if let Some(z) = self.p.get("z0").and_then(|v| v.as_f64()) {
            a.z0 = z.max(1.0);
        }
        if let Some(b) = self.p.get("balun").and_then(|v| v.as_f64()) {
            a.balun = b.max(0.01);
        }
        if let Some(e) = self.p.get("eff").and_then(|v| v.as_f64()) {
            a.eff = e.clamp(0.0, 1.0);
        }
        if let Some(l) = self.p.get("ld").and_then(|v| v.as_f64()) {
            a.ld = l.max(3.0);
        }
        Ok(a)
    }
}

impl Data {
    /// Parse node data (empty or unreadable: the default scene, with the parse error).
    pub fn parse(s: &str) -> (Data, Option<String>) {
        if s.trim().is_empty() {
            return (Data { v: 1, scene: examples()[0].1.clone(), ..Default::default() }, None);
        }
        match serde_json::from_str::<Data>(s) {
            Ok(d) => (d, None),
            Err(e) => (Data { v: 1, scene: examples()[0].1.clone(), ..Default::default() }, Some(format!("scene JSON: {e}"))),
        }
    }
    pub fn to_json(&self) -> String {
        serde_json::to_string(self).unwrap_or_default()
    }
}

impl SceneJ {
    /// Material of a wall / block: a preset key, a custom material by name; unknown → concrete
    /// (reported).
    fn material(&self, key: &str, warn: &mut Vec<String>) -> Material {
        if let Some(m) = Material::from_key(key) {
            return m;
        }
        if let Some(c) = self.mats.iter().find(|m| m.name == key) {
            return Material::Custom { eps_r: c.eps_r.max(1.0), sigma: c.sigma.max(0.0) };
        }
        warn.push(format!("unknown material \"{key}\": concrete"));
        Material::Concrete
    }
    /// The map's rectangle [x0, y0, x1, y1] (m): the declared world from (0, 0), grown to hold
    /// every antenna (the face's view and the heatmap's grid).
    pub fn bounds(&self) -> [f64; 4] {
        let (mut x0, mut y0, mut x1, mut y1) = (0.0f64, 0.0f64, self.world.w.max(1.0), self.world.h.max(1.0));
        let mut grow = |p: [f64; 2]| {
            x0 = x0.min(p[0]);
            y0 = y0.min(p[1]);
            x1 = x1.max(p[0]);
            y1 = y1.max(p[1]);
        };
        for a in &self.ants {
            grow(a.pos);
        }
        // (P5b) reflectors too (their vertex and rims: the band's facets lie in between)
        for c in &self.chains {
            for q in c.points(DEFAULT_F_TOP, &mut Vec::new()) {
                grow([q.x, q.y]);
            }
        }
        [x0, y0, x1, y1]
    }
    /// The physics scene (walls, blocks, regions, reflectors) for the module's default band.
    pub fn geometry(&self, warn: &mut Vec<String>) -> Scene {
        self.geometry_band(DEFAULT_F_TOP, warn)
    }
    /// The physics scene for a band whose top frequency is `f_top` Hz (a reflector's default
    /// facet count follows from λ/16 there).
    pub fn geometry_band(&self, f_top: f64, warn: &mut Vec<String>) -> Scene {
        let v = |p: [f64; 2]| V2::new(p[0], p[1]);
        Scene {
            walls: self.walls.iter().filter(|w| w.a != w.b).map(|w| Wall { a: v(w.a), b: v(w.b), mat: self.material(&w.mat, warn), t: w.t.max(0.0) }).collect(),
            blocks: self.blocks.iter().filter(|b| b.poly.len() >= 3).map(|b| Block { poly: b.poly.iter().map(|&p| v(p)).collect(), mat: self.material(&b.mat, warn) }).collect(),
            regions: self.regions.iter().filter(|r| r.poly.len() >= 3).map(|r| Region { poly: r.poly.iter().map(|&p| v(p)).collect(), db_m: r.db_m.max(0.0) }).collect(),
            t_junctions: self.t_junctions,
            chains: self
                .chains
                .iter()
                .map(|c| FacetChain { pts: c.points(f_top, warn), mat: self.material(&c.mat, warn), t: c.t.max(0.0) })
                .filter(|c| c.pts.len() >= 2)
                .collect(),
        }
    }
}

fn tx(id: u32, pos: [f64; 2], kind: &str, feed: &str, dbm: f64) -> AntJ {
    AntJ { id, role: "tx".into(), kind: kind.into(), pos, feed: feed.into(), dbm, ..Default::default() }
}
fn rx(id: u32, pos: [f64; 2], kind: &str, out: u32) -> AntJ {
    AntJ { id, role: "rx".into(), kind: kind.into(), pos, out, ..Default::default() }
}
fn wall(id: u32, a: [f64; 2], b: [f64; 2], mat: &str, t: f64) -> WallJ {
    WallJ { id, a, b, mat: mat.into(), t, extra: Map::new() }
}
fn rect(id: u32, x0: f64, y0: f64, x1: f64, y1: f64, mat: &str) -> BlockJ {
    BlockJ { id, poly: vec![[x0, y0], [x1, y0], [x1, y1], [x0, y1]], mat: mat.into(), extra: Map::new() }
}

/// Built-in scenes (P3: a few, P5 the two-element array; P6 adds the rest of design E3's list).
/// The first is the default of a new module; appended only.
pub fn examples() -> Vec<(&'static str, SceneJ)> {
    let w = |w: f64, h: f64| WorldJ { w, h, extra: Map::new() };
    // 1. a building 150 m behind the receiver: the classic ghost (concrete, Γ ≈ −0.4: −16 dB
    // at +1.0 µs, mild as in a real city)
    let ghost = SceneJ { world: w(260.0, 160.0), blocks: vec![rect(1, 220.0, 30.0, 240.0, 130.0, "concrete")], ants: vec![tx(1, [20.0, 80.0], "dipole", "v1", 20.0), rx(2, [70.0, 80.0], "isotropic", 1)], ..Default::default() };
    // 2. free space, 100 m (the calibration distance)
    let free = SceneJ { world: w(160.0, 120.0), ants: vec![tx(1, [30.0, 60.0], "dipole", "v1", 20.0), rx(2, [130.0, 60.0], "isotropic", 1)], ..Default::default() };
    // 3. a metal wall behind the receiver: a strong ghost (−8.5 dB at +1.0 µs, inverted)
    let metal = SceneJ { world: w(260.0, 200.0), walls: vec![wall(1, [220.0, 20.0], [220.0, 180.0], "metal", 0.01)], ants: vec![tx(1, [20.0, 100.0], "dipole", "v1", 20.0), rx(2, [70.0, 100.0], "isotropic", 1)], ..Default::default() };
    // 4. knife edge: a long wall with a free end, the probe in its shadow
    let knife = SceneJ { world: w(160.0, 120.0), walls: vec![wall(1, [80.0, -200.0], [80.0, 60.0], "concrete", 0.3)], ants: vec![tx(1, [20.0, 40.0], "dipole", "v1", 20.0), rx(2, [140.0, 40.0], "isotropic", 1)], ..Default::default() };
    // 5. office floor: 4 × 3 rooms of 8 m (concrete outside, plasterboard inside, doors)
    let mut walls = Vec::new();
    let (nx, ny, s, ox, oy) = (4usize, 3usize, 8.0, 20.0, 20.0);
    let mut id = 1;
    for i in 0..=nx {
        for j in 0..ny {
            let x = ox + i as f64 * s;
            let (y0, y1) = (oy + j as f64 * s, oy + (j + 1) as f64 * s);
            let outer = i == 0 || i == nx;
            walls.push(wall(id, [x, y0], [x, if outer { y1 } else { y1 - 1.0 }], if outer { "concrete" } else { "plasterboard" }, if outer { 0.25 } else { 0.1 }));
            id += 1;
        }
    }
    for j in 0..=ny {
        for i in 0..nx {
            let y = oy + j as f64 * s;
            let (x0, x1) = (ox + i as f64 * s, ox + (i + 1) as f64 * s);
            let outer = j == 0 || j == ny;
            walls.push(wall(id, [x0, y], [if outer { x1 } else { x1 - 1.0 }, y], if outer { "concrete" } else { "plasterboard" }, if outer { 0.2 } else { 0.1 }));
            id += 1;
        }
    }
    let office = SceneJ { world: w(80.0, 64.0), walls, ants: vec![tx(100, [5.0, 32.0], "dipole", "v1", 10.0), rx(101, [43.0, 39.0], "isotropic", 1), rx(102, [27.0, 23.0], "dipole", 2)], ..Default::default() };
    // 6. (P5) two dipoles on one feed 12 m apart (≈ 2.5 λ at 61.25 MHz): the two-source
    // interference pattern (lobes and nulls; design E3's two-element array)
    let array = SceneJ { world: w(160.0, 120.0), ants: vec![tx(1, [50.0, 54.0], "dipole", "v1", 17.0), tx(2, [50.0, 66.0], "dipole", "v1", 17.0), rx(3, [140.0, 60.0], "isotropic", 1)], ..Default::default() };
    // 7. (P5b) a parabolic dish: 30 m metal reflector (f/D 0.4, facets from λ/16 at the band's
    // top), a dipole feed at its focus, a probe on the axis 240 m away and one 20° off it. The
    // beam, its side lobes and the shadow behind the dish come from the facets' PO sum.
    let dish = SceneJ {
        world: w(300.0, 160.0),
        chains: vec![ChainJ { id: 1, shape: "parabola".into(), pos: [30.0, 80.0], az: 0.0, aperture: 30.0, focal: 12.0, ..Default::default() }],
        ants: vec![tx(1, [42.0, 80.0], "dipole", "v1", 20.0), rx(2, [282.0, 80.0], "isotropic", 1), rx(3, [267.5, 160.0], "isotropic", 2)],
        ..Default::default()
    };
    vec![("Ghost from a building", ghost), ("Free space, 100 m", free), ("Metal wall (strong ghost)", metal), ("Knife edge", knife), ("Office floor", office), ("Two-element array", array), ("Parabolic dish", dish)]
}
