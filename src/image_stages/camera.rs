//! TV camera image pickup: photoconductive camera tubes (vidicon, Plumbicon,
//! Saticon) and CCD sensors, modelled per **field**.
//!
//! ## Signal path (per field, only the rows of the field being encoded)
//! ```text
//! source R'G'B' ──scan geometry / registration / microphonics (per tube)──►
//!   inverse gamma (Rec.709) ─► linear light × exposure × colour temperature × shading
//!   ─► burn-in (slow sensitivity memory) ─► + residual charge (tubes) / FPN + smear (CCD)
//!   ─► blooming (excess charge spreads) ─► beam discharge (lag, beam-current limit,
//!   comet tails) ─► beam bending ─► head-amp noise (white + 1/f + f-rising, shot)
//!   ─► target gamma + gamma corrector (OETF) ─► aperture correction with coring ─► clip
//! ```
//!
//! ## Physics
//! * **Charge image.** A photoconductive target integrates light into a charge
//!   pattern; the scanning beam recharges (reads) it once per field. Because the
//!   beam spot covers about two raster lines, a tube camera is effectively *field
//!   integrating*, so the charge state is kept per field-line pair (`h/2` rows)
//!   and shared by both fields. Each field reads it at its own line positions
//!   (¾ of the pair it belongs to, ¼ of the neighbouring pair) and puts what
//!   the beam left back the same way (charge is conserved), so the stored
//!   image keeps full vertical resolution instead of two-line steps; the
//!   charge left behind also spreads sideways a little every field
//!   (`lag_soft`, beam spot / target leakage), so lag and comet trails are
//!   soft, not a stack of hard-edged copies.
//! * **Lag.** The beam only partially discharges the target (it has a finite
//!   beam resistance against the target capacitance): output = (1−r)·q, the rest
//!   r·q stays for the next field. r is larger in low light (lag is worst in the
//!   dark) and much larger for an antimony-trisulphide vidicon than for a
//!   lead-oxide Plumbicon or a Saticon. `lag` scales the pickup's typical values.
//! * **Comet tails.** The beam current can only deposit a limited charge per field
//!   (`beam`, in multiples of peak-white charge). Highlights above it cannot be
//!   discharged in one field; the remainder decays at most `beam` per field, so a
//!   moving highlight drags a long tail. The target potential saturates, so the
//!   stored charge saturates at `Q_SAT` (target surface reaching the cathode
//!   potential, ~30× peak-white charge).
//! * **Blooming / beam bending.** Overload light of the field (above the beam limit / CCD full
//!   well) spreads laterally (tubes: both directions; CCD: along the column).
//!   Strong charge also deflects the low-velocity beam, displacing the picture to
//!   the right of a highlight (`bend`, px).
//! * **Burn-in.** Prolonged exposure of the photoconductor changes its
//!   sensitivity: a slow memory B of the light, per frame row (full
//!   resolution; each field updates its own rows), that rises with the
//!   build-up time (`burn_tau`) and falls with the much longer recovery time
//!   (`burn_rec`); the sensitivity becomes 1 − `burn`·B, giving a negative
//!   (burn > 0) or positive (burn < 0) ghost of whatever stood still in front
//!   of the camera. The light feeding the memory is softened (`burn_soft`,
//!   lateral charge spreading), so ghosts have soft edges. The memory belongs
//!   to the tube: it survives the source restarting or looping (only a
//!   pickup change clears it).
//! * **Gamma.** Source pictures are gamma-encoded; they are converted to linear
//!   light (inverse Rec.709). The target responds as signal = charge^γt
//!   (vidicon γt ≈ 0.65, Plumbicon ≈ 0.95, Saticon/CCD 1.0). The camera's gamma
//!   corrector applies the Rec.709-shaped OETF with exponent `gamma`, compensating
//!   the target gamma by `gamma_comp` (1 = fully). With neutral settings the
//!   chain is the identity.
//! * **Noise.** Head-amplifier noise is added to the signal current *before*
//!   gamma correction (so it is amplified in the dark parts, as in real cameras):
//!   white, f-rising ("triangular", from the target capacitance at the amp input),
//!   low-frequency (1/f-like horizontal streaking) and photon shot noise ∝ √signal.
//!   New noise every field.
//! * **Scan geometry.** Each tube's beam is deflected by its own yoke: scan
//!   linearity error (rate varies linearly across the scan, edges fixed), size,
//!   position, rotation, keystone. Registration: R and B tubes are offset /
//!   rotated / resized relative to G. Microphonics: mechanical vibration of the
//!   tube electrodes modulates the deflection (horizontal wobble at `mic_freq`).
//! * **Shading.** Lens / target sensitivity falloff toward the corners.
//! * **Colour temperature.** Scene illuminant (`scene_k`) vs camera white balance
//!   (`balance_k`): per-channel gains from a black-body approximation.
//! * **CCD.** No lag. Frame-transfer smear: while charge is shifted to the store
//!   it passes under every pixel of its column, collecting `smear` × the column's
//!   mean light → vertical streaks through highlights. Fixed-pattern noise: a
//!   static per-pixel gain (PRNU) and offset (DSNU) map. Blooming along columns.
//! * **Aperture correction.** Detail enhancement from the green channel (as
//!   broadcast cameras do): horizontal (±2 px) and vertical (±1 field line)
//!   second difference, cored (small details = noise are not boosted).
//!
//! Approximations: geometry is applied by resampling the gamma-encoded source
//! (beam reads in scan space, so lag lives in scan space); head-amp noise is
//! added before the target-gamma exponent (exact for γt = 1).

use crate::dsp::Rng;
use crate::encoder::row_field;
use crate::stage::{FieldImage, ImageCtx, ImageStage, Param, ParamSet};
use crate::standard::{Scan, Standard};
use rayon::prelude::*;

// ---------------------------------------------------------------------------
// Shared helpers (also used by the telecine module)
// ---------------------------------------------------------------------------

/// SplitMix64 hash: cheap, well mixed; used for per-row / per-frame randomness.
#[inline]
pub(crate) fn hash64(mut x: u64) -> u64 {
    x = x.wrapping_add(0x9E37_79B9_7F4A_7C15);
    x = (x ^ (x >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    x = (x ^ (x >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    x ^ (x >> 31)
}

/// Size of the shared Gaussian noise table (random offsets into it per row).
pub(crate) const NOISE_N: usize = 1 << 18;

/// Precomputed unit-variance Gaussian table (Box–Muller), `NOISE_N + extra` long
/// so that a row of `extra` values can be read from any offset `< NOISE_N`.
pub(crate) fn noise_table(seed: u64, extra: usize) -> Vec<f32> {
    let mut r = Rng(seed | 1);
    let n = NOISE_N + extra;
    let mut v = Vec::with_capacity(n + 1);
    while v.len() < n {
        let u1 = r.uniform().max(1e-7);
        let u2 = r.uniform();
        let m = (-2.0 * u1.ln()).sqrt();
        let a = std::f32::consts::TAU * u2;
        v.push(m * a.cos());
        v.push(m * a.sin());
    }
    v.truncate(n);
    v
}

/// 1-D lookup table with linear interpolation over `[lo, hi]` (clamped).
#[derive(Clone, Default)]
pub(crate) struct Lut {
    lo: f32,
    scale: f32,
    max_i: f32,
    t: Vec<f32>,
}

impl Lut {
    pub(crate) fn new(lo: f32, hi: f32, n: usize, f: impl Fn(f32) -> f32) -> Self {
        let t: Vec<f32> = (0..=n).map(|i| f(lo + (hi - lo) * i as f32 / n as f32)).collect();
        Lut { lo, scale: n as f32 / (hi - lo), max_i: n as f32 - 1e-3, t }
    }
    #[inline(always)]
    pub(crate) fn at(&self, x: f32) -> f32 {
        // max/min (not clamp) so that NaN maps to 0 instead of propagating.
        let p = ((x - self.lo) * self.scale).max(0.0).min(self.max_i);
        // SAFETY: 0 <= p <= n - 1e-3 (finite), so the conversion is in range and
        // i + 1 <= n < t.len().
        unsafe {
            let i: usize = p.to_int_unchecked::<u32>() as usize;
            let f = p - i as f32;
            let a = *self.t.get_unchecked(i);
            a + (*self.t.get_unchecked(i + 1) - a) * f
        }
    }
}

impl Lut {
    /// `v[i] = lut(v[i])`, with the table parameters hoisted out of the loop.
    #[inline]
    pub(crate) fn map_in_place(&self, v: &mut [f32]) {
        let (lo, sc, mx) = (self.lo, self.scale, self.max_i);
        let t: &[f32] = &self.t;
        for x in v.iter_mut() {
            let p = ((*x - lo) * sc).max(0.0).min(mx);
            // SAFETY: as in `at`.
            unsafe {
                let i: usize = p.to_int_unchecked::<u32>() as usize;
                let f = p - i as f32;
                let a = *t.get_unchecked(i);
                *x = a + (*t.get_unchecked(i + 1) - a) * f;
            }
        }
    }
}

/// Rec.709-shaped OETF with a free exponent `g` (linear toe below 0.018,
/// slope chosen for continuity; equals Rec.709 for g = 0.45).
pub(crate) fn oetf(l: f32, g: f32) -> f32 {
    const B: f32 = 0.018;
    if l < B {
        let k = (1.099 * B.powf(g) - 0.099) / B;
        k * l
    } else {
        1.099 * l.powf(g) - 0.099
    }
}

/// Inverse Rec.709 OETF (R'G'B' → linear light).
pub(crate) fn inv_oetf(v: f32) -> f32 {
    if v < 0.081 {
        v / 4.5
    } else {
        ((v + 0.099) / 1.099).powf(1.0 / 0.45)
    }
}

/// Approximate linear RGB of a black body at `k` kelvin (Tanner Helland fit),
/// used for white-balance gains.
fn kelvin_rgb(k: f32) -> [f32; 3] {
    let t = k / 100.0;
    let r = if t <= 66.0 { 255.0 } else { 329.698_73 * (t - 60.0).powf(-0.133_204_76) };
    let g = if t <= 66.0 { 99.470_8 * t.ln() - 161.119_57 } else { 288.122_17 * (t - 60.0).powf(-0.075_514_85) };
    let b = if t >= 66.0 {
        255.0
    } else if t <= 19.0 {
        0.0
    } else {
        138.517_73 * (t - 10.0).ln() - 305.044_8
    };
    [r, g, b].map(|v: f32| (v.clamp(0.0, 255.0) / 255.0).max(1e-3).powf(2.2))
}

/// First frame row belonging to field `parity` (rows alternate).
pub(crate) fn field_row_offset(s525: bool, parity: usize) -> usize {
    if row_field(s525, 0) == parity {
        0
    } else {
        1
    }
}

// ---------------------------------------------------------------------------
// Camera
// ---------------------------------------------------------------------------

const PICKUPS: &[&str] = &["Vidicon (Sb2S3)", "Plumbicon (lead-oxide)", "Saticon (Se-As-Te)", "CCD (frame/interline transfer)"];
const CCD: usize = 3;

/// Per-pickup physical constants.
struct PickupK {
    /// Target gamma γt.
    gamma: f32,
    /// Residual (lag) fraction per field in the dark / at high light.
    r_lo: f32,
    r_hi: f32,
}

const PICK: [PickupK; 4] = [
    PickupK { gamma: 0.65, r_lo: 0.55, r_hi: 0.20 },
    PickupK { gamma: 0.95, r_lo: 0.12, r_hi: 0.03 },
    PickupK { gamma: 1.00, r_lo: 0.08, r_hi: 0.02 },
    PickupK { gamma: 1.00, r_lo: 0.00, r_hi: 0.00 },
];

/// Charge (relative to peak white) at which lag falls halfway to its high-light value.
const LAG_Q0: f32 = 0.15;
/// Target saturation charge (× peak white): the surface reaches cathode potential.
const Q_SAT: f32 = 30.0;

/// Per-channel scan geometry (output pixel → target position).
#[derive(Clone, Copy, Default)]
struct Geo {
    size_h: f32,
    size_v: f32,
    cos: f32,
    sin: f32,
    dx: f32,
    dy: f32,
}

/// Parameter snapshot passed into the parallel passes.
#[derive(Clone, Copy)]
struct P {
    ccd: bool,
    gain: [f32; 3],
    shading: f32,
    burn: f32,
    /// Per-frame approach rates of the burn memory: rising (build-up) and
    /// falling (recovery).
    burn_up: f32,
    burn_dn: f32,
    /// Burn-in softness (px, 0 = sharp); vertical one-pole coefficient.
    burn_soft: f32,
    burn_soft_v: f32,
    lag: f32,
    /// Lag / comet softness: per-field lateral spread of the stored charge
    /// (px, 0 = none).
    lag_soft: f32,
    r_lo: f32,
    r_hi: f32,
    beam: f32,
    bloom: f32,
    bend: f32,
    smear: f32,
    fpn: f32,
    nl_h: f32,
    nl_v: f32,
    key: f32,
    geo: [Geo; 3],
    geo_on: bool,
    /// Geometry is a pure per-channel translation (fast path).
    geo_shift: bool,
    geo_same: bool,
    noise: f32,
    noise_hf: f32,
    noise_lf: f32,
    shot: f32,
    ap_h: f32,
    ap_v: f32,
    coring: f32,
    clip: f32,
}

pub struct CameraTube {
    /// Noise salt (`ImageStage::set_salt`).
    salt: u64,
    p: ParamSet,
    s525: bool,
    field_rate: f64,
    fh: f64,
    w: usize,
    h: usize,
    noise: Vec<f32>,
    /// Same noise low-passed along the line (per channel, ~33 px correlation),
    /// normalised to unit rms: the 1/f-like component.
    noise_lf: Vec<f32>,
    /// R'G'B' → linear light (inverse Rec.709).
    dec: Lut,
    /// Charge → output R'G'B' (target gamma, gamma corrector, OETF).
    enc: Lut,
    enc_key: [f32; 3],
    /// Residual target charge per field-line pair (tubes), w*3 per row.
    res: Vec<f32>,
    /// Burn-in memory per frame row (each field updates its own rows).
    burn: Vec<f32>,
    /// This field's light for the burn-in update (softened), and the charge
    /// left after the beam (before it is spread back onto the target).
    bl: Vec<f32>,
    rem: Vec<f32>,
    /// Field buffer (this field's rows): charge, then output R'G'B'.
    fb: Vec<f32>,
    /// Excess charge for blooming.
    ex: Vec<f32>,
    /// CCD fixed-pattern map (gain, offset) per frame pixel and channel.
    fpn_g: Vec<f32>,
    fpn_o: Vec<f32>,
    /// Normalised x² per column (shading).
    xn2: Vec<f32>,
    /// Per-value (x, channel) gain and column-shading terms for pass A.
    gx3: Vec<f32>,
    sx3: Vec<f32>,
    last_pickup: usize,
    last_field: Option<u64>,
}

impl CameraTube {
    pub fn new(std: &Standard) -> Self {
        let g = |p: Param, grp: &'static str| p.in_group(grp);
        let p = ParamSet::new(vec![
            g(Param::choice("pickup", "Pickup device", PICKUPS, 1), "Pickup"),
            g(Param::float("exposure", "Exposure (iris)", -3.0, 5.0, 0.0, "stops"), "Pickup"),
            g(Param::float("scene_k", "Scene illuminant", 2000.0, 10000.0, 3200.0, "K"), "Pickup"),
            g(Param::float("balance_k", "White balance setting", 2000.0, 10000.0, 3200.0, "K"), "Pickup"),
            g(Param::float("lag", "Lag (× pickup typical)", 0.0, 10.0, 1.0, "x"), "Tube target"),
            g(Param::float("lag_soft", "Lag / comet softness", 0.0, 4.0, 1.0, "px"), "Tube target"),
            g(Param::float("beam", "Beam current limit / CCD full well", 0.3, 6.0, 2.0, "× white"), "Tube target"),
            g(Param::float("bloom", "Blooming", 0.0, 2.0, 0.3, ""), "Tube target"),
            g(Param::float("bend", "Beam bending", 0.0, 6.0, 0.0, "px"), "Tube target"),
            g(Param::float("burn", "Burn-in strength (−: positive ghost)", -1.0, 1.0, 0.0, ""), "Tube target"),
            g(Param::log("burn_tau", "Burn-in build-up time", 1.0, 3600.0, 60.0, "s"), "Tube target"),
            g(Param::log("burn_rec", "Burn-in recovery time", 1.0, 36000.0, 1200.0, "s"), "Tube target"),
            g(Param::float("burn_soft", "Burn-in softness", 0.0, 10.0, 1.5, "px"), "Tube target"),
            g(Param::float("smear", "Frame-transfer smear", 0.0, 0.3, 0.03, ""), "CCD"),
            g(Param::float("fpn", "Fixed-pattern noise", 0.0, 0.05, 0.004, ""), "CCD"),
            g(Param::float("shading", "Corner shading", 0.0, 0.6, 0.04, ""), "Scan geometry"),
            g(Param::float("scan_nl_h", "H scan non-linearity", -0.2, 0.2, 0.0, ""), "Scan geometry"),
            g(Param::float("scan_nl_v", "V scan non-linearity", -0.2, 0.2, 0.0, ""), "Scan geometry"),
            g(Param::float("h_size", "H size error", -0.1, 0.1, 0.0, ""), "Scan geometry"),
            g(Param::float("v_size", "V size error", -0.1, 0.1, 0.0, ""), "Scan geometry"),
            g(Param::float("h_pos", "H position", -20.0, 20.0, 0.0, "px"), "Scan geometry"),
            g(Param::float("v_pos", "V position", -20.0, 20.0, 0.0, "px"), "Scan geometry"),
            g(Param::float("rotation", "Raster rotation", -3.0, 3.0, 0.0, "°"), "Scan geometry"),
            g(Param::float("keystone", "Keystone", -0.1, 0.1, 0.0, ""), "Scan geometry"),
            g(Param::float("mic_amp", "Microphonics amplitude", 0.0, 6.0, 0.0, "px"), "Scan geometry"),
            g(Param::log("mic_freq", "Microphonics frequency", 10.0, 3000.0, 180.0, "Hz"), "Scan geometry"),
            g(Param::float("r_dx", "Red tube H offset", -6.0, 6.0, 0.35, "px"), "Registration"),
            g(Param::float("r_dy", "Red tube V offset", -6.0, 6.0, 0.0, "px"), "Registration"),
            g(Param::float("r_rot", "Red tube rotation", -1.0, 1.0, 0.0, "°"), "Registration"),
            g(Param::float("r_size", "Red tube size", -0.03, 0.03, 0.0, ""), "Registration"),
            g(Param::float("b_dx", "Blue tube H offset", -6.0, 6.0, -0.25, "px"), "Registration"),
            g(Param::float("b_dy", "Blue tube V offset", -6.0, 6.0, 0.15, "px"), "Registration"),
            g(Param::float("b_rot", "Blue tube rotation", -1.0, 1.0, 0.0, "°"), "Registration"),
            g(Param::float("b_size", "Blue tube size", -0.03, 0.03, 0.0, ""), "Registration"),
            g(Param::float("noise", "Head-amp white noise", 0.0, 0.1, 0.003, "rms"), "Noise"),
            g(Param::float("noise_hf", "Head-amp f-rising noise", 0.0, 0.1, 0.004, "rms"), "Noise"),
            g(Param::float("noise_lf", "Low-frequency (1/f) noise", 0.0, 0.05, 0.0015, "rms"), "Noise"),
            g(Param::float("shot", "Shot noise", 0.0, 0.1, 0.003, "rms"), "Noise"),
            g(Param::float("aperture", "Aperture correction H", 0.0, 2.0, 0.35, ""), "Processing"),
            g(Param::float("aperture_v", "Aperture correction V", 0.0, 2.0, 0.25, ""), "Processing"),
            g(Param::float("coring", "Detail coring", 0.0, 0.1, 0.015, ""), "Processing"),
            g(Param::float("gamma", "Gamma correction", 0.3, 1.0, 0.45, ""), "Processing"),
            g(Param::float("gamma_comp", "Target gamma compensation", 0.0, 1.0, 1.0, ""), "Processing"),
            g(Param::float("white_clip", "White clip", 0.9, 1.2, 1.07, ""), "Processing"),
        ]);
        let mut s = CameraTube {
            salt: 0,
            p,
            s525: true,
            field_rate: 59.94,
            fh: 15734.0,
            w: 0,
            h: 0,
            noise: Vec::new(),
            noise_lf: Vec::new(),
            dec: Lut::new(-0.1, 1.2, 4096, |v| if v < 0.0 { v / 4.5 } else { inv_oetf(v) }),
            enc: Lut::default(),
            enc_key: [f32::NAN; 3],
            res: Vec::new(),
            burn: Vec::new(),
            bl: Vec::new(),
            rem: Vec::new(),
            fb: Vec::new(),
            ex: Vec::new(),
            fpn_g: Vec::new(),
            fpn_o: Vec::new(),
            xn2: Vec::new(),
            gx3: Vec::new(),
            sx3: Vec::new(),
            last_pickup: usize::MAX,
            last_field: None,
        };
        s.reset(std);
        s
    }

    fn alloc(&mut self, w: usize, h: usize) {
        if w == self.w && h == self.h && !self.fb.is_empty() {
            return;
        }
        self.w = w;
        self.h = h;
        let w3 = w * 3;
        let rows = h.div_ceil(2);
        self.res = vec![0.0; rows * w3];
        self.burn = vec![0.0; h * w3];
        self.bl = vec![0.0; rows * w3];
        self.rem = vec![0.0; rows * w3];
        self.fb = vec![0.0; rows * w3];
        self.ex = vec![0.0; rows * w3];
        self.fpn_g.clear();
        self.fpn_o.clear();
        let cx = (w as f32 - 1.0) * 0.5;
        self.xn2 = (0..w).map(|x| ((x as f32 - cx) / cx).powi(2)).collect();
        self.gx3 = vec![1.0; w3];
        self.sx3 = vec![0.0; w3];
        if self.noise.len() < NOISE_N + w3 + 8 {
            self.noise = noise_table(crate::dsp::salted(0xC0FF_EE11, self.salt), w3 + 8);
            // one-pole low-pass (stride 3 = per channel), forward then backward
            let mut lf = noise_table(crate::dsp::salted(0x1F1F_0001, self.salt), w3 + 8);
            smooth_row(&mut lf, 3, 0.97);
            let rms = (lf.iter().map(|v| v * v).sum::<f32>() / lf.len() as f32).sqrt().max(1e-9);
            lf.iter_mut().for_each(|v| *v /= rms);
            self.noise_lf = lf;
        }
    }

    fn ensure_fpn(&mut self) {
        let n = self.w * self.h * 3;
        if self.fpn_g.len() == n {
            return;
        }
        // Static per-photosite maps (PRNU gain, DSNU offset), generated once.
        let s = self.salt;
        self.fpn_g = (0..n).map(|i| gauss_hash((i as u64 * 2 + 1) ^ s)).collect();
        self.fpn_o = (0..n).map(|i| gauss_hash((i as u64 * 2 + 0x5555_0000_0000) ^ s)).collect();
    }

    fn snapshot(&self) -> P {
        let p = &self.p;
        let pick = p.idx("pickup").min(PICKUPS.len() - 1);
        let ccd = pick == CCD;
        let k = &PICK[pick];
        let sk = kelvin_rgb(p.get("scene_k"));
        let bk = kelvin_rgb(p.get("balance_k"));
        let ratio = [sk[0] / bk[0], sk[1] / bk[1], sk[2] / bk[2]];
        let ex = 2f32.powf(p.get("exposure"));
        let gain = [ex * ratio[0] / ratio[1], ex, ex * ratio[2] / ratio[1]];
        let deg = std::f32::consts::PI / 180.0;
        let mk = |dx: f32, dy: f32, rot: f32, size: f32| {
            let a = (p.get("rotation") + rot) * deg;
            Geo {
                size_h: 1.0 + p.get("h_size") + size,
                size_v: 1.0 + p.get("v_size") + size,
                cos: a.cos(),
                sin: a.sin(),
                dx: p.get("h_pos") + dx,
                dy: p.get("v_pos") + dy,
            }
        };
        let geo = [
            mk(p.get("r_dx"), p.get("r_dy"), p.get("r_rot"), p.get("r_size")),
            mk(0.0, 0.0, 0.0, 0.0),
            mk(p.get("b_dx"), p.get("b_dy"), p.get("b_rot"), p.get("b_size")),
        ];
        let same = |a: &Geo, b: &Geo| {
            a.size_h == b.size_h && a.size_v == b.size_v && a.sin == b.sin && a.dx == b.dx && a.dy == b.dy
        };
        let geo_same = same(&geo[0], &geo[1]) && same(&geo[2], &geo[1]);
        let ident = Geo { size_h: 1.0, size_v: 1.0, cos: 1.0, sin: 0.0, dx: 0.0, dy: 0.0 };
        let warp = p.get("scan_nl_h") != 0.0
            || p.get("scan_nl_v") != 0.0
            || p.get("keystone") != 0.0
            || p.get("mic_amp") != 0.0;
        let geo_on = warp || !(geo_same && same(&geo[1], &ident));
        let geo_shift = geo_on
            && !warp
            && geo.iter().all(|g| g.size_h == 1.0 && g.size_v == 1.0 && g.sin == 0.0);
        P {
            ccd,
            gain,
            shading: p.get("shading"),
            burn: if ccd { 0.0 } else { p.get("burn") },
            // each row is updated once per frame (by its own field)
            burn_up: (1.0 - (-2.0 / (p.get("burn_tau") as f64 * self.field_rate)).exp()) as f32,
            burn_dn: (1.0 - (-2.0 / (p.get("burn_rec") as f64 * self.field_rate)).exp()) as f32,
            burn_soft: p.get("burn_soft"),
            // vertically, field rows are two frame lines apart
            burn_soft_v: soft_a(0.5 * p.get("burn_soft")),
            lag: if ccd { 0.0 } else { p.get("lag") },
            lag_soft: if ccd { 0.0 } else { p.get("lag_soft") },
            r_lo: k.r_lo,
            r_hi: k.r_hi,
            beam: p.get("beam"),
            bloom: p.get("bloom"),
            bend: if ccd { 0.0 } else { p.get("bend") },
            smear: if ccd { p.get("smear") } else { 0.0 },
            fpn: if ccd { p.get("fpn") } else { 0.0 },
            nl_h: p.get("scan_nl_h"),
            nl_v: p.get("scan_nl_v"),
            key: p.get("keystone"),
            geo,
            geo_on,
            geo_shift,
            geo_same,
            noise: p.get("noise"),
            noise_hf: p.get("noise_hf") * std::f32::consts::FRAC_1_SQRT_2,
            noise_lf: p.get("noise_lf"),
            shot: p.get("shot"),
            ap_h: p.get("aperture"),
            ap_v: p.get("aperture_v"),
            coring: p.get("coring"),
            clip: p.get("white_clip"),
        }
    }

    fn update_enc(&mut self) {
        let pick = self.p.idx("pickup").min(PICKUPS.len() - 1);
        let key = [PICK[pick].gamma, self.p.get("gamma"), self.p.get("gamma_comp")];
        if key == self.enc_key {
            return;
        }
        self.enc_key = key;
        let [gt, g, comp] = key;
        // Target response s^γt followed by a corrector that removes γt^comp,
        // then the OETF: E = oetf(s^(γt^(1-comp))).
        let e = gt.powf(1.0 - comp);
        let k0 = oetf(0.001, g) / 0.001;
        self.enc = Lut::new(-0.0625, 6.0, 8192, move |s| if s <= 0.0 { k0 * s } else { oetf(s.powf(e), g) });
    }
}

/// Deterministic unit Gaussian from a hash (Irwin–Hall of 4 uniforms).
fn gauss_hash(i: u64) -> f32 {
    let h = hash64(i);
    let s: u32 = (0..4).map(|k| ((h >> (16 * k)) & 0xFFFF) as u32).sum();
    (s as f32 / 65535.0 - 2.0) * 1.732_050_8
}

/// Bilinear sample of channel `c` at frame position (u, v); black more than
/// a pixel outside the target, clamped to the edge within a pixel of it.
#[inline(always)]
fn sample(src: &[f32], w: usize, h: usize, u: f32, v: f32, c: usize) -> f32 {
    if !(u > -1.0 && v > -1.0 && u < w as f32 && v < h as f32) {
        return 0.0;
    }
    let u = u.max(0.0).min(w as f32 - 1.001);
    let v = v.max(0.0).min(h as f32 - 1.001);
    let (x0, y0) = (u as usize, v as usize);
    let (fx, fy) = (u - x0 as f32, v - y0 as f32);
    let i = (y0 * w + x0) * 3 + c;
    let j = i + w * 3;
    let a = src[i] + (src[i + 3] - src[i]) * fx;
    let b = src[j] + (src[j + 3] - src[j]) * fx;
    a + (b - a) * fy
}

/// Two-sided exponential smoothing (forward + backward one-pole, unit DC gain)
/// along a strided sequence.
#[inline]
pub(crate) fn smooth_row(v: &mut [f32], stride: usize, a: f32) {
    if stride == 3 && v.len().is_multiple_of(3) && !v.is_empty() {
        return smooth_row3(v, a);
    }
    let b = 1.0 - a;
    for c in 0..stride {
        let mut s = 0.0f32;
        let mut i = c;
        while i < v.len() {
            s = a * s + b * v[i];
            v[i] = s;
            i += stride;
        }
        s = 0.0;
        let n = (v.len() - c - 1) / stride;
        let mut i = c + n * stride;
        loop {
            s = a * s + b * v[i];
            v[i] = s;
            if i < stride {
                break;
            }
            i -= stride;
        }
    }
}

/// `smooth_row` for interleaved RGB (stride 3): the three channels' filters
/// run in the same loop (three independent recursions in flight instead of
/// one), with exactly the arithmetic of the generic version.
#[inline]
fn smooth_row3(v: &mut [f32], a: f32) {
    let b = 1.0 - a;
    let (mut s0, mut s1, mut s2) = (0.0f32, 0.0f32, 0.0f32);
    for px in v.chunks_exact_mut(3) {
        s0 = a * s0 + b * px[0];
        s1 = a * s1 + b * px[1];
        s2 = a * s2 + b * px[2];
        px[0] = s0;
        px[1] = s1;
        px[2] = s2;
    }
    let (mut s0, mut s1, mut s2) = (0.0f32, 0.0f32, 0.0f32);
    for px in v.chunks_exact_mut(3).rev() {
        s0 = a * s0 + b * px[0];
        s1 = a * s1 + b * px[1];
        s2 = a * s2 + b * px[2];
        px[0] = s0;
        px[1] = s1;
        px[2] = s2;
    }
}

/// Gaussian-like horizontal spread of interleaved RGB by about `px` pixels
/// (standard deviation): repeated 3-tap passes [k, 1−2k, k] (each adds 2k
/// to the variance; edges extended). Vectorises, unlike a recursive filter.
fn spread_rgb(v: &mut [f32], px: f32, tmp: &mut Vec<f32>) {
    if px <= 0.0 || v.len() < 6 {
        return;
    }
    let var = px * px;
    let n = ((2.0 * var).ceil() as usize).clamp(1, 32);
    let k = (var / (2.0 * n as f32)).min(0.25);
    let c = 1.0 - 2.0 * k;
    let len = v.len();
    tmp.resize(len + 6, 0.0);
    for _ in 0..n {
        // tmp = v with one pixel of edge extension on both sides
        tmp[3..len + 3].copy_from_slice(v);
        tmp.copy_within(3..6, 0);
        tmp.copy_within(len..len + 3, len + 3);
        let (l, m, r) = (&tmp[..len], &tmp[3..len + 3], &tmp[6..len + 6]);
        for (((o, a), b), d) in v.iter_mut().zip(l).zip(m).zip(r) {
            *o = k * (a + d) + c * b;
        }
    }
}

/// One-pole coefficient for `smooth_row` giving a spread of about `px`
/// pixels (0 = none).
fn soft_a(px: f32) -> f32 {
    if px <= 0.0 {
        0.0
    } else {
        (-1.0 / px).exp()
    }
}

/// Smooths `v` (field rows of `w3` values) vertically: forward then
/// backward one-pole across rows, vectorised along the row.
fn smooth_rows_v(v: &mut [f32], w3: usize, a: f32) {
    let n = v.len() / w3;
    let b = 1.0 - a;
    for j in 1..n {
        let (p, c) = v.split_at_mut(j * w3);
        c[..w3].iter_mut().zip(&p[(j - 1) * w3..]).for_each(|(e, p)| *e = a * p + b * *e);
    }
    for j in (0..n.saturating_sub(1)).rev() {
        let (c, nx) = v.split_at_mut((j + 1) * w3);
        c[j * w3..].iter_mut().zip(&nx[..w3]).for_each(|(e, n)| *e = a * n + b * *e);
    }
}

impl ImageStage for CameraTube {
    fn params(&self) -> &ParamSet {
        &self.p
    }
    fn params_mut(&mut self) -> &mut ParamSet {
        &mut self.p
    }
    fn set_salt(&mut self, salt: u64) {
        self.salt = salt;
        // noise tables and fixed-pattern maps made again with it
        self.noise.clear();
        self.fpn_g.clear();
        self.fpn_o.clear();
        let (w, h) = (self.w, self.h);
        if w > 0 {
            self.w = 0;
            self.alloc(w, h);
        }
    }
    fn reset(&mut self, std: &Standard) {
        self.s525 = std.scan == Scan::L525;
        self.field_rate = std.field_rate;
        self.fh = std.fh;
        self.w = 0;
        self.fb.clear();
        self.alloc(std.width, std.height);
        self.last_field = None;
    }

    fn process(&mut self, ctx: &ImageCtx, img: &mut FieldImage) {
        let (w, h) = (img.w, img.h);
        if w < 8 || h < 8 || img.rgb.len() != w * h * 3 {
            return;
        }
        self.alloc(w, h);
        let pick = self.p.idx("pickup").min(PICKUPS.len() - 1);
        let restart = match self.last_field {
            Some(f) => ctx.field < f || ctx.field > f + 4,
            None => true,
        };
        // A new stream clears the stored charge (lag); the burn-in is a
        // property of the tube and stays (only another pickup clears it).
        if pick != self.last_pickup || restart {
            self.res.fill(0.0);
        }
        if pick != self.last_pickup {
            self.burn.fill(0.0);
            self.last_pickup = pick;
        }
        self.last_field = Some(ctx.field);
        self.update_enc();
        let p = self.snapshot();
        if p.ccd && p.fpn > 0.0 {
            self.ensure_fpn();
        }

        let w3 = w * 3;
        let off = field_row_offset(self.s525, ctx.parity);
        let nj = (h - off).div_ceil(2);
        let cx = (w as f32 - 1.0) * 0.5;
        let cy = (h as f32 - 1.0) * 0.5;
        let src = &img.rgb;
        let dec = &self.dec;
        let fpn_g = &self.fpn_g;
        let fpn_o = &self.fpn_o;
        // microphonics: phase of the vibration at the start of this field
        let t0 = ctx.field as f64 / self.field_rate;
        let mic_w = std::f64::consts::TAU * self.p.get("mic_freq") as f64;
        let mic_a = self.p.get("mic_amp");
        let line_t = 1.0 / self.fh;

        let mut pm = crate::prof::start();
        // ---- pass A: scan geometry, light, burn-in, charge ----
        // per-value column gain: colour/exposure gain and the column part of shading
        for x in 0..w {
            for c in 0..3 {
                self.gx3[3 * x + c] = p.gain[c];
                self.sx3[3 * x + c] = p.gain[c] * 0.5 * p.shading * self.xn2[x];
            }
        }
        let (gx3, sx3) = (&self.gx3, &self.sx3);
        let fb = &mut self.fb[..nj * w3];
        let bl = &mut self.bl[..nj * w3];
        let ex = &mut self.ex[..nj * w3];
        // Stored charge lives on the line-pair grid (the beam spot covers
        // about two lines: a tube is field integrating). Pair j sits between
        // frame lines 2j and 2j+1; this field's line j reads it at its own
        // position: ¾ of pair j and ¼ of the pair on its other side (d), so
        // the charge image keeps full vertical resolution (no 2-line steps).
        let d: isize = if off == 0 { -1 } else { 1 };
        let res_rd: &[f32] = &self.res[..nj * w3];
        let burn_rd: &[f32] = &self.burn;
        fb.par_chunks_mut(w3).zip(bl.par_chunks_mut(w3)).zip(ex.par_chunks_mut(w3)).enumerate().for_each(
            |(j, ((q, lb), e))| {
                let y = 2 * j + off;
                let yn = (y as f32 - cy) / cy;
                let srow = &src[y * w3..(y + 1) * w3];
                // 1. what the beam reads (gamma-encoded source value)
                if p.geo_shift {
                    // pure per-tube translation: constant bilinear weights per channel
                    for (c, g) in p.geo.iter().enumerate() {
                        // a line read from more than a line outside the target
                        // is black (as `sample` does for the general scan)
                        let vy = y as f32 + g.dy;
                        if !(vy > -1.0 && vy < h as f32) {
                            for x in 0..w {
                                q[3 * x + c] = 0.0;
                            }
                            continue;
                        }
                        let u0 = g.dx.floor();
                        let v0 = (y as f32 + g.dy).floor();
                        let (fx, fy) = (g.dx - u0, y as f32 + g.dy - v0);
                        let ix = u0 as isize;
                        let ya = (v0 as isize).clamp(0, h as isize - 1) as usize;
                        let yb = (v0 as isize + 1).clamp(0, h as isize - 1) as usize;
                        let ra = &src[ya * w3..(ya + 1) * w3];
                        let rb = &src[yb * w3..(yb + 1) * w3];
                        let (w00, w01, w10, w11) = ((1.0 - fx) * (1.0 - fy), fx * (1.0 - fy), (1.0 - fx) * fy, fx * fy);
                        let lo = (-ix).max(0) as usize;
                        let hi = ((w as isize - 1 - ix).min(w as isize)).max(lo as isize) as usize;
                        if fx == 0.0 && fy == 0.0 && ix == 0 {
                            for x in lo..hi {
                                q[3 * x + c] = ra[3 * x + c];
                            }
                        } else if fy == 0.0 {
                            for x in lo..hi {
                                let k = (x as isize + ix) as usize * 3 + c;
                                q[3 * x + c] = w00 * ra[k] + w01 * ra[k + 3];
                            }
                        } else {
                            for x in lo..hi {
                                let k = (x as isize + ix) as usize * 3 + c;
                                q[3 * x + c] = w00 * ra[k] + w01 * ra[k + 3] + w10 * rb[k] + w11 * rb[k + 3];
                            }
                        }
                        for x in (0..lo).chain(hi..w) {
                            // beyond a pixel outside the target: black (as `sample`)
                            let u = x as f32 + g.dx;
                            if !(u > -1.0 && u < w as f32) {
                                q[3 * x + c] = 0.0;
                                continue;
                            }
                            let xa = (x as isize + ix).clamp(0, w as isize - 1) as usize * 3 + c;
                            let xb = (x as isize + ix + 1).clamp(0, w as isize - 1) as usize * 3 + c;
                            q[3 * x + c] = w00 * ra[xa] + w01 * ra[xb] + w10 * rb[xa] + w11 * rb[xb];
                        }
                    }
                } else if p.geo_on {
                    // (field line j is scanned j line periods after the field starts)
                let mic = if mic_a != 0.0 {
                        mic_a * ((mic_w * (t0 + j as f64 * line_t)) % std::f64::consts::TAU).sin() as f32
                    } else {
                        0.0
                    };
                    let vn = yn + 0.5 * p.nl_v * (yn * yn - 1.0);
                    for x in 0..w {
                        let xn = (x as f32 - cx) / cx;
                        // linearity error: scan speed varies linearly, edges fixed
                        let un = (xn + 0.5 * p.nl_h * (xn * xn - 1.0)) * (1.0 + p.key * yn);
                        let mut uv = (0.0f32, 0.0f32);
                        for (c, g) in p.geo.iter().enumerate() {
                            if c == 0 || !p.geo_same {
                                let px = un * cx * g.size_h;
                                let py = vn * cy * g.size_v;
                                uv = (cx + px * g.cos - py * g.sin + g.dx + mic, cy + px * g.sin + py * g.cos + g.dy);
                            }
                            q[3 * x + c] = sample(src, w, h, uv.0, uv.1, c);
                        }
                    }
                } else {
                    q.copy_from_slice(srow);
                }
                // 2. linear light × gain × shading
                let rs = 1.0 - 0.5 * p.shading * yn * yn;
                dec.map_in_place(q);
                for ((q, g), s) in q.iter_mut().zip(gx3).zip(sx3) {
                    *q *= g * rs - s;
                }
                // 3. burn-in: the light is remembered for the memory update
                //    (below, softened); the sensitivity follows the memory
                if p.burn != 0.0 {
                    lb.copy_from_slice(q);
                    let b = &burn_rd[y * w3..(y + 1) * w3];
                    // (bounded: a memory above full light must not make the
                    // sensitivity negative, nor a negative burn above double)
                    q.iter_mut().zip(b).for_each(|(q, b)| *q *= (1.0 - p.burn * b).clamp(0.0, 2.0));
                }
                // 4. charge on the target / in the photosite
                if p.ccd && p.fpn > 0.0 {
                    let g = &fpn_g[y * w3..(y + 1) * w3];
                    let o = &fpn_o[y * w3..(y + 1) * w3];
                    for i in 0..w3 {
                        q[i] = q[i] * (1.0 + p.fpn * g[i]) + 0.25 * p.fpn * o[i];
                    }
                }
                // overload: light this field beyond what the beam / well can take
                if p.bloom > 0.0 {
                    e.iter_mut().zip(q.iter()).for_each(|(e, l)| *e = (l - p.beam).max(0.0));
                }
                if !p.ccd {
                    let r0 = &res_rd[j * w3..(j + 1) * w3];
                    let jn = j as isize + d;
                    if jn >= 0 && (jn as usize) < nj {
                        let rn = &res_rd[jn as usize * w3..(jn as usize + 1) * w3];
                        q.iter_mut().zip(r0).zip(rn).for_each(|((q, a), b)| *q += 0.75 * a + 0.25 * b);
                    } else {
                        q.iter_mut().zip(r0).for_each(|(q, a)| *q += a);
                    }
                }
            },
        );
        // burn-in memory: approaches this field's (softened) light, quickly
        // while building up, slowly while recovering; each field updates
        // its own rows (full vertical resolution)
        if p.burn != 0.0 {
            if p.burn_soft > 0.0 {
                bl.par_chunks_mut(w3).for_each_init(Vec::new, |t, row| spread_rgb(row, p.burn_soft, t));
                smooth_rows_v(bl, w3, p.burn_soft_v);
            }
            let blr: &[f32] = bl;
            let (up, dn) = (p.burn_up, p.burn_dn);
            self.burn.par_chunks_mut(w3).enumerate().filter(|(y, _)| *y >= off && (*y - off) % 2 == 0 && (*y - off) / 2 < nj).for_each(|(y, b)| {
                let l = &blr[(y - off) / 2 * w3..][..w3];
                b.iter_mut().zip(l).for_each(|(b, &l)| {
                    let k = if l > *b { up } else { dn };
                    *b += k * (l - *b);
                });
            });
        }

        pm.lap(48, "cam A light");
        // ---- CCD frame-transfer smear: column mean added to the whole column ----
        if p.ccd && p.smear > 0.0 {
            let sum = fb
                .par_chunks(w3)
                .fold(|| vec![0.0f32; w3], |mut a, row| {
                    a.iter_mut().zip(row).for_each(|(a, v)| *a += v);
                    a
                })
                .reduce(|| vec![0.0f32; w3], |mut a, b| {
                    a.iter_mut().zip(&b).for_each(|(a, v)| *a += v);
                    a
                });
            let k = p.smear / nj as f32;
            fb.par_chunks_mut(w3).for_each(|row| row.iter_mut().zip(&sum).for_each(|(q, s)| *q += k * s));
        }

        // ---- blooming: overload light (above beam limit / full well) spreads ----
        // (from this field's light only, so stored residual charge cannot feed back)
        if p.bloom > 0.0 {
            let any = ex.par_chunks(w3).map(|e| e.iter().fold(0.0f32, |m, &v| m.max(v))).reduce(|| 0.0, f32::max);
            if any > 0.0 {
                let (ah, av) = if p.ccd { (0.0, (-1.0f32 / 12.0).exp()) } else { ((-1.0f32 / 3.0).exp(), (-1.0f32 / 1.5).exp()) };
                if ah > 0.0 {
                    ex.par_chunks_mut(w3).for_each(|row| smooth_row(row, 3, ah));
                }
                // vertical: forward then backward across field rows (vectorised over the row)
                let bv = 1.0 - av;
                for j in 1..nj {
                    let (a, b) = ex.split_at_mut(j * w3);
                    let prev = &a[(j - 1) * w3..];
                    b[..w3].iter_mut().zip(prev).for_each(|(e, p)| *e = av * p + bv * *e);
                }
                for j in (0..nj.saturating_sub(1)).rev() {
                    let (a, b) = ex.split_at_mut((j + 1) * w3);
                    let cur = &mut a[j * w3..];
                    cur.iter_mut().zip(&b[..w3]).for_each(|(e, n)| *e = av * n + bv * *e);
                }
                let k = p.bloom * if p.ccd { 6.0 } else { 3.0 };
                fb.par_chunks_mut(w3).zip(ex.par_chunks(w3)).for_each(|(q, e)| {
                    q.iter_mut().zip(e).for_each(|(q, e)| *q += k * e);
                });
            }
        }

        pm.lap(49, "cam smear+bloom");
        // ---- pass C: beam discharge (lag, comet), bending, noise, gamma ----
        let enc = &self.enc;
        let noise = &self.noise;
        let noise_lf = &self.noise_lf;
        let field = ctx.field;
        let salt = self.salt;
        let qmax = Q_SAT.max(p.beam);
        let (lag_hi, lag_d) = (p.lag * p.r_hi, p.lag * (p.r_lo - p.r_hi) * LAG_Q0);
        let noisy = p.noise > 0.0 || p.noise_hf > 0.0 || p.shot > 0.0;
        let rem = &mut self.rem[..nj * w3];
        fb.par_chunks_mut(w3).zip(rem.par_chunks_mut(w3)).enumerate().for_each_init(
            || vec![0.0f32; w3],
            |tmp, (j, (q, r))| {
                // discharge: the beam removes (1 - r(q))·q, at most `beam`
                if p.ccd {
                    for i in 0..w3 {
                        tmp[i] = q[i].max(0.0).min(p.beam);
                    }
                } else {
                    for i in 0..w3 {
                        let qq = q[i].max(0.0).min(qmax);
                        let rr = (lag_hi + lag_d / (LAG_Q0 + qq)).min(0.95);
                        let o = ((1.0 - rr) * qq).min(p.beam);
                        r[i] = qq - o; // left on the target
                        tmp[i] = o;
                    }
                }
                // beam bending: strong charge to the left deflects the beam
                if p.bend > 0.0 && q.iter().fold(0.0f32, |m, &v| m.max(v)) > 1.0 {
                    let a = (-1.0f32 / 15.0).exp();
                    let mut e = 0.0f32;
                    for x in 0..w {
                        let s = (q[3 * x] + q[3 * x + 1] + q[3 * x + 2]) * (1.0 / 3.0) - 1.0;
                        e = a * e + (1.0 - a) * s.max(0.0) * 4.0;
                        let d = p.bend * e / (1.0 + e);
                        let u = (x as f32 - d).max(0.0);
                        let i0 = u as usize;
                        let f = u - i0 as f32;
                        let i1 = (i0 + 1).min(w - 1);
                        for c in 0..3 {
                            q[3 * x + c] = tmp[3 * i0 + c] + (tmp[3 * i1 + c] - tmp[3 * i0 + c]) * f;
                        }
                    }
                    tmp.copy_from_slice(q);
                }
                // head-amplifier + shot noise (new every field)
                let h1 = hash64(field.wrapping_mul(0x1_0000) ^ j as u64 ^ salt);
                if noisy {
                    let o1 = (h1 as usize) & (NOISE_N - 1);
                    let o2 = ((h1 >> 20) as usize) & (NOISE_N - 1);
                    let o3 = ((h1 >> 40) as usize) & (NOISE_N - 1);
                    let n1 = &noise[o1..o1 + w3];
                    let n2a = &noise[o2..o2 + w3];
                    let n2b = &noise[o2 + 3..o2 + 3 + w3];
                    let n3 = &noise[o3..o3 + w3];
                    for i in 0..w3 {
                        let s = tmp[i];
                        tmp[i] = s + p.noise * n1[i] + p.noise_hf * (n2b[i] - n2a[i]) + p.shot * s.max(0.0).sqrt() * n3[i];
                    }
                }
                if p.noise_lf > 0.0 {
                    // 1/f-like streaks: read the pre-low-passed table (unit rms)
                    let o4 = (hash64(h1) as usize) & (NOISE_N - 1);
                    let n4 = &noise_lf[o4..o4 + w3];
                    tmp.iter_mut().zip(n4).for_each(|(t, n)| *t += p.noise_lf * n);
                }
                // target gamma + gamma corrector
                q.copy_from_slice(tmp);
                enc.map_in_place(q);
            },
        );

        // the charge left after the beam goes back onto the line-pair grid
        // (the adjoint of the read in pass A: charge is conserved), spread
        // a little sideways by the beam spot / target (soft lag trails)
        if !p.ccd {
            if p.lag_soft > 0.0 {
                rem.par_chunks_mut(w3).for_each_init(Vec::new, |t, row| spread_rgb(row, p.lag_soft, t));
            }
            let remr: &[f32] = rem;
            self.res[..nj * w3].par_chunks_mut(w3).enumerate().for_each(|(j, r)| {
                let ok = |k: isize| k >= 0 && (k as usize) < nj;
                let own = &remr[j * w3..(j + 1) * w3];
                let w0 = if ok(j as isize + d) { 0.75 } else { 1.0 };
                let jm = j as isize - d;
                if ok(jm) {
                    let o = &remr[jm as usize * w3..(jm as usize + 1) * w3];
                    r.iter_mut().zip(own).zip(o).for_each(|((r, a), b)| *r = w0 * a + 0.25 * b);
                } else {
                    r.iter_mut().zip(own).for_each(|(r, a)| *r = w0 * a);
                }
            });
        }
        pm.lap(50, "cam C discharge");
        // ---- pass D: aperture correction (from G), coring, clip, write rows ----
        let fbr: &[f32] = fb;
        let out = &mut img.rgb;
        let ap = p.ap_h > 0.0 || p.ap_v > 0.0;
        // rows of this field only (the encoder ignores the others)
        out.par_chunks_mut(w3).enumerate().filter(|(y, _)| *y >= off && (*y - off).is_multiple_of(2)).for_each(|(y, orow)| {
            let j = (y - off) / 2;
            let row = &fbr[j * w3..(j + 1) * w3];
            if !ap {
                for (o, v) in orow.iter_mut().zip(row) {
                    *o = v.clamp(-0.05, p.clip);
                }
                return;
            }
            let up = &fbr[j.saturating_sub(1) * w3..][..w3];
            let dn = &fbr[(j + 1).min(nj - 1) * w3..][..w3];
            // green of this line and its field neighbours, then the cored detail
            let mut g = [0.0f32; 1024];
            let mut gu = [0.0f32; 1024];
            let mut gd = [0.0f32; 1024];
            let mut d = [0.0f32; 1024];
            let wn = w.min(1024);
            for x in 0..wn {
                g[x] = row[3 * x + 1];
                gu[x] = up[3 * x + 1];
                gd[x] = dn[3 * x + 1];
            }
            let (cr, ah, av) = (p.coring, p.ap_h, p.ap_v);
            for x in 2..wn.saturating_sub(2) {
                let dh = g[x] - 0.5 * (g[x - 2] + g[x + 2]);
                let dv = g[x] - 0.5 * (gu[x] + gd[x]);
                d[x] = ah * (dh - dh.max(-cr).min(cr)) + av * (dv - dv.max(-cr).min(cr));
            }
            for x in 0..wn {
                let dd = d[x];
                orow[3 * x] = (row[3 * x] + dd).max(-0.05).min(p.clip);
                orow[3 * x + 1] = (row[3 * x + 1] + dd).max(-0.05).min(p.clip);
                orow[3 * x + 2] = (row[3 * x + 2] + dd).max(-0.05).min(p.clip);
            }
            for i in wn * 3..w3 {
                orow[i] = row[i].max(-0.05).min(p.clip);
            }
        });
        pm.lap(51, "cam D aperture");
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The interleaved RGB version gives exactly the generic one-channel-at-a-time result.
    #[test]
    fn smooth_row3_is_exact() {
        let v: Vec<f32> = (0..2160).map(|i| ((i * 7919) % 1000) as f32 * 0.001 - 0.3).collect();
        for &a in &[0.0f32, 0.24, 0.7, 0.97] {
            let mut x = v.clone();
            smooth_row(&mut x, 3, a);
            // reference: the generic per-channel loop
            let mut y = v.clone();
            let b = 1.0 - a;
            for c in 0..3 {
                let mut s = 0.0f32;
                let mut i = c;
                while i < y.len() {
                    s = a * s + b * y[i];
                    y[i] = s;
                    i += 3;
                }
                s = 0.0;
                let mut i = c + (y.len() - c - 1) / 3 * 3;
                loop {
                    s = a * s + b * y[i];
                    y[i] = s;
                    if i < 3 {
                        break;
                    }
                    i -= 3;
                }
            }
            assert!(x.iter().zip(&y).all(|(p, q)| p.to_bits() == q.to_bits()));
        }
    }
}
