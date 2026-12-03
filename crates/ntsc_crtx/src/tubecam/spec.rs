//! The four camera tubes: Saticon and vidicon, 2/3" and 1" (DECISIONS 300).
//!
//! Datasheet values (sources in DECISIONS 300):
//! - Saticon 1" H8362 (Hitachi, 1977): 28.6 mm, 159 mm, scanned 12.7 × 9.5
//!   mm, magnetic focus and deflection, G4 900 V, G3 720 V, G2 300 V,
//!   target 50 V, focus field 52 G, 0.3 µA at 10 lx (2854 K), dark current
//!   0.5 nA, gamma 1, lag < 3 % at 1/20 s (0.4 µA signal, 0.6 µA beam, bias
//!   light 5 nA).
//! - Saticon 2/3" H8397A (Hitachi, 1977): 105 mm, scanned 8.8 × 6.6 mm,
//!   Se-As-Te about 4 µm (As about 10 %) on SnO2 with an Sb2S3 layer on the
//!   beam side, G4 425 V, G3 290 V, target 50 V, beam 0.6 µA, 45 % at 400
//!   TV lines, gamma 1, R / G / B 160 / 200 / 100 nA (2000 lx, f/4, 3200 K),
//!   flare 1 % (vidicon 5 %), dark current doubles every 9 °C.
//! - Vidicon 1" 7735A (RCA / Hitachi / Hamamatsu): 28.6 mm, 159 mm, scanned
//!   12.7 × 9.5 mm, G3 and G4 tied 250–300 V, G2 300 V, focus 40 G, gamma
//!   0.65, 0.2 µA at 10 lx with 0.02 µA dark current (target 20–40 V),
//!   0.14 µA at 1 lx (35–70 V, dark 0.2 µA), 0.2 µA at 500 lx (10–20 V,
//!   dark 0.004 µA), lag 20 % at 1/20 s, 30 % at 400 TV lines.
//! - Vidicon 2/3" 8844 (Hamamatsu): 19.6 mm, 103 mm, scanned 8.8 × 6.6 mm,
//!   separate mesh G4 400 V, G3 240 V, G2 300 V, focus 50 G, target 10–40
//!   V, gamma 0.65, dark 0.02 µA, lag 25 % max at 1/20 s, 25 % at 400 TV
//!   lines.
//! - Head amplifier (Philips Technical Review 27, 1966, the Plumbicon): a
//!   FET with 200 Ω equivalent noise resistance and 25 pF at its input.
//!
//! What no datasheet gives (electrode lengths and radii, coil and yoke
//! sizes, the mesh gap, the gun's aperture, beam angles and energy spread,
//! the layers' optics, the traps) is set from the tube's size and fitted to
//! the datasheet numbers it decides (focus field, amplitude response, lag,
//! flare); each one says so where it is set.

/// The photoconductor.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Kind {
    /// Se-As-Te, a blocking (heterojunction) target: photocurrent ∝ light,
    /// gamma 1, little dark current, lag mostly the beam's.
    Saticon,
    /// Sb2S3, a photoconductor with ohmic contacts: photocurrent ∝ light^0.65
    /// and rising steeply with the target voltage, dark current with it,
    /// lag mostly the layer's (traps).
    Vidicon,
}

/// The tube's size (its envelope's diameter class).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Size {
    /// 2/3": 8.8 × 6.6 mm scanned.
    TwoThirds,
    /// 1": 12.7 × 9.5 mm scanned.
    One,
}

/// The photoconductor's response.
#[derive(Clone, Copy, Debug)]
pub enum Photo {
    /// j = s × E × (F / F_ref)^m: E lux, s A/lm (current per lumen on the
    /// layer), F the field across the layer, F_ref its value at the rated
    /// target voltage with the surface at the cathode's potential.
    Blocking { s: f64, m: f64 },
    /// j = K(V) × E^γ, K a quadratic in log10 V through datasheet points:
    /// log10 K = k0 + k1 L + k2 L², L = log10(V / 1 V), K in A/m² at 1 lx.
    Ohmic { gamma: f64, k: [f64; 3] },
}

/// One camera tube.
#[derive(Clone, Copy, Debug)]
pub struct Spec {
    pub kind: Kind,
    pub size: Size,
    pub name: &'static str,
    // -- geometry, metres; z along the axis from the target (0) towards the gun
    /// Scanned area.
    pub scan_w: f64,
    pub scan_h: f64,
    /// The envelope's outside radius and length.
    pub envelope_r: f64,
    pub length: f64,
    /// Faceplate glass: thickness and index.
    pub faceplate: f64,
    pub n_glass: f64,
    /// Mesh (the G4 mesh): its distance from the target and the share of
    /// electrons and light it lets through.
    pub mesh_z: f64,
    pub mesh_open: f64,
    /// The G2 aperture's plane, where the traced beam starts.
    pub g2_z: f64,
    /// Electrodes on the wall (radius): G3 from `g4_end` to `g3_end`, G4
    /// (the mesh's holder) from the mesh to `g4_end`.
    pub wall_r: f64,
    pub g4_end: f64,
    pub g3_end: f64,
    /// Focus coil (z from, z to, inner and outer radius) and yoke (z from,
    /// z to, its windings' radius).
    pub coil: [f64; 4],
    pub yoke: [f64; 3],
    // -- voltages against the cathode
    pub v_g2: f64,
    pub v_g3: f64,
    pub v_g4: f64,
    /// Rated target (signal plate) voltage, and its range.
    pub v_target: f64,
    pub v_target_range: (f64, f64),
    /// The datasheet's focus field at the coil's centre (gauss), for the
    /// focus search's start.
    pub focus_gauss: f64,
    // -- the gun: the beam leaving the G2 aperture
    /// The triode gun: a crossover (a Gaussian of sigma `crossover_sigma`)
    /// `crossover` behind the G2 aperture of diameter `aperture`, which
    /// limits the beam's angles; the main (magnetic) lens images the
    /// crossover on the target. The setup fits `crossover_sigma` until the
    /// traced spot's sigma is `spot_sigma` (the datasheet's amplitude
    /// response at 400 TV lines, read as the beam's: exp(−2π²σ²f²)).
    pub aperture: f64,
    pub crossover: f64,
    pub crossover_sigma: f64,
    pub spot_sigma: f64,
    /// The electrons' energy spread at the cathode (thermal, widened by the
    /// Boersch effect in the crossover), as a temperature in eV.
    pub kt_ev: f64,
    /// Rated beam current reaching the target (A).
    pub beam: f64,
    // -- the target
    /// Layer thickness and relative permittivity (its capacitance per area).
    pub layer: f64,
    pub eps_r: f64,
    pub photo: Photo,
    /// Dark current density at the rated target voltage and 30 °C (A/m²), its
    /// rise with the field across the layer (log10 slope against log10 V for
    /// the ohmic layer, 0 for the blocking), and the temperature that
    /// doubles it (°C).
    pub dark: f64,
    pub dark_slope: [f64; 2],
    pub dark_double_c: f64,
    /// Traps: share of the photocurrent each takes when empty, its capacity
    /// (V on the layer) and its release time (s).
    pub traps: [(f64, f64, f64); 3],
    /// The share of a white light each tube of a three-tube camera gets
    /// (prism and trim filters; the lens side, so as given): R, G, B.
    pub band: [f64; 3],
    // -- optics of the faceplate and target, per band R, G, B
    /// Photoconductor refractive index.
    pub n_layer: [f64; 3],
    /// Optical depth of the layer (absorption coefficient × thickness).
    pub depth: [f64; 3],
    /// Light the layer sends back into the glass diffusely (roughness, the
    /// beam-side layer), fitted to the datasheet flare.
    pub diffuse: [f64; 3],
    /// Reflectance of the mesh's wires and of the electrodes behind.
    pub mesh_reflect: f64,
    pub electrode_reflect: f64,
    // -- the camera
    /// The signal current of a 100 % white (A), the camera's reference.
    pub white: f64,
}

/// ε0.
pub const EPS0: f64 = 8.854_187_8e-12;

impl Spec {
    /// Capacitance per area of the layer (F/m²).
    pub fn c_area(&self) -> f64 {
        EPS0 * self.eps_r / self.layer
    }

    /// Scanned area (m²).
    pub fn area(&self) -> f64 {
        self.scan_w * self.scan_h
    }

    /// Places the gun, the focus coil and the yoke (DECISIONS 300): G2 where
    /// the datasheet's focus field brings the beam, at G3's energy, round one
    /// loop of its helix onto the target (the tubes' one-loop magnetic
    /// focus: L = 2π √(2 (e/m) V3) / ((e/m) B)); the coil over the whole
    /// flight; the yoke's saddles from 4 % of it to where, traced, the beam
    /// lands squarest on the target's edges and corners (0.87–0.99 of it:
    /// 0.01–0.1 eV across the axis at the edges, 0.07–0.3 eV at the corners,
    /// as tubes made to land their beam square do; DECISIONS 300).
    fn place(mut self) -> Spec {
        let em = super::trace::E_M;
        let b = self.focus_gauss * 1e-4;
        self.g2_z = std::f64::consts::TAU * (2.0 * em * self.v_g3).sqrt() / (em * b);
        self.g3_end = self.g2_z - 1.0e-3;
        let one = self.size == Size::One;
        let (ri, ro) = if one { (16.5e-3, 23e-3) } else { (11e-3, 16e-3) };
        self.coil = [-0.12 * self.g2_z, 1.12 * self.g2_z, ri, ro];
        let end = match (self.kind, one) {
            (Kind::Saticon, false) => 0.91,
            (Kind::Saticon, true) => 0.95,
            (Kind::Vidicon, false) => 0.87,
            (Kind::Vidicon, true) => 0.99,
        };
        self.yoke = [0.04 * self.g2_z, end * self.g2_z, if one { 15.5e-3 } else { 10.3e-3 }];
        self
    }

    pub fn get(kind: Kind, size: Size) -> Spec {
        let one = size == Size::One;
        // Geometry by size. The envelope, length and scanned area are the
        // datasheets'; the electrodes' lengths, radii and the coils are set
        // from them (assumed: the wall electrodes just inside the glass, G2
        // where the gun's stem ends, a focus coil over the whole tube and a
        // yoke over its middle, as the yoke assemblies of these tubes are).
        let (scan_w, scan_h, envelope_r, length, faceplate) = if one {
            (12.7e-3, 9.5e-3, 14.3e-3, 159e-3, 2.5e-3)
        } else {
            (8.8e-3, 6.6e-3, 9.0e-3, 105e-3, 2.0e-3)
        };
        let wall_r = envelope_r - if one { 1.2e-3 } else { 1.0e-3 };
        let mesh_z = if one { 1.5e-3 } else { 1.2e-3 };
        let g4_end = if one { 9e-3 } else { 6e-3 };
        // (G2's distance, the coil and the yoke are set below, once the
        // voltages and the focus field are known: `place`)
        let (g2_z, coil, yoke) = (0.0, [0.0; 4], [0.0; 3]);
        let common = |kind, name| Spec {
            kind,
            size,
            name,
            scan_w,
            scan_h,
            envelope_r,
            length,
            faceplate,
            n_glass: 1.51,
            mesh_z,
            // (assumed: mesh transparency about 50 %, as the diode-gun patent
            // US 4,682,077 gives)
            mesh_open: 0.5,
            g2_z,
            wall_r,
            g4_end,
            g3_end: g2_z - 1.0e-3,
            coil,
            yoke,
            v_g2: 300.0,
            v_g3: 0.0,
            v_g4: 0.0,
            v_target: 0.0,
            v_target_range: (0.0, 0.0),
            focus_gauss: 0.0,
            aperture: 0.0,
            crossover: 0.0,
            crossover_sigma: 10e-6,
            spot_sigma: 0.0,
            kt_ev: 0.0,
            beam: 0.0,
            layer: 0.0,
            eps_r: 0.0,
            photo: Photo::Blocking { s: 0.0, m: 0.0 },
            dark: 0.0,
            dark_slope: [0.0; 2],
            dark_double_c: 9.0,
            traps: [(0.0, 1.0, 1.0); 3],
            band: [0.0; 3],
            n_layer: [0.0; 3],
            depth: [0.0; 3],
            diffuse: [0.0; 3],
            mesh_reflect: 0.4,
            electrode_reflect: 0.15,
            white: 0.0,
        };
        // the readout's share of a frame: active lines × active line time
        // (NTSC: 0.926 × 0.83). A datasheet's signal current is the current
        // while the beam reads, so the layer's current over the whole frame
        // is that × this.
        const READ: f64 = 0.77;
        // area of a 1" tube's scanned area, where the vidicon numbers were taken
        let a1 = 12.7e-3 * 9.5e-3;
        match kind {
            Kind::Saticon => {
                let mut s = common(Kind::Saticon, if one { "Saticon 1\" (H8362)" } else { "Saticon 2/3\" (H8397A)" });
                (s.v_g3, s.v_g4) = if one { (720.0, 900.0) } else { (290.0, 425.0) };
                s.v_target = 50.0;
                s.v_target_range = (50.0, 50.0);
                s.focus_gauss = if one { 52.0 } else { 50.0 };
                // 45 % at 400 TV lines (2/3", H8397A): σ 6.6 µm; the 1" 50 %
                // (assumed): σ 8.9 µm. The spot is then about half a line
                // pitch (σ), as a camera tube's must be to read the whole
                // target between its lines.
                s.spot_sigma = if one { 8.9e-6 } else { 6.6e-6 };
                // (assumed: a 30–40 µm G2 aperture 2 mm after the crossover)
                s.aperture = if one { 40e-6 } else { 30e-6 };
                s.crossover = 2.0e-3;
                // (a triode gun's spread widened by the Boersch effect; fitted
                // to the H8362's lag, under 3 % at 1/20 s: 0.17 eV, 1970 K)
                s.kt_ev = 0.17;
                s.beam = 0.6e-6;
                s.layer = 4.0e-6;
                s.eps_r = 6.3;
                // 0.3 µA at 10 lx on the 1" layer, over the frame
                s.photo = Photo::Blocking { s: 0.3e-6 * READ / (10.0 * a1), m: 0.6 };
                s.dark = 0.5e-9 * READ / a1;
                s.traps = [(0.012, 0.6, 0.030), (0.004, 1.0, 1.5), (0.0005, 2.0, 40.0)];
                // 160 / 200 / 100 nA of a 3200 K white: shares of 0.9
                s.band = [0.9 * 160.0 / 460.0, 0.9 * 200.0 / 460.0, 0.9 * 100.0 / 460.0];
                s.n_layer = [2.5, 2.6, 2.7];
                // (Te-doped front layer: red absorbed about two thirds)
                s.depth = [1.1, 4.0, 8.0];
                // (fitted: 1 % of white in a black patch a tenth of the
                // picture high, green tube, f/4 — the datasheet's flare; the
                // optics test)
                s.diffuse = [0.040, 0.040, 0.040];
                s.white = if one { 0.4e-6 } else { 0.2e-6 };
                s.place()
            }
            Kind::Vidicon => {
                let mut s = common(Kind::Vidicon, if one { "Vidicon 1\" (7735A)" } else { "Vidicon 2/3\" (8844)" });
                (s.v_g3, s.v_g4) = if one { (280.0, 280.0) } else { (240.0, 400.0) };
                s.v_target = 30.0;
                s.v_target_range = (10.0, 60.0);
                s.focus_gauss = if one { 40.0 } else { 50.0 };
                // 25 % at 400 TV lines (8844): σ 8.7 µm; 30 % (7735A): σ 11.7 µm
                s.spot_sigma = if one { 11.7e-6 } else { 8.7e-6 };
                s.aperture = if one { 40e-6 } else { 30e-6 };
                s.crossover = 1.5e-3;
                // (assumed: an older triode gun, about 3000 K)
                s.kt_ev = 0.26;
                s.beam = 0.4e-6;
                // (assumed: an Sb2S3 layer, part porous)
                s.layer = 2.0e-6;
                s.eps_r = 4.5;
                // K through the 7735A's three points (signal currents, 1"):
                // 15 V: 0.2 µA at 500 lx, 30 V: 0.2 µA at 10 lx, 60 V: 0.14 µA
                // at 1 lx; with gamma 0.65, as densities over the frame.
                let g = 0.65f64;
                let pts = [(15.0f64, 0.2e-6 / 500f64.powf(g)), (30.0, 0.2e-6 / 10f64.powf(g)), (60.0, 0.14e-6)];
                let lk: Vec<(f64, f64)> = pts.iter().map(|&(v, k)| (v.log10(), (k * READ / a1).log10())).collect();
                s.photo = Photo::Ohmic { gamma: g, k: quad(&lk) };
                // dark: 0.004 µA (15 V), 0.02 µA (30 V), 0.2 µA (60 V) on 1"
                let ld: Vec<(f64, f64)> = [(15.0f64, 0.004e-6), (30.0, 0.02e-6), (60.0, 0.2e-6)].iter().map(|&(v, i)| (v.log10(), (i * READ / a1).log10())).collect();
                let q = quad(&ld);
                s.dark = 10f64.powf(q[0] + q[1] * 30f64.log10() + q[2] * 30f64.log10().powi(2));
                s.dark_slope = [q[1], q[2]];
                // (traps fitted to 20 % at 1/20 s from 0.2 µA, DECISIONS 300)
                s.traps = [(0.50, 1.6, 0.050), (0.10, 2.0, 0.35), (0.004, 3.0, 60.0)];
                // (assumed: Sb2S3 is panchromatic, its red cut at 730 nm)
                s.band = [0.27, 0.40, 0.23];
                s.n_layer = [2.9, 3.1, 3.4];
                s.depth = [1.8, 4.0, 8.0];
                // (fitted: 5 % so, the H8397A's figure for vidicons; a porous
                // layer sends much back)
                s.diffuse = [0.28, 0.28, 0.28];
                s.white = if one { 0.2e-6 } else { 0.1e-6 };
                s.place()
            }
        }
    }
}

/// The quadratic in x through three points (x, y): [c0, c1, c2].
fn quad(p: &[(f64, f64)]) -> [f64; 3] {
    let (x0, y0) = p[0];
    let (x1, y1) = p[1];
    let (x2, y2) = p[2];
    let d01 = (y1 - y0) / (x1 - x0);
    let d12 = (y2 - y1) / (x2 - x1);
    let c2 = (d12 - d01) / (x2 - x0);
    let c1 = d01 - c2 * (x0 + x1);
    let c0 = y0 - c1 * x0 - c2 * x0 * x0;
    [c0, c1, c2]
}

impl Spec {
    /// The ohmic layer's K (A/m² at 1 lx) for a voltage across it.
    pub fn k_of(k: &[f64; 3], volts: f64) -> f64 {
        let l = volts.max(0.05).log10();
        10f64.powf(k[0] + k[1] * l + k[2] * l * l)
    }

    /// Dark current density (A/m²) with `volts` across the layer at `temp_c`.
    pub fn dark_at(&self, volts: f64, temp_c: f64) -> f64 {
        let t = 2f64.powf((temp_c - 30.0) / self.dark_double_c);
        match self.photo {
            Photo::Blocking { .. } => self.dark * t * (volts / self.v_target).clamp(0.0, 1.5),
            Photo::Ohmic { .. } => {
                let l = volts.max(0.05).log10();
                let l0 = self.v_target.log10();
                let a = self.dark_slope;
                self.dark * t * 10f64.powf(a[0] * (l - l0) + a[1] * (l * l - l0 * l0))
            }
        }
    }
}
