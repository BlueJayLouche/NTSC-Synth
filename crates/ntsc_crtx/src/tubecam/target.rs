//! The target: the photoconductive layer as a field of small capacitors
//! (DECISIONS 300). Between the beam's visits each element's beam-side
//! surface rises towards the signal plate's potential as the layer conducts
//! (light, dark current, the traps giving back what they took); when the
//! beam passes, its electrons land on the element — as many as can reach a
//! surface at that potential (the acceptance, from the traced electrons) —
//! and bring it back towards the cathode's. The charge they land is the
//! signal current. This is the reference on the CPU; `shaders/target.comp`
//! does the same per element on the GPU (the two are compared by a test).

use super::spec::{Photo, Spec};

/// The layer's constants for a tube as operated.
#[derive(Clone, Copy, Debug)]
pub struct Layer {
    /// Capacitance per area (F/m²).
    pub c: f64,
    /// Signal plate potential (V).
    pub v_t: f64,
    pub photo: Photo,
    /// Dark current density at the operating point (A/m²) and the spec to
    /// follow it with the field.
    pub spec: Spec,
    pub temp_c: f64,
    /// Bias light as an illuminance (lux), and the traps.
    pub e_bias: f64,
    pub traps: [(f64, f64, f64); 3],
}

/// A datasheet's signal current is measured while the beam reads; over the
/// frame the layer's current is this share of it (active lines × active
/// line time, 525/60).
pub const READ: f64 = 0.77;

impl Layer {
    /// The layer of a tube at target voltage `v_t`, faceplate `temp_c`, with a
    /// bias light giving `bias_a` amperes of signal current over the scanned
    /// area.
    pub fn new(s: &Spec, v_t: f64, temp_c: f64, bias_a: f64) -> Layer {
        let mut l = Layer { c: s.c_area(), v_t, photo: s.photo, spec: *s, temp_c, e_bias: 0.0, traps: s.traps };
        let j = bias_a * READ / s.area();
        l.e_bias = match s.photo {
            Photo::Blocking { s: k, .. } => j / k,
            Photo::Ohmic { gamma, k } => (j / Spec::k_of(&k, v_t)).powf(1.0 / gamma),
        };
        l
    }

    /// Photocurrent density (A/m²) for `e` lux with the surface at `v`.
    #[inline]
    pub fn photo(&self, e: f64, v: f64) -> f64 {
        let across = (self.v_t - v).max(0.0);
        let e = (e + self.e_bias).max(0.0);
        match self.photo {
            Photo::Blocking { s, m } => s * e * (across / self.v_t).powf(m),
            Photo::Ohmic { gamma, k } => Spec::k_of(&k, across) * e.powf(gamma) * (across / 0.05).min(1.0),
        }
    }

    /// The surface's and the traps' rates (V/s) for `e` lux.
    #[inline]
    fn rates(&self, st: &[f64; 4], e: f64) -> [f64; 4] {
        let v = st[0];
        let g = self.photo(e, v);
        let dark = self.spec.dark_at((self.v_t - v).max(0.0), self.temp_c);
        let mut dv = dark / self.c;
        let mut o = [0.0; 4];
        let mut taken = 0.0;
        for k in 0..3 {
            let (p, cap, tau) = self.traps[k];
            let n = st[k + 1];
            let into = p * g * (1.0 - n / cap).max(0.0);
            taken += into;
            o[k + 1] = into / self.c - n / tau;
            dv += n / tau;
        }
        dv += (g - taken) / self.c;
        // (no field across the layer, nothing more flows)
        if v >= self.v_t && dv > 0.0 {
            dv = 0.0;
        }
        o[0] = dv;
        o
    }

    /// Light and dark for `dt` seconds (midpoint steps of at most 2 ms).
    pub fn expose(&self, st: &mut [f64; 4], e: f64, dt: f64) {
        let n = (dt / 2e-3).ceil().max(1.0) as usize;
        let h = dt / n as f64;
        for _ in 0..n {
            let a = self.rates(st, e);
            let mut mid = *st;
            for k in 0..4 {
                mid[k] += 0.5 * h * a[k];
            }
            let b = self.rates(&mid, e);
            for k in 0..4 {
                st[k] += h * b[k];
            }
            st[0] = st[0].min(self.v_t);
        }
    }

    /// The beam for `dt`: `j` A/m² of it on the element, of which the share
    /// `accept(v)` can land. Returns the charge it landed (C/m²).
    pub fn read(&self, st: &mut [f64; 4], j: f64, accept: impl Fn(f64) -> f64, dt: f64) -> f64 {
        let v0 = st[0];
        // (two midpoint steps: the acceptance falls fast as v drops)
        let h = 0.5 * dt;
        for _ in 0..2 {
            let a = accept(st[0]);
            let mid = st[0] - 0.5 * h * j * a / self.c;
            st[0] -= h * j * accept(mid) / self.c;
        }
        (v0 - st[0]) * self.c
    }
}

/// The acceptance from a node's table: linear between the steps, all above,
/// none below.
pub fn accept_of(table: &[f32], v: f64) -> f64 {
    use super::trace::{ACCEPT, ACCEPT_HI, ACCEPT_LO};
    let f = (v - ACCEPT_LO) / (ACCEPT_HI - ACCEPT_LO) * (ACCEPT - 1) as f64;
    if f <= 0.0 {
        return table[0] as f64 * (f * 4.0).exp();
    }
    if f >= (ACCEPT - 1) as f64 {
        return 1.0;
    }
    let i = f as usize;
    let a = f - i as f64;
    table[i] as f64 * (1.0 - a) + table[i + 1] as f64 * a
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::tubecam::fields::Fields;
    use crate::tubecam::spec::{Kind, Size};
    use crate::tubecam::trace::{self, NODE_FLOATS, NU, NV, PROFILE};

    /// The centre node's spot of a tube as set up: its half-size, density
    /// profile and acceptance (the traced electrons).
    pub(crate) struct Spot {
        half: f64,
        prof: Vec<f32>,
        acc: Vec<f32>,
    }

    pub(crate) fn spot_of(s: &Spec) -> Spot {
        let mut f = Fields::solve(s, trace::TRACE_SURFACE);
        let st = trace::setup(s, &mut f, 1.0);
        spot_of_tables(&trace::tables(s, &f, &st, 256, 0))
    }

    pub(crate) fn spot_of_tables(t: &trace::Tables) -> Spot {
        let node = &t.nodes[((NV / 2) * NU + NU / 2) * NODE_FLOATS..][..NODE_FLOATS];
        Spot { half: node[2] as f64, prof: node[4..4 + PROFILE * PROFILE].to_vec(), acc: node[4 + PROFILE * PROFILE..].to_vec() }
    }

    /// A patch of elements across the middle of the target, read at the top
    /// of each field (as the picture's top lines), line after line as an
    /// interlaced camera does, with the centre node's spot: returns each
    /// field's mean signal current over the patch while the beam reads it
    /// (A, for the whole scanned area).
    pub(crate) fn patch_signal(s: &Spec, layer: &Layer, beam: f64, spot: &Spot, lux: impl Fn(usize, f64) -> f64, fields: usize) -> Vec<f64> {
        let (half, prof, acc) = (spot.half, &spot.prof[..], &spot.acc[..]);
        let density = |dx: f64, dy: f64| {
            let b = 2.0 * half / PROFILE as f64;
            let (fx, fy) = ((dx + half) / b - 0.5, (dy + half) / b - 0.5);
            if fx < 0.0 || fy < 0.0 || fx > (PROFILE - 1) as f64 || fy > (PROFILE - 1) as f64 {
                return 0.0;
            }
            let (i, j) = (fx as usize, fy as usize);
            let (a, c) = (fx - i as f64, fy - j as f64);
            let p = |i: usize, j: usize| prof[j.min(PROFILE - 1) * PROFILE + i.min(PROFILE - 1)] as f64;
            (p(i, j) * (1.0 - a) + p(i + 1, j) * a) * (1.0 - c) + (p(i, j + 1) * (1.0 - a) + p(i + 1, j + 1) * a) * c
        };
        // 525 lines, 486 active; a patch of 12 frame rows, elements a third
        // of a row high and as wide
        let rows = 486.0;
        let pitch = s.scan_h / rows;
        let (ne_y, ne_x) = (36usize, 24usize);
        let ex = pitch / 3.0;
        let line_t = 1.0 / 15734.26;
        let act = 0.83 * line_t;
        let speed = s.scan_w / act;
        let field_t = 1.0 / 59.94;
        let mut el = vec![[0.0f64; 4]; ne_x * ne_y];
        let mut out = Vec::new();
        for fi in 0..fields {
            let parity = fi % 2;
            let mut q = 0.0;
            // the patch's rows of this field: frame rows 0, 2, … (or 1, 3, …)
            // of the 12; the beam passes each at its line's time
            let mut tnow = 0.0;
            for row in (parity..12).step_by(2) {
                let y_b = (row as f64 + 0.5) * pitch;
                let t_line = row as f64 / 2.0 * line_t;
                // light until the beam comes (each element; the beam's
                // horizontal sweep over the patch is short, so per line)
                for e in el.iter_mut().enumerate() {
                    let x = (e.0 % ne_x) as f64 * ex;
                    let li = lux(fi, x);
                    layer.expose(e.1, li, t_line - tnow);
                }
                tnow = t_line;
                // the beam across: 64 steps over the patch's width plus the
                // spot's reach
                let span = ne_x as f64 * ex + 2.0 * half;
                let steps = 96;
                let dt = span / speed / steps as f64;
                for k in 0..steps {
                    let x_b = -half + (k as f64 + 0.5) * span / steps as f64;
                    for (n, e) in el.iter_mut().enumerate() {
                        let (x, y) = ((n % ne_x) as f64 * ex, (n / ne_x) as f64 * pitch / 3.0);
                        let d = density(x - x_b, y - y_b);
                        if d > 0.0 {
                            let dq = layer.read(e, beam * d, |v| accept_of(acc, v), dt);
                            // (the patch's middle only: its edges miss the
                            // lines beyond it)
                            if (2.0 * pitch..10.0 * pitch).contains(&y) {
                                q += dq;
                            }
                        }
                    }
                }
            }
            // light for the rest of the field
            for e in el.iter_mut().enumerate() {
                let x = (e.0 % ne_x) as f64 * ex;
                layer.expose(e.1, lux(fi, x), field_t - tnow);
            }
            // charge per area of the patch, over a field, as a current over
            // the scanned area while read
            let patch_area = ne_x as f64 * ex * 8.0 * pitch;
            out.push(q * (ex * pitch / 3.0) / patch_area * s.area() / (field_t * READ));
        }
        out
    }

    /// Sensitivity: a steady light gives the datasheet's signal current
    /// (Saticon 1": 0.3 µA at 10 lx; vidicon 1": 0.2 µA at 10 lx, 30 V).
    #[test]
    fn signal_current_matches_the_datasheets() {
        for (kind, lux, want) in [(Kind::Saticon, 10.0, 0.3e-6), (Kind::Vidicon, 10.0, 0.2e-6)] {
            let s = Spec::get(kind, Size::One);
            let layer = Layer::new(&s, s.v_target, 30.0, 0.0);
            let dark = s.dark_at(s.v_target, 30.0) * s.area() / READ;
            let sig = patch_signal(&s, &layer, s.beam, &spot_of(&s), |_, _| lux, 12);
            let got = sig[sig.len() - 1] - dark;
            eprintln!("{}: {:.3} µA at {lux} lx (want {:.3}), dark {:.4} µA", s.name, got * 1e6, want * 1e6, dark * 1e6);
            assert!((got - want).abs() < 0.12 * want, "{got} {want}");
        }
    }

    /// The decay after the light goes out at a field's start: each field's
    /// signal over the same patch kept dark (dark current, bias light),
    /// as a share of the lit signal. [0] is the read as the light goes out
    /// (the last field's light); [3] is 1/20 s later, the third field.
    pub(crate) fn decay(s: &Spec, spot: &Spot, layer: &Layer, beam: f64, from: f64, fields_after: usize) -> (f64, Vec<f64>) {
        // the light for `from` amperes
        let lux = match s.photo {
            Photo::Blocking { s: k, .. } => from * READ / s.area() / k,
            Photo::Ohmic { gamma, k } => (from * READ / s.area() / Spec::k_of(&k, s.v_target)).powf(1.0 / gamma),
        };
        let on = 30usize;
        let n = on + fields_after;
        let lit = patch_signal(s, layer, beam, spot, |f, _| if f < on { lux } else { 0.0 }, n);
        let dark = patch_signal(s, layer, beam, spot, |_, _| 0.0, n);
        let base = lit[on - 1] - dark[on - 1];
        (base, (on..n).map(|f| (lit[f] - dark[f]) / base).collect())
    }

    /// Lag: the signal 1/20 s (the third field) after the light goes out,
    /// against the datasheets' (Saticon 1": under 3 % from 0.4 µA with 5 nA
    /// of bias light; vidicon 1": 20 % from 0.2 µA).
    #[test]
    fn lag_matches_the_datasheets() {
        for (kind, from, bias, lo, hi) in [(Kind::Saticon, 0.4e-6, 5e-9, 0.005, 0.03), (Kind::Vidicon, 0.2e-6, 0.0, 0.15, 0.25)] {
            let s = Spec::get(kind, Size::One);
            let layer = Layer::new(&s, s.v_target, 30.0, bias);
            let (base, lag) = decay(&s, &spot_of(&s), &layer, if kind == Kind::Saticon { 0.6e-6 } else { s.beam }, from, 10);
            eprintln!("{}: signal {:.3} µA, after the light: {:?}", s.name, base * 1e6, lag.iter().map(|x| format!("{:.1} %", x * 100.0)).collect::<Vec<_>>());
            assert!(lag[3] > lo && lag[3] < hi, "{} third field {}", s.name, lag[3]);
        }
    }

    /// (Calibration: the vidicon's lag for trap settings, printed.)
    #[test]
    #[ignore]
    fn vidicon_lag_scan() {
        let s0 = Spec::get(Kind::Vidicon, Size::One);
        let spot = spot_of(&s0);
        for p in [0.3, 0.5, 0.7, 0.9] {
            for tau in [0.035, 0.05, 0.08] {
                let mut s = s0;
                s.traps[0] = (p, s0.traps[0].1, tau);
                let layer = Layer::new(&s, s.v_target, 30.0, 0.0);
                let (base, lag) = decay(&s, &spot, &layer, s.beam, 0.2e-6, 12);
                eprintln!("p {p} tau {tau}: {:.3} µA, {:?}", base * 1e6, lag.iter().map(|x| format!("{:.1}", x * 100.0)).collect::<Vec<_>>());
            }
        }
    }
}
