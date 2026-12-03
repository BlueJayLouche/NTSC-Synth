//! Visualiser modules: they pass their input through and show it on their
//! face in the patch bay (the engine collects `Module::take_viz` after each
//! frame; the patch bay draws it).
//!
//! * **Oscilloscope** — raster lines of the signal (first line, number of
//!   lines, vertical range), like the receiver's scope but anywhere in the
//!   patch.
//! * **Waterfall** — spectrum over time: FFT power spectra (Welch average
//!   or peak hold of all windows in each row's time slice), mapped to a
//!   colour gradient; rows at a set rate in signal time, scrolling down or
//!   to the left. The patch bay scrolls them smoothly at the screen's
//!   refresh rate and only uploads the new rows to the GPU texture.

use super::desc;
use crate::patch::{port, Category, Desc, Io, Module, Port, Viz};
use crate::stage::{Param, ParamSet};
use crate::standard::{Scan, Standard};
use rayon::prelude::*;
use rustfft::{num_complex::Complex32, Fft, FftPlanner};
use std::sync::Arc;

const VIZ_IN: [Port; 1] = [port("in", "In")];
const VIZ_OUT: [Port; 1] = [port("thru", "Thru")];

/// Face sizes (canvas units) of the display area.
pub const VIZ_SIZES: [[f32; 2]; 4] = [[300.0, 150.0], [420.0, 220.0], [640.0, 340.0], [900.0, 480.0]];
pub const SIZE_LABELS: &[&str] = &["Small", "Medium", "Large", "Huge"];

/// Display area size of a visualiser node (param "size").
pub fn viz_size(ps: &ParamSet) -> [f32; 2] {
    VIZ_SIZES[ps.idx("size").min(VIZ_SIZES.len() - 1)]
}

fn thru(io: &mut Io) {
    let n = io.n;
    let x = io.input(0);
    if let Some(o) = io.outs.get_mut(0) {
        match x {
            Some(x) => o.copy_from_slice(&x[..n]),
            None => o.fill(0.0),
        }
    }
}

// ---------------------------------------------------------------------------
// Oscilloscope
// ---------------------------------------------------------------------------

pub struct Scope {
    d: Desc,
    p: ParamSet,
    out: Option<Viz>,
}

impl Scope {
    pub fn new() -> Self {
        let d = Desc {
            frame_only: true,
            modulatable: false,
            viz: true,
            ..desc(
                "scope",
                Category::Visual,
                "Oscilloscope: shows raster lines of the signal at its input (first line, number of lines, vertical range), like the receiver's scope but anywhere in the patch. The input passes through unchanged.",
                &VIZ_IN,
                &VIZ_OUT,
                Some(0),
            )
        };
        let p = ParamSet::new(vec![
            Param::choice("size", "Display size", SIZE_LABELS, 1),
            Param::int("first", "First line", 1, 625, 40),
            Param::int("lines", "Lines shown", 1, 32, 1),
            Param::choice("range", "Vertical range", &["Composite (−0.45…1 V)", "Synth (0…1 V)", "±1 V", "Auto (fit the signal)"], 0),
        ]);
        Scope { d, p, out: None }
    }
}

impl Default for Scope {
    fn default() -> Self {
        Self::new()
    }
}

impl Module for Scope {
    fn desc(&self) -> &Desc {
        &self.d
    }
    fn params(&self) -> &ParamSet {
        &self.p
    }
    fn params_mut(&mut self) -> &mut ParamSet {
        &mut self.p
    }
    fn reset(&mut self, _std: &Standard) {
        self.out = None;
    }
    fn process(&mut self, io: &mut Io) {
        thru(io);
        let (spl, total) = (io.r.spl, io.std.lines);
        let first = (self.p.get("first").round() as usize).clamp(1, total);
        let nl = (self.p.get("lines").round() as usize).clamp(1, 32);
        let mut data = Vec::with_capacity(nl * spl);
        if let Some(x) = io.input(0) {
            for k in 0..nl {
                let l = (first - 1 + k) % total;
                let a = l * spl;
                if a + spl <= x.len() {
                    data.extend_from_slice(&x[a..a + spl]);
                } else {
                    data.extend(std::iter::repeat_n(0.0, spl));
                }
            }
        } else {
            data.resize(nl * spl, 0.0);
        }
        let (lo, hi, composite) = match self.p.idx("range") {
            1 => (-0.05, 1.05, false),
            2 => (-1.0, 1.0, false),
            3 => {
                let (mn, mx) = data.iter().fold((f32::MAX, f32::MIN), |a, &v| (a.0.min(v), a.1.max(v)));
                let pad = ((mx - mn) * 0.08).max(0.02);
                (mn - pad, mx + pad, false)
            }
            _ => (-0.45, 1.0, true),
        };
        self.out = Some(Viz::Scope { data, spl, first, total, lo, hi, s525: io.std.scan == Scan::L525, composite });
    }
    fn take_viz(&mut self) -> Option<Viz> {
        self.out.take()
    }
    fn as_any(&mut self) -> &mut dyn std::any::Any {
        self
    }
}

// ---------------------------------------------------------------------------
// Waterfall
// ---------------------------------------------------------------------------

pub const GRADIENTS: &[&str] = &["Classic (black, blue, red, yellow, white)", "Viridis", "Inferno", "Grey", "Green phosphor", "Ice"];

/// Colour (RGB) of level `l` (0…255) in gradient `g` (`GRADIENTS`): the waterfall's, the SDR's
/// and the RF field heatmap's (the UI's `grad_color` uses it).
pub fn grad_rgb(g: u8, l: u8) -> [u8; 3] {
    let t = l as f32 / 255.0;
    let stops: &[(f32, [u8; 3])] = match g {
        1 => &[(0.0, [68, 1, 84]), (0.25, [59, 82, 139]), (0.5, [33, 145, 140]), (0.75, [94, 201, 98]), (1.0, [253, 231, 37])],
        2 => &[(0.0, [0, 0, 4]), (0.25, [87, 16, 110]), (0.5, [188, 55, 84]), (0.75, [249, 142, 9]), (1.0, [252, 255, 164])],
        3 => &[(0.0, [0, 0, 0]), (1.0, [255, 255, 255])],
        4 => &[(0.0, [0, 0, 0]), (0.6, [30, 160, 60]), (1.0, [200, 255, 200])],
        5 => &[(0.0, [0, 0, 8]), (0.4, [20, 60, 150]), (0.75, [90, 200, 240]), (1.0, [255, 255, 255])],
        _ => &[(0.0, [0, 0, 0]), (0.25, [0, 0, 160]), (0.5, [200, 0, 60]), (0.75, [255, 200, 0]), (1.0, [255, 255, 255])],
    };
    let k = stops.iter().position(|s| s.0 >= t).unwrap_or(stops.len() - 1).max(1);
    let (a, b) = (stops[k - 1], stops[k]);
    let f = ((t - a.0) / (b.0 - a.0).max(1e-6)).clamp(0.0, 1.0);
    let c = |i: usize| (a.1[i] as f32 + f * (b.1[i] as f32 - a.1[i] as f32)) as u8;
    [c(0), c(1), c(2)]
}
const FFT_SIZES: [usize; 4] = [1024, 2048, 4096, 8192];

pub struct Waterfall {
    d: Desc,
    p: ParamSet,
    /// Last samples of the previous frame (windows may reach back).
    hist: Vec<f32>,
    acc: f64,
    fft: Option<(usize, Arc<dyn Fft<f32>>, Vec<f32>)>,
    /// Frequency range actually shown (MHz).
    f_range: [f32; 2],
    rows: Vec<Vec<u8>>,
}

impl Waterfall {
    pub fn new() -> Self {
        let d = Desc {
            frame_only: true,
            modulatable: false,
            viz: true,
            ..desc(
                "waterfall",
                Category::Visual,
                "Waterfall: the spectrum of the signal at its input over time (FFT power, Welch-averaged or peak-held over each row's time slice), coloured by a gradient, scrolling down or to the left. Frequency range, dB range, FFT size and row rate are adjustable. The input passes through unchanged.",
                &VIZ_IN,
                &VIZ_OUT,
                Some(0),
            )
        };
        let p = ParamSet::new(vec![
            Param::choice("size", "Display size", SIZE_LABELS, 1),
            Param::choice("grad", "Colours", GRADIENTS, 0),
            Param::choice("dir", "Scrolling", &["Top to bottom (newest at the top)", "Right to left (newest at the right)"], 0),
            Param::choice("fft", "FFT size", &["1024", "2048", "4096", "8192"], 2),
            Param::float("rate", "Rows per second", 15.0, 240.0, 120.0, "/s"),
            Param::float("f_lo", "Lowest frequency", 0.0, 9.0, 0.0, "MHz"),
            Param::float("f_hi", "Highest frequency", 0.1, 9.0, 9.0, "MHz"),
            Param::float("db_min", "Floor", -160.0, -20.0, -100.0, "dB"),
            Param::float("db_max", "Ceiling", -80.0, 20.0, 0.0, "dB"),
            Param::choice("avg", "Each row", &["Average of its windows", "Peak hold"], 0),
            Param::choice("win", "Window", &["Hann", "Blackman-Harris"], 0),
        ]);
        Waterfall { d, p, hist: Vec::new(), acc: 0.0, fft: None, f_range: [0.0, 7.16], rows: Vec::new() }
    }

    fn plan(&mut self, n: usize, bh: bool) {
        let key = n * 2 + bh as usize;
        if self.fft.as_ref().is_some_and(|f| f.0 == key) {
            return;
        }
        let fft = FftPlanner::<f32>::new().plan_fft_forward(n);
        let w: Vec<f32> = (0..n)
            .map(|i| {
                let x = 2.0 * std::f64::consts::PI * i as f64 / n as f64;
                (if bh { 0.35875 - 0.48829 * x.cos() + 0.14128 * (2.0 * x).cos() - 0.01168 * (3.0 * x).cos() } else { 0.5 - 0.5 * x.cos() }) as f32
            })
            .collect();
        self.fft = Some((key, fft, w));
    }
}

impl Default for Waterfall {
    fn default() -> Self {
        Self::new()
    }
}

impl Module for Waterfall {
    fn desc(&self) -> &Desc {
        &self.d
    }
    fn params(&self) -> &ParamSet {
        &self.p
    }
    fn params_mut(&mut self) -> &mut ParamSet {
        &mut self.p
    }
    fn reset(&mut self, _std: &Standard) {
        self.hist.clear();
        self.acc = 0.0;
    }
    fn process(&mut self, io: &mut Io) {
        thru(io);
        let n = io.n;
        let fs = io.std.fs;
        let nfft = FFT_SIZES[self.p.idx("fft").min(3)];
        self.plan(nfft, self.p.idx("win") == 1);
        let (_, fft, win) = self.fft.as_ref().unwrap();
        let rate = self.p.get("rate").clamp(1.0, 1000.0) as f64;
        self.acc += rate * n as f64 / fs;
        let nrows = self.acc.floor() as usize;
        self.acc -= nrows as f64;
        // signal: previous frame's tail + this frame
        let x = io.input(0);
        let mut buf = std::mem::take(&mut self.hist);
        if buf.len() != nfft {
            buf = vec![0.0; nfft];
        }
        let base = buf.len();
        match x {
            Some(x) => buf.extend_from_slice(&x[..n]),
            None => buf.extend(std::iter::repeat_n(0.0, n)),
        }
        // frequency range → bins; display width = bins in range (64…2048)
        let half = nfft / 2;
        let hz_bin = fs / nfft as f64;
        let nyq = fs / 2.0 / 1e6;
        let f_lo = (self.p.get("f_lo") as f64).clamp(0.0, nyq - 0.05);
        let f_hi = (self.p.get("f_hi") as f64).clamp(f_lo + 0.05, nyq);
        let b0 = ((f_lo * 1e6 / hz_bin).floor() as usize).min(half - 1);
        let b1 = ((f_hi * 1e6 / hz_bin).ceil() as usize).clamp(b0 + 1, half);
        let wpx = (b1 - b0).clamp(64, 2048);
        let (dmin, dmax) = (self.p.get("db_min"), self.p.get("db_max").max(self.p.get("db_min") + 1.0));
        let peak_mode = self.p.idx("avg") == 1;
        // amplitude reference: a 1 V sine = 0 dB
        let wsum: f32 = win.iter().sum();
        let norm = 1.0 / (wsum * 0.5).powi(2);
        let rows: Vec<Vec<u8>> = (0..nrows)
            .into_par_iter()
            .map_init(
                || (vec![Complex32::new(0.0, 0.0); nfft], vec![Complex32::new(0.0, 0.0); fft.get_inplace_scratch_len()], vec![0.0f32; half]),
                |(c, scr, pw), r| {
                    // this row's time slice of the frame; windows centred in it
                    let a = base + r * n / nrows;
                    let e = base + (r + 1) * n / nrows;
                    let span = e - a;
                    let hop = nfft / 2;
                    let count = if span > nfft { ((span - nfft) / hop + 1).min(32) } else { 1 };
                    let step = if count > 1 { (span - nfft) as f64 / (count - 1) as f64 } else { 0.0 };
                    pw.fill(0.0);
                    for k in 0..count {
                        let st = if count > 1 { a + (k as f64 * step) as usize } else { (a + span / 2).saturating_sub(nfft / 2) };
                        let st = st.min(buf.len() - nfft);
                        for (j, v) in c.iter_mut().enumerate() {
                            *v = Complex32::new(buf[st + j] * win[j], 0.0);
                        }
                        fft.process_with_scratch(c, scr);
                        for (p, v) in pw.iter_mut().zip(c.iter()) {
                            let q = v.norm_sqr();
                            if peak_mode {
                                *p = p.max(q);
                            } else {
                                *p += q;
                            }
                        }
                    }
                    let g = if peak_mode { norm } else { norm / count as f32 };
                    // bins b0..b1 → wpx pixels (max over the bins of a pixel)
                    let nb = b1 - b0;
                    (0..wpx)
                        .map(|x| {
                            let lo = b0 + x * nb / wpx;
                            let hi = (b0 + (x + 1) * nb / wpx).max(lo + 1).min(half);
                            let m = pw[lo..hi].iter().fold(0.0f32, |a, &v| a.max(v)) * g;
                            let db = 10.0 * (m + 1e-30).log10();
                            (((db - dmin) / (dmax - dmin)).clamp(0.0, 1.0) * 255.0) as u8
                        })
                        .collect()
                },
            )
            .collect();
        // keep the tail for windows reaching back
        let l = buf.len();
        self.hist = buf[l - nfft..].to_vec();
        self.rows.extend(rows);
        // (nobody looking: don't pile up)
        if self.rows.len() > 4096 {
            let k = self.rows.len() - 4096;
            self.rows.drain(..k);
        }
        // (the shown range: whole bins)
        self.f_range = [(b0 as f64 * hz_bin / 1e6) as f32, (b1 as f64 * hz_bin / 1e6) as f32];
    }
    fn take_viz(&mut self) -> Option<Viz> {
        if self.rows.is_empty() {
            return None;
        }
        Some(Viz::Waterfall {
            rows: std::mem::take(&mut self.rows),
            rate: self.p.get("rate"),
            f_lo: self.f_range[0],
            f_hi: self.f_range[1],
            db: [self.p.get("db_min"), self.p.get("db_max")],
            grad: self.p.idx("grad") as u8,
            dir: self.p.idx("dir") as u8,
        })
    }
    fn as_any(&mut self) -> &mut dyn std::any::Any {
        self
    }
}
