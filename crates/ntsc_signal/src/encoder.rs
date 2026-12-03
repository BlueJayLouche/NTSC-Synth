//! Composite generator: RGB24 frame -> full NTSC / PAL / SECAM waveform.

use ntsc_base::dsp::{carrier_tables, fir, lowpass, lowpass_kaiser, rc_step, Biquad};
use ntsc_base::stage::{wire, Block, FieldImage, Param, ParamSet};
use ntsc_base::standard::{ColorSystem, LineInfo, Scan, Standard};
use crate::vbi;
use rayon::prelude::*;
use std::f64::consts::PI;

/// What the generator encodes: two field images, or R, G, B sample planes
/// already on the line grid (patch bay; one frame each, 0..1).
#[derive(Clone, Copy)]
pub enum EncSrc<'a> {
    Fields([&'a FieldImage; 2]),
    Raster([&'a [f32]; 3]),
}

const SIN33: f32 = 0.544_639_04;
const COS33: f32 = 0.838_670_6;

pub fn encoder_params() -> ParamSet {
    ParamSet::new(vec![
        Param::toggle("color", "Colour", true),
        Param::choice("setup", "Setup (pedestal)", &["Standard", "0 IRE", "7.5 IRE"], 0),
        Param::float("sch", "SC-H phase", -180.0, 180.0, 0.0, "°"),
        Param::float("sc_off", "Subcarrier offset (unlocked source)", -300.0, 300.0, 0.0, "Hz"),
        Param::float("sync_rise", "Sync/blank rise time (0 = std)", 0.0, 1000.0, 0.0, "ns"),
        Param::float("luma_bw", "Luma bandwidth (0 = std)", 0.0, 8.0, 0.0, "MHz"),
        Param::choice("outputs", "Extra outputs", &["Composite only", "+ S-Video (Y/C)", "+ Component (YPbPr)", "+ RGB (sync on green)"], 0),
        Param::toggle("vits", "VITS / ITS test lines", true).in_group("VBI data"),
        Param::toggle("cc", "Closed captions (line 21)", true).in_group("VBI data"),
        Param::toggle("teletext", "Teletext", true).in_group("VBI data"),
        Param::toggle("wss", "WSS (line 23)", true).in_group("VBI data"),
        Param::toggle("vitc", "VITC time code", false).in_group("VBI data"),
        // VIR (NTSC lines 19 / 282): the reference a VIR-controlled set
        // steers its hue and colour by
        Param::toggle("vir", "VIR reference (NTSC line 19)", false).in_group("VBI data"),
        // Macrovision-style analog copy protection (see vbi/copyprot.rs)
        Param::choice(
            "cp_mode",
            "Copy protection",
            &["Off", "AGC pulses (Type 1)", "AGC + 2-line colorstripe", "AGC + 4-line colorstripe"],
            0,
        )
        .in_group("Copy protection"),
        Param::toggle("cp_cycle", "AGC pulse cycling", true).in_group("Copy protection"),
        Param::toggle("cp_bpp", "End-of-field back-porch pulses", false).in_group("Copy protection"),
    ])
}

/// Colour-difference pre-filters (C1, C2 planes) to the standards' masks.
/// The windowed-sinc cut-off is the −6 dB point, so before v0.8.93 the
/// "1.3 MHz" I / U / V / Dr / Db filters were 6 dB down at 1.3 MHz and the
/// "0.5 MHz" Q filter 6 dB down at 0.5 MHz — outside every mask:
/// * NTSC (FCC 73.682(a)(20)(iii); BT.470 M): I < 2 dB down at 1.3 MHz,
///   ≥ 20 dB at 3.6 MHz → 1.7 MHz cut-off: −1.0 dB @ 1.3, −85 dB @ 3.6.
///   Q < 2 dB at 0.4, < 6 dB at 0.5, ≥ 6 dB at 0.6 MHz → Kaiser β 5, 0.55
///   MHz: −1.1 / −3.8 / −9.1 dB (a Blackman window of the same length is
///   too gradual for that 200 kHz mask).
/// * PAL-M (525 lines, BT.470): U/V < 2 dB at 1.3, > 20 dB at 3.6 MHz → as I.
/// * PAL B/G/D/K/I/N (BT.470): U/V < 3 dB at 1.3, > 20 dB at 4 MHz; SECAM
///   Dr/Db (before LF pre-emphasis) ≤ 3 dB at 1.3, ≥ 30 dB at 3.5 MHz →
///   1.65 MHz: −1.95 dB @ 1.3, ≈ −80 dB @ 3.5–4.
fn chroma_firs(std: &Standard) -> (Vec<f32>, Vec<f32>) {
    use ntsc_base::standard::Scan;
    let fs = std.fs;
    let wide = if std.scan == Scan::L525 { 1.7e6 } else { 1.65e6 };
    match std.color {
        ColorSystem::Ntsc => (lowpass(1.7e6, fs, 41), lowpass_kaiser(0.55e6, fs, 81, 5.0)),
        _ => (lowpass(wide, fs, 41), lowpass(wide, fs, 41)),
    }
}

pub struct Encoder {
    /// The nominal standard (as selected).
    pub base: Standard,
    /// Effective standard (setup / rise-time overrides applied).
    pub std: Standard,
    tables: [Vec<LineInfo>; 2],
    half_tmpl: [Vec<f32>; 4],
    burst_env: Vec<f32>,
    burst_range: (usize, usize),
    gates: [(Vec<f32>, usize, usize); 3],
    base_s: Vec<f32>,
    base_c: Vec<f32>,
    luma_fir: Vec<f32>,
    c1_fir: Vec<f32>,
    c2_fir: Vec<f32>,
    hl: usize,
    px_pos: Vec<f64>,
    planes: [Vec<f32>; 3],
    pub frame_index: u64,
    pub abs_sample: u64,
    built_key: (usize, i32, i32),
    pub cc_text: String,
    /// Vertical-interval lines to carry instead of generating any (a TV's
    /// Composite out passing on what it received, `Decoder::vbi_pass`):
    /// per frame line number (1-based), one line's samples with 0H at
    /// `std.lead`, blanking 0 V; empty = blank. Spliced into the lines'
    /// data part (after the burst to the front porch) of normal blanked
    /// lines, and the first half of 625-line line 23.
    pub vbi_pass: Vec<Vec<f32>>,
    ybuf: Vec<f32>,
    /// Raster input (each line's Y / C1 / C2 straight from it, `raster_window`; v0.8.157 —
    /// before, the whole frame converted into three planes first, `rplanes`).
    raster: bool,
}

struct Scratch {
    a: [Vec<f32>; 3],
    f: [Vec<f32>; 3],
}

impl Encoder {
    pub fn new(std: Standard) -> Self {
        let mut e = Encoder {
            base: std.clone(),
            std,
            tables: [Vec::new(), Vec::new()],
            half_tmpl: Default::default(),
            burst_env: Vec::new(),
            burst_range: (0, 0),
            gates: Default::default(),
            base_s: Vec::new(),
            base_c: Vec::new(),
            luma_fir: Vec::new(),
            c1_fir: Vec::new(),
            c2_fir: Vec::new(),
            hl: 0,
            px_pos: Vec::new(),
            planes: Default::default(),
            frame_index: 0,
            abs_sample: 0,
            built_key: (usize::MAX, 0, 0),
            cc_text: "NTSC SYNTH - REAL TIME COMPOSITE VIDEO".into(),
            vbi_pass: Vec::new(),
            ybuf: Vec::new(),
            raster: false,
        };
        e.rebuild(&encoder_params());
        e
    }

    fn rebuild(&mut self, p: &ParamSet) {
        let mut std = self.base.clone();
        match p.idx("setup") {
            1 => std.set_setup(0.0),
            2 => std.set_setup(0.075),
            _ => {}
        }
        let rise = p.get("sync_rise");
        if rise > 0.0 {
            std.sync_rise = rise as f64 * 1e-9;
            std.blank_rise = rise as f64 * 1e-9;
        }
        let lbw = p.get("luma_bw");
        if lbw > 0.0 {
            std.luma_bw = lbw as f64 * 1e6;
        }
        self.built_key = (p.idx("setup"), rise.round() as i32, (lbw * 100.0).round() as i32);

        let spl = std.spl;
        let half = spl / 2;
        let fs = std.fs;
        let mk_pulse = |w: f64| -> Vec<f32> {
            (0..half)
                .map(|j| {
                    let t = std.t_of(j as f64);
                    (std.v_sync as f64 * (rc_step(t, std.sync_rise) - rc_step(t - w, std.sync_rise))) as f32
                })
                .collect()
        };
        self.half_tmpl = [vec![0.0; half], mk_pulse(std.hsync_w), mk_pulse(std.eq_w), mk_pulse(std.broad_w)];

        let b0 = std.burst_start;
        let b1 = if std.color == ColorSystem::Secam { std.active_end } else { b0 + std.burst_cycles / std.fsc };
        self.burst_env = (0..spl)
            .map(|k| {
                let t = std.t_of(k as f64);
                (rc_step(t - b0, std.burst_rise) - rc_step(t - b1, std.burst_rise)) as f32
            })
            .collect();
        self.burst_range = nonzero_range(&self.burst_env);

        let h = 1.0 / std.fh;
        let mk_gate = |t0: f64, t1: f64| {
            let g: Vec<f32> = (0..spl)
                .map(|k| {
                    let t = std.t_of(k as f64);
                    (rc_step(t - t0, std.blank_rise) - rc_step(t - t1, std.blank_rise)) as f32
                })
                .collect();
            let (a, b) = nonzero_range(&g);
            (g, a, b)
        };
        self.gates = [
            mk_gate(std.active_start, std.active_end),
            mk_gate(std.active_start, h * 0.5),
            // PAL line 23: picture only in the second half; WSS occupies 11–38.4 µs
            mk_gate(h * 0.5 + 6.6e-6, std.active_end),
        ];
        let (s, c) = carrier_tables(std.sc_num, std.sc_den, spl);
        self.base_s = s;
        self.base_c = c;
        self.luma_fir = lowpass(std.luma_bw, fs, 31);
        let (c1, c2) = chroma_firs(&std);
        self.c1_fir = c1;
        self.c2_fir = c2;
        self.hl = self.luma_fir.len().max(self.c1_fir.len()).max(self.c2_fir.len()) / 2;
        let hl = self.hl;
        self.px_pos = (0..spl + 2 * hl)
            .map(|i| (std.t_of(i as f64 - hl as f64) - std.pix_start) * std.pix_rate)
            .collect();
        let n = std.width * std.height;
        if self.planes[0].len() != n {
            self.planes = [vec![0.0; n], vec![0.0; n], vec![0.0; n]];
        }
        self.tables = [std.line_table(0), std.line_table(1)];
        self.std = std;
    }

    /// Field images -> Y / C1 / C2 planes (as `raster_window`). Each output
    /// row is taken from the image of the field it belongs to.
    fn load_fields(&mut self, fields: [&FieldImage; 2]) {
        let w = self.std.width;
        let color = self.std.color;
        let s525 = self.std.scan == Scan::L525;
        let [py, p1, p2] = &mut self.planes;
        py.par_chunks_mut(w)
            .zip(p1.par_chunks_mut(w))
            .zip(p2.par_chunks_mut(w))
            .enumerate()
            .for_each(|(row, ((y, c1), c2))| {
                let img = fields[row_field(s525, row)];
                let src = &img.rgb[row * w * 3..(row + 1) * w * 3];
                for x in 0..w {
                    let (r, g, b) = (src[3 * x], src[3 * x + 1], src[3 * x + 2]);
                    let yy = 0.299 * r + 0.587 * g + 0.114 * b;
                    y[x] = yy;
                    match color {
                        ColorSystem::Ntsc => {
                            c1[x] = 0.595_716 * r - 0.274_453 * g - 0.321_263 * b;
                            c2[x] = 0.211_456 * r - 0.522_591 * g + 0.311_135 * b;
                        }
                        ColorSystem::Pal => {
                            c1[x] = 0.492_111 * (b - yy);
                            c2[x] = 0.877_283 * (r - yy);
                        }
                        ColorSystem::Secam => {
                            c1[x] = 1.505 * (b - yy);
                            c2[x] = -1.902 * (r - yy);
                        }
                    }
                }
            });
    }

    /// Encode one frame (two field images) into `block`: composite on
    /// `block.video`, plus S-Video / component / RGB wires if enabled.
    pub fn encode_block(&mut self, fields: [&FieldImage; 2], block: &mut Block, p: &ParamSet) {
        self.encode_src(EncSrc::Fields(fields), block, p);
    }

    /// Encode one frame from images or raster planes (see `EncSrc`).
    pub fn encode_src(&mut self, src: EncSrc, block: &mut Block, p: &ParamSet) {
        let outputs = p.idx("outputs");
        let mut video = std::mem::take(&mut block.video);
        let mut ybuf = std::mem::take(&mut self.ybuf);
        self.encode_into(src, &mut video, if outputs == 1 { Some(&mut ybuf) } else { None }, p);
        block.drop_interface_wires();
        match outputs {
            1 => {
                // S-Video: Y = sync + luma (+VBI); C = burst + chroma
                let c: Vec<f32> = video.iter().zip(&ybuf).map(|(v, y)| v - y).collect();
                block.set_wire(wire::Y, ybuf.clone());
                block.set_wire(wire::C, c);
            }
            2 | 3 => {
                let [a, b, c] = self.encode_rgb_like(src, outputs == 3);
                if outputs == 2 {
                    block.set_wire(wire::Y_COMP, a);
                    block.set_wire(wire::PB, b);
                    block.set_wire(wire::PR, c);
                } else {
                    block.set_wire(wire::R, a);
                    block.set_wire(wire::G, b);
                    block.set_wire(wire::B, c);
                }
            }
            _ => {}
        }
        block.video = video;
        self.ybuf = ybuf;
    }

    /// Component (Y'PbPr, SMPTE/EBU N10 levels: Y 0..700 mV with −300 mV
    /// sync, Pb/Pr ±350 mV, half luma bandwidth) or RGB (0..700 mV each,
    /// sync on green). Uses the frame's line structure; no subcarrier.
    pub fn encode_rgb_like(&self, src: EncSrc, rgb: bool) -> [Vec<f32>; 3] {
        let std = &self.std;
        let spl = std.spl;
        let half = spl / 2;
        let w = std.width;
        let s525 = std.scan == Scan::L525;
        let table = &self.tables[(self.frame_index.wrapping_sub(1) % 2) as usize];
        let fs = std.fs;
        let ybw = std.luma_bw.max(5.5e6);
        let lp_full = lowpass(ybw, fs, 31);
        let lp_half = lowpass(ybw * 0.5, fs, 31);
        let hl = 15usize;
        // sync templates rescaled to the bi-level −300 mV component sync
        let k_sync = -0.3 / std.v_sync;
        let mut all = vec![0.0f32; 3 * spl * std.lines];
        all.par_chunks_mut(3 * spl).enumerate().for_each(|(i, chunk)| {
            let li = table[i];
            let (w0, rest) = chunk.split_at_mut(spl);
            let (w1, w2) = rest.split_at_mut(spl);
            // sync goes on Y (component) or G (RGB)
            let sync_wire: &mut [f32] = if rgb { &mut *w1 } else { &mut *w0 };
            for (k, v) in sync_wire[..half].iter_mut().enumerate() {
                *v = self.half_tmpl[li.first as usize][k] * k_sync;
            }
            for (k, v) in sync_wire[half..].iter_mut().enumerate() {
                *v = self.half_tmpl[li.second as usize][k] * k_sync;
            }
            let Some((row, gate)) = li.video else { return };
            let (ref genv, ka, kb) = self.gates[gate as usize];
            let n = kb - ka;
            // resample R,G,B rows to the sample grid (or take the raster)
            let mut ch = [vec![0.0f32; n + 2 * hl], vec![0.0f32; n + 2 * hl], vec![0.0f32; n + 2 * hl]];
            match src {
                EncSrc::Fields(fields) => {
                    let img = fields[row_field(s525, row)];
                    let src = &img.rgb[row * w * 3..(row + 1) * w * 3];
                    // (band-limited: R, G, B all carry full-band detail; the
                    // pixel position of sample k is affine in k)
                    let pos = |k: isize| (std.t_of(k as f64) - std.pix_start) * std.pix_rate;
                    let k0 = ka as isize - hl as isize;
                    let sc = ntsc_base::dsp::sinc();
                    for (c, dst) in ch.iter_mut().enumerate() {
                        let row_c: Vec<f32> = (0..w).map(|x| src[3 * x + c]).collect();
                        sc.line(&row_c, pos(k0), pos(k0 + 1) - pos(k0), dst);
                    }
                }
                EncSrc::Raster(pl) => {
                    for (c, dst) in ch.iter_mut().enumerate() {
                        for (j, d) in dst.iter_mut().enumerate() {
                            let k = (i * spl + ka + j) as isize - hl as isize;
                            *d = if k >= 0 { pl[c].get(k as usize).copied().unwrap_or(0.0) } else { 0.0 };
                        }
                    }
                }
            }
            let mut sig = if rgb {
                ch
            } else {
                let mut y = vec![0.0f32; n + 2 * hl];
                let mut pb = vec![0.0f32; n + 2 * hl];
                let mut pr = vec![0.0f32; n + 2 * hl];
                for j in 0..n + 2 * hl {
                    let (r, g, b) = (ch[0][j], ch[1][j], ch[2][j]);
                    let yy = 0.299 * r + 0.587 * g + 0.114 * b;
                    y[j] = yy;
                    pb[j] = (b - yy) / 1.772;
                    pr[j] = (r - yy) / 1.402;
                }
                [y, pb, pr]
            };
            let mut out = [vec![0.0f32; n], vec![0.0f32; n], vec![0.0f32; n]];
            for c in 0..3 {
                let h = if !rgb && c > 0 { &lp_half } else { &lp_full };
                fir(&sig[c], h, &mut out[c]);
            }
            sig[0].clear();
            let dst = [w0, w1, w2];
            for (c, d) in dst.into_iter().enumerate() {
                for j in 0..n {
                    d[ka + j] += genv[ka + j] * 0.7 * out[c][j];
                }
            }
        });
        let mut res = [Vec::with_capacity(spl * std.lines), Vec::with_capacity(spl * std.lines), Vec::with_capacity(spl * std.lines)];
        for chunk in all.chunks(3 * spl) {
            for c in 0..3 {
                res[c].extend_from_slice(&chunk[c * spl..(c + 1) * spl]);
            }
        }
        res
    }

    /// Encode one frame into `out` (spl*lines samples, volts). If `yout` is
    /// given, the luma-only part (sync + VBI + luma) is written there too.
    fn encode_into(&mut self, src: EncSrc, out: &mut Vec<f32>, yout: Option<&mut Vec<f32>>, p: &ParamSet) {
        let n = self.std.samples_per_frame();
        out.resize(n, 0.0);
        match yout {
            Some(y) => {
                y.resize(n, 0.0);
                self.encode_slices(src, out, Some(y), p)
            }
            None => self.encode_slices(src, out, None, p),
        }
    }

    /// Encode one frame into `out` (exactly samples_per_frame long; every
    /// sample is written, so it may hold anything before). `yout` likewise
    /// gets the luma-only part (sync + VBI + luma) when given.
    /// Splice a passed-on VBI line (`vbi_pass`) into line `l` (1-based)
    /// of the frame being built: only normal blanked lines (H sync, no
    /// picture; 625-line line 23 up to its picture half), between 0.5 µs
    /// after the burst and the front porch, with 0.2 µs raised-cosine
    /// fades — the line's own sync and burst stay the encoder's.
    fn splice_vbi(&self, li: &ntsc_base::standard::LineInfo, l: usize, pl: &[f32], line: &mut [f32]) {
        use ntsc_base::standard::{Gate, Pulse, Scan};
        let std = &self.std;
        if li.first != Pulse::HSync || li.second != Pulse::None {
            return;
        }
        let t_end = match li.video {
            None => 1.0 / std.fh - 1.5e-6,
            // (the picture gate there opens at H/2 + 6.6 µs, WSS ends 38.4 µs)
            Some((_, Gate::SecondHalf)) if std.scan == Scan::L625 && l == 23 => 0.5 / std.fh + 6.6e-6,
            _ => return,
        };
        let t0 = std.burst_start + std.burst_cycles / std.fsc + 0.5e-6;
        let fade = 0.2e-6;
        let k_of = |t: f64| (std.lead as f64 + t * std.fs).round().clamp(0.0, line.len() as f64) as usize;
        for k in k_of(t0)..k_of(t_end) {
            let t = std.t_of(k as f64);
            let u = ((t - t0) / fade).min((t_end - t) / fade).clamp(0.0, 1.0);
            let w = (0.5 - 0.5 * (std::f64::consts::PI * u).cos()) as f32;
            line[k] += w * (pl[k] - line[k]);
        }
    }

    /// Passed-on VBI lines (`vbi_pass`) under this encoder's own burst: each
    /// line's chroma (VIR, ITS / VITS chroma) re-phased from the burst it was
    /// received with to the burst it goes out with, as it stood to its own
    /// burst — what a set's CVBS out, passing the line with its burst,
    /// gives. A frame store's delay puts the line under another line of the
    /// colour sequence (NTSC one frame: 180°; PAL one frame: 270° and the
    /// V-switch the other way), and the source's SC-H is its own. Before
    /// v0.8.98 the chroma kept the received phase: field-2 VIR 180° off.
    /// Per line: the received burst against this line's subcarrier gives the
    /// rotation Δ (PAL: and the received swing, from the burst turning ±90°
    /// to the neighbouring passed line); the chroma, demodulated against the
    /// received subcarrier (two one-cycle boxes, −3 dB ≈ 1.1 MHz), goes back
    /// on this line's (PAL: V inverted when the swings differ). Only a line
    /// with coherent chroma (|Σw| ≥ ½ Σ|w|) is touched: data (teletext,
    /// captions, VITC, WSS) has none and passes sample for sample; a line
    /// already in phase too. SECAM (FM chroma, no phase) is passed as it is.
    fn rephase_vbi(&mut self, frame: u64, frame_start: u64, sch: f64, sc_off: f64) {
        use ntsc_base::standard::ColorSystem;
        let std = &self.std;
        if std.color == ColorSystem::Secam || self.vbi_pass.is_empty() {
            return;
        }
        let spl = std.spl;
        let pal = std.color == ColorSystem::Pal;
        let table = &self.tables[(frame % 2) as usize];
        let (br0, br1) = self.burst_range;
        let a_nom = std.burst_amp as f64;
        let step = std.fsc / std.fs + sc_off / std.fs;
        let tau = 2.0 * std::f64::consts::PI;
        // this line's subcarrier phase (cycles) at sample 0
        let ph0 = |i: usize| {
            let n0 = frame_start + (i * spl) as u64;
            std.sc_phase(n0) + sch + sc_off * n0 as f64 / std.fs
        };
        // received burst on line l (1-based) against this line's subcarrier:
        // 2j · mean(x e^{−jθ}) = NTSC −A e^{jΔ}; PAL (A/√2)(−1 + j·alt) e^{jΔ}
        let burst = |l: usize| -> Option<(f64, f64)> {
            let x = self.vbi_pass.get(l).filter(|v| v.len() == spl)?;
            let li = table.get(l - 1)?;
            if !li.burst {
                return None;
            }
            let p0 = ph0(l - 1);
            let (mut re, mut im, mut wsum) = (0.0f64, 0.0f64, 0.0f64);
            for k in br0..br1 {
                let w = self.burst_env[k] as f64;
                let th = tau * (p0 + step * k as f64);
                re += w * x[k] as f64 * th.cos();
                im -= w * x[k] as f64 * th.sin();
                wsum += w;
            }
            // 2j·(re + j im) = −2 im + 2j re
            let (zr, zi) = (-2.0 * im / wsum.max(1e-9), 2.0 * re / wsum.max(1e-9));
            let amp = (zr * zr + zi * zi).sqrt();
            // (a missing burst — blanked lines — says nothing)
            (amp > 0.25 * a_nom).then(|| (zi.atan2(zr), amp))
        };
        let wrap = |a: f64| (a + std::f64::consts::PI).rem_euclid(tau) - std::f64::consts::PI;
        let n = self.vbi_pass.len();
        let rs: Vec<Option<(f64, f64)>> = (0..n).map(|l| if l == 0 { None } else { burst(l) }).collect();
        let lbox = (std.fs / std.fsc).round().max(2.0) as usize;
        let t0 = std.burst_start + std.burst_cycles / std.fsc + 0.5e-6;
        let k0 = ((std.lead as f64 + t0 * std.fs).round().max(0.0) as usize).min(spl);
        let k1 = ((std.lead as f64 + (1.0 / std.fh - 1.5e-6) * std.fs).round() as usize).min(spl);
        let mut new_lines: Vec<(usize, Vec<f32>)> = Vec::new();
        for l in 1..n {
            let Some((r, _)) = rs[l] else { continue };
            let i = l - 1;
            // received swing (PAL): r(l ± 1) − r(l) = +90° · alt(l)
            let (delta, alt_rx) = if pal {
                let nb = |m: usize| rs.get(m).copied().flatten().map(|(rm, _)| wrap(rm - r));
                let up = nb(l + 1).map(|d| d.signum());
                let dn = l.checked_sub(1).and_then(nb).map(|d| d.signum());
                let alt = match (up, dn) {
                    (Some(a), Some(b)) if a == b => a,
                    (Some(a), None) | (None, Some(a)) => a,
                    _ => continue,
                };
                (wrap(r - (std::f64::consts::PI - std::f64::consts::FRAC_PI_4 * alt)), alt as f32)
            } else {
                (wrap(r - std::f64::consts::PI), 1.0f32)
            };
            let alt_out = if pal { std.pal_vswitch(frame, i) } else { 1.0 };
            if delta.abs() < 1f64.to_radians() && alt_rx == alt_out {
                continue;
            }
            let x = &self.vbi_pass[l];
            let p0 = ph0(i);
            // demodulate against the received subcarrier (θ_out + Δ)
            let mut dr = vec![0.0f64; spl];
            let mut di = vec![0.0f64; spl];
            for k in 0..spl {
                let th = tau * (p0 + step * k as f64) + delta;
                dr[k] = x[k] as f64 * th.cos();
                di[k] = -(x[k] as f64) * th.sin();
            }
            // two centred one-cycle boxes (nulls at fsc multiples: the 2fsc
            // image and the luma's DC go)
            let boxf = |v: &mut Vec<f64>| {
                let mut o = vec![0.0f64; spl];
                let h = lbox / 2;
                let mut acc = 0.0;
                for k in 0..spl + h {
                    if k < spl {
                        acc += v[k];
                    }
                    if k >= lbox {
                        acc -= v[k - lbox];
                    }
                    if k >= h {
                        o[k - h] = acc / lbox as f64;
                    }
                }
                *v = o;
            };
            for v in [&mut dr, &mut di] {
                boxf(v);
                boxf(v);
            }
            // w = 2j · (dr + j di) = −2 di + 2j dr
            let (mut sw_r, mut sw_i, mut sw_a) = (0.0f64, 0.0f64, 0.0f64);
            for k in k0..k1 {
                let (wr, wi) = (-2.0 * di[k], 2.0 * dr[k]);
                sw_r += wr;
                sw_i += wi;
                sw_a += (wr * wr + wi * wi).sqrt();
            }
            let cnt = (k1 - k0).max(1) as f64;
            // (no chroma to speak of, or not coherent: data, leave it)
            if sw_a / cnt < 0.1 * a_nom || (sw_r * sw_r + sw_i * sw_i).sqrt() < 0.5 * sw_a {
                continue;
            }
            let mut y = x.clone();
            let flip = alt_rx != alt_out;
            for k in k0..k1 {
                let (wr, wi) = (-2.0 * di[k], 2.0 * dr[k]);
                let th = tau * (p0 + step * k as f64);
                // received chroma Im{w e^{j(θ+Δ)}}, out Im{w' e^{jθ}}
                let old = wr * (th + delta).sin() + wi * (th + delta).cos();
                let wi2 = if flip { -wi } else { wi };
                let new = wr * th.sin() + wi2 * th.cos();
                y[k] += (new - old) as f32;
            }
            new_lines.push((l, y));
        }
        for (l, y) in new_lines {
            self.vbi_pass[l] = y;
        }
    }

    pub fn encode_slices(&mut self, src: EncSrc, out: &mut [f32], yout: Option<&mut [f32]>, p: &ParamSet) {
        let key = (p.idx("setup"), p.get("sync_rise").round() as i32, (p.get("luma_bw") * 100.0).round() as i32);
        if key != self.built_key {
            self.rebuild(p);
        }
        if !self.vbi_pass.is_empty() && p.on("color") {
            let (f, fs0) = (self.frame_index, self.abs_sample);
            self.rephase_vbi(f, fs0, p.get("sch") as f64 / 360.0, p.get("sc_off") as f64);
        }
        // (a raster: each line's window converted from it below, `raster_window`)
        let raster_in = match src {
            EncSrc::Fields(fields) => {
                self.load_fields(fields);
                self.raster = false;
                None
            }
            EncSrc::Raster(rgb) => {
                self.raster = true;
                Some(rgb)
            }
        };
        assert_eq!(out.len(), self.std.samples_per_frame());
        let want_y = yout.is_some();
        let ybuf: &mut [f32] = yout.unwrap_or(&mut []);
        assert!(!want_y || ybuf.len() == out.len());

        let std = &self.std;
        let spl = std.spl;
        let half = spl / 2;
        let w = std.width;
        let frame = self.frame_index;
        let frame_start = self.abs_sample;
        let table = &self.tables[(frame % 2) as usize];
        let span = std.v_white - std.v_black;
        let color_on = p.on("color");
        let sch = p.get("sch") as f64 / 360.0;
        let sc_off = p.get("sc_off") as f64;
        let vbi_cfg = vbi::VbiSettings {
            vits: p.on("vits"),
            cc: p.on("cc"),
            teletext: p.on("teletext"),
            wss: p.on("wss"),
            cc_text: self.cc_text.clone(),
            vitc: p.on("vitc"),
            vir: p.on("vir"),
            cp: vbi::CpMode::from_idx(p.idx("cp_mode")),
            cp_level: vbi::copyprot::agc_level(std, frame, p.on("cp_cycle")),
            cp_bpp: p.on("cp_bpp"),
        };
        // colorstripe burst sign (NTSC only; fetched once per frame)
        let cs_tmpl = (matches!(vbi_cfg.cp, vbi::CpMode::Agc2Line | vbi::CpMode::Agc4Line)
            && std.color == ColorSystem::Ntsc)
            .then(|| vbi::templates_for(std));
        let hl = self.hl;
        let (br0, br1) = self.burst_range;
        let me = &*self;

        // Luma-only copy for S-Video: zipped chunks (empty when not wanted).
        let ychunks: Vec<&mut [f32]> = if want_y { ybuf.chunks_mut(spl).collect() } else { Vec::new() };
        let ychunks = std::sync::Mutex::new(ychunks.into_iter().map(Some).collect::<Vec<_>>());
        // Lines go in pairs: SECAM's FM chroma (a serial chain per line)
        // runs for both lines of a pair in one interleaved loop
        // (`secam_chroma_jobs`); every line gets exactly the arithmetic it
        // got alone.
        out.par_chunks_mut(2 * spl).enumerate().for_each_init(
            || {
                let sc = || Scratch {
                    a: [vec![0.0; spl + 2 * hl], vec![0.0; spl + 2 * hl], vec![0.0; spl + 2 * hl]],
                    f: [vec![0.0; spl], vec![0.0; spl], vec![0.0; spl]],
                };
                // (one scratch per line of the pair: the SECAM jobs read
                // their colour difference from it after both lines)
                // ((v0.8.157) and the last line with picture made here: its scratch, gate and
                // row — see "the same line again" below)
                ([sc(), sc()], Vec::<SecJob>::new(), None::<(usize, usize, usize)>)
            },
            |st, (pi, pair)| {
              let (scs, jobs, last) = (&mut st.0, &mut st.1, &mut st.2);
              jobs.clear();
              for (pk, line) in pair.chunks_mut(spl).enumerate() {
                let i = 2 * pi + pk;
                // (this line's scratch, and the other one: the line before's)
                let (s, o) = {
                    let (a, b) = scs.split_at_mut(1);
                    if pk == 0 { (&mut a[0], &b[0]) } else { (&mut b[0], &a[0]) }
                };
                let mut body = || {
                let mut pm = ntsc_base::prof::start();
                let li = table[i];
                line[..half].copy_from_slice(&me.half_tmpl[li.first as usize]);
                line[half..].copy_from_slice(&me.half_tmpl[li.second as usize]);

                let n0 = frame_start + (i * spl) as u64;
                // subcarrier phase (cycles) at line sample 0, incl. SC-H and frequency offset
                let ph0c = std.sc_phase(n0) + sch + sc_off * n0 as f64 / std.fs;
                let ph0 = 2.0 * PI * ph0c;
                let (s0, c0) = (ph0.sin() as f32, ph0.cos() as f32);
                // an offset subcarrier also runs off within the line (not
                // only from line to line): per-sample phase reference then
                // ((v0.8.157) only at the samples it is read at — the burst's and the
                // picture's (its gate's ka..kb) —, the same sin_cos of the same phase; before,
                // the whole line)
                let rot: Option<(Vec<f32>, Vec<f32>)> = (sc_off != 0.0).then(|| {
                    let dw = 2.0 * PI * sc_off / std.fs;
                    let (mut sv, mut cv) = (vec![0.0f32; spl], vec![0.0f32; spl]);
                    let pic = li.video.map(|(_, g)| (me.gates[g as usize].1, me.gates[g as usize].2));
                    for (a, b) in std::iter::once((br0, br1)).chain(pic) {
                        for k in a..b {
                            let (s, c) = (ph0 + dw * k as f64).sin_cos();
                            (sv[k], cv[k]) = (s as f32, c as f32);
                        }
                    }
                    (sv, cv)
                });
                let sc_at = |k: usize| match &rot {
                    Some((sv, cv)) => (sv[k], cv[k]),
                    None => (s0, c0),
                };
                let alt = std.pal_vswitch(frame, i);

                // S-Video: test-signal chroma goes to C, not into Y (added to
                // the composite line after the Y copy below)
                let mut vits_c: Option<(Vec<f32>, (usize, usize))> = None;
                if li.video.is_none() {
                    let step = std.fsc / std.fs + sc_off / std.fs;
                    if want_y {
                        let mut cb = vec![0.0f32; spl];
                        let r = vbi::render_line_split(std, &vbi_cfg, frame, i + 1, line, Some(&mut cb), ph0c, step);
                        vits_c = (r.1 > r.0).then_some((cb, r));
                    } else {
                        vbi::render_line(std, &vbi_cfg, frame, i + 1, line, ph0c, step);
                    }
                } else if i + 1 == 23 && std.scan == ntsc_base::standard::Scan::L625 {
                    vbi::render_wss(std, &vbi_cfg, line);
                }
                if let Some(pl) = me.vbi_pass.get(i + 1).filter(|v| v.len() == spl) {
                    me.splice_vbi(&li, i + 1, pl, line);
                }
                // copy protection: end-of-field back-porch pulses (luma, so before the Y copy)
                vbi::render_cp_porch(std, &vbi_cfg, i + 1, line);
                // S-Video luma wire: sync + VBI so far (+ luma below)
                let mut yl: Option<&mut [f32]> = if want_y { ychunks.lock().unwrap()[i].take() } else { None };
                if let Some(y) = yl.as_deref_mut() {
                    y.copy_from_slice(line);
                }
                if let Some((cb, (a, b))) = &vits_c {
                    for k in *a..*b {
                        line[k] += cb[k];
                    }
                }

                pm.lap(43, "enc tmpl+vbi");
                if li.burst && color_on && std.color != ColorSystem::Secam {
                    let a = std.burst_amp;
                    // colorstripe: trailing part of the burst phase-inverted on this line
                    let stripe = cs_tmpl.as_ref().filter(|_| vbi::colorstripe_line(std, &vbi_cfg, i + 1)).map(|t| t.cs_sign());
                    for k in br0..br1 {
                        let (s0, c0) = sc_at(k);
                        let sn = s0 * me.base_c[k] + c0 * me.base_s[k];
                        let cs = c0 * me.base_c[k] - s0 * me.base_s[k];
                        let v = match std.color {
                            ColorSystem::Ntsc => -a * sn,
                            _ => a * std::f32::consts::FRAC_1_SQRT_2 * (-sn + alt * cs),
                        };
                        let env = match stripe {
                            Some(sg) => me.burst_env[k] * sg[k],
                            None => me.burst_env[k],
                        };
                        line[k] += env * v;
                    }
                }

                pm.lap(44, "enc burst");
                let Some((row, gate)) = li.video else {
                    if li.burst && color_on && std.color == ColorSystem::Secam {
                        jobs.push(SecJob { pk, i, alt, plane: 0, n: 0, ka: 0, gate: None });
                    }
                    return;
                };
                let (ref genv, ka, kb) = me.gates[gate as usize];
                let n = kb - ka;
                let m = n + 2 * hl;
                let base = row * w;
                // (v0.8.157) The same line again (bars, a still pattern: most lines): when the
                // last line with picture this worker made, in the other scratch, had the same
                // gate (so the same samples ka..kb) and the same input — field images: its
                // rows of the three planes the same bits; raster: its three windows on the
                // sample grid the same bits — its filtered planes are this line's (the same
                // arithmetic on the same values), copied instead of filtered again (and from
                // field images the windows are not made either: nothing else reads them).
                let prev = last.filter(|&(lp, lg, _)| lp != pk && lg == gate as usize).map(|l| l.2);
                let mut same = !me.raster && prev.is_some_and(|lb| (0..3).all(|pl| same_bits(&me.planes[pl][base..base + w], &me.planes[pl][lb..lb + w])));
                if let Some(rgb) = raster_in {
                    // the raster's samples ka-hl .. kb+hl of line i (0 before the
                    // frame start / after its end)
                    let k0 = (i * spl + ka) as isize - hl as isize;
                    raster_window(std.color, rgb, std.samples_per_frame(), k0, &mut s.a, m);
                } else if !same {
                    for pl in 0..3 {
                        let dst = &mut s.a[pl][..m];
                        let src = &me.planes[pl][base..base + w];
                        // luma: band-limited interpolation (a linear one's
                        // sinc² loses 1.3 dB at 3 MHz, 3 dB at 4.2); the
                        // colour planes are narrow (≤ 1.5 MHz: < 0.2 dB)
                        if pl == 0 {
                            // (px_pos is affine: one line of positions)
                            ntsc_base::dsp::sinc().line(src, me.px_pos[ka], me.px_pos[1] - me.px_pos[0], dst);
                        } else {
                            ntsc_base::dsp::lerp_many(src, &me.px_pos[ka..ka + m], dst);
                        }
                    }
                }
                pm.lap(45, "enc planes");
                if me.raster {
                    same = prev.is_some() && (0..3).all(|pl| same_bits(&s.a[pl][..m], &o.a[pl][..m]));
                }
                *last = Some((pk, gate as usize, base));
                if same {
                    for pl in 0..3 {
                        s.f[pl][..n].copy_from_slice(&o.f[pl][..n]);
                    }
                } else {
                    let firs = [&me.luma_fir, &me.c1_fir, &me.c2_fir];
                    for pl in 0..3 {
                        let off = hl - firs[pl].len() / 2;
                        fir(&s.a[pl][off..off + n + firs[pl].len() - 1], firs[pl], &mut s.f[pl][..n]);
                    }
                }
                pm.lap(46, "enc fir");
                match std.color {
                    ColorSystem::Ntsc | ColorSystem::Pal => {
                        let ntsc = std.color == ColorSystem::Ntsc;
                        let cg = if color_on { 1.0 } else { 0.0 };
                        let (fy, f1, f2) = (&s.f[0][..n], &s.f[1][..n], &s.f[2][..n]);
                        let (bc, bs, ge) = (&me.base_c[ka..ka + n], &me.base_s[ka..ka + n], &genv[ka..ka + n]);
                        let ln = &mut line[ka..ka + n];
                        // (the reference phase per sample: from the table of an
                        // offset subcarrier, else constant — one loop each, so
                        // the common case has no per-sample branch)
                        match &rot {
                            Some((sv, cvv)) => {
                                let (sv, cvv) = (&sv[ka..ka + n], &cvv[ka..ka + n]);
                                for j in 0..n {
                                let y = fy[j];
                                let (u, v) = if ntsc {
                                    let (ii, q) = (f1[j], f2[j]);
                                    (q * COS33 - ii * SIN33, ii * COS33 + q * SIN33)
                                } else {
                                    (f1[j], alt * f2[j])
                                };
                                let (s0, c0) = (sv[j], cvv[j]);
                                let sn = s0 * bc[j] + c0 * bs[j];
                                let cs = c0 * bc[j] - s0 * bs[j];
                                let vid = std.v_black + span * (y + cg * (u * sn + v * cs));
                                ln[j] += ge[j] * vid;
                                }
                            }
                            None => {
                                for j in 0..n {
                                    let y = fy[j];
                                    let (u, v) = if ntsc {
                                        let (ii, q) = (f1[j], f2[j]);
                                        (q * COS33 - ii * SIN33, ii * COS33 + q * SIN33)
                                    } else {
                                        (f1[j], alt * f2[j])
                                    };
                                    let sn = s0 * bc[j] + c0 * bs[j];
                                    let cs = c0 * bc[j] - s0 * bs[j];
                                    let vid = std.v_black + span * (y + cg * (u * sn + v * cs));
                                    ln[j] += ge[j] * vid;
                                }
                            }
                        }
                        if let Some(yy) = yl.as_deref_mut() {
                            for j in 0..n {
                                yy[ka + j] += ge[j] * (std.v_black + span * fy[j]);
                            }
                        }
                    }
                    ColorSystem::Secam => {
                        for j in 0..n {
                            let k = ka + j;
                            line[k] += genv[k] * (std.v_black + span * s.f[0][j]);
                            if let Some(yy) = yl.as_deref_mut() {
                                yy[k] += genv[k] * (std.v_black + span * s.f[0][j]);
                            }
                        }
                        if li.burst && color_on {
                            jobs.push(SecJob { pk, i, alt, plane: if alt > 0.0 { 1 } else { 2 }, n, ka, gate: Some(gate as usize) });
                        }
                    }
                }
                pm.lap(47, "enc modulate");
                };
                body();
              }
              if !jobs.is_empty() {
                  secam_chroma_jobs(std, frame, &me.burst_env, br0, br1, &me.gates, jobs, scs, pair, spl);
              }
            },
        );
        self.frame_index += 1;
        self.abs_sample += self.std.samples_per_frame() as u64;
    }
}

/// (v0.8.157) Samples k0 .. k0 + m of a raster frame (`nf` samples; k0 may lie before it)
/// as Y / C1 / C2 (NTSC: I,Q  PAL: U,V  SECAM: Db,Dr) into `a[..][..m]`, straight from the
/// R, G, B input: 0 before the frame's start and after its end; past the end of the
/// shortest input what 0 inputs give (SECAM Dr: −1.902·0 = −0); the same conversion per
/// sample as before. (Before: `load_raster` converted the whole frame, blanking included,
/// into three planes, and each line copied its window from them — the same values.)
fn raster_window(color: ColorSystem, rgb: [&[f32]; 3], nf: usize, k0: isize, a: &mut [Vec<f32>; 3], m: usize) {
    let [py, p1, p2] = a;
    let (py, p1, p2) = (&mut py[..m], &mut p1[..m], &mut p2[..m]);
    // the frame's part of the window: [skip, skip + avail); of it, inputs on all three
    // for the first k samples
    let skip = ((-k0).max(0) as usize).min(m);
    let s0 = k0.max(0) as usize;
    let avail = nf.saturating_sub(s0).min(m - skip);
    let mi = rgb.iter().map(|p| p.len()).min().unwrap_or(0).min(nf);
    let k = mi.saturating_sub(s0).min(avail);
    let (r, g, b) = (&rgb[0][s0.min(mi)..s0.min(mi) + k], &rgb[1][s0.min(mi)..s0.min(mi) + k], &rgb[2][s0.min(mi)..s0.min(mi) + k]);
    let (y, c1, c2) = (&mut py[skip..skip + k], &mut p1[skip..skip + k], &mut p2[skip..skip + k]);
    // (the colour system decided once: straight loops)
    macro_rules! conv {
        ($f1:expr, $f2:expr) => {
            for x in 0..k {
                let (r, g, b) = (r[x], g[x], b[x]);
                let yy = 0.299 * r + 0.587 * g + 0.114 * b;
                y[x] = yy;
                c1[x] = $f1(r, g, b, yy);
                c2[x] = $f2(r, g, b, yy);
            }
        };
    }
    match color {
        ColorSystem::Ntsc => conv!(
            |r: f32, g: f32, b: f32, _y: f32| 0.595_716 * r - 0.274_453 * g - 0.321_263 * b,
            |r: f32, g: f32, b: f32, _y: f32| 0.211_456 * r - 0.522_591 * g + 0.311_135 * b
        ),
        ColorSystem::Pal => conv!(|_r: f32, _g: f32, b: f32, yy: f32| 0.492_111 * (b - yy), |r: f32, _g: f32, _b: f32, yy: f32| 0.877_283 * (r - yy)),
        ColorSystem::Secam => conv!(|_r: f32, _g: f32, b: f32, yy: f32| 1.505 * (b - yy), |r: f32, _g: f32, _b: f32, yy: f32| -1.902 * (r - yy)),
    }
    for p in [&mut *py, &mut *p1, &mut *p2] {
        p[..skip].fill(0.0);
        p[skip + avail..].fill(0.0);
    }
    // beyond the inputs: what 0 inputs give (SECAM Dr: -1.902*0 = -0)
    py[skip + k..skip + avail].fill(0.0);
    p1[skip + k..skip + avail].fill(0.0);
    p2[skip + k..skip + avail].fill(if color == ColorSystem::Secam { -0.0 } else { 0.0 });
}

/// (v0.8.157) Two slices of the same length holding the same bits (−0 is not 0, a NaN only
/// its own bits): blocks of 16 compared at once.
#[inline]
fn same_bits(a: &[f32], b: &[f32]) -> bool {
    if a.len() != b.len() {
        return false;
    }
    let (ac, bc) = (a.chunks_exact(16), b.chunks_exact(16));
    let tail = ac.remainder().iter().zip(bc.remainder()).all(|(x, y)| x.to_bits() == y.to_bits());
    tail && ac.zip(bc).all(|(x, y)| x.iter().zip(y).fold(0u32, |d, (p, q)| d | (p.to_bits() ^ q.to_bits())) == 0)
}

/// One line's SECAM FM chroma to make (`secam_chroma_jobs`): the line
/// in its pair (`pk`), its number in the frame, the V-switch sign (Db /
/// Dr), the colour difference `d` for samples ka.. (empty: none) and the
/// picture gate it is enveloped by.
struct SecJob {
    pk: usize,
    i: usize,
    alt: f32,
    /// `d`: plane `plane` (0: none), samples 0..n, of the line's scratch.
    plane: usize,
    n: usize,
    ka: usize,
    gate: Option<usize>,
}

/// SECAM FM chroma for the lines of a pair: LF pre-emphasis, FM around
/// the Db/Dr rest frequency, 0/0/180° phase-reversal sequence, HF "bell"
/// pre-emphasis of the carrier (the anti-bell filter, with its phase: the
/// receiver's bell, the inverse, then leaves the FM almost undelayed —
/// before v0.8.92 only its amplitude, so the bell's colour-dependent delay
/// of 0.4–1.1 µs stayed in the chroma). The serial parts (the
/// pre-emphasis IIR and the phase sum; the anti-bell) of two lines run in
/// one loop: the CPU overlaps the two dependency chains. Per line the
/// arithmetic is the same as done alone.
#[allow(clippy::too_many_arguments)]
fn secam_chroma_jobs(
    std: &Standard,
    frame: u64,
    env: &[f32],
    k0: usize,
    k1: usize,
    gates: &[(Vec<f32>, usize, usize)],
    jobs: &[SecJob],
    scs: &[Scratch; 2],
    pair: &mut [f32],
    spl: usize,
) {
    if k1 <= k0 {
        return;
    }
    let n = k1 - k0;
    let pre = Biquad::lead_lag(85e3, 255e3, std.fs);
    // The pre-emphasis is first order (b2 = a2 = 0): Biquad::tick's z2 is
    // then 0·x - 0·y = ±0, and adding it changes at most the sign of a zero
    // output, which f0 + df·y absorbs — so it is left out here.
    debug_assert!(pre.b2 == 0.0 && pre.a2 == 0.0);
    let (b0, b1, a1) = (pre.b0, pre.b1, pre.a1);
    let m0 = 0.115 * (std.v_white - std.v_black) as f64;
    let fs = std.fs;
    let bell = Biquad::secam_antibell(4.286e6, fs);
    // per job: rest frequency, deviation, start phase, input
    struct St<'a> {
        f0: f64,
        df: f64,
        ph: f64,
        z1: f32,
        d: &'a [f32],
        ka: usize,
        genv: &'a [f32],
    }
    let mut st: Vec<St> = jobs
        .iter()
        .map(|j| {
            let db = j.alt > 0.0;
            let (f0, df) = if db { (std.secam_fob, std.secam_dfob) } else { (std.secam_for, std.secam_dfor) };
            let abs_line = frame * std.lines as u64 + j.i as u64;
            // the 0/0/180° line sequence is also reversed from one field to
            // the next (BT.470), i.e. in the second field of every frame
            let field_inv = std.field_of(j.i + 1) as u64;
            let ph = if (abs_line % 3 == 2) as u64 ^ field_inv == 1 { 0.5 } else { 0.0 };
            let genv: &[f32] = j.gate.map(|g| &gates[g].0[..]).unwrap_or(&[]);
            let d: &[f32] = if j.plane > 0 { &scs[j.pk].f[j.plane][..j.n] } else { &[] };
            St { f0, df, ph, z1: 0.0, d, ka: j.ka, genv }
        })
        .collect();
    SECAM_SCRATCH.with(|sc| {
        let mut sc = sc.borrow_mut();
        let (fv, pv) = &mut *sc;
        let nj = st.len();
        fv.resize(n * nj, 0.0);
        pv.resize(n * nj, 0.0);
        // (1) serial: LF pre-emphasis -> instantaneous frequency -> phase
        #[inline(always)]
        fn step(s: &mut St, k: usize, b0: f32, b1: f32, a1: f32, fs: f64) -> (f64, f64) {
            let dv = if k >= s.ka && k - s.ka < s.d.len() { s.d[k - s.ka] * s.genv[k] } else { 0.0 };
            let y = b0 * dv + s.z1;
            s.z1 = b1 * dv - a1 * y;
            let f = (s.f0 + s.df * y as f64).clamp(3.9e6, 4.756e6);
            s.ph += f / fs;
            (f, s.ph)
        }
        if nj == 2 {
            let (sa, sb) = st.split_at_mut(1);
            let (sa, sb) = (&mut sa[0], &mut sb[0]);
            let (fa, fb_) = fv.split_at_mut(n);
            let (pa, pb) = pv.split_at_mut(n);
            for j in 0..n {
                let k = k0 + j;
                let (f, p) = step(sa, k, b0, b1, a1, fs);
                let (g, q) = step(sb, k, b0, b1, a1, fs);
                fa[j] = f;
                pa[j] = p;
                fb_[j] = g;
                pb[j] = q;
            }
        } else {
            for (q, s) in st.iter_mut().enumerate() {
                for j in 0..n {
                    let (f, p) = step(s, k0 + j, b0, b1, a1, fs);
                    fv[q * n + j] = f;
                    pv[q * n + j] = p;
                }
            }
        }
        // (2) independent per sample, so vectorised: the carrier (into
        // the frequency buffer, no longer needed)
        for q in 0..nj {
            let (fvq, pvq) = (&mut fv[q * n..(q + 1) * n], &pv[q * n..(q + 1) * n]);
            for j in 0..n {
                fvq[j] = m0 * ntsc_base::dsp::cos_acc(2.0 * PI * pvq[j]);
            }
        }
        // (3) serial: the anti-bell filter (from the carrier's start), then
        // the burst / picture envelope (the subcarrier blanking)
        let ev = &env[k0..k1];
        let mut bq = vec![bell; nj];
        let out = |q: usize, j: usize, y: f32, pair: &mut [f32]| {
            pair[jobs[q].pk * spl + k0 + j] += ev[j] * y;
        };
        if nj == 2 {
            let (b0q, b1q) = bq.split_at_mut(1);
            let (ba, bb) = (&mut b0q[0], &mut b1q[0]);
            let (fa, fb_) = fv.split_at(n);
            for j in 0..n {
                let ya = ba.tick(fa[j] as f32);
                let yb = bb.tick(fb_[j] as f32);
                out(0, j, ya, pair);
                out(1, j, yb, pair);
            }
        } else {
            for (q, b) in bq.iter_mut().enumerate() {
                for j in 0..n {
                    let y = b.tick(fv[q * n + j] as f32);
                    out(q, j, y, pair);
                }
            }
        }
    });
}

thread_local! {
    /// secam_chroma_jobs's frequency / phase buffers (reused, no allocation per pair)
    static SECAM_SCRATCH: std::cell::RefCell<(Vec<f64>, Vec<f64>)> = const { std::cell::RefCell::new((Vec::new(), Vec::new())) };
}

/// Which field (0 = first in time, 1 = second) an output row belongs to.
/// 525-line: the first field's lines are the odd rows; 625-line: the even rows.
#[inline]
pub fn row_field(s525: bool, row: usize) -> usize {
    if s525 { 1 - (row % 2) } else { row % 2 }
}

fn nonzero_range(v: &[f32]) -> (usize, usize) {
    let a = v.iter().position(|&x| x.abs() > 1e-7).unwrap_or(0);
    let b = v.iter().rposition(|&x| x.abs() > 1e-7).map(|i| i + 1).unwrap_or(0);
    (a, b)
}

#[cfg(test)]
mod tests {
    use super::*;
    use ntsc_base::dsp::fir_mag;
    use ntsc_base::standard::System;

    /// A passed-on VBI line keeps its chroma as it stood to its own burst
    /// under this encoder's burst: a line received 270° (PAL, V-switch the
    /// other way) / 213° (NTSC) off the output line's subcarrier comes out
    /// with the same U, V against the output burst; a data line (no
    /// coherent chroma) and a line already in phase pass sample for sample.
    /// Before v0.8.98 the chroma kept the received phase (field-2 VIR 180°
    /// off after a TV's Composite out).
    #[test]
    fn passed_vbi_chroma_follows_the_new_burst() {
        for (sys, inph) in [(System::PalBG, false), (System::NtscM, false), (System::PalBG, true), (System::NtscM, true)] {
            let std = Standard::new(sys);
            let pal = std.color == ColorSystem::Pal;
            let mut e = Encoder::new(std.clone());
            let mut ep = encoder_params();
            for k in ["vits", "cc", "teletext", "wss"] {
                ep.set(k, 0.0);
            }
            let (frame, fs0) = (3u64, 3 * std.samples_per_frame() as u64);
            e.frame_index = frame;
            e.abs_sample = fs0;
            e.rebuild(&ep);
            let spl = std.spl;
            let step = std.fsc / std.fs;
            let tau = 2.0 * std::f64::consts::PI;
            let ph0 = |i: usize| std.sc_phase(fs0 + (i * spl) as u64);
            let table = std.line_table(frame % 2);
            let (u0, v0) = (0.10f64, 0.15f64);
            let kc = |t: f64| (std.lead as f64 + t * std.fs).round() as usize;
            let (ka, kb) = (kc(std.burst_start + 4e-6), kc(1.0 / std.fh - 6e-6));
            let mut rng = ntsc_base::dsp::Rng(12345);
            // lines 10…18 (bursts on all of them): a chroma bar received off
            // phase (`inph`: in phase); line 14 data (random 7 Mbit/s NRZ)
            let lines: Vec<usize> = (10..=18).collect();
            e.vbi_pass = vec![Vec::new(); std.lines + 1];
            for &l in &lines {
                assert!(table[l - 1].burst, "{sys:?} line {l} has no burst");
                let i = l - 1;
                let alt_out = if pal { std.pal_vswitch(frame, i) as f64 } else { 1.0 };
                let (dph, alt) = match l {
                    _ if inph => (0.0, alt_out),
                    _ if pal => (0.75, -alt_out),
                    _ => (213.0 / 360.0, 1.0),
                };
                let mut x = vec![0.0f32; spl];
                let mut bit = 0.0f32;
                for k in 0..spl {
                    let th = tau * (ph0(i) + dph + step * k as f64);
                    let a = std.burst_amp as f64;
                    let b = if pal { a * std::f64::consts::FRAC_1_SQRT_2 * (-th.sin() + alt * th.cos()) } else { -a * th.sin() };
                    x[k] = e.burst_env[k] * b as f32;
                    if (ka..kb).contains(&k) {
                        x[k] += if l == 14 {
                            if k % 4 == 0 {
                                bit = if rng.uniform() < 0.5 { 0.0 } else { 0.4 };
                            }
                            bit
                        } else {
                            (0.3 + u0 * th.sin() + alt * v0 * th.cos()) as f32
                        };
                    }
                }
                e.vbi_pass[l] = x;
            }
            let orig = e.vbi_pass.clone();
            let mut out = vec![0.0f32; std.samples_per_frame()];
            e.encode_slices(EncSrc::Raster([&[], &[], &[]]), &mut out, None, &ep);
            for &l in &lines {
                let i = l - 1;
                let line = &out[i * spl..(i + 1) * spl];
                // (the splice starts after the burst: compare from there)
                let k0 = kc(std.burst_start + std.burst_cycles / std.fsc + 0.8e-6);
                if l == 14 || inph {
                    for k in k0..kc(1.0 / std.fh - 2e-6) {
                        assert!((line[k] - orig[l][k]).abs() < 1e-6, "{sys:?} line {l} touched at {k}");
                    }
                    continue;
                }
                // U, V of the bar's middle against the output line's burst
                let alt_out = if pal { std.pal_vswitch(frame, i) as f64 } else { 1.0 };
                let (mut wr, mut wi, mut n) = (0.0f64, 0.0f64, 0.0f64);
                for k in ka + 60..kb - 60 {
                    let th = tau * (ph0(i) + step * k as f64);
                    wr += line[k] as f64 * th.sin();
                    wi += line[k] as f64 * th.cos();
                    n += 1.0;
                }
                let (u, v) = (2.0 * wr / n, 2.0 * wi / n / alt_out);
                assert!((u - u0).abs() < 0.006 && (v - v0).abs() < 0.006, "{sys:?} line {l}: U {u:.4} V {v:.4}");
            }
        }
    }

    fn db(h: &[f32], f: f64, std: &Standard) -> f64 {
        20.0 * fir_mag(h, f, std.fs).log10()
    }

    /// The colour-difference pre-filters meet FCC 73.682(a)(20)(iii) (NTSC
    /// I/Q) and BT.470 (PAL U/V, SECAM Dr/Db) — before v0.8.93 they were
    /// 6 dB down at the nominal band edges.
    #[test]
    fn chroma_prefilters_meet_the_standards() {
        let n = Standard::new(System::NtscM);
        let (i, q) = chroma_firs(&n);
        assert!(db(&i, 1.3e6, &n) > -2.0 && db(&i, 3.6e6, &n) <= -20.0, "I");
        assert!(db(&q, 0.4e6, &n) > -2.0 && db(&q, 0.5e6, &n) > -6.0 && db(&q, 0.6e6, &n) <= -6.0, "Q");
        for sys in [System::PalBG, System::PalI, System::SecamL] {
            let s = Standard::new(sys);
            let (u, v) = chroma_firs(&s);
            for h in [&u, &v] {
                assert!(db(h, 1.3e6, &s) > -3.0, "{sys:?} 1.3 MHz: {}", db(h, 1.3e6, &s));
                assert!(db(h, 3.5e6, &s) <= -30.0 && db(h, 4.0e6, &s) <= -20.0, "{sys:?} stop band");
            }
        }
        let m = Standard::new(System::PalM);
        let (u, _) = chroma_firs(&m);
        assert!(db(&u, 1.3e6, &m) > -2.0 && db(&u, 3.6e6, &m) <= -20.0, "PAL-M");
    }
}
