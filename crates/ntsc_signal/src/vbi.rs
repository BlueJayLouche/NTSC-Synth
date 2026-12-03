//! Vertical-blanking-interval data: VITS/ITS test signals, EIA-608 closed
//! captions, Teletext, WSS — generator side, plus a closed-caption decoder.
//!
//! Everything is added on top of blanking (0 V) after the burst and before
//! the front porch. Waveforms are built once per standard into templates
//! (band-limited: raised-cosine edges / sin² pulses / Nyquist-shaped data),
//! so the per-line work is only a few additions (a few µs per line).
//!
//! * 525-line: NTC-7 composite (lines 17/280), NTC-7 combination (18/281),
//!   EIA-608 captions on line 21 (field 1; field-2 line 284 carries nulls).
//! * 625-line: ITU-R BT.473 ITS (17, 18, 330, 331), WST teletext on lines
//!   7–22 / 320–335 (minus the ITS lines), WSS on line 23 via [`render_wss`].
//! * Optional: VITC time code (525: 14, 16 / 277, 279; 625: 19, 21 /
//!   332, 334) and Macrovision-style copy protection (AGC pulses on
//!   525: 10–13 / 273–276, 625: 9–12 / 322–325; colorstripe and end-of-field
//!   back-porch pulses on picture lines). On 625-line systems teletext
//!   gives up the lines taken by VITC / AGC pulses ([`ttx_reserved`]).
//!
//! Receiver side: [`CcDecoder`] (captions) and [`VbiMonitor`] (VITC reader,
//! teletext packet statistics, CC reception state → [`VbiStatus`]).

mod cc;
pub mod copyprot;
mod monitor;
mod teletext;
mod vitc;
mod vits;
mod wss;

pub use cc::CcDecoder;
pub use copyprot::CpMode;
pub use monitor::{VbiMonitor, VbiStatus};

use ntsc_base::standard::{ColorSystem, Scan, Standard};
use std::sync::{Arc, OnceLock, RwLock};

#[derive(Clone, Debug, Default)]
pub struct VbiSettings {
    pub vits: bool,
    pub cc: bool,
    pub teletext: bool,
    pub wss: bool,
    pub cc_text: String,
    /// VITC time code on the VITC lines.
    pub vitc: bool,
    /// VIR on NTSC lines 19 / 282.
    pub vir: bool,
    /// Copy-protection mode (AGC pulses / + colorstripe).
    pub cp: CpMode,
    /// AGC-pulse level this frame, in units of (white − blanking)
    /// (see [`copyprot::agc_level`]).
    pub cp_level: f32,
    /// End-of-field back-porch pulses (with `cp` on).
    pub cp_bpp: bool,
}

/// Per-standard precomputed waveforms.
pub struct Templates {
    key: Key,
    vits: Vec<vits::VitsLine>,
    vir: Vec<vits::VitsLine>,
    cc: Option<cc::CcTmpl>,
    ttx: Option<teletext::TtxTmpl>,
    wss: Option<wss::WssTmpl>,
    vitc: vitc::VitcTmpl,
    cp: copyprot::CpTmpl,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
struct Key {
    system: ntsc_base::standard::System,
    spl: usize,
    lead: usize,
    fs: u64,
    white: u32,
    /// The encoder's sync / blanking rise times (its `sync_rise` knob) shape
    /// the templates too.
    rise: (u64, u64),
}

impl Key {
    fn of(std: &Standard) -> Self {
        Key { system: std.system, spl: std.spl, lead: std.lead, fs: std.fs.to_bits(), white: std.v_white.to_bits(), rise: (std.sync_rise.to_bits(), std.blank_rise.to_bits()) }
    }
}

impl Templates {
    fn build(std: &Standard) -> Self {
        let l525 = std.scan == Scan::L525;
        Templates {
            key: Key::of(std),
            vits: vits::build(std),
            vir: vits::build_vir(std),
            cc: l525.then(|| cc::CcTmpl::build(std)),
            ttx: (!l525).then(|| teletext::TtxTmpl::build(std)),
            wss: (!l525).then(|| wss::WssTmpl::build(std)),
            vitc: vitc::VitcTmpl::build(std),
            cp: copyprot::CpTmpl::build(std),
        }
    }
}

fn templates(std: &Standard) -> Arc<Templates> {
    static CACHE: OnceLock<RwLock<Vec<Arc<Templates>>>> = OnceLock::new();
    let key = Key::of(std);
    let c = CACHE.get_or_init(Default::default);
    if let Some(t) = c.read().unwrap().iter().find(|t| t.key == key) {
        return t.clone();
    }
    let t = Arc::new(Templates::build(std));
    let mut w = c.write().unwrap();
    if let Some(t) = w.iter().find(|t| t.key == key) {
        return t.clone();
    }
    // (bounded: sweeping the encoder's rise-time knob makes a new key per value)
    if w.len() >= 8 {
        w.remove(0);
    }
    w.push(t.clone());
    t
}

/// Add VBI content to a blanking line (a line that carries no picture).
/// `line` holds spl samples with 0H at sample `std.lead`; it already
/// contains sync pulses (and burst where applicable). `sc_phase0` is the
/// subcarrier phase in cycles at sample 0, `sc_step` cycles per sample.
/// `line_no` is 1-based within the frame, `frame` the frame counter.
pub fn render_line(
    std: &Standard,
    cfg: &VbiSettings,
    frame: u64,
    line_no: usize,
    line: &mut [f32],
    sc_phase0: f64,
    sc_step: f64,
) {
    render_line_split(std, cfg, frame, line_no, line, None, sc_phase0, sc_step);
}

/// `render_line` with the test signals' chroma added to `chroma` instead of
/// `line` (when given): the S-Video encoder puts it on the C wire. Returns
/// the sample range written to `chroma`.
#[allow(clippy::too_many_arguments)]
pub fn render_line_split(
    std: &Standard,
    cfg: &VbiSettings,
    frame: u64,
    line_no: usize,
    line: &mut [f32],
    chroma: Option<&mut [f32]>,
    sc_phase0: f64,
    sc_step: f64,
) -> (usize, usize) {
    let cp_on = cfg.cp != CpMode::Off;
    if !(cfg.vits || cfg.cc || cfg.teletext || cfg.vitc || cfg.vir || cp_on) || line.len() < std.spl {
        return (0, 0);
    }
    let t = templates(std);
    if cfg.vits {
        if let Some(v) = t.vits.iter().find(|v| v.line_no == line_no) {
            let alt = if std.color == ColorSystem::Pal { std.pal_vswitch(frame, line_no - 1) } else { 1.0 };
            return v.apply(line, chroma, sc_phase0, sc_step, alt);
        }
    }
    if cfg.vir && !(cp_on && copyprot::is_agc_line(std, line_no)) {
        if let Some(v) = t.vir.iter().find(|v| v.line_no == line_no) {
            return v.apply(line, chroma, sc_phase0, sc_step, 1.0);
        }
    }
    if cp_on && copyprot::is_agc_line(std, line_no) {
        t.cp.render_agc(std, line, cfg.cp_level);
        return (0, 0);
    }
    if cfg.vitc && vitc::is_vitc_line(std, line_no) {
        t.vitc.render(std, frame, line_no, line);
        return (0, 0);
    }
    match std.scan {
        Scan::L525 => {
            if cfg.cc && (line_no == 21 || line_no == 284) {
                if let Some(c) = &t.cc {
                    let pair = if line_no == 21 { cc::pair_for_frame(&cfg.cc_text, frame) } else { (0x80, 0x80) };
                    c.render(line, pair);
                }
            }
        }
        Scan::L625 => {
            if cfg.teletext {
                if let Some(tt) = &t.ttx {
                    tt.render(std, cfg, frame, line_no, line);
                }
            }
        }
    }
    (0, 0)
}

/// WSS (ETSI EN 300 294) for 625-line line 23, "4:3 full format". Adds the
/// waveform (11.0 µs .. 38.4 µs after 0H) to `line`; the encoder calls it
/// for line 23 (whose picture must then start after ~38.5 µs).
pub fn render_wss(std: &Standard, cfg: &VbiSettings, line: &mut [f32]) {
    if !cfg.wss || std.scan != Scan::L625 || line.len() < std.spl {
        return;
    }
    if let Some(w) = &templates(std).wss {
        w.render(line);
    }
}

/// End-of-field back-porch pulses (copy protection, option `cp_bpp`):
/// call for every line; acts only on the designated picture lines.
pub fn render_cp_porch(std: &Standard, cfg: &VbiSettings, line_no: usize, line: &mut [f32]) {
    if cfg.cp == CpMode::Off || !cfg.cp_bpp || line.len() < std.spl || !copyprot::is_bpp_line(std, line_no) {
        return;
    }
    templates(std).cp.render_bpp(line);
}

/// Does picture line `line_no` carry a colorstripe burst (NTSC only)?
pub fn colorstripe_line(std: &Standard, cfg: &VbiSettings, line_no: usize) -> bool {
    copyprot::colorstripe_line(std, cfg.cp, line_no)
}

/// The per-standard VBI templates (the encoder fetches them once per frame
/// for the colorstripe burst sign, [`Templates::cs_sign`]).
pub fn templates_for(std: &Standard) -> Arc<Templates> {
    templates(std)
}

impl Templates {
    /// Colorstripe burst sign per sample (+1 … −1), see `CpTmpl::cs_sign`.
    pub fn cs_sign(&self) -> &[f32] {
        &self.cp.cs_sign
    }
}

/// Lines teletext must leave free for other services (625-line): ITS
/// (when on), copy-protection AGC lines, VITC lines.
pub(crate) fn ttx_reserved(std: &Standard, cfg: &VbiSettings, l: usize) -> bool {
    (cfg.vits && matches!(l, 17 | 18 | 330 | 331))
        || (cfg.cp != CpMode::Off && copyprot::is_agc_line(std, l))
        || (cfg.vitc && vitc::is_vitc_line(std, l))
}

// ---------------------------------------------------------------------------
// shared helpers

/// Times (s, relative to 0H) of every sample of a line.
fn sample_times(std: &Standard) -> Vec<f64> {
    (0..std.spl).map(|k| std.t_of(k as f64)).collect()
}

/// Index range [a, b) of |v| > eps.
fn nz_range(v: &[f32]) -> (usize, usize) {
    let a = v.iter().position(|&x| x.abs() > 1e-7).unwrap_or(0);
    let b = v.iter().rposition(|&x| x.abs() > 1e-7).map(|i| i + 1).unwrap_or(0);
    (a, b.max(a))
}

/// A short sampled pulse: `vals` added at `line[k0..]`.
#[derive(Clone)]
struct Pulse {
    k0: usize,
    vals: Vec<f32>,
}

impl Pulse {
    /// Trim a full-line waveform to its non-zero support.
    fn from_line(v: &[f32]) -> Self {
        let (a, b) = nz_range(v);
        Pulse { k0: a, vals: v[a..b].to_vec() }
    }
    #[inline]
    fn add_to(&self, line: &mut [f32]) {
        let n = self.vals.len().min(line.len().saturating_sub(self.k0));
        for (d, s) in line[self.k0..self.k0 + n].iter_mut().zip(&self.vals[..n]) {
            *d += *s;
        }
    }
    #[inline]
    fn add_scaled(&self, line: &mut [f32], g: f32) {
        let n = self.vals.len().min(line.len().saturating_sub(self.k0));
        for (d, s) in line[self.k0..self.k0 + n].iter_mut().zip(&self.vals[..n]) {
            *d += g * *s;
        }
    }
}

/// Odd parity in bit 7 (EIA-608 and teletext characters).
#[inline]
fn odd_parity(c: u8) -> u8 {
    let c = c & 0x7F;
    if c.count_ones().is_multiple_of(2) { c | 0x80 } else { c }
}

#[cfg(test)]
mod tests {
    use super::*;
    use ntsc_base::standard::System;

    #[test]
    fn hamming_8_4_table() {
        let want = [0x15, 0x02, 0x49, 0x5E, 0x64, 0x73, 0x38, 0x2F, 0xD0, 0xC7, 0x8C, 0x9B, 0xA1, 0xB6, 0xFD, 0xEA];
        for (d, &w) in want.iter().enumerate() {
            assert_eq!(teletext::ham84(d as u8), w, "nibble {d}");
        }
    }

    #[test]
    fn teletext_slots() {
        let its = |l: usize| matches!(l, 17 | 18 | 330 | 331);
        let none = |_: usize| false;
        assert_eq!(teletext::slot_of(7, &its), Some((0, 0, 14)));
        assert_eq!(teletext::slot_of(17, &its), None);
        assert_eq!(teletext::slot_of(19, &its), Some((0, 10, 14)));
        assert_eq!(teletext::slot_of(335, &none), Some((1, 15, 16)));
        assert_eq!(teletext::slot_of(23, &none), None);
        // with copy protection + VITC: 4 AGC + 2 VITC + 2 ITS lines given up
        let std = Standard::new(System::PalBG);
        let cfg = VbiSettings { vits: true, teletext: true, vitc: true, cp: CpMode::Agc, ..Default::default() };
        let skip = |l: usize| ttx_reserved(&std, &cfg, l);
        assert_eq!(teletext::slot_of(9, &skip), None);
        assert_eq!(teletext::slot_of(19, &skip), None);
        assert_eq!(teletext::slot_of(13, &skip), Some((0, 2, 8)));
    }

    #[test]
    fn wss_layout() {
        let e = wss::elements(&wss::DATA_4_3);
        assert_eq!(e.len(), 137);
        let std = Standard::new(System::PalBG);
        let cfg = VbiSettings { wss: true, ..Default::default() };
        let mut line = vec![0f32; std.spl];
        render_wss(&std, &cfg, &mut line);
        let k0 = line.iter().position(|&v| v > 0.25).unwrap();
        let k1 = line.iter().rposition(|&v| v > 0.25).unwrap();
        let (t0, t1) = (std.t_of(k0 as f64), std.t_of(k1 as f64));
        assert!((t0 - 11.0e-6).abs() < 0.1e-6, "start {t0}");
        assert!((t1 - 38.4e-6).abs() < 0.3e-6, "end {t1}");
        let peak = line.iter().cloned().fold(0.0, f32::max);
        assert!((peak - 0.5).abs() < 0.02, "peak {peak}");
    }

    /// Per-line cost of the VBI renderer (printed; `--nocapture`).
    #[test]
    fn per_line_cost() {
        for sys in [System::NtscM, System::PalBG] {
            let std = Standard::new(sys);
            let cfg = VbiSettings {
                vits: true,
                cc: true,
                teletext: true,
                wss: true,
                cc_text: "TIMING TEST".into(),
                vitc: true,
                vir: false,
                cp: CpMode::Agc,
                cp_level: 1.0,
                cp_bpp: false,
            };
            let mut line = vec![0f32; std.spl];
            let lines: Vec<usize> = (7..=22).chain(320..=335).chain([10, 11, 273, 274, 280, 281, 284]).collect();
            render_line(&std, &cfg, 0, 17, &mut line, 0.0, 0.25); // build templates
            let t = std::time::Instant::now();
            let n = 200;
            for f in 0..n {
                for &l in &lines {
                    render_line(&std, &cfg, f, l, &mut line, 0.1, 0.2);
                }
            }
            let us = t.elapsed().as_secs_f64() * 1e6 / (n as f64 * lines.len() as f64);
            println!("{}: {us:.2} µs/line", std.name);
            assert!(us < 50.0);
        }
    }
}
