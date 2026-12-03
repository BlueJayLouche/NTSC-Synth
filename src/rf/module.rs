//! The RF module ("rf_field", *RF field (radio waves)*; the design's id "rf" is the RF link
//! device's, Analog devices; design D4, phase P3: the CPU
//! reference tracer). A true 2D top-down radio world (owner I.1): TX antennas fed by the
//! built-in modulators (Video 1–4 / Audio 1–4: the SDR's transmitters, `rf_tx`) or by band
//! cables (Band in 1–4), RX probes anywhere, each into one of the four Probe band outputs
//! (owner I.10), which carry the field's band in absolute power (√mW, `patch::band`) to an
//! SDR's Band in (its front end maps dBm to dBFS).
//!
//! Per frame (engine thread): the feeds are modulated / aligned to this module's band (`start`,
//! `rate`: the SDR's keys and meaning, so the band cable's label reads them), convolved with the
//! newest channel set (`conv`, crossfading over a frame when it changed) and written to the
//! patched probe jacks with the environmental noise. The channel comes from a worker thread
//! (`worker`) that re-traces whenever the scene (node data, `scene_json`) or a setting it
//! depends on changes; `process()` never waits for it (except in synchronous mode).

use super::channel::{Band, TimeLimit};
use super::conv::{Conv, GcJob, GpuConv};
use super::heatmap::{self, HeatJob, HeatShared, ImgSet, HM_Q, HM_SRC};
use super::scene_json::{Data, SceneJ};
use super::trace_cpu::TraceParams;
use super::worker::{self, ChannelSet, Job, Shared, ENV_CHOICES, N_FEEDS, N_OUT};
use crate::patch::band::{self, Aa, Aligned};
use crate::patch::modules::rf_tx::{self, AOut, AudioTx, VOut, VideoTx};
use crate::patch::modules::sdr::{amp, cis64, group, key, label, scratch, sig_to_audio_fast, Osc, CH, EMPH, R_CHOICES, SB, SCR_A, TX_A_MODES, TX_V_MODES};
use crate::patch::modules::desc;
use crate::patch::{band_port, port, Category, Desc, Io, Module, Port, Viz};
use crate::stage::{Param, ParamSet};
use crate::standard::Standard;
use rayon::prelude::*;
use rustfft::num_complex::Complex32 as C;
use std::sync::Arc;

/// Video / sound modulators and band inputs.
pub const NV: usize = 4;
pub const NA: usize = 4;
pub const NB: usize = 4;

const INS: [Port; NV + NA + NB] = [
    port("v1", "Video 1"),
    port("v2", "Video 2"),
    port("v3", "Video 3"),
    port("v4", "Video 4"),
    port("a1", "Audio 1"),
    port("a2", "Audio 2"),
    port("a3", "Audio 3"),
    port("a4", "Audio 4"),
    band_port("b1", "Band in 1"),
    band_port("b2", "Band in 2"),
    band_port("b3", "Band in 3"),
    band_port("b4", "Band in 4"),
];
const OUTS: [Port; N_OUT] = [band_port("p1", "Probe 1"), band_port("p2", "Probe 2"), band_port("p3", "Probe 3"), band_port("p4", "Probe 4")];

/// `v{i}_snd` choices (the face shows them too).
pub const SND: &[&str] = &["None", "Audio 1", "Audio 2", "Audio 3", "Audio 4"];
pub const TRACERS: &[&str] = &["Auto", "GPU ray query", "GPU compute", "CPU reference"];
/// (P7) `hm_range` choices (appended only).
pub const HM_RANGE: &[&str] = &["Fixed (bottom / top levels)", "Auto (follows the field)"];
/// (P7) `conv` choices (appended only).
pub const CONVS: &[&str] = &["Auto", "CPU", "GPU (one frame later)"];
/// (P7) Defaults decided by measurement (DECISIONS 271–276).
pub const DEPTH_DB: f32 = 40.0;
pub const PRE_TAPS: usize = super::channel::PRE_DEFAULT;
pub const TRANS_DEF: i32 = 16;
pub const SIZES: &[&str] = &["Small", "Medium", "Large", "Huge"];

/// Face size (w, h) per `size` choice.
pub fn face_size(size: usize) -> [f32; 2] {
    [[420.0, 260.0], [600.0, 360.0], [820.0, 500.0], [1100.0, 680.0]][size.min(3)]
}

/// (P6, owner I.8) The face's size: `face_w` × `face_h` when the face was resized with its
/// handle (saved with the patch), else the `size` choice's.
pub fn face_size_of(p: &ParamSet) -> [f32; 2] {
    let (w, h) = (p.get("face_w"), p.get("face_h"));
    if w > 0.0 && h > 0.0 {
        [w.clamp(FACE_MIN[0], FACE_MAX[0]), h.clamp(FACE_MIN[1], FACE_MAX[1])]
    } else {
        face_size(p.idx("size"))
    }
}
/// Resize limits of the face (patch units).
pub const FACE_MIN: [f32; 2] = [420.0, 260.0];
pub const FACE_MAX: [f32; 2] = [2400.0, 1600.0];

/// (P6, design C7) Quality while dragging lasts this long after the last drag edit (s): full
/// quality follows about 0.3 s after the release.
pub const DRAG_HOLD_S: f64 = 0.3;

/// (P6, design C7) The tracer settings while dragging, at quality `q` (`drag_q`, 0.05–1): rays
/// × q (in powers of two: 0.25 = rays / 4), the trees' depth ≤ 3: reflections ≤ 3 (GPU and CPU
/// limits alike) and wall transmissions ≤ 2 (transmissions dominate a building's cost: the
/// office floor's drag update 0.68 → 0.20 s on one tracer thread). The heatmap takes √q of its
/// cells across (q of the cells: half resolution at 0.25) and q of its CPU time budget. Returns
/// false when nothing is reduced (q = 1).
pub fn drag_reduce(tp: &mut TraceParams, cpu_rays_log2: &mut u32, cpu_refl: &mut u32, q: f64) -> bool {
    if !(q < 1.0) {
        return false;
    }
    let d = (-q.max(1e-3).log2()).round().max(0.0) as u32;
    tp.rays_log2 = tp.rays_log2.saturating_sub(d).max(8);
    tp.diff_rays_log2 = tp.diff_rays_log2.saturating_sub(d).max(6);
    tp.po_rays_log2 = tp.po_rays_log2.saturating_sub(d).max(6);
    *cpu_rays_log2 = cpu_rays_log2.saturating_sub(d).max(8);
    tp.max_refl = tp.max_refl.min(3);
    tp.max_trans = tp.max_trans.min(2);
    *cpu_refl = (*cpu_refl).min(3);
    true
}

/// (v0.8.136) A band cable's mean power (mW: the band carries √mW) and its power spectrum on the
/// overlay's grid (`worker::OV_H` bins from the band's lower edge: bin i at f_lo + i·fs/OV_H,
/// mW per bin): the mean over every 7th sample, and Hann-windowed FFTs of 32 segments spread
/// over the frame (a tone's power lands in its bin and the two beside it, summing to the tone's).
fn band_spectrum(x: &[C], fft: &dyn rustfft::Fft<f32>) -> (f64, Vec<f32>) {
    let n = worker::OV_H;
    let (s, c) = x.iter().step_by(7).fold((0.0f64, 0usize), |(s, c), v| (s + v.norm_sqr() as f64, c + 1));
    let p = if c > 0 { s / c as f64 } else { 0.0 };
    let mut spec = vec![0.0f32; n];
    if x.len() < n {
        return (p, spec);
    }
    let w: Vec<f32> = (0..n).map(|i| 0.5 - 0.5 * (std::f32::consts::TAU * i as f32 / n as f32).cos()).collect();
    let w2: f32 = w.iter().map(|v| v * v).sum();
    const SEG: usize = 32;
    let step = (x.len() - n) / (SEG - 1);
    let mut buf = vec![C::new(0.0, 0.0); n];
    let mut scr = vec![C::new(0.0, 0.0); fft.get_inplace_scratch_len()];
    for g in 0..SEG {
        let at = g * step;
        buf.iter_mut().zip(&x[at..at + n]).zip(&w).for_each(|((b, v), w)| *b = *v * *w);
        fft.process_with_scratch(&mut buf, &mut scr);
        for (j, v) in buf.iter().enumerate() {
            // (FFT bin j → the overlay's bin from the lower edge)
            spec[(j + n / 2) % n] += v.norm_sqr() / (n as f32 * w2 * SEG as f32);
        }
    }
    (p, spec)
}

/// What the face shows (`Viz::Values` layout).
pub mod vals {
    /// 0 no channel yet (tracing), 1 running
    pub const STATE: usize = 0;
    pub const PATHS: usize = 1;
    pub const MS_TRACE: usize = 2;
    pub const MS_CHANNEL: usize = 3;
    pub const TXS: usize = 4;
    pub const PROBES: usize = 5;
    pub const DROPPED: usize = 6;
    /// the worker is computing a newer channel
    pub const BUSY: usize = 7;
    /// this module's process() time, ms per frame
    pub const MS_FRAME: usize = 8;
    pub const WARNINGS: usize = 9;
    /// probe jack k: output power (dBm, −999 = unpatched / silent) at 10 + k, noise power at 14 + k
    pub const OUT_DBM: usize = 10;
    pub const NOISE_DBM: usize = 14;
    /// (P4) the tracer that made the channel (`gpu::Backend::code`: 0 CPU, 1 GPU ray query,
    /// 2 GPU compute), 1 if that was a fallback from the chosen one, 1 if the GPU made H
    pub const BACKEND: usize = 18;
    pub const FALLBACK: usize = 19;
    pub const GPU_H: usize = 20;
    /// (P5) the heatmap is on; its worker is computing
    pub const HM: usize = 21;
    pub const HM_BUSY: usize = 22;
    /// (P5b) the band's top frequency, MHz (the face draws reflectors with the facets the tracer
    /// uses: their default count follows λ/16 there)
    pub const F_TOP_MHZ: usize = 23;
    /// (P6) the channel in use was traced at the reduced quality while dragging (design C7); the
    /// module is dragging now; a GPU device is being created; the tracer workers' share of the
    /// machine (%, busy time × the tracer pool's threads / cores, ~1 s); the heatmap frequency
    /// (MHz, RF: the measure tool's λ)
    pub const REDUCED: usize = 24;
    pub const DRAGGING: usize = 25;
    pub const GPU_STARTING: usize = 26;
    pub const TRACER_PCT: usize = 27;
    pub const HM_F_MHZ: usize = 28;
    /// bit f set: feed f (0–3 video, 4–7 sound, 8–11 band) has its input patched (a TX on an
    /// unpatched feed radiates nothing)
    pub const FEEDS_ON: usize = 29;
    /// (P7) the budget's reduction level of the channel in use and of the heatmap shown (0 =
    /// full quality); the RF module's measured share of the machine (%: every RF field module,
    /// tracer pool + engine side), its cap, the engine side's part, the GPU duty (%), the
    /// convolution on the GPU (1), the CPU time of the last channel job (ms)
    pub const GOV: usize = 30;
    pub const HM_GOV: usize = 31;
    pub const RF_PCT: usize = 32;
    pub const CAP_PCT: usize = 33;
    pub const ENG_PCT: usize = 34;
    pub const GPU_PCT: usize = 35;
    pub const CONV_GPU: usize = 36;
    pub const JOB_CPU_MS: usize = 37;
    /// (P8) a channel / heatmap job failed or was abandoned by the watchdog within the last
    /// minute (1 failed, 2 abandoned: the worker was replaced); the message is in the log
    pub const FAULT: usize = 38;
    /// (v0.8.136) band cable k (Band in 1–4): its mean power (dBm; −999 not read: unpatched, or in
    /// another band with no probe needing it; `BAND_SILENT`: patched, silent) at 39 + k,
    /// and its power spectrum at `BAND_SPEC + k·OV_H` (mW per overlay bin, the overlay's
    /// frequency order: `Overlay::f_lo` + i·fs/OV_H; sums to the mean power): the probe chips
    /// weigh it with each band-fed pair's |H|², the TX inspector shows what it radiates
    pub const BAND_DBM: usize = 39;
    /// a band cable patched and read, but silent (no power at all)
    pub const BAND_SILENT: f32 = -998.0;
    pub const BAND_SPEC: usize = 43;
    pub const LEN: usize = BAND_SPEC + 4 * crate::rf::worker::OV_H;
}

pub struct Rf {
    d: Desc,
    p: ParamSet,
    std: Option<Standard>,
    r: usize,
    vtx: Vec<VideoTx>,
    atx: Vec<AudioTx>,
    a_hp: Vec<(f32, f32)>,
    align: Vec<band::Align>,
    al_buf: Vec<Vec<C>>,
    /// band feeds: residual rotation phase (cycles)
    ph_rot: [f64; NB],
    feed_buf: Vec<Vec<C>>,
    scene: Arc<SceneJ>,
    scene_ver: u64,
    data_err: Option<String>,
    shared: Arc<Shared>,
    spawned: bool,
    version: u64,
    sent_key: u64,
    cur: Option<Arc<ChannelSet>>,
    conv: Conv,
    viz: Option<Viz>,
    /// (P5) the heatmap worker, the key of the last heatmap job, the last image handed out
    heat: Arc<HeatShared>,
    heat_spawned: bool,
    heat_version: u64,
    heat_key: u64,
    map_ver: u64,
    /// (P6) the scene's drag mark (`Data::drag_t`), the overlay handed out last, the tracer CPU
    /// estimate (time, busy µs at its start, the last value)
    drag_t: f64,
    ov_ver: u64,
    /// (P7) the reduction level of the last heatmap handed out; the convolution runs on the GPU
    hm_gov: u32,
    conv_gpu: bool,
    /// (P7) the GPU convolution (one frame later) while in use, `conv` Auto's measurements, the
    /// frame counter, a note for the inspector
    gconv: Option<GpuConv>,
    auto: ConvAuto,
    frame_no: u64,
    conv_note: Option<String>,
    /// (P7, tests) run as in the app whatever the process-wide synchronous mode says
    force_async: bool,
    /// (v0.8.136) the band cables' power spectra (overlay bins, mW, smoothed over frames) and
    /// mean powers (dBm) for the face (`vals::BAND_SPEC`, `vals::BAND_DBM`), the FFT they use
    band_spec: Vec<Vec<f32>>,
    band_dbm: [f32; NB],
    spec_fft: Option<Arc<dyn rustfft::Fft<f32>>>,
}

/// (P7) `conv` Auto (owner I.5: the CPU by default, the GPU when the CPU nears the cap): the
/// CPU convolution's share of the machine (EMA over ~1 s), frames it has been above half the
/// cap, its cost before a switch (ns per frame), no new switch before `hold`.
#[derive(Default)]
struct ConvAuto {
    share: f64,
    over: u32,
    cpu_ns: f64,
    hold: Option<std::time::Instant>,
}

impl Rf {
    pub fn new(_std: &Standard) -> Self {
        let mut ps = vec![
            Param::float("start", "Band start", 0.0, 3000.0, 54.0, "MHz").in_group("Band"),
            Param::choice("rate", "Band width (CPU)", &["×2 video rate (28.6 MHz NTSC / 35.5 MHz PAL)", "×3 (43 / 53 MHz)", "×4 (57 / 71 MHz)"], 1).in_group("Band"),
            Param::choice("size", "Display size", SIZES, 1).in_group("Display"),
        ];
        // the built-in modulators: the SDR's keys and ranges (design D3); the level is the
        // modulator's relative to its TX antenna's power (0 dB = full power: the sync tip of a
        // negative-AM TV signal is the TX power)
        let vdef = [1.25f32, 13.25, 23.25, 7.25];
        for i in 1..=NV {
            let g = group(&format!("Video TX {i}"));
            ps.push(Param::float(key("v", i, "f"), label(format!("V{i} vision carrier")), 0.0, 72.0, vdef[i - 1], "MHz").in_group(g));
            ps.push(Param::choice(key("v", i, "mod"), label(format!("V{i} modulation")), TX_V_MODES, 0).in_group(g));
            ps.push(Param::float(key("v", i, "db"), label(format!("V{i} level (re TX power)")), -120.0, 0.0, 0.0, "dB").in_group(g));
            ps.push(Param::float(key("v", i, "dev"), label(format!("V{i} FM deviation")), 0.5, 12.0, 4.0, "MHz").in_group(g));
            ps.push(Param::choice(key("v", i, "snd"), label(format!("V{i} sound from")), SND, 0).in_group(g));
            ps.push(Param::float(key("v", i, "snd_db"), label(format!("V{i} sound level")), -40.0, 0.0, -10.0, "dB").in_group(g));
        }
        let adef = [18.3f32, 18.9, 19.5, 20.1];
        for j in 1..=NA {
            let g = group(&format!("Audio TX {j}"));
            ps.push(Param::float(key("a", j, "f"), label(format!("A{j} frequency")), 0.0, 72.0, adef[j - 1], "MHz").in_group(g));
            ps.push(Param::choice(key("a", j, "mod"), label(format!("A{j} modulation")), TX_A_MODES, 0).in_group(g));
            ps.push(Param::float(key("a", j, "db"), label(format!("A{j} level (re TX power)")), -120.0, 0.0, 0.0, "dB").in_group(g));
            ps.push(Param::float(key("a", j, "dev"), label(format!("A{j} FM deviation")), 0.5, 150.0, 75.0, "kHz").in_group(g));
            ps.push(Param::float(key("a", j, "depth"), label(format!("A{j} AM depth")), 0.0, 1.0, 0.8, "").in_group(g));
            ps.push(Param::choice(key("a", j, "emph"), label(format!("A{j} pre-emphasis (FM)")), EMPH, 2).in_group(g));
        }
        ps.extend([
            // tracer (design E2, P4): Auto = GPU ray query if the device offers it and its
            // self-test passed, else the GPU compute grid, else the CPU reference (`rf::gpu`);
            // a forced GPU backend falls back the same way. Choice order kept from P3.
            Param::choice("tracer", "Tracer", TRACERS, 0).in_group("Tracer"),
            Param::int("rays_log2", "Rays per TX (log2, GPU)", 10, 20, 16).in_group("Tracer"),
            Param::int("refl", "Reflections (most per path)", 0, 16, 6).in_group("Tracer"),
            // (P7) the count is a safety cap now; the depth limit (`depth_db`) ends paths by their
            // loss (range 0–8 extended to 16, default 4 → 16: DECISIONS 271)
            Param::int("trans", "Wall transmissions (most per path)", 0, 16, TRANS_DEF).in_group("Tracer"),
            Param::int("diff", "Diffraction order", 0, 2, 1).in_group("Tracer"),
            Param::int("diff_rays_log2", "Rays per diffracting edge (log2)", 8, 14, 11).in_group("Tracer"),
            Param::float("cutoff", "Path amplitude cutoff", -160.0, -60.0, -120.0, "dB").in_group("Tracer"),
            Param::float("ir_us", "Max delay spread (impulse response)", 1.0, 100.0, 20.0, "µs").in_group("Tracer"),
            // the CPU reference's own limits (design D6.4: rays capped to keep the update
            // within C7's 3 s on a quarter of the machine)
            Param::int("cpu_rays_log2", "CPU tracer: rays per TX (log2)", 8, 16, 12).in_group("Tracer"),
            Param::int("cpu_refl", "CPU tracer: reflections (most)", 0, 16, 4).in_group("Tracer"),
            // environment (owner I.9): ITU-R P.372 man-made + galactic noise at every probe
            Param::choice("env_noise", "Environmental noise (ITU-R P.372)", ENV_CHOICES, 3).in_group("Environment"),
            // level calibration: free space at this distance equals 3D Friis (λ/4πd)²
            Param::log("cal_m", "Calibration distance (2D = 3D Friis here)", 1.0, 10000.0, 100.0, "m").in_group("Environment"),
            // heatmap (P5, design C5 / E2): the field over the whole world at one frequency (an
            // offset in the band, like the modulators' carriers), from the traced beams; levels
            // in dBm as an isotropic probe would receive them there (the probes' calibration)
            Param::toggle("hm", "Heatmap", true).in_group("Heatmap"),
            Param::float("hm_f", "Heatmap frequency (in the band)", 0.0, 72.0, 1.25, "MHz").in_group("Heatmap"),
            Param::choice("hm_q", "Heatmap shows", HM_Q, 0).in_group("Heatmap"),
            Param::choice("hm_src", "Heatmap of", HM_SRC, 0).in_group("Heatmap"),
            Param::float("hm_db_lo", "Heatmap bottom level", -160.0, 0.0, -90.0, "dBm").in_group("Heatmap"),
            Param::float("hm_db_hi", "Heatmap top level", -120.0, 20.0, -10.0, "dBm").in_group("Heatmap"),
            Param::choice("hm_grad", "Heatmap colours", crate::patch::modules::viz::GRADIENTS, 0).in_group("Heatmap"),
            Param::int("hm_res", "Heatmap cells across (GPU)", 128, 2048, 640).in_group("Heatmap"),
            Param::float("hm_rate", "Heatmap updates (most per second)", 0.5, 30.0, 5.0, "/s").in_group("Heatmap"),
            Param::float("hm_alpha", "Heatmap opacity", 0.0, 1.0, 0.85, "").in_group("Heatmap"),
            Param::float("hm_wave_s", "Wave view: time for a front to cross the world", 0.2, 20.0, 3.0, "s").in_group("Heatmap"),
            // the CPU raster's own resolution (no GPU: the module's CPU share, design §A.8)
            Param::int("hm_cpu_res", "Heatmap cells across (CPU, most)", 64, 1024, 256).in_group("Heatmap"),
            // the CPU raster's time budget: fewer cells when the beams would take longer (a busy
            // scene: the office floor's ~250 beams per cell); P7's governor may lower it
            Param::float("hm_cpu_s", "Heatmap time budget (CPU)", 0.2, 10.0, 2.0, "s").in_group("Heatmap"),
            // (P5b) curved reflectors: rays of each lit facet's fan (they find the paths after
            // the facet and draw its beams; the field itself is the facet's PO integral)
            Param::int("po_rays_log2", "Rays per reflector facet (log2)", 6, 12, 9).in_group("Tracer"),
            // (P6, design C7) while the scene is dragged on the face: rays × this (0.25: / 4),
            // reflections ≤ 3, heatmap half resolution; full quality 0.3 s after the release
            Param::float("drag_q", "Quality while dragging", 0.05, 1.0, 0.25, "").in_group("Tracer"),
            // (P6, owner I.8) the face's size from its resize handle (0 = the Display size
            // choice; saved with the patch)
            Param::float("face_w", "Face width (0 = Display size)", 0.0, 2400.0, 0.0, "").in_group("Display"),
            Param::float("face_h", "Face height (0 = Display size)", 0.0, 1600.0, 0.0, "").in_group("Display"),
            // (v0.8.136) the paths to the selected probe (their lines from the TXs, the delays and
            // levels of the strongest) are a debug view, off by default (owner: "these lines
            // connecting RX to TX, make these a debug option, I don't wanna see it on by
            // default"); a new key, so patches saved with the old default-on `show_paths` open
            // without them
            Param::toggle("dbg_paths", "Debug: paths to the selected probe (lines, delays, levels)", false).in_group("Debug"),
            // (P7) the whole RF module's CPU share (owner: at most 25 % of the machine), held by
            // the budget governor (`budget`): it slows the updates first, then traces at reduced
            // quality ("quality reduced (budget)" on the face)
            Param::float("cpu_cap", "CPU budget (share of the machine, all RF modules)", 5.0, 50.0, 25.0, "%").in_group("Tracer"),
            // (P7) a path's depth by the power its interactions took, not by a count of walls:
            // the realistic end of a reverberation tail (DECISIONS 271)
            Param::float("depth_db", "Path depth: interaction loss limit", 10.0, 100.0, DEPTH_DB, "dB").in_group("Tracer"),
            // (P7) taps of the band-limited impulse response kept before t = 0 (DECISIONS 209 /
            // 219: the level error within ~1.25 MHz of the band edges; every probe's common
            // bulk delay)
            Param::int("pre_taps", "Impulse response precursor (taps)", 8, 1024, PRE_TAPS as i32).in_group("Tracer"),
            // (P7) the heatmap's levels: fixed (bottom / top) or following the field (Auto: the
            // span at most top − bottom)
            Param::choice("hm_range", "Heatmap levels", HM_RANGE, 1).in_group("Heatmap"),
            // (P7, owner I.5) where the convolution runs: Auto = the CPU unless it takes a large
            // part of the budget and a hardware GPU is there (then the GPU, one frame later)
            Param::choice("conv", "Convolution", CONVS, 0).in_group("Tracer"),
            // (P7) corner-to-corner diffraction along a face (slope diffraction): the field
            // behind a building comes round both its corners (DECISIONS 272)
            Param::toggle("graze", "Corner-to-corner diffraction along faces", true).in_group("Tracer"),
            // (P8) the watchdog: a channel / heatmap job running longer than this is abandoned
            // (logged with its stage in rf_log.txt, its GPU device dropped, a new worker started)
            // — generous: the office floor's full CPU heatmap takes ~25 CPU-s on a 2-core machine
            Param::float("job_limit", "Job time limit (watchdog)", 10.0, 600.0, super::diag::JOB_LIMIT_S as f32, "s").in_group("Tracer"),
        ]);
        let mut d = desc(
            "rf_field",
            Category::Device,
            "RF field (radio waves): a true 2D top-down radio world (walls, buildings, vegetation; vertical polarisation). TX antennas are fed by the built-in modulators (Video 1–4 / Audio 1–4, the SDR's transmitters: each one's modulation, carrier (absolute MHz in the band) and level on the face — select its TX, or the tool bar's Modulators) or by band cables (Band in 1–4, e.g. an SDR's Band out); RX probes anywhere give the field's band at Probe 1–4 in absolute power, into an SDR's Band in. Multipath, ghosts, shadowing and frequency-selective fading come from ray tracing the scene, edited on the face (tools for walls, buildings, blocks, vegetation, antennas, curved reflectors, measuring; drag the lower right corner to enlarge it; inspector: example scenes, the scene as JSON). TX power is real (dBm); free space at the calibration distance matches 3D Friis, beyond it the 2D world spreads 10 dB per decade. Environmental noise per ITU-R P.372.",
            &INS,
            &OUTS,
            None,
        );
        d.frame_only = true;
        d.modulatable = false;
        let (data, err) = Data::parse("");
        Rf {
            d,
            p: ParamSet::new(ps),
            std: None,
            r: 3,
            vtx: (0..NV).map(|_| VideoTx::new(3)).collect(),
            atx: (0..NA).map(|_| AudioTx::new()).collect(),
            a_hp: vec![(0.0, 0.0); NA],
            align: (0..NB).map(|_| band::Align::default()).collect(),
            al_buf: vec![Vec::new(); NB],
            ph_rot: [0.0; NB],
            feed_buf: vec![Vec::new(); N_FEEDS],
            scene: Arc::new(data.scene),
            scene_ver: 1,
            data_err: err,
            shared: Arc::new(Shared::default()),
            spawned: false,
            version: 0,
            sent_key: 0,
            cur: None,
            conv: Conv::default(),
            viz: None,
            heat: Arc::new(HeatShared::default()),
            heat_spawned: false,
            heat_version: 0,
            heat_key: 0,
            map_ver: 0,
            drag_t: 0.0,
            ov_ver: 0,
            hm_gov: 0,
            conv_gpu: false,
            gconv: None,
            auto: ConvAuto::default(),
            frame_no: 0,
            conv_note: None,
            force_async: false,
            band_spec: vec![Vec::new(); NB],
            band_dbm: [-999.0; NB],
            spec_fft: None,
        }
    }

    /// The channel set in use (tests).
    pub fn channel(&self) -> Option<&Arc<ChannelSet>> {
        self.cur.as_ref()
    }
    /// The newest heatmap image (tests).
    #[cfg(test)]
    pub fn heat_image(&self) -> Option<Arc<heatmap::RfImage>> {
        self.heat.latest()
    }
    /// The scene's version (tests: a new one means a new trace).
    #[cfg(test)]
    pub fn scene_version(&self) -> u64 {
        self.scene_ver
    }
    /// (P7, tests) Run as in the app (budget waits, reductions) even while other tests use the
    /// process-wide synchronous mode.
    #[cfg(test)]
    pub fn force_async(&mut self) {
        self.force_async = true;
    }
    /// The GPU convolution's frames and late frames (tests).
    #[cfg(test)]
    pub fn gpu_conv_stats(&self) -> Option<(u64, u64)> {
        self.gconv.as_ref().map(|g| (g.frames, g.late))
    }
    /// Forget the channel in use (tests: the next one starts without a crossfade).
    #[cfg(test)]
    pub fn reset_channel_for_test(&mut self) {
        self.cur = None;
    }
    /// (P8, tests) Stop the workers and wait (≤ `secs`) until their jobs in flight are done: an
    /// async test must not leave a trace running on the shared tracer pool for the next one.
    #[cfg(test)]
    pub fn quiesce_for_test(&mut self, secs: f64) {
        self.shared.stop();
        self.heat.stop();
        let t0 = std::time::Instant::now();
        while (self.shared.busy.load(std::sync::atomic::Ordering::Relaxed) || self.heat.busy.load(std::sync::atomic::Ordering::Relaxed)) && t0.elapsed().as_secs_f64() < secs {
            std::thread::sleep(std::time::Duration::from_millis(20));
        }
    }
    /// (P8, tests) A channel job is waiting, running or owed its full-quality redo (the heatmap
    /// waits for it).
    #[cfg(test)]
    pub fn channel_pending(&self) -> bool {
        self.shared.pending()
    }
    /// (P8, tests) The newest channel job sent and whether the channel in use and the heatmap
    /// shown are of the newest jobs (the stress tests: nothing left wedged).
    #[cfg(test)]
    pub fn settled(&self) -> (bool, bool) {
        let ch = self.cur.as_ref().is_some_and(|c| c.version == self.version) && !self.shared.busy.load(std::sync::atomic::Ordering::Relaxed);
        let hm = self.heat_version == 0 || self.heat.done_version() >= self.heat_version;
        (ch, hm)
    }
}

impl Drop for Rf {
    fn drop(&mut self) {
        self.shared.stop();
        self.heat.stop();
    }
}

/// (P7) Wall time of one rayon chunk of RF work into `acc` (ns): the engine side of the
/// budget (design F: every chunk of RF work is timed).
#[inline]
fn timed<T>(acc: &std::sync::atomic::AtomicU64, f: impl FnOnce() -> T) -> T {
    let t = std::time::Instant::now();
    let r = f();
    acc.fetch_add(t.elapsed().as_nanos() as u64, std::sync::atomic::Ordering::Relaxed);
    r
}

/// FNV-1a over 64-bit words (the job key).
fn fnv(words: &[u64]) -> u64 {
    words.iter().fold(0xcbf2_9ce4_8422_2325u64, |h, &w| (h ^ w).wrapping_mul(0x0000_0100_0000_01B3))
}

impl Module for Rf {
    fn desc(&self) -> &Desc {
        &self.d
    }
    fn params(&self) -> &ParamSet {
        &self.p
    }
    fn params_mut(&mut self) -> &mut ParamSet {
        &mut self.p
    }
    fn set_salt(&mut self, salt: u64) {
        self.conv.salt = crate::dsp::salted(0x0BF_0001, salt);
    }
    fn set_data(&mut self, data: &str) {
        let (d, err) = Data::parse(data);
        // (P6) a change of the drag mark or the presets alone is no new scene (no re-trace)
        if *self.scene != d.scene || self.data_err.is_some() != err.is_some() {
            self.scene = Arc::new(d.scene);
            self.scene_ver += 1;
        }
        self.data_err = err;
        self.drag_t = d.drag_t;
    }
    fn reset(&mut self, std: &Standard) {
        self.std = Some(std.clone());
        self.r = R_CHOICES[self.p.idx("rate").min(2)];
        let r = self.r;
        self.vtx = (0..NV).map(|_| VideoTx::new(r)).collect();
        self.atx = (0..NA).map(|_| AudioTx::new()).collect();
        self.a_hp = vec![(0.0, 0.0); NA];
        self.align.iter_mut().for_each(|a| a.reset());
        self.ph_rot = [0.0; NB];
        self.band_spec = vec![Vec::new(); NB];
        self.band_dbm = [-999.0; NB];
        self.conv.reset();
        // a channel of another band must not run on this one
        self.cur = None;
        self.sent_key = 0;
    }
    fn take_viz(&mut self) -> Option<Viz> {
        self.viz.take()
    }
    fn as_any(&mut self) -> &mut dyn std::any::Any {
        self
    }

    fn process(&mut self, io: &mut Io) {
        let Some(std) = self.std.clone() else { return };
        let t_frame = std::time::Instant::now();
        if R_CHOICES[self.p.idx("rate").min(2)] != self.r {
            self.reset(&std);
        }
        let r = self.r;
        let n = io.n;
        let nb = n * r;
        let fsv = std.fs;
        let fs = fsv * r as f64;
        let na = io.audio.0.len();
        let pv: Vec<f32> = (0..self.p.0.len()).map(|i| io.pv(&self.p, i).at(0)).collect();
        let g = |k: &str| -> f32 { self.p.0.iter().position(|p| p.key == k).map(|i| pv[i]).unwrap_or(0.0) };
        let gi = |k: &str| -> usize { g(k).round().max(0.0) as usize };
        let start = g("start") as f64;
        let band = Band::from_start(start * 1e6, fs);
        let feeds_on = (0..N_FEEDS).filter(|&f| if f < NV + NA { io.input(f).is_some() } else { io.band(f).is_some() }).fold(0u32, |m, f| m | (1 << f)) as f32;
        // band offset (MHz in the band) → cycles per band sample, centre = 0 (the SDR's `fband`)
        let fband = |mhz: f32| -> f64 { ((mhz as f64 * 1e6).clamp(0.0, fs) - fs * 0.5) / fs };

        // ---- the channel: a new job when the scene or a setting it depends on changed
        let mut feed_hz = [0.0f64; 8];
        for k in 0..NV {
            feed_hz[k] = band.fc + fband(g(key("v", k + 1, "f"))) * fs;
        }
        for k in 0..NA {
            feed_hz[NV + k] = band.fc + fband(g(key("a", k + 1, "f"))) * fs;
        }
        // the GPU settings; the worker caps them with the CPU reference's own (cpu_rays_log2,
        // cpu_refl) when the CPU traces (chosen or as the fallback)
        let tp = TraceParams {
            rays_log2: gi("rays_log2") as u32,
            max_refl: gi("refl") as u32,
            max_trans: gi("trans") as u32,
            diff_order: gi("diff") as u32,
            diff_rays_log2: gi("diff_rays_log2") as u32,
            cutoff_db: g("cutoff") as f64,
            f_ref: band.fc,
            po_rays_log2: gi("po_rays_log2") as u32,
            depth_db: g("depth_db") as f64,
            graze: g("graze") >= 0.5,
            ..TraceParams::default()
        };
        let mut tp = tp;
        let tl = TimeLimit { ir_us: g("ir_us") as f64, pre: gi("pre_taps").clamp(1, 4096), ..TimeLimit::default() };
        let cpu_cap = (g("cpu_cap") as f64 * 0.01).clamp(0.01, 1.0);
        let conv_mode = gi("conv");
        let sync = !self.force_async && worker::synchronous();
        super::budget::gov().set_cap(cpu_cap);
        let (cal_m, env) = (g("cal_m") as f64, gi("env_noise"));
        let mut words = vec![self.scene_ver, start.to_bits(), r as u64, fsv.to_bits(), tl.ir_us.to_bits(), cal_m.to_bits(), env as u64, tl.pre as u64, tp.depth_db.to_bits(), tp.graze as u64];
        let (tracer, mut cpu_rays_log2, mut cpu_refl) = (gi("tracer"), gi("cpu_rays_log2") as u32, gi("cpu_refl") as u32);
        // (P6, design C7) reduced quality while the face drags the scene, full quality
        // DRAG_HOLD_S after the last drag edit (never in synchronous mode: reproducible runs)
        let drag_q = g("drag_q") as f64;
        let dragging = !sync && self.drag_t > 0.0 && (super::editor::now_unix() - self.drag_t) < DRAG_HOLD_S;
        let reduced = dragging && drag_reduce(&mut tp, &mut cpu_rays_log2, &mut cpu_refl, drag_q);
        let tp_heat = tp.clone();
        words.extend([tp.rays_log2, tp.max_refl, tp.max_trans, tp.diff_order, tp.diff_rays_log2, tracer as u32, cpu_rays_log2, cpu_refl].map(|v| v as u64));
        words.push(tp.cutoff_db.to_bits());
        words.push(tp.po_rays_log2 as u64);
        words.extend(feed_hz.iter().map(|f| f.to_bits()));
        let jkey = fnv(&words);
        // (P8) a worker whose job the watchdog abandoned is replaced (its heatmap worker too:
        // it follows the channel worker's state); the stuck thread ends if it ever returns
        let limit = g("job_limit") as f64;
        if self.shared.is_abandoned() {
            let note = self.shared.fault_note(f64::INFINITY);
            self.shared.stop();
            self.shared = Arc::new(Shared::default());
            if let Some(n) = note {
                self.shared.abandon_note(n);
            }
            self.spawned = false;
            self.sent_key = 0;
            self.heat.stop();
            self.heat = Arc::new(HeatShared::default());
            self.heat_spawned = false;
            self.heat_key = 0;
        }
        if self.heat.is_abandoned() {
            let note = self.heat.fault_note(f64::INFINITY);
            self.heat.stop();
            self.heat = Arc::new(HeatShared::default());
            if let Some(n) = note {
                self.heat.abandon_note(n);
            }
            self.heat_spawned = false;
            self.heat_key = 0;
        }
        self.shared.set_limit(limit);
        self.heat.set_limit(limit);
        if !self.spawned {
            worker::spawn(self.shared.clone());
            self.spawned = true;
        }
        if jkey != self.sent_key {
            self.sent_key = jkey;
            self.version += 1;
            self.shared.send(Job { version: self.version, scene: self.scene.clone(), band, tp, tracer, cpu_rays_log2, cpu_refl, tl, cal_m, env, feed_hz, reduced, sync, cpu_cap });
            if sync {
                self.shared.wait(self.version, 600.0);
            }
        }
        // ---- the heatmap (P5): its own worker, after the channel's; never waited for (but in
        // synchronous mode)
        let hm_on = g("hm") >= 0.5;
        let mut map_new = None;
        if hm_on {
            let f_hz = heatmap::hm_freq(&band, g("hm_f") as f64);
            let img = ImgSet { q: gi("hm_q"), src: gi("hm_src"), db_lo: g("hm_db_lo") as f64, db_hi: (g("hm_db_hi") as f64).max(g("hm_db_lo") as f64 + 1.0), grad: gi("hm_grad").min(255) as u8, wave_s: g("hm_wave_s") as f64, auto: gi("hm_range") == 1 };
            let (mut res, mut cpu_res, rate, mut cpu_s) = (gi("hm_res").clamp(16, 4096), gi("hm_cpu_res").clamp(16, 4096), g("hm_rate") as f64, g("hm_cpu_s") as f64);
            if reduced {
                // (design C7) half resolution at 0.25: √q of the cells across, q of the budget
                let k = drag_q.clamp(0.05, 1.0).sqrt();
                res = ((res as f64 * k) as usize).max(16);
                cpu_res = ((cpu_res as f64 * k) as usize).max(16);
                cpu_s *= drag_q.clamp(0.05, 1.0);
            }
            let hkey = fnv(&[jkey, f_hz.to_bits(), res as u64, cpu_res as u64, img.q as u64, img.src as u64, img.db_lo.to_bits(), img.db_hi.to_bits(), img.grad as u64, img.wave_s.to_bits(), rate.to_bits(), cpu_s.to_bits(), img.auto as u64]);
            if !self.heat_spawned {
                heatmap::spawn_heat(self.heat.clone(), self.shared.clone());
                self.heat_spawned = true;
            }
            if hkey != self.heat_key {
                self.heat_key = hkey;
                self.heat_version += 1;
                let job = Job { version: self.version, scene: self.scene.clone(), band, tp: tp_heat.clone(), tracer, cpu_rays_log2, cpu_refl, tl, cal_m, env, feed_hz, reduced, sync, cpu_cap };
                self.heat.send(HeatJob { version: self.heat_version, job, f_hz, res, cpu_res, img, rate, cpu_s });
                if sync {
                    self.heat.wait(self.heat_version, 600.0);
                }
            }
            if let Some(m) = self.heat.latest() {
                if m.version != self.map_ver {
                    self.map_ver = m.version;
                    self.hm_gov = m.gov;
                    map_new = Some(m);
                }
            }
        } else {
            // (switched on again: a new job, and its image handed out again)
            self.heat_key = 0;
            self.map_ver = 0;
        }
        // the newest channel set; the one it replaces crossfades out over this frame
        let mut old: Option<Arc<ChannelSet>> = None;
        if let Some(s) = self.shared.latest() {
            if self.cur.as_ref().is_none_or(|c| c.serial != s.serial) && s.band == band {
                old = self.cur.replace(s);
            }
        }
        let Some(cur) = self.cur.clone() else {
            // (tracing: silence until the first channel set)
            for b in io.band_out.iter_mut().flatten() {
                b.data.clear();
            }
            let mut v = vec![0.0; vals::LEN];
            v[vals::HM] = hm_on as u8 as f32;
            v[vals::HM_BUSY] = self.heat.busy.load(std::sync::atomic::Ordering::Relaxed) as u8 as f32;
            v[vals::F_TOP_MHZ] = ((band.fc + 0.5 * band.fs) * 1e-6) as f32;
            self.face_vals(&mut v, dragging, &band, g("hm_f") as f64);
            v[vals::FEEDS_ON] = feeds_on;
            self.viz = Some(Viz::Rf { vals: v, map: map_new, ov: None });
            return;
        };
        let patched: Vec<bool> = (0..N_OUT).map(|o| io.band_out.get(o).is_some_and(|b| b.is_some())).collect();
        let need = |f: usize| [Some(&cur), old.as_ref()].iter().flatten().any(|s| s.pairs.iter().any(|p| p.feed == f && patched[p.out]));

        // (performance log: 64 modulators, 65 band feeds, 66 convolution)
        let mut lap = crate::prof::start();
        // (P7) the engine side's chunks, timed for the budget
        let eng = std::sync::atomic::AtomicU64::new(0);
        // ---- the feeds: built-in modulators (the SDR's transmitters, one per feed) …
        let vin: Vec<Option<&[f32]>> = (0..NV).map(|i| io.input(i).filter(|_| need(i))).collect();
        let snd_of = |i: usize| -> usize { gi(key("v", i + 1, "snd")) };
        let a_needed: Vec<bool> = (0..NA).map(|j| need(NV + j) || (0..NV).any(|i| vin[i].is_some() && snd_of(i) == j + 1)).collect();
        let ins_a: Vec<Option<&[f32]>> = (0..NA).map(|j| io.input(NV + j).filter(|_| a_needed[j])).collect();
        let ain: Vec<Option<Vec<f32>>> = self.a_hp.par_iter_mut().zip(ins_a.par_iter()).map(|(hp, x)| timed(&eng, || x.map(|x| sig_to_audio_fast(x, na, hp)))).collect();
        let vouts: Vec<Option<VOut>> = self
            .vtx
            .par_iter_mut()
            .enumerate()
            .map(|(i, tx)| {
                let v = vin[i]?;
                let t = std::time::Instant::now();
                let k = i + 1;
                let s = snd_of(i);
                let snd = if s > 0 { ain.get(s - 1).and_then(|a| a.as_ref()) } else { None };
                // (no fading, tuner error or anti-alias filter: propagation is the world's)
                let fc = fband(g(key("v", k, "f")));
                let lc = amp(g(key("v", k, "db")));
                let set = rf_tx::VSet { modu: gi(key("v", k, "mod")), fc, fcc: fc, level: lc, lc, fade0: 1.0, fade1: 1.0, dev_mhz: g(key("v", k, "dev")), snd_a: amp(g(key("v", k, "snd_db"))) };
                let o = rf_tx::prepare_video(tx, v, snd, &set, &std, r, n);
                eng.fetch_add(t.elapsed().as_nanos() as u64, std::sync::atomic::Ordering::Relaxed);
                Some(o)
            })
            .collect();
        let aouts: Vec<Option<AOut>> = self
            .atx
            .par_iter_mut()
            .enumerate()
            .map(|(j, tx)| {
                if !need(NV + j) {
                    return None;
                }
                let a = ain[j].as_ref()?;
                let k = j + 1;
                let f = fband(g(key("a", k, "f")));
                let lc = amp(g(key("a", k, "db")));
                let set = rf_tx::ASet { modu: gi(key("a", k, "mod")), f, fcl: f, level: lc, ac: lc, fade0: 1.0, fade1: 1.0, tau: [0.0, 50e-6, 75e-6][gi(key("a", k, "emph")).min(2)], dev_khz: g(key("a", k, "dev")), depth: g(key("a", k, "depth")) };
                Some(timed(&eng, || rf_tx::prepare_audio(tx, a, None, &set, nb)))
            })
            .collect();
        let mixer = timed(&eng, || rf_tx::Mixer::new(&vouts, &aouts, false, nb));
        let nbf = nb as f32;
        let mut feed_buf = std::mem::take(&mut self.feed_buf);
        let mut has = [false; N_FEEDS];
        for (f, buf) in feed_buf.iter_mut().enumerate().take(NV + NA) {
            let sel = if f < NV { rf_tx::Sel::Video(f) } else { rf_tx::Sel::Audio(f - NV) };
            let on = if f < NV { vouts[f].is_some() } else { aouts[f - NV].as_ref().is_some_and(|a| !a.z.is_empty()) };
            if !on {
                continue;
            }
            has[f] = true;
            buf.resize(nb, C::new(0.0, 0.0));
            let n_up = mixer.n_up(sel);
            buf.par_chunks_mut(CH).enumerate().for_each(|(ci, o)| {
                let t = std::time::Instant::now();
                let m0 = ci * CH;
                let len = o.len();
                scratch(&SCR_A, n_up.max(1) * len, |vb| {
                    let mut cm = mixer.chunk(ci, len, vb, sel);
                    let mut dummy = [C::new(0.0, 0.0); SB];
                    for (bi, ob) in o.chunks_mut(SB).enumerate() {
                        let m = m0 + bi * SB;
                        let bl = ob.len();
                        ob.fill(C::new(0.0, 0.0));
                        cm.block(ob, &mut dummy[..bl], m, bi, bl, (m + SB / 2) as f32 / nbf);
                    }
                });
                eng.fetch_add(t.elapsed().as_nanos() as u64, std::sync::atomic::Ordering::Relaxed);
            });
        }
        drop(mixer);
        rf_tx::recycle(&mut self.vtx, vouts);
        // … and band cables, brought into this band (rate / centre: `band::Align`; the radio
        // world has no anti-alias filter: what lies outside the band is not simulated)
        lap.lap(64, "rf modulators");
        // where each band feed's samples are: 1 the cable's own (same band), 2 the aligner's
        // buffer, 3 the feed buffer (rotated by the residual offset)
        let mut bsrc = [0u8; NB];
        for k in 0..NB {
            let f = NV + NA + k;
            let Some(src) = io.band(f).filter(|_| need(f)) else {
                self.align[k].reset();
                self.ph_rot[k] = 0.0;
                continue;
            };
            let (res, kind) = match timed(&eng, || self.align[k].run(src, n, std.spl, fsv, r, band.fc, Aa::Ideal, &mut self.al_buf[k])) {
                Aligned::Direct { res_hz } => (res_hz, 1),
                Aligned::Buffer { res_hz } => (res_hz, 2),
                Aligned::None => continue,
            };
            has[f] = true;
            bsrc[k] = kind;
            if res != 0.0 {
                // the residual sub-bin offset as a rotation (phase carried across frames)
                let fr = res / fs;
                let os = Osc::new(fr);
                let ph0 = self.ph_rot[k];
                let x: &[C] = if kind == 1 { &src.data } else { &self.al_buf[k] };
                let buf = &mut feed_buf[f];
                buf.resize(nb, C::new(0.0, 0.0));
                buf.par_chunks_mut(CH).zip(x.par_chunks(CH)).enumerate().for_each(|(ci, (o, x))| {
                    let t = std::time::Instant::now();
                    let mut p = cis64(ph0 + fr * (ci * CH) as f64);
                    for (ob, xb) in o.chunks_mut(SB).zip(x.chunks(SB)) {
                        for (j, (y, v)) in ob.iter_mut().zip(xb).enumerate() {
                            *y = *v * (p * os.tab[j]);
                        }
                        p = os.next(p);
                    }
                    eng.fetch_add(t.elapsed().as_nanos() as u64, std::sync::atomic::Ordering::Relaxed);
                });
                self.ph_rot[k] = (ph0 + fr * nb as f64).rem_euclid(1.0);
                bsrc[k] = 3;
            }
        }
        lap.lap(65, "rf band feeds");
        // ---- convolution into the patched probe jacks
        {
            let al_buf = &self.al_buf;
            let feeds: Vec<Option<&[C]>> = (0..N_FEEDS)
                .map(|f| {
                    if !has[f] {
                        return None;
                    }
                    let x: &[C] = match f.checked_sub(NV + NA).map(|k| bsrc[k]) {
                        Some(1) => &io.band(f).unwrap().data,
                        Some(2) => &al_buf[f - NV - NA],
                        _ => &feed_buf[f],
                    };
                    // (a cable frame of the wrong length: silence)
                    (x.len() >= nb).then(|| &x[..nb])
                })
                .collect();
            // (v0.8.136) each band cable's power and spectrum, for the face: the feed the TXs
            // radiate, or — no probe on it patched, so not brought into the band — the cable as
            // it comes when it is in this module's band already (an SDR at the same settings)
            let fft = self.spec_fft.get_or_insert_with(|| rustfft::FftPlanner::<f32>::new().plan_fft_forward(worker::OV_H)).clone();
            for k in 0..NB {
                let f = NV + NA + k;
                let x = feeds[f].or_else(|| io.band(f).filter(|b| b.r as usize == r && (b.centre_hz - band.fc).abs() < 1.0 && b.data.len() >= nb).map(|b| &b.data[..nb]));
                match x {
                    Some(x) => {
                        let (p, s) = band_spectrum(x, &*fft);
                        let sp = &mut self.band_spec[k];
                        if sp.len() != s.len() {
                            *sp = s;
                        } else {
                            // (smoothed over ~3 frames: a level readout, steady on moving pictures)
                            sp.iter_mut().zip(&s).for_each(|(a, b)| *a = 0.7 * *a + 0.3 * b);
                        }
                        self.band_dbm[k] = if p > 0.0 { (10.0 * p.log10()) as f32 } else { vals::BAND_SILENT };
                    }
                    None => {
                        self.band_spec[k].clear();
                        self.band_dbm[k] = -999.0;
                    }
                }
            }
            let centre = band::centre_of(start, fsv, r);
            let mut outs: Vec<Option<&mut Vec<C>>> = io
                .band_out
                .iter_mut()
                .take(N_OUT)
                .map(|b| {
                    b.as_deref_mut().map(|b| {
                        b.centre_hz = centre;
                        b.fs = fs;
                        b.r = r as u8;
                        &mut b.data
                    })
                })
                .collect();
            outs.resize_with(N_OUT, || None);
            let want: [bool; N_OUT] = std::array::from_fn(|o| outs[o].is_some());
            let fps = std.frame_rate;
            if conv_on_gpu(&mut self.gconv, &mut self.auto, self.conv.last_ns, &mut self.conv_note, &mut self.conv_gpu, conv_mode, fps) {
                // (P7) the GPU path, one frame later: frame n to the GPU, frame n − 1 out
                let state = self.conv.state();
                let copies: Vec<Option<Vec<C>>> = feeds.iter().map(|f| f.map(|x| x.to_vec())).collect();
                let gc = self.gconv.as_mut().unwrap();
                let done = if gc.frames == 0 {
                    // (the switch: this frame from the CPU now, and once more next frame)
                    self.conv.run(&feeds, nb, &cur, old.as_deref(), &mut outs);
                    Some(outs.iter().map(|o| o.as_ref().map(|v| v.to_vec())).collect())
                } else {
                    self.conv.advance(&feeds, nb, &cur, old.as_deref(), &want);
                    None
                };
                let gc = self.gconv.as_mut().unwrap();
                gc.frame(GcJob { frame: self.frame_no, feeds: copies, state, nb, set: cur.clone(), old: old.clone(), want, done }, &mut outs);
            } else {
                self.conv.run(&feeds, nb, &cur, old.as_deref(), &mut outs);
            }
            self.frame_no += 1;
        }
        lap.lap(66, "rf convolution");
        self.feed_buf = feed_buf;
        // (the convolution adds its blocks' time itself, `Conv::run`)
        super::budget::gov().add_engine_ns(eng.load(std::sync::atomic::Ordering::Relaxed));
        // ---- the face: status and levels
        let mut v = vec![0.0f32; vals::LEN];
        let st = &cur.stats;
        v[vals::STATE] = 1.0;
        v[vals::PATHS] = st.paths as f32;
        v[vals::MS_TRACE] = st.ms_trace as f32;
        v[vals::MS_CHANNEL] = st.ms_channel as f32;
        v[vals::TXS] = st.txs as f32;
        v[vals::PROBES] = st.probes as f32;
        v[vals::DROPPED] = st.dropped as f32;
        v[vals::BUSY] = self.shared.busy.load(std::sync::atomic::Ordering::Relaxed) as u8 as f32;
        v[vals::WARNINGS] = (st.warnings.len() + self.data_err.is_some() as usize + self.conv_note.is_some() as usize) as f32;
        for o in 0..N_OUT {
            let p = io.band_out.get(o).and_then(|b| b.as_ref()).map(|b| {
                // (every 7th sample: enough for a level)
                let (s, c) = b.data.iter().step_by(7).fold((0.0f64, 0usize), |(s, c), x| (s + x.norm_sqr() as f64, c + 1));
                if c > 0 && s > 0.0 { 10.0 * (s / c as f64).log10() } else { -999.0 }
            });
            v[vals::OUT_DBM + o] = p.unwrap_or(-999.0) as f32;
            v[vals::NOISE_DBM + o] = if cur.noise_dbm[o].is_finite() { cur.noise_dbm[o] as f32 } else { -999.0 };
        }
        v[vals::MS_FRAME] = t_frame.elapsed().as_secs_f32() * 1e3;
        v[vals::BACKEND] = st.backend.code();
        v[vals::FALLBACK] = st.fallback as u8 as f32;
        v[vals::GPU_H] = st.gpu_h as u8 as f32;
        v[vals::HM] = hm_on as u8 as f32;
        v[vals::HM_BUSY] = self.heat.busy.load(std::sync::atomic::Ordering::Relaxed) as u8 as f32;
        v[vals::F_TOP_MHZ] = ((band.fc + 0.5 * band.fs) * 1e-6) as f32;
        v[vals::REDUCED] = st.reduced as u8 as f32;
        v[vals::FEEDS_ON] = feeds_on;
        for k in 0..NB {
            v[vals::BAND_DBM + k] = self.band_dbm[k];
            let sp = &self.band_spec[k];
            if sp.len() == worker::OV_H {
                // (scaled to the frame's exact mean power: the segments' estimate keeps its shape)
                let tot: f32 = sp.iter().sum();
                let want = if self.band_dbm[k] > vals::BAND_SILENT { 10f32.powf(self.band_dbm[k] / 10.0) } else { 0.0 };
                let g = if tot > 0.0 { want / tot } else { 0.0 };
                v[vals::BAND_SPEC + k * worker::OV_H..][..worker::OV_H].iter_mut().zip(sp).for_each(|(o, s)| *o = s * g);
            }
        }
        v[vals::GOV] = st.gov as f32;
        v[vals::JOB_CPU_MS] = st.ms_cpu as f32;
        self.face_vals(&mut v, dragging, &band, g("hm_f") as f64);
        // (P6) the overlays of a channel set the face has not had yet
        let ov = (cur.serial != self.ov_ver).then(|| {
            self.ov_ver = cur.serial;
            cur.ov.clone()
        });
        self.viz = Some(Viz::Rf { vals: v, map: map_new, ov });
    }
}

impl Rf {
    /// (P6) The face's status values: dragging, GPU starting, the heatmap frequency; (P7) the
    /// budget: the measured RF share of the machine (every RF module: tracer pool + engine side)
    /// and its parts, the cap, the GPU duty, the levels in use.
    fn face_vals(&mut self, v: &mut [f32], dragging: bool, band: &Band, hm_f: f64) {
        // (P8) a failed (1) / abandoned (2) job within the last minute
        let fault = [self.shared.fault_note(60.0), self.heat.fault_note(60.0)];
        v[vals::FAULT] = fault.iter().flatten().map(|m| if m.contains("abandoned") { 2.0 } else { 1.0 }).fold(0.0, f32::max);
        v[vals::DRAGGING] = dragging as u8 as f32;
        v[vals::GPU_STARTING] = super::gpu::starting() as u8 as f32;
        v[vals::HM_F_MHZ] = (heatmap::hm_freq(band, hm_f) * 1e-6) as f32;
        let s = super::budget::gov().snap();
        v[vals::TRACER_PCT] = (100.0 * (s.share - s.share_eng).max(0.0)) as f32;
        v[vals::RF_PCT] = (100.0 * s.share) as f32;
        v[vals::ENG_PCT] = (100.0 * s.share_eng) as f32;
        v[vals::CAP_PCT] = (100.0 * s.cap) as f32;
        v[vals::GPU_PCT] = (100.0 * s.gpu_duty) as f32;
        v[vals::HM_GOV] = self.hm_gov as f32;
        v[vals::CONV_GPU] = self.conv_gpu as u8 as f32;
    }
}

/// (P7) Where this frame's convolution runs (`conv`: 0 Auto, 1 CPU, 2 GPU), starting or
/// ending the GPU path. Auto: the GPU when the CPU convolution has taken more than half the
/// cap for ~3 s and a hardware GPU device exists already (never made here: the engine thread
/// does not wait for a device); back to the CPU when the GPU path errs, is late for more than
/// a fifth of its frames, or costs the engine side more than the CPU convolution did (then no
/// new switch for 30 s). A switch repeats one frame (to the GPU) or drops one (back).
fn conv_on_gpu(gconv: &mut Option<GpuConv>, auto: &mut ConvAuto, last_ns: u64, conv_note: &mut Option<String>, conv_gpu: &mut bool, mode: usize, fps: f64) -> bool {
    let cap = super::budget::gov().snap().cap;
    let frame_ns = 1e9 / fps.max(1.0);
    let share = last_ns as f64 / (frame_ns * super::budget::cores() as f64);
    auto.share = 0.97 * auto.share + 0.03 * share;
    let on = match mode {
        1 => false,
        2 => {
            if let Some(e) = gconv.as_ref().and_then(|g| g.error()) {
                if conv_note.is_none() {
                    super::gpu::log_note(format!("GPU convolution: {e} (the CPU convolves)"));
                }
                *conv_note = Some(format!("GPU convolution: {e} (the CPU convolves)"));
                false
            } else {
                true
            }
        }
        _ => {
            if let Some(g) = gconv.as_ref() {
                let bad = g.error().is_some() || (g.frames > 60 && g.late * 5 > g.frames) || (g.frames > 90 && g.host_ns > auto.cpu_ns.max(1.0));
                if bad {
                    let m = format!("Auto convolution back on the CPU: {}", g.error().unwrap_or_else(|| "the GPU path cost more".into()));
                    super::gpu::log_note(m.clone());
                    *conv_note = Some(m);
                    auto.hold = Some(std::time::Instant::now());
                    auto.over = 0;
                }
                !bad
            } else {
                let held = auto.hold.is_some_and(|t| t.elapsed().as_secs_f64() < 30.0);
                auto.over = if auto.share > 0.5 * cap { auto.over + 1 } else { 0 };
                let gpu_ok = super::gpu::existing(false).is_some_and(|c| c.conv_usable().is_ok());
                if !held && gpu_ok && auto.over as f64 > 3.0 * fps {
                    auto.cpu_ns = auto.share * frame_ns * super::budget::cores() as f64;
                    true
                } else {
                    false
                }
            }
        }
    };
    if on && gconv.is_none() {
        *gconv = Some(GpuConv::new(mode == 2));
    }
    if !on && gconv.is_some() && (mode != 2 || gconv.as_ref().is_some_and(|g| g.error().is_some())) {
        *gconv = None;
    }
    let on = on && gconv.is_some();
    *conv_gpu = on;
    on
}
