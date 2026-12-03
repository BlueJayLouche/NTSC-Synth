//! "Macrovision-style" analog copy protection (generator side).
//!
//! The real Macrovision ACP waveforms are proprietary; this is a physically
//! plausible re-creation of the published *mechanism*, not a bit-exact copy.
//!
//! ## AGC pulses ("Type 1")
//! A VCR records with an automatic gain control that measures the video
//! level during (or just after) sync: it compares the sync-tip depth and/or
//! the peak level on a few lines against a reference and adjusts the gain.
//! The protection puts, on a block of vertical-blanking lines of every
//! field, several pairs of
//! * a **pseudo-sync** pulse (sync level, ≈ 2.3 µs — too short to be taken
//!   as an H sync: TV sync separators class it as an equalising-width pulse;
//!   a gated H AFC ignores it because it is far from 0H, an ungated sawtooth
//!   comparator sees the evenly spread pulses' errors nearly cancel), and
//! * an **AGC pulse** immediately after it (≈ 3 µs, up to ≈ 115 IRE above
//!   blanking = "super-white").
//!
//! A record AGC sees a huge apparent signal (the AGC pulses are far above
//! peak white, and the pseudo-syncs give it extra sync-tip samples), so it
//! turns its gain down and the recording comes out dark. Real Type 1 also
//! **cycles** the AGC-pulse amplitude slowly (here: a raised-cosine ramp
//! between ≈ 20 IRE and full amplitude with a 16 s period), so the copy
//! "pumps" in brightness instead of being uniformly dark (option `cp_cycle`).
//! A TV is unaffected: it ignores what happens in the vertical interval
//! (sync-derived AGC, gated AFC, picture lines untouched).
//!
//! Line assignment (chosen not to collide with the other VBI services):
//! * 525-line: lines 10–13 (field 1) and 273–276 (field 2). CC is on 21/284,
//!   VITS on 17–18/280–281, VITC on 14,16/277,279.
//! * 625-line: lines 9–12 (field 1) and 322–325 (field 2). ITS is on
//!   17–18/330–331, VITC on 19,21/332,334, WSS on 23. Teletext normally uses
//!   all of 7–22/320–335: when copy protection is on, the inserter **gives
//!   up these four lines per field** (teletext moves to the remaining lines;
//!   see `teletext::slot_of`).
//!
//! Pulse train: 6 pairs per line, evenly spread from 11 µs after 0H to
//! about 1 µs before the end of the active line. All edges are raised
//! cosine with the standard's sync rise time (the generator's usual
//! band-limiting), so the sync→super-white jump is one smooth edge.
//!
//! ## End-of-field back-porch pulses (option `cp_bpp`, default off)
//! On the last 3 picture lines of each field the back porch after the
//! burst is raised by 30 % of white (30 IRE) up to picture start (≈ 1.4 µs
//! on 525, ≈ 2.3 µs on 625). A VCR's keyed back-porch clamp / AGC then
//! misjudges the black level just before vertical sync. Receivers
//! with a fast per-line back-porch clamp (our default) show those 3 lines
//! slightly darker; on a real CRT they are hidden in the overscan. Off by
//! default for that reason.
//!
//! ## Colorstripe (NTSC only)
//! On 2 consecutive lines out of every 17 (2-line) or 4 out of every 21
//! (4-line) picture lines, the trailing ≈ 3/4 of the colour burst (from
//! cycle ≈ 2.5 of 9) is phase-inverted, so the burst as a whole reads as
//! inverted (at ≈ 45 % amplitude: 6.5 cycles inverted against 2.5). A
//! receiver whose burst PLL has a long time constant (vector-averaging / multiplying phase detector) averages it
//! away; a fast-acting burst PLL, ringing-filter receiver or a VCR's colour-
//! under processor re-phases on those lines and produces horizontal hue
//! stripes. The decoder's `burst_lock` sets how far ours follows.
//! PAL/SECAM: real colorstripe is an NTSC-only process (PAL's V-switch and
//! swinging burst already defeat it), so for those systems the colorstripe
//! choices behave as AGC pulses only — see `colorstripe_line`.

use super::{sample_times, Pulse};
use ntsc_base::dsp::rc_step;
use ntsc_base::standard::{ColorSystem, Scan, Standard};

/// Pseudo-sync width (s).
const PSEUDO_W: f64 = 2.3e-6;
/// AGC pulse width (s).
const AGC_W: f64 = 3.0e-6;
/// Pulse pairs per line.
const N_PAIRS: usize = 6;
/// First pseudo-sync leading edge after 0H (s).
const FIRST: f64 = 11.0e-6;
/// Full AGC pulse level above blanking, in units of (white − blanking).
pub const AGC_FULL: f32 = 1.15;
/// Low end of the amplitude cycle (≈ 20 IRE).
pub const AGC_LOW: f32 = 0.20;
/// Amplitude cycling period (s).
pub const CYCLE_S: f64 = 16.0;

/// Copy-protection mode (encoder param `cp_mode`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum CpMode {
    #[default]
    Off,
    Agc,
    Agc2Line,
    Agc4Line,
}

impl CpMode {
    pub fn from_idx(i: usize) -> Self {
        match i {
            1 => CpMode::Agc,
            2 => CpMode::Agc2Line,
            3 => CpMode::Agc4Line,
            _ => CpMode::Off,
        }
    }
}

/// Is `line_no` (1-based) an AGC-pulse line?
pub fn is_agc_line(std: &Standard, line_no: usize) -> bool {
    match std.scan {
        Scan::L525 => matches!(line_no, 10..=13 | 273..=276),
        Scan::L625 => matches!(line_no, 9..=12 | 322..=325),
    }
}

/// End-of-field back-porch-pulse lines: the last 3 full picture lines of
/// each field.
pub fn is_bpp_line(std: &Standard, line_no: usize) -> bool {
    match std.scan {
        Scan::L525 => matches!(line_no, 260..=262 | 522..=524),
        Scan::L625 => matches!(line_no, 308..=310 | 620..=622),
    }
}

/// Colorstripe on this line? NTSC colour only (PAL/SECAM: AGC-only, see
/// module doc). Counted from the first picture line of each field.
pub fn colorstripe_line(std: &Standard, mode: CpMode, line_no: usize) -> bool {
    if std.color != ColorSystem::Ntsc {
        return false;
    }
    let (period, n) = match mode {
        CpMode::Agc2Line => (17, 2),
        CpMode::Agc4Line => (21, 4),
        _ => return false,
    };
    std.active.iter().any(|&(a, b, _)| line_no >= a && line_no <= b && (line_no - a) % period < n)
}

/// AGC pulse level (fraction of white-minus-blanking) for frame `frame`.
pub fn agc_level(std: &Standard, frame: u64, cycle: bool) -> f32 {
    if !cycle {
        return AGC_FULL;
    }
    let t = frame as f64 * std.lines as f64 / std.fh; // seconds since start
    let x = 0.5 * (1.0 - (2.0 * std::f64::consts::PI * t / CYCLE_S).cos()) as f32;
    // starts at full level (cos phase shifted by half a period)
    AGC_LOW + (AGC_FULL - AGC_LOW) * (1.0 - x)
}

/// Precomputed waveforms.
pub struct CpTmpl {
    /// pseudo-sync pulses (absolute volts)
    pseudo: Pulse,
    /// AGC pulses at unit amplitude (scaled by level · (white − blanking))
    agc: Pulse,
    /// back-porch pulse (absolute volts)
    bpp: Pulse,
    /// burst sign envelope for colorstripe lines: +1 then −1 (raised-cosine
    /// reversal), multiplies the normal burst envelope
    pub cs_sign: Vec<f32>,
}

impl CpTmpl {
    pub fn build(std: &Standard) -> Self {
        let ts = sample_times(std);
        let r = std.sync_rise;
        let span = std.active_end - 1.0e-6 - FIRST - PSEUDO_W - AGC_W;
        let pitch = span / (N_PAIRS - 1) as f64;
        let mut ps = vec![0f32; std.spl];
        let mut ag = vec![0f32; std.spl];
        for (k, &t) in ts.iter().enumerate() {
            let (mut p, mut a) = (0.0, 0.0);
            for j in 0..N_PAIRS {
                let t0 = FIRST + j as f64 * pitch;
                let t1 = t0 + PSEUDO_W;
                // same rc_step at t1 for both: one smooth sync→super-white edge
                p += rc_step(t - t0, r) - rc_step(t - t1, r);
                a += rc_step(t - t1, r) - rc_step(t - t1 - AGC_W, r);
            }
            ps[k] = (std.v_sync as f64 * p) as f32;
            ag[k] = a as f32;
        }
        // back-porch pulse: after the burst, ending just before picture start
        let burst_end = std.burst_start + std.burst_cycles / std.fsc;
        let (b0, b1) = (burst_end + 0.15e-6, std.active_start - 0.05e-6);
        let lvl = 0.30 * std.v_white as f64;
        let bpp: Vec<f32> =
            ts.iter().map(|&t| (lvl * (rc_step(t - b0, std.blank_rise) - rc_step(t - b1, std.blank_rise))) as f32).collect();
        // colorstripe: reverse burst phase from cycle 2.5 (through zero, over ~1 cycle)
        let ts_rev = std.burst_start + 2.5 / std.fsc;
        let cs_sign = ts.iter().map(|&t| (1.0 - 2.0 * rc_step(t - ts_rev, 0.6 / std.fsc)) as f32).collect();
        CpTmpl { pseudo: Pulse::from_line(&ps), agc: Pulse::from_line(&ag), bpp: Pulse::from_line(&bpp), cs_sign }
    }

    /// Pseudo-sync + AGC pulse pairs; `level` in units of (white − blanking).
    pub fn render_agc(&self, std: &Standard, line: &mut [f32], level: f32) {
        self.pseudo.add_to(line);
        self.agc.add_scaled(line, level * std.v_white);
    }

    pub fn render_bpp(&self, line: &mut [f32]) {
        self.bpp.add_to(line);
    }
}
