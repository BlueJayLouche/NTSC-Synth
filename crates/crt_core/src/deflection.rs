//! The tube's side of the set: the horizontal and vertical deflection output stages and the
//! yoke, gun blanking during flyback, the gun (cutoff, gamma, drive), and EHT sag.
//!
//! The chassis' small-signal electronics are not here. The host's receiver sends what they
//! produce, time-stamped on its stream clock:
//!
//! 1. H drive: the time its H oscillator puts each line's 0H.
//! 2. V drive: the time its V oscillator triggers each vertical retrace.
//! 3. Line drive: the cathode drive of each line that carries picture, R'G'B' after the
//!    receiver's contrast, brightness, beam limiter and driver bandwidth.
//!
//! The raster comes from that timing alone: interlace, rolling, tearing and picture shifts are
//! where the drive pulses fall. Each ramp has a constant slope, set by the size control and the
//! system's nominal line and field rates, so an off-rate field keeps its line spacing and scans
//! further or shorter, and an off-frequency line flies back earlier or later. Nothing here
//! separates sync, runs an oscillator, low-passes the video or limits the beam current.

use crate::electron::{beam_kinematics, fine_table_lookup, Calibration, FineSpot, GridSpot};
use crate::params::{LiveParams, TubeParams};
use crate::signal::cos_turns;
use bytemuck::{Pod, Zeroable};
use std::collections::VecDeque;

/// One stretch of beam. The GPU fires each of these through the yoke.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, Pod, Zeroable)]
pub struct BeamSample {
    /// Horizontal yoke field, tesla.
    pub bh: f32,
    /// Vertical yoke field, tesla.
    pub bv: f32,
    /// Gun currents, amps.
    pub current: [f32; 3],
    /// Anode voltage now, kilovolts.
    pub kv: f32,
    /// Position inside the display frame, 0 to 1.
    pub t: f32,
    /// Dynamic convergence kick for the red and blue beams, radians.
    pub kick_red: [f32; 2],
    pub kick_blue: [f32; 2],
    /// Lens matrix at this raster position, first and second rows, 1/m.
    pub focus_x: [f32; 2],
    pub focus_y: [f32; 2],
    /// How long this entry lasts, in samples of the stream clock (`Timing::fs`). Steady picture
    /// areas are gathered into runs of up to four drive samples, so the yoke and the GPU work
    /// once for all of them.
    pub run: f32,
    /// Length of mask this entry sweeps during a flyback, in metres. Zero means the
    /// normal scan speed.
    pub sweep: f32,
}

/// What the tube did during one display frame.
#[derive(Clone, Copy, Debug, Default)]
pub struct FrameStats {
    /// Drive samples stepped through, picture and black.
    pub samples: u32,
    /// Vertical retraces started.
    pub fields: u32,
    /// Rate of the H and V drive, from the last two pulses of each, Hz.
    pub h_freq: f32,
    pub v_freq: f32,
    pub avg_current: f32,
    pub anode_kv: f32,
    /// Total charge fired in this frame per gun, coulombs.
    pub charge: [f32; 3],
}

/// The broadcast system of one TV: the stream clock and the nominal rates the deflection
/// stages are set up for. The host gives these per instance.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Timing {
    /// Stream clock, samples per second. Every time stamp is in these samples.
    pub fs: f64,
    /// Nominal line rate, Hz.
    pub fh: f64,
    /// Nominal field rate, Hz.
    pub field_rate: f64,
}

impl Timing {
    /// 525 lines, 59.94 fields (NTSC-M, NTSC-J, NTSC-4.43, PAL-M): 910 samples a line.
    pub const LINES_525: Timing = Timing { fs: 4.5e6 / 286.0 * 910.0, fh: 4.5e6 / 286.0, field_rate: 4.5e6 / 286.0 * 2.0 / 525.0 };
    /// 625 lines, 50 fields (PAL-B/G/I/N, SECAM): 1136 samples a line.
    pub const LINES_625: Timing = Timing { fs: 15_625.0 * 1136.0, fh: 15_625.0, field_rate: 50.0 };

    /// Time the horizontal scan takes at the nominal line rate, s.
    pub fn line_scan(&self) -> f64 {
        1.0 / self.fh - H_FLYBACK
    }

    /// Time the vertical scan takes at the nominal field rate, s.
    pub fn field_scan(&self) -> f64 {
        1.0 / self.field_rate - V_FLYBACK
    }
}

impl Default for Timing {
    fn default() -> Self {
        Self::LINES_525
    }
}

/// Horizontal flyback time.
pub const H_FLYBACK: f64 = 11.4e-6;
/// How far the horizontal flyback starts before the drive's 0H.
pub const H_LEAD: f64 = 1.75e-6;
/// Vertical flyback time.
pub const V_FLYBACK: f64 = 0.6e-3;
/// Furthest a ramp runs, in half-widths, when its drive pulse is late or missing: the yoke
/// current saturates there.
const RAMP_LIMIT: f64 = 1.25;
const GAMMA_LUT: usize = 1024;
/// Screen luminance of a white field at full drive, cd/m2, to turn the light wanted at
/// black into a gun current.
const BLACK_GLOW_PER_DRIVE: f32 = 150.0;
/// Drive sample pitch used for black where no line drive arrived: 13.5 MHz.
const BLACK_PITCH_S: f64 = 1.0 / 13.5e6;

/// Beam-on samples being gathered into one entry.
#[derive(Clone, Copy, Default)]
struct Run {
    n: u32,
    /// Stream samples it lasts.
    span: f32,
    first_uv: [f32; 2],
    last_uv: [f32; 2],
    first: [f32; 3],
    total: [f32; 3],
    first_t: f32,
    last_t: f32,
}

/// Longest run. A run is 0.28 us long, about a mask pitch of travel.
const MAX_RUN: u32 = 4;
/// Below this many samples a frame the tube is slowed right down: keep every sample.
const RUNS_FROM_SAMPLES: f64 = 20_000.0;

/// One deflection output stage: a ramp of constant slope, and a cosine flyback of fixed length
/// that a drive pulse starts. Its value runs from -1 to 1 across the nominal scan.
#[derive(Clone, Copy, Debug)]
struct Stage {
    /// Flyback length, and ramp slope per stream sample.
    fly: f64,
    slope: f64,
    /// When the last flyback started, and the ramp's value then.
    start: f64,
    from: f64,
    /// When the flyback before it started, for the drive rate.
    last_start: f64,
}

impl Stage {
    fn new(fly_s: f64, scan_s: f64, fs: f64) -> Self {
        Self { fly: fly_s * fs, slope: 2.0 / (scan_s * fs), start: f64::NEG_INFINITY, from: 1.0, last_start: f64::NEG_INFINITY }
    }

    /// Value and whether the gun is blanked, at stream time `t`.
    #[inline]
    fn at(&self, t: f64) -> (f64, bool) {
        let d = t - self.start;
        if d < self.fly {
            let c = 0.5 + 0.5 * cos_turns((0.5 * d / self.fly) as f32) as f64;
            (-1.0 + (self.from + 1.0) * c, true)
        } else if d.is_finite() {
            ((-1.0 + self.slope * (d - self.fly)).min(RAMP_LIMIT), false)
        } else {
            // No drive yet: the stage rests at the end of its ramp.
            (RAMP_LIMIT, false)
        }
    }

    /// A drive pulse starts the flyback at `t`. During a flyback the output device is already
    /// switched, so a pulse then does nothing.
    fn trigger(&mut self, t: f64) {
        if t - self.start < self.fly {
            return;
        }
        self.from = self.at(t).0;
        self.last_start = self.start;
        self.start = t;
    }

    /// Drive rate from the last two flybacks, Hz.
    fn rate(&self, fs: f64) -> f64 {
        let d = self.start - self.last_start;
        if d.is_finite() && d > 0.0 { fs / d } else { 0.0 }
    }
}

/// One line's cathode drive.
struct Line {
    /// Stream time of the first sample, and stream samples between samples.
    t0: f64,
    pitch: f64,
    rgb: Vec<[f32; 3]>,
}

/// One TV's tube: deflection output stages, gun and EHT, plus the factory setup.
pub struct Crt {
    pub tube: TubeParams,
    pub cal: Calibration,
    timing: Timing,
    h: Stage,
    v: Stage,
    /// Drive pulses and line drive received and not yet reached.
    h_drive: VecDeque<f64>,
    v_drive: VecDeque<f64>,
    lines: VecDeque<Line>,
    /// Emptied line buffers, for reuse.
    spare: Vec<Vec<[f32; 3]>>,
    /// Stream time drawn up to.
    cursor: f64,
    i_avg: f64,
    kv_now: f64,
    fields: u32,
    gamma_lut: (f32, Vec<f32>),
    run: Run,
    max_run: u32,
    last_u: f32,
    /// Longest run of gathered samples. Set to 1 to keep every sample.
    pub run_limit: u32,
}

impl Crt {
    /// Calibrates a tube (about a second) for a TV of the given system.
    pub fn new(mut tube: TubeParams, timing: Timing) -> Self {
        let cal = Calibration::factory(&mut tube);
        let kv_now = tube.anode_kv as f64;
        Self {
            tube,
            cal,
            timing,
            h: Stage::new(H_FLYBACK, timing.line_scan(), timing.fs),
            v: Stage::new(V_FLYBACK, timing.field_scan(), timing.fs),
            h_drive: VecDeque::new(),
            v_drive: VecDeque::new(),
            lines: VecDeque::new(),
            spare: Vec::new(),
            cursor: f64::NAN,
            i_avg: 0.0,
            kv_now,
            fields: 0,
            gamma_lut: (0.0, Vec::new()),
            run: Run::default(),
            max_run: 1,
            last_u: 0.0,
            run_limit: MAX_RUN,
        }
    }

    pub fn timing(&self) -> Timing {
        self.timing
    }

    /// Changes the system, as when the host's TV switches between 525 and 625 lines: the
    /// deflection stages are set up again for the new nominal rates and pending drive is dropped.
    /// The stream clock starts again; the next `advance` sets where.
    pub fn set_timing(&mut self, timing: Timing) {
        if timing == self.timing {
            return;
        }
        self.timing = timing;
        self.h = Stage::new(H_FLYBACK, timing.line_scan(), timing.fs);
        self.v = Stage::new(V_FLYBACK, timing.field_scan(), timing.fs);
        self.h_drive.clear();
        self.v_drive.clear();
        while let Some(l) = self.lines.pop_front() {
            self.spare.push(l.rgb);
        }
        self.cursor = f64::NAN;
    }

    /// H drive: the stream time of a line's 0H. One per line, in time order.
    pub fn push_hdrive(&mut self, t: f64) {
        self.h_drive.push_back(t);
    }

    /// V drive: the stream time a vertical retrace is triggered. One per field, in time order.
    pub fn push_vdrive(&mut self, t: f64) {
        self.v_drive.push_back(t);
    }

    /// Line drive: cathode drive R'G'B' for one line, `rgb[k]` at stream time `t0 + k * pitch`.
    /// 0 is black level and 1 peak white; below 0 the gun cuts off, above 1 is overdrive.
    /// Outside these samples the drive is black. Packets come in time order.
    pub fn push_line(&mut self, t0: f64, pitch: f64, rgb: &[[f32; 3]]) {
        let mut buf = self.spare.pop().unwrap_or_default();
        buf.clear();
        buf.extend_from_slice(rgb);
        self.lines.push_back(Line { t0, pitch, rgb: buf });
    }

    /// Average beam current, amps: what a receiver's beam limiter senses.
    pub fn avg_current(&self) -> f64 {
        self.i_avg
    }

    /// Draws the stream from `t_from` to `t_to` (stream samples). Beam states with current
    /// flowing are written to `out`, which is cleared first. Drive that has not arrived for this
    /// interval is a host fault: the stages hold their ramps and the drive is black.
    pub fn advance(&mut self, t_from: f64, t_to: f64, live: &LiveParams, out: &mut Vec<BeamSample>) -> FrameStats {
        out.clear();
        let mut stats = FrameStats::default();
        self.fields = 0;
        if self.gamma_lut.0 != live.gamma {
            // Covers drive up to 1.5, for overdriven signals.
            let lut = (0..=GAMMA_LUT).map(|i| (i as f32 / GAMMA_LUT as f32 * 1.5).powf(live.gamma)).collect();
            self.gamma_lut = (live.gamma, lut);
        }
        // A jump in the stream (first call, or the host skipped ahead): start there.
        let mut t = if (self.cursor - t_from).abs() < 1.0 { self.cursor } else { t_from };
        let span = (t_to - t).max(1e-9);
        let fs = self.timing.fs;
        let black = BLACK_PITCH_S * fs;
        self.max_run = if span / black < RUNS_FROM_SAMPLES { 1 } else { self.run_limit.max(1) };
        let frame = Frame { t_from: t, inv_span: 1.0 / span, tau_per_sample: 1.0 / (fs * 0.12) };
        let mut steps = 0u32;
        while t < t_to {
            // Line drive already passed is dropped.
            while self.lines.front().is_some_and(|l| l.t0 + l.pitch * l.rgb.len() as f64 <= t) {
                let l = self.lines.pop_front().unwrap();
                self.spare.push(l.rgb);
            }
            match self.lines.front() {
                Some(l) if l.t0 <= t + 1e-6 => {
                    let line = self.lines.pop_front().unwrap();
                    let k0 = ((t - line.t0) / line.pitch - 1e-6).ceil().max(0.0) as usize;
                    let mut done = true;
                    for k in k0..line.rgb.len() {
                        let ts = line.t0 + line.pitch * k as f64;
                        if ts >= t_to {
                            t = ts;
                            done = false;
                            break;
                        }
                        self.step(ts, line.rgb[k], line.pitch, &frame, live, out, &mut stats);
                        steps += 1;
                    }
                    if done {
                        t = line.t0 + line.pitch * line.rgb.len() as f64;
                        self.spare.push(line.rgb);
                    } else {
                        self.lines.push_front(line);
                    }
                }
                next => {
                    let end = next.map_or(t_to, |l| l.t0.min(t_to));
                    while t < end {
                        self.step(t, [0.0; 3], black, &frame, live, out, &mut stats);
                        steps += 1;
                        t += black;
                    }
                }
            }
        }
        self.cursor = t;
        self.flush_run(live, out);
        stats.samples = steps;
        stats.fields = self.fields;
        stats.h_freq = self.h.rate(fs) as f32;
        stats.v_freq = self.v.rate(fs) as f32;
        stats.avg_current = self.i_avg as f32;
        stats.anode_kv = self.kv_now as f32;
        stats
    }

    /// One drive sample at stream time `ts`, lasting `pitch` stream samples.
    #[inline]
    #[allow(clippy::too_many_arguments)]
    fn step(&mut self, ts: f64, drive: [f32; 3], pitch: f64, frame: &Frame, live: &LiveParams, out: &mut Vec<BeamSample>, stats: &mut FrameStats) {
        // Drive pulses reached by now start their flybacks. The horizontal one starts a fixed
        // lead before the 0H it is timed to.
        let lead = H_LEAD * self.timing.fs;
        while self.h_drive.front().is_some_and(|&h| h - lead <= ts) {
            let h = self.h_drive.pop_front().unwrap();
            self.h.trigger(h - lead);
        }
        while self.v_drive.front().is_some_and(|&v| v <= ts) {
            let v = self.v_drive.pop_front().unwrap();
            self.v.trigger(v);
            self.fields += 1;
        }
        let (s_h, h_blank) = self.h.at(ts);
        let (s_v, v_blank) = self.v.at(ts);
        let t = ((ts - frame.t_from) * frame.inv_span) as f32;

        // Yoke drive: the vertical ramp runs top to bottom.
        let u = (s_h as f32) * live.h_size + live.h_shift;
        let v = (-s_v as f32) * live.v_size + live.v_shift;
        // Gun: cutoff below black, gamma, drive.
        let mut current = [0.0_f32; 3];
        let mut sum = 0.0_f32;
        let gamma = &self.gamma_lut.1[..=GAMMA_LUT];
        for c in 0..3 {
            let d = drive[c].clamp(0.0, 1.5);
            let f = d / 1.5 * GAMMA_LUT as f32;
            // Between 0 and GAMMA_LUT, as `d` is clamped.
            let i = unsafe { f.to_int_unchecked::<usize>() };
            let (a, b) = (gamma[i], gamma[(i + 1).min(GAMMA_LUT)]);
            let drive_i = a + (b - a) * (f - i as f32);
            // The gun never quite cuts off during the picture. Blanking below does.
            current[c] = live.peak_current * live.gun_gain[c] * (drive_i + live.black_glow / BLACK_GLOW_PER_DRIVE);
            sum += current[c];
        }
        // Gun blanking during flyback, from the deflection stages' own flyback pulses.
        if (h_blank || v_blank) && !live.show_retrace {
            current = [0.0; 3];
            sum = 0.0;
        }

        // EHT load follows the average current.
        let tau = (pitch * frame.tau_per_sample).min(1.0);
        self.i_avg += (sum as f64 - self.i_avg) * tau;
        self.kv_now = self.tube.anode_kv as f64 - self.i_avg * live.eht_impedance as f64 / 1000.0;

        // The yoke solve is only needed while the beam is on, and once per run.
        if sum > 1e-7 {
            let dt = pitch / self.timing.fs;
            for c in 0..3 {
                stats.charge[c] += (current[c] as f64 * dt) as f32;
            }
            let tol = live.peak_current * 0.012;
            let steady = self.run.n > 0 && self.run.n < self.max_run && (0..3).all(|c| (current[c] - self.run.first[c]).abs() < tol);
            if !steady {
                self.flush_run(live, out);
                self.run.first = current;
                self.run.first_uv = [u, v];
                self.run.first_t = t;
                self.run.total = [0.0; 3];
                self.run.span = 0.0;
            }
            self.run.n += 1;
            self.run.span += pitch as f32;
            self.run.last_uv = [u, v];
            self.run.last_t = t;
            for c in 0..3 {
                self.run.total[c] += current[c];
            }
        } else {
            self.flush_run(live, out);
        }
    }

    /// Turns the run being gathered into one beam state, at its middle.
    fn flush_run(&mut self, live: &LiveParams, out: &mut Vec<BeamSample>) {
        let r = self.run;
        if r.n == 0 {
            return;
        }
        self.run.n = 0;
        let u = 0.5 * (r.first_uv[0] + r.last_uv[0]);
        let v = 0.5 * (r.first_uv[1] + r.last_uv[1]);
        let t = 0.5 * (r.first_t + r.last_t);
        let current = r.total.map(|c| c / r.n as f32);
        // Yoke drive: raw linear current, plus the S-correction, plus the
        // raster correction, each on its own service control.
        let (lin_h, lin_v) = (self.cal.bh_peak * u, self.cal.bv_peak * v);
        let (tab_h, tab_v) = (fine_table_lookup(&self.cal.h_table_fine, u), fine_table_lookup(&self.cal.v_table_fine, v));
        let spot = GridSpot::new(u, v);
        let fine = FineSpot::new(u, v);
        let exact = fine.read(&self.cal.drive_fine);
        let (sc, pin) = (live.s_correction, live.pincushion);
        let bh = lin_h + (tab_h - lin_h) * sc + (exact[0] - tab_h) * pin;
        let bv = lin_v + (tab_v - lin_v) * sc + (exact[1] - tab_v) * pin;
        let kick_red = fine.read(&self.cal.conv_red_fine).map(|k| k * live.dynamic_convergence);
        let kick_blue = fine.read(&self.cal.conv_blue_fine).map(|k| k * live.dynamic_convergence);
        let focus_x = spot.read(&self.cal.focus_x);
        let focus_y = spot.read(&self.cal.focus_y);
        // A flyback crosses the screen several times faster than the scan, so its charge
        // is laid along a much longer strip.
        let du = (r.last_uv[0] - r.first_uv[0]).abs();
        let per_sample = if r.n > 1 { du / (r.n - 1) as f32 } else { (r.last_uv[0] - self.last_u).abs() };
        self.last_u = r.last_uv[0];
        let sweep = if live.show_retrace { per_sample * r.n as f32 * self.cal.raster_half.0 } else { 0.0 };
        out.push(BeamSample { bh, bv, current, sweep, kv: self.kv_now as f32, t, kick_red, kick_blue, focus_x, focus_y, run: r.span });
    }

    /// Beam speed in metres per second at the current anode voltage.
    pub fn beam_speed(&self) -> f64 {
        beam_kinematics(self.kv_now).0
    }
}

/// What the per-sample step needs that doesn't change within a frame.
struct Frame {
    t_from: f64,
    inv_span: f64,
    tau_per_sample: f64,
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A host: drive pulses and line drive for `fields` fields of a system, `lines` lines a
    /// field (262.5 interlaced), each line's picture from `pic(field, line)`. The H pulses
    /// can be moved by `h_shift(line index)` stream samples.
    struct Host {
        timing: Timing,
        t_line: f64,
        next_line: u64,
        next_field: u64,
        lines_per_field: f64,
        field_samples: f64,
    }

    impl Host {
        fn new(timing: Timing, lines_per_field: f64) -> Self {
            let t_line = timing.fs / timing.fh;
            Self { timing, t_line, next_line: 0, next_field: 0, lines_per_field, field_samples: t_line * lines_per_field }
        }

        /// Pushes drive up to stream time `until`.
        fn feed(&mut self, crt: &mut Crt, until: f64, pic: &dyn Fn(u64, f64) -> f32, h_off: &dyn Fn(u64) -> f64) {
            let active_from = 122.0 / 13.5e6 * self.timing.fs;
            let pitch = self.timing.fs / 13.5e6;
            loop {
                let tl = self.next_line as f64 * self.t_line;
                let tf = self.next_field as f64 * self.field_samples;
                if tl.min(tf) >= until {
                    break;
                }
                if tf <= tl {
                    crt.push_vdrive(tf);
                    self.next_field += 1;
                    continue;
                }
                // The H oscillator's pulse may move; the video stays at the signal's time.
                crt.push_hdrive(tl + h_off(self.next_line));
                // Lines 21 onwards of each field carry picture.
                let in_field = (tl - (self.next_field - 1) as f64 * self.field_samples) / self.t_line;
                if in_field > 20.0 && in_field < self.lines_per_field - 1.0 {
                    let y = pic(self.next_field - 1, in_field);
                    crt.push_line(tl + active_from, pitch, &vec![[y; 3]; 720]);
                }
                self.next_line += 1;
            }
        }
    }

    fn quiet() -> LiveParams {
        LiveParams { eht_impedance: 0.0, black_glow: 0.0, ..Default::default() }
    }

    /// Runs `seconds`, display frames of 1/60 s, and returns every beam sample of the last
    /// `keep` seconds with its stream time.
    fn run(timing: Timing, lines: f64, seconds: f64, keep: f64, live: &LiveParams, pic: &dyn Fn(u64, f64) -> f32, h_off: &dyn Fn(u64) -> f64) -> (Crt, Vec<(f64, BeamSample)>, FrameStats) {
        let mut crt = Crt::new(TubeParams::default(), timing);
        let mut host = Host::new(timing, lines);
        let frame = timing.fs / 60.0;
        let mut out = Vec::new();
        let mut kept = Vec::new();
        let mut st = FrameStats::default();
        let frames = (seconds * 60.0) as u32;
        for f in 0..frames {
            let (a, b) = (f as f64 * frame, (f + 1) as f64 * frame);
            // About a field of drive arrives ahead of what is drawn.
            host.feed(&mut crt, b + timing.fs / 50.0, pic, h_off);
            st = crt.advance(a, b, live, &mut out);
            if (frames - f) as f64 <= keep * 60.0 {
                kept.extend(out.iter().map(|s| (a + s.t as f64 * (b - a), *s)));
            }
        }
        (crt, kept, st)
    }

    /// Vertical field of the first beam sample of each line, grouped by field: a gap of more
    /// than a few lines in time starts a new field.
    fn lines_by_field(samples: &[(f64, BeamSample)], t_line: f64) -> Vec<Vec<f32>> {
        let mut fields: Vec<Vec<f32>> = Vec::new();
        let mut last = f64::NEG_INFINITY;
        for (t, s) in samples {
            if t - last > 4.0 * t_line || fields.is_empty() {
                fields.push(Vec::new());
            }
            // Lines are 0.16 of a line apart in time (the horizontal blanking).
            if t - last > 0.08 * t_line {
                fields.last_mut().unwrap().push(s.bv);
            }
            last = *t;
        }
        fields
    }

    fn white(_: u64, _: f64) -> f32 {
        1.0
    }
    fn none(_: u64) -> f64 {
        0.0
    }

    /// The second field's lines must land half a line spacing from the first field's, from the
    /// V drive's timing alone, in both systems.
    #[test]
    fn interlace_comes_from_the_drive_timing() {
        for (timing, lines) in [(Timing::LINES_525, 262.5), (Timing::LINES_625, 312.5)] {
            let t_line = timing.fs / timing.fh;
            let (_, s, st) = run(timing, lines, 0.5, 0.1, &quiet(), &white, &none);
            assert!((st.h_freq as f64 - timing.fh).abs() < 1.0, "{st:?}");
            assert!((st.v_freq as f64 - timing.field_rate).abs() < 0.1, "{st:?}");
            let f = lines_by_field(&s, t_line);
            assert!(f.len() >= 4, "{}", f.len());
            for w in f[1..f.len() - 1].windows(2) {
                let spacing = (w[0][1] - w[0][0]).abs();
                let diff = (w[0][0] - w[1][0]).abs() / spacing;
                assert!((diff - 0.5).abs() < 0.05, "{timing:?}: fields differ by {diff} of a line");
            }
        }
    }

    /// Progressive (262 lines a field): every field on the same lines.
    #[test]
    fn whole_line_fields_repeat_the_same_lines() {
        let timing = Timing::LINES_525;
        let (_, s, _) = run(timing, 262.0, 0.5, 0.1, &quiet(), &white, &none);
        let f = lines_by_field(&s, timing.fs / timing.fh);
        for w in f[1..f.len() - 1].windows(2) {
            let spacing = (w[0][1] - w[0][0]).abs();
            assert!((w[0][0] - w[1][0]).abs() / spacing < 0.05);
        }
    }

    /// A long field keeps its line spacing and scans further down; it doesn't squeeze its lines.
    #[test]
    fn an_off_rate_field_keeps_its_line_spacing() {
        let timing = Timing::LINES_525;
        let t_line = timing.fs / timing.fh;
        let (crt, s, st) = run(timing, 280.0, 0.5, 0.1, &quiet(), &white, &none);
        assert!((st.v_freq - 56.2).abs() < 0.2, "{st:?}");
        let f = lines_by_field(&s, t_line);
        let (_, n, _) = run(timing, 262.0, 0.5, 0.1, &quiet(), &white, &none);
        let g = lines_by_field(&n, t_line);
        let spacing = |l: &Vec<f32>| (l[100] - l[99]).abs();
        let (a, b) = (spacing(&f[1]), spacing(&g[1]));
        assert!((a / b - 1.0).abs() < 0.01, "{a} {b}");
        // It scans past where the nominal field ends.
        let range = |l: &Vec<f32>| l.iter().fold(f32::MIN, |m, &x| m.max(x)) - l.iter().fold(f32::MAX, |m, &x| m.min(x));
        assert!(range(&f[1]) > range(&g[1]) + 10.0 * b, "{} {}", range(&f[1]), range(&g[1]));
        let _ = crt;
    }

    /// V drive slightly off rate: the picture rolls, each field starting at a different
    /// place in the picture's lines, while the raster itself stays put.
    #[test]
    fn a_slow_v_drive_rolls_the_picture() {
        let timing = Timing::LINES_525;
        let t_line = timing.fs / timing.fh;
        // Black bar on lines 100 to 110 of the source; fields 263 lines long against
        // 262.5 source lines, so the bar moves up the screen field by field.
        let host_field = 263.0 * t_line;
        let mut crt = Crt::new(TubeParams::default(), timing);
        let live = quiet();
        let (mut out, mut bar_at) = (Vec::new(), Vec::new());
        let (mut next_line, mut next_field) = (0u64, 0u64);
        let src_field = 262.5;
        let frame = timing.fs / 60.0;
        for f in 0..30u32 {
            let (a, b) = (f as f64 * frame, (f + 1) as f64 * frame);
            while (next_line as f64 * t_line).min(next_field as f64 * host_field) < b + timing.fs / 50.0 {
                let (tl, tf) = (next_line as f64 * t_line, next_field as f64 * host_field);
                if tf <= tl {
                    crt.push_vdrive(tf);
                    next_field += 1;
                } else {
                    crt.push_hdrive(tl);
                    let src_line = (next_line as f64 % src_field) as u32;
                    let y = if (100..110).contains(&src_line) { 0.0 } else { 1.0 };
                    crt.push_line(tl + 122.0 / 13.5e6 * timing.fs, timing.fs / 13.5e6, &[[y; 3]; 720]);
                    next_line += 1;
                }
            }
            crt.advance(a, b, &live, &mut out);
            // The bar is a gap of ten dark lines between lit ones (10.2 lines in time; the
            // vertical flyback's gap is 9.6): where it starts.
            if let Some(w) = out.windows(2).find(|w| (w[1].t - w[0].t) as f64 * frame > 9.9 * t_line && (w[1].t - w[0].t) as f64 * frame < 11.0 * t_line) {
                bar_at.push(w[0].bv);
            }
        }
        assert!(bar_at.len() > 10, "{}", bar_at.len());
        // Half a line a field, the same way every field: about fifteen lines in thirty frames.
        let steady = bar_at.windows(2).all(|w| w[1] >= w[0]);
        let drift = (bar_at[bar_at.len() - 1] - bar_at[0]).abs();
        assert!(steady && drift > 1e-4, "the bar should roll steadily: {bar_at:?}");
    }

    /// H drive late on some lines: those lines fly back later and start from further right;
    /// the next line, on time again, is where it should be. The slope never changes.
    #[test]
    fn a_tearing_h_drive_moves_lines_not_their_scale() {
        let timing = Timing::LINES_525;
        let t_line = timing.fs / timing.fh;
        let late = 10.0;
        let tear = |l: u64| if l % 262 >= 150 && l % 262 < 160 { late * ((l % 262) - 149) as f64 } else { 0.0 };
        let (_, torn, _) = run(timing, 262.5, 0.3, 0.05, &quiet(), &white, &tear);
        let (_, clean, _) = run(timing, 262.5, 0.3, 0.05, &quiet(), &white, &none);
        // Horizontal field at the first beam sample of each line.
        let starts = |s: &[(f64, BeamSample)]| -> Vec<(f64, f32, f32)> {
            let mut v = Vec::new();
            let mut last = f64::NEG_INFINITY;
            for (t, b) in s {
                if t - last > 0.08 * t_line {
                    v.push((*t, b.bh, b.bv));
                }
                last = *t;
            }
            v
        };
        let (a, b) = (starts(&torn), starts(&clean));
        // Same scan speed: field per stream sample within a line, everywhere.
        let speed = |s: &[(f64, BeamSample)]| {
            let i = s.len() / 3;
            (s[i + 1].1.bh - s[i].1.bh) as f64 / (s[i + 1].0 - s[i].0)
        };
        assert!((speed(&torn) / speed(&clean) - 1.0).abs() < 0.02);
        // Some line starts moved, and by about the delay.
        let moved = a.iter().zip(&b).filter(|(x, y)| (x.1 - y.1).abs() > 1e-6).count();
        assert!(moved >= 5, "{moved}");
        assert!(moved < a.len() / 4, "{moved} of {}", a.len());
    }

    /// The tube adds no beam limiter and no video low-pass: a full-white field fires the same
    /// current per sample as a single white line, and a black-to-white step is sharp.
    #[test]
    fn no_beam_limiter_and_no_video_lowpass() {
        let timing = Timing::LINES_625;
        let live = LiveParams { black_glow: 0.0, ..Default::default() };
        let (_, full, _) = run(timing, 312.5, 0.3, 0.02, &live, &white, &none);
        let one = |_: u64, l: f64| if (l - 150.0).abs() < 0.6 { 1.0 } else { 0.0 };
        let (_, single, _) = run(timing, 312.5, 0.3, 0.02, &live, &one, &none);
        let peak = |s: &[(f64, BeamSample)]| s.iter().map(|x| x.1.current[1]).fold(0.0, f32::max);
        assert!((peak(&full) / peak(&single) - 1.0).abs() < 1e-4, "{} {}", peak(&full), peak(&single));
        // Step: half black, half white, along one line.
        let mut crt = Crt::new(TubeParams::default(), timing);
        crt.run_limit = 1;
        let pitch = timing.fs / 13.5e6;
        let rgb: Vec<[f32; 3]> = (0..720).map(|k| if k < 360 { [0.0; 3] } else { [1.0; 3] }).collect();
        crt.push_vdrive(0.0);
        for l in 0..40 {
            let h = l as f64 * timing.fs / timing.fh;
            crt.push_hdrive(h);
            crt.push_line(h + 132.0 / 13.5e6 * timing.fs, pitch, &rgb);
        }
        let mut out = Vec::new();
        crt.advance(0.0, 30.0 * timing.fs / timing.fh, &live, &mut out);
        let max = out.iter().map(|s| s.current[0]).fold(0.0, f32::max);
        // Every sample is either off or at full current: nothing in between.
        assert!(out.iter().all(|s| s.current[0] < 1e-9 || (s.current[0] / max - 1.0).abs() < 1e-5));
        assert!(!out.is_empty());
    }

    /// Missing drive is the host's fault: the ramps run on to their limit and stop there,
    /// and no oscillator of the tube's own makes up pulses.
    #[test]
    fn no_drive_no_timing_of_its_own() {
        let timing = Timing::LINES_525;
        let mut crt = Crt::new(TubeParams::default(), timing);
        let live = LiveParams { black_glow: 0.0, ..Default::default() };
        crt.push_vdrive(0.0);
        crt.push_hdrive(0.0);
        let mut out = Vec::new();
        let st = crt.advance(0.0, timing.fs / 60.0, &live, &mut out);
        assert_eq!(st.fields, 1);
        assert!(out.is_empty(), "no line drive, black glow off: no beam");
        let (s, blank) = crt.h.at(timing.fs / 60.0);
        assert!(!blank && (s - RAMP_LIMIT).abs() < 1e-9);
    }
}
