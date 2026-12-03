//! Sync separator (in the manner of an LM1881-type chip) working on a
//! composite-sync gate (1 while the signal is below the sync threshold).
//!
//! * **H sync** — one pulse per line, of the standard's H-sync width, from
//!   the leading edge of the sync pulse. Edges less than ¾ of a line after
//!   the last accepted one are ignored, so the equalising pulses and the
//!   serrations of the vertical interval (twice the line rate) are removed
//!   and H sync runs on steadily through it.
//! * **V sync** — starts when a sync pulse lasts longer than twice the
//!   H-sync width (only the broad pulses of the vertical sync do; H pulses
//!   and equalising pulses are shorter) and ends a quarter line after the
//!   last broad pulse. So V sync is high for about the broad pulses (plus a
//!   quarter line). Integer counting, as the pulse-width discriminator of a
//!   sync-separator chip (cheaper than an integrator, same result).
//! * **Field** — taken when V sync starts: if it starts near the middle of
//!   a line (the vertical sync of the field that begins with a half line)
//!   the field is 1, otherwise 0. Held until the next V sync.
//! * **Burst gate** — the back porch where the colour burst sits, after
//!   each accepted H edge (not during vertical sync or inside a pulse).
//!
//! Everything follows the incoming signal's own timing (an unstable or
//! unlocked source moves its H / V sync with it).

use crate::standard::Standard;

#[derive(Clone)]
pub struct SyncSep {
    /// Nominal line period, H pulse width, burst gate start and width,
    /// broad-pulse threshold and V-sync hold-off (samples).
    line: i64,
    hw: i64,
    bst: i64,
    bw: i64,
    broad: u32,
    v_end: u32,
    t: i64,
    last_h: i64,
    prev: bool,
    /// Samples the current sync pulse has lasted / since the last broad pulse.
    run: u32,
    since: u32,
    v: bool,
    field: f32,
}

impl SyncSep {
    pub fn new(std: &Standard) -> Self {
        let fs = std.fs;
        let burst_w = if std.fsc > 0.0 { std.burst_cycles / std.fsc } else { 2.5e-6 };
        let line = std.spl as i64;
        SyncSep {
            line,
            hw: (std.hsync_w * fs).round() as i64,
            bst: (std.burst_start * fs).round() as i64,
            bw: (burst_w * fs).round() as i64,
            // a pulse longer than twice the H-sync width is a broad pulse
            broad: (2.0 * std.hsync_w * fs).round() as u32,
            // V sync ends a quarter line after the last broad pulse (longer
            // than the serrations between broad pulses)
            v_end: (line / 4) as u32,
            t: 0,
            last_h: i64::MIN / 2,
            prev: false,
            run: 0,
            since: u32::MAX / 2,
            v: false,
            field: 0.0,
        }
    }

    /// One sample of the sync gate → [H sync, V sync, field, burst gate] (0 / 1).
    #[inline(always)]
    pub fn step(&mut self, g: bool) -> [f32; 4] {
        let t = self.t;
        // H: leading edges at least ¾ line apart (equalising pulses and
        // serrations come every half line and are skipped)
        if g && !self.prev && 4 * (t - self.last_h) > 3 * self.line {
            self.last_h = t;
        }
        self.prev = g;
        let dt = t - self.last_h;
        let h = dt < self.hw;
        // V: a broad pulse starts (or keeps) vertical sync
        if g {
            self.run = self.run.saturating_add(1);
            if self.run >= self.broad {
                self.since = 0;
                if !self.v {
                    self.v = true;
                    // V sync starting in the middle of a line: the field
                    // that begins with a half line
                    let ph = (t - self.last_h).rem_euclid(self.line);
                    self.field = if 4 * ph >= self.line && 4 * ph < 3 * self.line { 1.0 } else { 0.0 };
                }
            }
        } else {
            self.run = 0;
            self.since = self.since.saturating_add(1);
            if self.v && self.since > self.v_end {
                self.v = false;
            }
        }
        self.t += 1;
        // the back porch (not during vertical sync, nor inside a pulse)
        let burst = dt >= self.bst && dt < self.bst + self.bw && !g && !self.v;
        [h as u8 as f32, self.v as u8 as f32, self.field, burst as u8 as f32]
    }
}

/// Added to the input filter's every step: its state settles 5·10⁻¹⁸ V above
/// the input instead of decaying toward 0 V into subnormal floats (25× slower;
/// a snap to the input instead cost a compare in the loop's chain).
const SUBNORMAL_GUARD: f32 = 1e-18;

/// (v0.8.137) The input of a sync-separator chip as the LM1881 has it (TI
/// datasheet SNLS384G): the signal AC-coupled (0.1 µF) into a sync-tip clamp
/// that charges the coupling capacitor with up to 0.8 mA whenever the input
/// falls below the clamp level and discharges it with 11 µA otherwise, so the
/// sync tips sit at the clamp level whatever the signal's DC level and
/// amplitude (0.5–2 V p-p); its comparator slices a fixed 70 mV (typ., 55–85)
/// above them — near the middle of the sync for a 0.5 V p-p signal, at 11 %
/// of it for 2 V p-p. Optionally the datasheet's input low-pass (620 Ω and
/// 510 pF: 500 kHz, the subcarrier −18 dB) before it, which keeps chroma and
/// noise dipping toward the tips from being taken for sync. A signal with
/// nothing below its black level gets its blacks clamped as the "tips".
#[derive(Clone)]
pub struct TipClamp {
    /// The coupling capacitor's voltage (V) when it last charged, and the
    /// samples since: it only discharges between the tips that charge it, so
    /// its voltage is `c0 − leak · since` — in this form no sample's voltage
    /// waits on the one before (as `c −= leak` did: a chain of ~5 ns per
    /// sample with the filter's). The clamped input is `input + c`, its
    /// lowest level (the sync tips) at 0.
    c0: f32,
    since: u32,
    /// Most the clamp charges, and the discharge, per sample (V).
    charge: f32,
    leak: f32,
    /// Input low-pass: state and coefficient (1 = no filter).
    lp: f32,
    a: f32,
}

impl TipClamp {
    pub fn new(fs: f64, filter: bool) -> Self {
        // the typical application's coupling capacitor
        const C: f64 = 0.1e-6;
        let dt = 1.0 / fs;
        let mut t = TipClamp { c0: 0.0, since: 0, charge: (0.8e-3 / C * dt) as f32, leak: (11e-6 / C * dt) as f32, lp: 0.0, a: 1.0 };
        t.set_filter(fs, filter);
        t
    }

    /// The input filter in or out (the clamp keeps its charge).
    pub fn set_filter(&mut self, fs: f64, on: bool) {
        // one RC pole: 620 Ω, 510 pF (316 ns)
        self.a = if on { (1.0 - (-1.0 / (620.0 * 510e-12 * fs)).exp()) as f32 } else { 1.0 };
    }

    pub fn filtered(&self) -> bool {
        self.a < 1.0
    }

    /// The input filter's step.
    #[inline(always)]
    fn filt(a: f32, lp: f32, x: f32) -> f32 {
        if a < 1.0 {
            (1.0 - a) * lp + (a * x + SUBNORMAL_GUARD)
        } else {
            x
        }
    }

    /// One input sample → (the separator's input before the coupling: the
    /// sample through the input filter, V; the coupling capacitor's voltage
    /// at this sample). The clamped input is `lp + c` (the unfiltered sample
    /// clamped: `x + c`); the clamp then charges or discharges.
    #[inline(always)]
    pub fn step(&mut self, x: f32) -> (f32, f32) {
        self.lp = Self::filt(self.a, self.lp, x);
        let c = self.c0 - self.leak * self.since as f32;
        let pin = self.lp + c;
        if pin < 0.0 {
            self.c0 = c + (-pin).min(self.charge);
            self.since = 0;
        } else {
            self.since = self.since.saturating_add(1);
        }
        (self.lp, c)
    }
}

/// (v0.8.137) The standard's composite sync at video level for every sample of
/// a frame: 0 V at blanking, the sync tips at the standard's sync level
/// (−40 IRE, −286 mV, for 525 lines; −300 mV for 625), H, equalising and
/// broad pulses on each half line as the line table has them, with the
/// standard's raised-cosine edges — the Encoder's own sync (the same pulse
/// templates), i.e. a sync generator's composite sync output, band-limited so
/// it can be added to a picture as it is.
pub fn csync_table(std: &Standard) -> Vec<f32> {
    use crate::dsp::rc_step;
    use crate::standard::Pulse;
    let spl = std.spl;
    let half = spl / 2;
    // (the second half's template a sample longer when the line has an odd count)
    let mk = |w: f64, n: usize| -> Vec<f32> {
        (0..n)
            .map(|j| {
                let t = std.t_of(j as f64);
                if w > 0.0 {
                    (std.v_sync as f64 * (rc_step(t, std.sync_rise) - rc_step(t - w, std.sync_rise))) as f32
                } else {
                    0.0
                }
            })
            .collect()
    };
    // templates per pulse kind (Pulse order: none, H, equalising, broad), for
    // the first and the second half of a line
    let widths = [0.0, std.hsync_w, std.eq_w, std.broad_w];
    let first: Vec<Vec<f32>> = widths.iter().map(|&w| mk(w, half)).collect();
    let second: Vec<Vec<f32>> = widths.iter().map(|&w| mk(w, spl - half)).collect();
    let idx = |p: Pulse| p as usize;
    let mut out = vec![0.0f32; spl * std.lines];
    for (line, li) in out.chunks_mut(spl).zip(std.line_table(0)) {
        line[..half].copy_from_slice(&first[idx(li.first)]);
        line[half..].copy_from_slice(&second[idx(li.second)]);
    }
    out
}

/// The separator's outputs for every sample of a frame of the ideal raster
/// (bit 0 H sync, 1 V sync, 2 field, 3 burst gate): run over the frame's
/// sync gate twice so the second pass starts settled.
pub fn raster_table(std: &Standard, sync: &[u8]) -> Vec<u8> {
    let mut s = SyncSep::new(std);
    for &g in sync {
        s.step(g != 0);
    }
    sync.iter()
        .map(|&g| {
            let o = s.step(g != 0);
            (o[0] as u8) | (o[1] as u8) << 1 | (o[2] as u8) << 2 | (o[3] as u8) << 3
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::patch::Raster;
    use crate::standard::System;

    #[test]
    fn separator_on_the_ideal_raster() {
        for sys in System::ALL {
            let std = Standard::new(sys);
            let r = Raster::new(&std);
            let tab = raster_table(&std, &r.sync);
            let bit = |p: usize, b: u8| (tab[p] >> b) & 1;
            let rises = |b: u8| (0..tab.len()).filter(|&p| bit(p, b) == 1 && bit((p + tab.len() - 1) % tab.len(), b) == 0).collect::<Vec<_>>();
            // one H pulse per line, about a line apart, also through the vertical interval
            let h = rises(0);
            assert_eq!(h.len(), std.lines, "{sys:?} H pulses");
            for w in h.windows(2) {
                let d = (w[1] - w[0]) as f64 / std.spl as f64;
                assert!((d - 1.0).abs() < 0.02, "{sys:?} H spacing {d}");
            }
            // two V syncs per frame, half a frame apart
            let v = rises(1);
            assert_eq!(v.len(), 2, "{sys:?} V syncs");
            let dv = (v[1] - v[0]) as f64 / tab.len() as f64;
            assert!((dv - 0.5).abs() < 0.01, "{sys:?} V spacing {dv}");
            // V sync lasts about the broad pulses (2.5–3 lines) plus a quarter line
            for &s in &v {
                let len = (s..s + 6 * std.spl).take_while(|&p| bit(p % tab.len(), 1) == 1).count() as f64 / std.spl as f64;
                assert!((2.4..3.6).contains(&len), "{sys:?} V length {len} lines");
            }
            // the field alternates, and matches the raster's own field numbering
            let f0 = bit(v[0] + 10, 2);
            let f1 = bit(v[1] + 10, 2);
            assert_ne!(f0, f1, "{sys:?} field");
            for &s in &v {
                let line = (s + std.spl) / std.spl % std.lines;
                assert_eq!(bit(s + 10, 2), r.field_of_line[line], "{sys:?} field vs raster at line {line}");
            }
            // the burst gate lies in the blanking, after H sync
            for p in 0..tab.len() {
                if bit(p, 3) == 1 {
                    assert_eq!(r.blank[p], 1, "{sys:?} burst gate in picture at {p}");
                    assert_eq!(r.sync[p], 0, "{sys:?} burst gate in sync at {p}");
                }
            }
        }
    }

    /// (v0.8.137) The Sync / ramp generator's Comp. sync is the Encoder's own sync: in the
    /// blanking of a black picture (no colour, no setup) the Encoder's output and the table agree;
    /// the tips reach the standard's sync level. Sliced at half depth and separated, its H sync
    /// starts at 0H (the line's first sample after the leading edge's 50 % point) on every line.
    #[test]
    fn composite_sync_is_the_encoders() {
        use crate::encoder::{encoder_params, EncSrc, Encoder};
        for sys in System::ALL {
            let std = Standard::new(sys);
            let r = Raster::new(&std);
            let cs = csync_table(&std);
            assert_eq!(cs.len(), r.frame_len);
            let tip = cs.iter().cloned().fold(f32::MAX, f32::min);
            assert!((tip - std.v_sync as f32).abs() < 1e-4, "{sys:?} tip {tip} vs {}", std.v_sync);
            let mut enc = Encoder::new(std.clone());
            let mut ep = encoder_params();
            ep.set("color", 0.0);
            ep.set("setup", 1.0);
            for k in ["vits", "cc", "teletext", "wss"] {
                ep.set(k, 0.0);
            }
            let black = vec![0.0f32; r.frame_len];
            let mut out = vec![0.0f32; std.samples_per_frame()];
            enc.encode_slices(EncSrc::Raster([&black, &black, &black]), &mut out, None, &ep);
            let worst = (0..r.frame_len).filter(|&p| r.blank[p] == 1).map(|p| (out[p] - cs[p]).abs()).fold(0.0f32, f32::max);
            assert!(worst < 2e-3, "{sys:?}: encoder vs comp. sync differ by {worst} V in the blanking");
            let half = 0.5 * std.v_sync as f32;
            let gate: Vec<u8> = cs.iter().map(|&v| (v < half) as u8).collect();
            let tab = raster_table(&std, &gate);
            let n = tab.len();
            let rises: Vec<usize> = (0..n).filter(|&p| tab[p] & 1 == 1 && tab[(p + n - 1) % n] & 1 == 0).collect();
            assert_eq!(rises.len(), std.lines, "{sys:?} H pulses");
            for &p in &rises {
                let k = (p % std.spl) as f64;
                // 0H: t = 0 at sample `lead`; the first sample past the 50 % point
                assert!((k - std.lead as f64).abs() <= 1.0, "{sys:?} H sync at sample {k} of the line, 0H at {}", std.lead);
            }
        }
    }

    /// (v0.8.137) The LM1881 input: whatever the signal's size (0.5–2 V p-p) and DC level, the
    /// sync tips are clamped and sliced 70 mV above them — one H sync per line and two V syncs
    /// per frame from a halved, a doubled and a DC-shifted composite sync alike. A fixed −0.15 V
    /// level (the only slicing before v0.8.137) finds nothing in the halved one (tips at −143 mV)
    /// and takes the whole of the shifted one (blanking at −0.3 V) for sync.
    #[test]
    fn tip_clamp_slices_any_size_and_level() {
        for sys in [System::NtscM, System::PalBG] {
            let std = Standard::new(sys);
            let cs = csync_table(&std);
            let count = |gain: f32, dc: f32, clamp: bool, filter: bool| -> (usize, usize) {
                let mut tc = TipClamp::new(std.fs, filter);
                let mut sep = SyncSep::new(&std);
                let (mut h, mut v, mut ph, mut pv) = (0, 0, 0.0, 0.0);
                // two frames to settle (the coupling capacitor charges from 0 V), the third counted
                for f in 0..3 {
                    for &c0 in &cs {
                        let x = gain * c0 + dc;
                        let (lp, c) = tc.step(x);
                        let g = if clamp { lp + c < 0.07 } else { lp < -0.15 };
                        let o = sep.step(g);
                        if f == 2 {
                            h += (o[0] > 0.5 && ph < 0.5) as usize;
                            v += (o[1] > 0.5 && pv < 0.5) as usize;
                        }
                        (ph, pv) = (o[0], o[1]);
                    }
                }
                (h, v)
            };
            for (gain, dc) in [(1.0, 0.0), (0.5, 0.0), (2.0, 0.0), (1.0, 0.5), (0.5, -0.3)] {
                for filter in [false, true] {
                    let (h, v) = count(gain, dc, true, filter);
                    assert!(h.abs_diff(std.lines) <= 1 && v == 2, "{sys:?} ×{gain} {dc:+} V filter {filter}: {h} H, {v} V");
                }
            }
            // the old fixed level: nothing from the halved signal, garbage from the shifted one
            let (h, _) = count(0.5, 0.0, false, false);
            assert_eq!(h, 0, "{sys:?} fixed level, halved");
            let (h, v) = count(0.5, -0.3, false, false);
            assert!(h.abs_diff(std.lines) > 1 || v != 2, "{sys:?} fixed level, shifted: {h} H {v} V");
        }
    }
}

