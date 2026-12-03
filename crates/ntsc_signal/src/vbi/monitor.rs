//! Receiver-side VBI monitor: VITC reader, teletext packet statistics and
//! closed-caption reception state, summarised in [`VbiStatus`].
//!
//! The receiver hands over the samples of a handful of vertical-interval
//! lines per field (only the lines [`VbiMonitor::wants`] asks for), so the
//! cost is a few µs per line: VITC on 2 lines per field, teletext on ≤ 16
//! lines per field (625-line only), nothing else.
//!
//! Like real equipment the monitor does not know what the transmitter
//! inserted; it relies on the line conventions of the services:
//! * VITC on 14/16 + 277/279 (525) or 19/21 + 332/334 (625), see `vitc.rs`.
//! * Teletext on 7–22 / 320–335 (625). A line counts as a teletext line when
//!   a clock run-in followed by the framing code is found on it
//!   (`teletext::check_line`, independent of the signal level) in this and
//!   recent frames, or when it carried packets in most recent frames (then a
//!   missing packet is a lost one); it is OK when framing code and the
//!   Hamming-protected address decode. A run-in look-alike without framing
//!   code (band-limited noise on an RF picture) is no packet. Only fields
//!   with V locked count.
//! * CC: the receiver's existing line-21 caption decoder reports per frame
//!   whether a caption waveform (run-in + start bits) was found and whether
//!   both bytes had good parity.
//!
//! All percentages are over a sliding window of ≈ 1 s of fields.

use super::{teletext, vitc};
use ntsc_base::standard::{Scan, Standard};
use std::collections::VecDeque;

/// VBI reception summary (part of the receiver status).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct VbiStatus {
    /// Fraction of received caption pairs with correct parity over ≈ 1 s;
    /// None when no caption waveform was seen in that time.
    pub cc: Option<f32>,
    /// Fraction of teletext lines decoded OK (framing + Hamming) over ≈ 1 s;
    /// None when no teletext-like lines were seen.
    pub ttx: Option<f32>,
    /// Last VITC time code with a good CRC (h, m, s, f).
    pub vitc_tc: Option<[u8; 4]>,
    /// Fraction of VITC lines with a good CRC over ≈ 1 s; None when no VITC
    /// was seen for ≈ 2 s.
    pub vitc_ok: Option<f32>,
}

impl VbiStatus {
    /// Compact one-line summary, e.g.
    /// `VBI: CC ok · Teletext 97 % · VITC 00:01:02:03 (100 %)`; None if
    /// nothing is present.
    pub fn summary(&self) -> Option<String> {
        let mut parts = Vec::new();
        if let Some(c) = self.cc {
            parts.push(if c >= 0.95 { "CC ok".to_string() } else { format!("CC {:.0} %", c * 100.0) });
        }
        if let Some(t) = self.ttx {
            parts.push(format!("Teletext {:.0} %", t * 100.0));
        }
        if let Some(v) = self.vitc_ok {
            let tc = self.vitc_tc.map(vitc::tc_string).unwrap_or_else(|| "--:--:--:--".into());
            parts.push(format!("VITC {tc} ({:.0} %)", v * 100.0));
        }
        (!parts.is_empty()).then(|| format!("VBI: {}", parts.join(" · ")))
    }
}

/// Sliding window of per-field (good, total) counts.
#[derive(Default)]
struct Win {
    q: VecDeque<(u32, u32)>,
    good: u32,
    total: u32,
}

impl Win {
    fn push(&mut self, good: u32, total: u32, len: usize) {
        self.q.push_back((good, total));
        self.good += good;
        self.total += total;
        while self.q.len() > len.max(1) {
            let (g, t) = self.q.pop_front().unwrap();
            self.good -= g;
            self.total -= t;
        }
    }
    fn ratio(&self) -> Option<f32> {
        (self.total > 0).then(|| self.good as f32 / self.total as f32)
    }
}

#[derive(Default)]
pub struct VbiMonitor {
    cc: Win,
    ttx: Win,
    vitc: Win,
    /// fields since a VITC line was last seen (sync pattern present)
    vitc_age: u32,
    last_tc: Option<[u8; 4]>,
    /// Per teletext line (7–22, 320–335 as 0..32): how sure the monitor is
    /// that the line carries teletext — +1 for every frame a run-in with
    /// its framing code is found on it, −1 for every frame without
    /// (0..=TTX_SURE); packets on a line count from 2 on. A line it
    /// is sure of (≥ 2: data in most recent frames, so not a one-off line
    /// misnumbered while the receiver settles) that now shows no run-in
    /// (noise drowned it, a recorder in the path lost it) is a lost packet, not
    /// "no teletext"; when the service stops it is forgotten in a few
    /// frames.
    ttx_hits: [u8; 32],
    // per-field accumulators
    f_ttx: (u32, u32),
    f_vitc: (u32, u32),
    pub status: VbiStatus,
}

impl VbiMonitor {
    pub fn new() -> Self {
        VbiMonitor { vitc_age: u32::MAX, ..Default::default() }
    }

    /// Frame line number (1-based) of receiver output row `row` (rows are
    /// half-lines since the first broad pulse of the field minus
    /// `row_base_half`; field-1 and field-2 rows have opposite parity).
    pub fn line_of_row(std: &Standard, row: i64) -> Option<usize> {
        // half-line index of the first broad pulse of field 1 / field 2
        let (hb1, hb2) = match std.scan {
            Scan::L525 => (6, 531),
            Scan::L625 => (0, 625),
        };
        let rb = std.row_base_half as i64;
        let hb = if (row + rb + hb1).rem_euclid(2) == 0 { hb1 } else { hb2 };
        let l = (row + rb + hb) / 2 + 1;
        (1..=std.lines as i64).contains(&l).then_some(l as usize)
    }

    /// Does the monitor want the samples of line `line_no`?
    pub fn wants(std: &Standard, line_no: usize) -> bool {
        vitc::is_vitc_line(std, line_no) || (std.scan == Scan::L625 && matches!(line_no, 7..=22 | 320..=335))
    }

    /// One VBI line. `x`: samples, `t0`: fractional index of 0H in `x`,
    /// `blank`: blanking level (V), `white`: white − blanking at the input (V).
    pub fn feed_line(&mut self, std: &Standard, line_no: usize, x: &[f32], t0: f64, blank: f32, white: f32) {
        if vitc::is_vitc_line(std, line_no) {
            self.f_vitc.1 += 1;
            if let Some(r) = vitc::slice(std, x, t0, blank, white) {
                if r.sync_ok >= 6 {
                    // Present only after a word with a good CRC (in the last
                    // 2 s): sync pairs alone are no proof — the slicer
                    // re-times each group on the nearest falling edge, which
                    // any data with edges everywhere provides (tape-smeared
                    // teletext on 625-line lines 19 / 21 read as "VITC 0 %"
                    // before v0.8.98). Once present, a line with sync pairs
                    // but a bad CRC is a damaged VITC line.
                    let ok = vitc::crc_ok(&r.word);
                    if ok {
                        self.vitc_age = 0;
                        self.f_vitc.0 += 1;
                        self.last_tc = Some(vitc::decode_tc(&r.word));
                    }
                    if ok || (self.vitc_age as usize) < 2 * fields_per_sec(std) {
                        return; // a VITC line, not teletext
                    }
                }
            }
        }
        if std.scan == Scan::L625 && matches!(line_no, 7..=22 | 320..=335) {
            let k = if line_no <= 22 { line_no - 7 } else { line_no - 320 + 16 };
            let r = teletext::check_line(std, x, t0, blank, white);
            let h = &mut self.ttx_hits[k];
            // a packet is a run-in confirmed by the framing code; a run-in
            // alone (noise can mimic one) is no packet, and on a line not
            // known to carry teletext it is not a lost one either
            if matches!(r, teletext::TtxLine::NoData | teletext::TtxLine::NoFraming) {
                if *h >= 2 {
                    self.f_ttx.1 += 1;
                }
                *h = h.saturating_sub(1);
                return;
            }
            *h = (*h + 1).min(TTX_SURE);
            // counted once the line has carried framing codes in recent
            // frames: a single chance 0x27 in noise (1 in 256 of the
            // run-in look-alikes) is not reported as a teletext service
            if *h >= 2 {
                self.f_ttx.1 += 1;
                if r == teletext::TtxLine::Ok {
                    self.f_ttx.0 += 1;
                }
            }
        }
    }

    /// The receiver's V is not locked: its line numbers mean nothing, the
    /// teletext line history is forgotten.
    pub fn unlocked(&mut self) {
        self.ttx_hits = [0; 32];
    }

    /// Caption line result for this field (field 1 of 525-line systems
    /// only): `found` = waveform present, `parity_ok` = both bytes good.
    pub fn feed_cc(&mut self, found: bool, parity_ok: bool, std: &Standard) {
        let len = fields_per_sec(std) / 2; // one caption line per frame
        self.cc.push((found && parity_ok) as u32, found as u32, len);
    }

    /// Close a field: update the windows and the status.
    pub fn end_field(&mut self, std: &Standard) {
        let len = fields_per_sec(std);
        self.ttx.push(self.f_ttx.0, self.f_ttx.1, len);
        self.vitc.push(self.f_vitc.0, self.f_vitc.1, len);
        self.f_ttx = (0, 0);
        self.f_vitc = (0, 0);
        self.vitc_age = self.vitc_age.saturating_add(1);
        let vitc_present = (self.vitc_age as usize) < 2 * len;
        if !vitc_present {
            self.last_tc = None;
        }
        self.status = VbiStatus {
            cc: if std.scan == Scan::L525 { self.cc.ratio() } else { None },
            ttx: self.ttx.ratio(),
            vitc_tc: self.last_tc,
            vitc_ok: if vitc_present { self.vitc.ratio() } else { None },
        };
    }
}

/// Ceiling of `VbiMonitor::ttx_hits`.
const TTX_SURE: u8 = 4;

fn fields_per_sec(std: &Standard) -> usize {
    (2.0 * std.fh / std.lines as f64).round() as usize
}

#[cfg(test)]
mod tests {
    use super::*;
    use ntsc_base::standard::System;

    #[test]
    fn rows_to_lines() {
        let n = Standard::new(System::NtscM);
        assert_eq!(VbiMonitor::line_of_row(&n, -3), Some(21));
        assert_eq!(VbiMonitor::line_of_row(&n, -2), Some(284));
        assert_eq!(VbiMonitor::line_of_row(&n, -17), Some(14));
        assert_eq!(VbiMonitor::line_of_row(&n, -12), Some(279));
        let p = Standard::new(System::PalBG);
        assert_eq!(VbiMonitor::line_of_row(&p, 0), Some(23));
        assert_eq!(VbiMonitor::line_of_row(&p, -8), Some(19));
        assert_eq!(VbiMonitor::line_of_row(&p, -7), Some(332));
        assert_eq!(VbiMonitor::line_of_row(&p, -32), Some(7));
        assert_eq!(VbiMonitor::line_of_row(&p, -31), Some(320));
    }

    /// Generator → receiver round trip: returns the receiver's VBI status
    /// and the frame counter of the last encoded frame. Also prints the
    /// per-field cost of the VBI monitor alone.
    fn round_trip(sys: System, enc_set: &[(&str, f32)], frames: u64) -> (VbiStatus, u64, crate::decoder::DecoderStatus) {
        use ntsc_base::stage::{Block, FieldImage};
        let std = Standard::new(sys);
        let mut enc = crate::encoder::Encoder::new(std.clone());
        let mut dec = crate::decoder::Decoder::new(std.clone());
        let mut p = crate::encoder::encoder_params();
        for &(k, v) in enc_set {
            p.set(k, v);
        }
        // grey ramp picture
        let rgb: Vec<u8> = (0..std.width * std.height).flat_map(|i| [(i % std.width * 255 / std.width) as u8; 3]).collect();
        let img = FieldImage::from_rgb8(std.width, std.height, &rgb);
        let mut block = Block::new();
        for _ in 0..frames {
            enc.encode_block([&img, &img], &mut block, &p);
            dec.feed_block(&block);
        }
        (dec.status.vbi, enc.frame_index - 1, dec.status)
    }

    #[test]
    fn vitc_and_teletext_round_trip() {
        // NTSC: VITC + CC + copy protection; the receiver must stay locked
        let (v, last, st) = round_trip(System::NtscM, &[("vitc", 1.0), ("cp_mode", 2.0)], 40);
        println!("NTSC: {:?} {:?}", v.summary(), st);
        assert!(st.v_locked && st.h_lock_ratio > 0.99);
        assert_eq!(v.vitc_ok, Some(1.0));
        assert_eq!(v.cc, Some(1.0));
        assert_eq!(v.ttx, None);
        // the last decoded field belongs to the frame before the last encoded one (or that one)
        let tc = v.vitc_tc.unwrap();
        let std = Standard::new(System::NtscM);
        assert!(tc == vitc::timecode(&std, last) || tc == vitc::timecode(&std, last - 1), "{tc:?} vs frame {last}");
        // PAL: teletext + VITC + AGC pulses (teletext moves off the reserved lines)
        let (v, last, st) = round_trip(System::PalBG, &[("vitc", 1.0), ("cp_mode", 1.0)], 40);
        println!("PAL: {:?} {:?}", v.summary(), st);
        assert!(st.v_locked && st.h_lock_ratio > 0.99);
        assert_eq!(v.vitc_ok, Some(1.0));
        assert!(v.ttx.unwrap() > 0.99, "teletext {:?}", v.ttx);
        let std = Standard::new(System::PalBG);
        let tc = v.vitc_tc.unwrap();
        assert!(tc == vitc::timecode(&std, last) || tc == vitc::timecode(&std, last - 1));
        // PAL, defaults (no VITC): teletext on all 14 lines, no VITC reported
        let (v, _, _) = round_trip(System::PalBG, &[], 20);
        assert!(v.ttx.unwrap() > 0.99);
        assert_eq!(v.vitc_ok, None);
    }

    /// Tape-smeared teletext on the 625-line VITC lines (19 / 21 / 332 / 334)
    /// is not VITC: the slicer's per-group re-timing finds sync pairs in it,
    /// but no word has a good CRC — no VITC reported (before v0.8.98:
    /// "VITC 0 %" on VCR playback with VITC off). A real VITC through the
    /// same low-pass stays present.
    #[test]
    fn smeared_teletext_is_not_vitc() {
        use ntsc_base::stage::{Block, FieldImage};
        let std = Standard::new(System::PalBG);
        let img = FieldImage::from_rgb8(std.width, std.height, &vec![128u8; std.width * std.height * 3]);
        // (a VHS-like luma channel: 2.5 MHz low-pass)
        let lp = ntsc_base::dsp::lowpass(2.5e6, std.fs, 63);
        for vitc_on in [false, true] {
            let mut enc = crate::encoder::Encoder::new(std.clone());
            let mut p = crate::encoder::encoder_params();
            p.set("vitc", if vitc_on { 1.0 } else { 0.0 });
            let mut m = VbiMonitor::new();
            let mut b = Block::new();
            let (mut synced, spl, h) = (0usize, std.spl, lp.len() / 2);
            for _ in 0..60 {
                enc.encode_block([&img, &img], &mut b, &p);
                let mut y = vec![0.0f32; b.video.len() - 2 * h];
                ntsc_base::dsp::fir(&b.video, &lp, &mut y);
                for (fld, ls) in [(0, [19usize, 21]), (1, [332, 334])] {
                    let _ = fld;
                    for l in ls {
                        // (line l starts at sample (l − 1)·spl; the filtered
                        // signal is h samples early)
                        let a = (l - 1) * spl;
                        let x = &y[a.saturating_sub(h)..a.saturating_sub(h) + spl];
                        let t0 = std.lead as f64;
                        if vitc::slice(&std, x, t0, 0.0, std.v_white).is_some_and(|r| r.sync_ok >= 6) {
                            synced += 1;
                        }
                        m.feed_line(&std, l, x, t0, 0.0, std.v_white);
                    }
                    m.end_field(&std);
                }
            }
            if vitc_on {
                assert!(m.status.vitc_ok.is_some_and(|r| r > 0.9), "VITC lost: {:?}", m.status);
            } else {
                // (the case is there: sync pairs found in the teletext)
                // (one such line made it "present" before v0.8.98)
                assert!(synced >= 5, "smeared teletext gave sync pairs on {synced} lines only");
                assert_eq!(m.status.vitc_ok, None, "{:?}", m.status);
            }
        }
    }

    /// Teletext reception does not depend on the signal level (the slicer
    /// works from the clock run-in): ±6 dB and more give 100 %, with the
    /// ITS test lines (17/18/330/331) on, which are not teletext.
    #[test]
    fn teletext_level_independent() {
        use ntsc_base::stage::{Block, FieldImage};
        let std = Standard::new(System::PalBG);
        let p = crate::encoder::encoder_params();
        let rgb: Vec<u8> = (0..std.width * std.height).flat_map(|i| [(i % std.width * 255 / std.width) as u8; 3]).collect();
        let img = FieldImage::from_rgb8(std.width, std.height, &rgb);
        for g in [0.3f32, 0.5, 0.7, 1.0, 1.5, 2.0] {
            let mut enc = crate::encoder::Encoder::new(std.clone());
            let mut dec = crate::decoder::Decoder::new(std.clone());
            let mut block = Block::new();
            for _ in 0..40 {
                enc.encode_block([&img, &img], &mut block, &p);
                block.video.iter_mut().for_each(|v| *v *= g);
                dec.feed_block(&block);
            }
            let t = dec.status.vbi.ttx;
            println!("gain {g}: teletext {t:?}");
            assert!(t.is_some_and(|t| t > 0.99), "gain {g}: teletext {t:?}");
        }
    }

    /// Item 9 (pass 2): an RF picture without teletext — band-limited
    /// noise on the VBI lines, which now and then looks like a 3.47 MHz
    /// run-in for 2 µs — reports no teletext (before: "Teletext 0 %" most of
    /// the time). Each line here: noise through a resonator at Rb/2.
    #[test]
    fn teletext_noise_is_no_service() {
        let std = Standard::new(System::PalBG);
        let mut m = VbiMonitor::new();
        let mut rng = ntsc_base::dsp::Rng(4242);
        // 2-pole resonator at 444·fH/2, pole radius 0.9 (≈ 0.5 MHz wide)
        let w0 = std::f64::consts::PI * 444.0 * std.fh / std.fs;
        let (a1, a2) = (2.0 * 0.9 * w0.cos(), -0.81);
        let mut runins = 0;
        for _field in 0..200 {
            for l in (7..=22).chain(320..=335) {
                let (mut y1, mut y2) = (0.0f64, 0.0f64);
                let x: Vec<f32> = (0..std.spl)
                    .map(|_| {
                        let y = 0.02 * rng.gauss() as f64 + a1 * y1 + a2 * y2;
                        y2 = y1;
                        y1 = y;
                        y as f32
                    })
                    .collect();
                if teletext::check_line(&std, &x, std.lead as f64, 0.0, std.v_white) != teletext::TtxLine::NoData {
                    runins += 1;
                }
                m.feed_line(&std, l, &x, std.lead as f64, 0.0, std.v_white);
            }
            m.end_field(&std);
            assert_eq!(m.status.ttx, None, "noise reported as teletext");
        }
        // (the noise did look like run-ins: the framing code is what tells)
        assert!(runins > 100, "only {runins} run-in look-alikes");
    }

    /// Cost of the monitor per field over lines 7–22 (2 VITC + 14 teletext).
    #[test]
    fn monitor_cost() {
        let std = Standard::new(System::PalBG);
        let cfg = crate::vbi::VbiSettings { teletext: true, vitc: true, ..Default::default() };
        let lines: Vec<usize> = (7..=22).collect();
        let bufs: Vec<Vec<f32>> = lines
            .iter()
            .map(|&l| {
                let mut b = vec![0f32; std.spl];
                crate::vbi::render_line(&std, &cfg, 3, l, &mut b, 0.0, 0.2);
                b
            })
            .collect();
        let mut m = VbiMonitor::new();
        let n = 200;
        let t = std::time::Instant::now();
        for _ in 0..n {
            for (&l, b) in lines.iter().zip(&bufs) {
                m.feed_line(&std, l, b, std.lead as f64, 0.0, std.v_white);
            }
            m.end_field(&std);
        }
        let us = t.elapsed().as_secs_f64() * 1e6 / n as f64;
        println!("VBI monitor: {us:.1} µs/field ({:?})", m.status.summary());
        assert_eq!(m.status.ttx, Some(1.0));
        assert_eq!(m.status.vitc_ok, Some(1.0));
        assert!(us < 100.0);
    }
}
