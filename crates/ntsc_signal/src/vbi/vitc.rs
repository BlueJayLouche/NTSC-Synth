//! VITC — Vertical Interval Time Code (SMPTE 12M / EBU style), generator
//! and reader.
//!
//! A VITC line carries 90 NRZ bits: 9 groups of 10 bits, each group
//! starting with the sync pair '1','0' followed by 8 bits. Groups 1–8 carry
//! the 64 time-code bits (same layout as LTC: frame/sec/min/hour BCD units
//! and tens interleaved with eight 4-bit user-bit groups and flags), group 9
//! carries an 8-bit CRC. Bits are sent LSB first.
//!
//! * Bit rate: 115·fH (525-line, ≈ 1.81 Mb/s) or 116·fH (625-line,
//!   ≈ 1.81 Mb/s). 90 bits ≈ 49.7 µs.
//! * Start: leading edge of bit 0 at 10.0 µs (525) / 11.2 µs (625) after 0H.
//! * Levels: '0' = blanking, '1' = 80 IRE (525) / 550 mV (625). Edges are
//!   raised cosine, 200 ns 10–90 % (SMPTE: 200 ± 50 ns), spectrum well
//!   below 3 MHz, so VITC survives a VHS recording (it was designed to be
//!   read from tape, even in shuttle).
//! * CRC: generator polynomial G(x) = x⁸ + 1 over bits 0..81 (sync bits
//!   included). For x⁸+1 the CRC simply makes the XOR of every 8th bit of
//!   the whole 90-bit word zero: the reader checks that the 8 "columns"
//!   (bit index mod 8) each have even parity.
//! * Lines: 525: 14 and 16 (field 1), 277 and 279 (field 2);
//!   625: 19 and 21 (field 1), 332 and 334 (field 2) — two lines per field
//!   for redundancy, as recommended. These lines are given up by teletext
//!   when VITC is on.
//! * Time code: counts the generator's frame counter. 525-line material
//!   uses 30-frame labels without drop-frame (flag off), so the code runs
//!   0.1 % slow against wall-clock time — like non-drop-frame NTSC TC.
//!   The field-mark bit (525: bit 27, 625: bit 59 of the 64 data bits) is
//!   set on the second field.

use super::{sample_times, Pulse};
use ntsc_base::dsp::rc_step;
use ntsc_base::standard::{Scan, Standard};

pub const N_BITS: usize = 90;
const RISE: f64 = 200e-9;

/// The 4 VITC lines (1-based) of a standard.
pub fn lines(std: &Standard) -> [usize; 4] {
    match std.scan {
        Scan::L525 => [14, 16, 277, 279],
        Scan::L625 => [19, 21, 332, 334],
    }
}

pub fn is_vitc_line(std: &Standard, line_no: usize) -> bool {
    lines(std).contains(&line_no)
}

fn bit_t(std: &Standard) -> f64 {
    1.0 / (std.fh * if std.scan == Scan::L525 { 115.0 } else { 116.0 })
}

fn t_start(std: &Standard) -> f64 {
    if std.scan == Scan::L525 { 10.0e-6 } else { 11.2e-6 }
}

fn level(std: &Standard) -> f64 {
    if std.scan == Scan::L525 { 0.8 * std.v_white as f64 } else { 0.55 / 0.7 * std.v_white as f64 }
}

/// Frame labels per second (no drop frame).
fn fps_label(std: &Standard) -> u64 {
    if std.scan == Scan::L525 { 30 } else { 25 }
}

/// Time code (h, m, s, f) of frame counter `frame`.
pub fn timecode(std: &Standard, frame: u64) -> [u8; 4] {
    let fl = fps_label(std);
    let f = frame % fl;
    let s = frame / fl;
    [((s / 3600) % 24) as u8, ((s / 60) % 60) as u8, (s % 60) as u8, f as u8]
}

/// 64 time-code data bits (index 0 = first sent), LTC/VITC layout.
fn data_bits(std: &Standard, tc: [u8; 4], field2: bool) -> [u8; 64] {
    let mut d = [0u8; 64];
    let mut put = |pos: usize, n: usize, v: u8| {
        for i in 0..n {
            d[pos + i] = (v >> i) & 1;
        }
    };
    let [h, m, s, f] = tc;
    put(0, 4, f % 10);
    put(8, 2, f / 10);
    // bit 10 drop-frame = 0, bit 11 colour frame = 0, user bits all 0
    put(16, 4, s % 10);
    put(24, 3, s / 10);
    put(32, 4, m % 10);
    put(40, 3, m / 10);
    put(48, 4, h % 10);
    put(56, 2, h / 10);
    if field2 {
        let fm = if std.scan == Scan::L525 { 27 } else { 59 };
        d[fm] = 1;
    }
    d
}

/// Full 90-bit word (with sync pairs and CRC).
pub fn word(std: &Standard, tc: [u8; 4], field2: bool) -> [u8; N_BITS] {
    let d = data_bits(std, tc, field2);
    let mut w = [0u8; N_BITS];
    for g in 0..9 {
        w[g * 10] = 1;
        w[g * 10 + 1] = 0;
        if g < 8 {
            w[g * 10 + 2..g * 10 + 10].copy_from_slice(&d[g * 8..g * 8 + 8]);
        }
    }
    let crc = crc(&w[..82]);
    w[82..90].copy_from_slice(&crc);
    w
}

/// CRC of G(x) = x⁸ + 1 over `bits` (bits 0..81): CRC bit j makes the XOR
/// of all bits with the same index mod 8 (over the full 90 bits) zero.
pub fn crc(bits: &[u8]) -> [u8; 8] {
    let mut col = [0u8; 8];
    for (i, &b) in bits.iter().enumerate() {
        col[i % 8] ^= b & 1;
    }
    let mut out = [0u8; 8];
    for (j, o) in out.iter_mut().enumerate() {
        *o = col[(82 + j) % 8];
    }
    out
}

/// True if the 90-bit word passes the CRC check.
pub fn crc_ok(w: &[u8; N_BITS]) -> bool {
    let mut col = [0u8; 8];
    for (i, &b) in w.iter().enumerate() {
        col[i % 8] ^= b & 1;
    }
    col.iter().all(|&c| c == 0)
}

/// Decode (h, m, s, f) from a word (no CRC check here).
pub fn decode_tc(w: &[u8; N_BITS]) -> [u8; 4] {
    let get = |pos: usize, n: usize| -> u8 {
        let mut v = 0u8;
        for i in 0..n {
            let g = (pos + i) / 8;
            v |= w[g * 10 + 2 + (pos + i) % 8] << i;
        }
        v
    };
    let f = get(0, 4) + 10 * get(8, 2);
    let s = get(16, 4) + 10 * get(24, 3);
    let m = get(32, 4) + 10 * get(40, 3);
    let h = get(48, 4) + 10 * get(56, 2);
    [h, m, s, f]
}

pub struct VitcTmpl {
    cells: Vec<Pulse>,
}

impl VitcTmpl {
    pub fn build(std: &Standard) -> Self {
        let tb = bit_t(std);
        let t0 = t_start(std);
        let hi = level(std);
        let times = sample_times(std);
        let cells = (0..N_BITS)
            .map(|j| {
                let (e0, e1) = (t0 + j as f64 * tb, t0 + (j + 1) as f64 * tb);
                let v: Vec<f32> =
                    times.iter().map(|&t| (hi * (rc_step(t - e0, RISE) - rc_step(t - e1, RISE))) as f32).collect();
                Pulse::from_line(&v)
            })
            .collect();
        VitcTmpl { cells }
    }

    pub fn render(&self, std: &Standard, frame: u64, line_no: usize, line: &mut [f32]) {
        let field2 = std.field_of(line_no) == 1;
        let w = word(std, timecode(std, frame), field2);
        for (c, &b) in self.cells.iter().zip(&w) {
            if b != 0 {
                c.add_to(line);
            }
        }
    }
}

// ---------------------------------------------------------------------------
// reader

/// Result of slicing one line.
pub struct VitcLine {
    /// Sync pairs ('1','0') found where expected (0..=9).
    pub sync_ok: usize,
    pub word: [u8; N_BITS],
}

/// Slice a VITC line. `x`: line samples, `t0`: fractional index of 0H in
/// `x`, `blank`: blanking level (V), `white`: nominal white − blanking (V).
///
/// Timing: the first rising edge (bit 0, always '1') near the nominal start
/// gives the bit clock origin; within every group the sync '1'→'0' edge
/// (start of bit 10g+1, always present) re-times the group, so a slightly
/// wrong line period (tape timebase error) does not accumulate over the
/// 50 µs word. Slicing level: halfway between blanking and the peak.
pub fn slice(std: &Standard, x: &[f32], t0: f64, blank: f32, white: f32) -> Option<VitcLine> {
    let fs = std.fs;
    let tb = bit_t(std);
    let n = x.len();
    if n < 4 {
        return None;
    }
    let at = |t: f64| -> f32 {
        let p = t0 + t * fs;
        if p < 0.0 || p >= (n - 1) as f64 {
            return blank;
        }
        let i = p as usize;
        let f = (p - i as f64) as f32;
        x[i] + (x[i + 1] - x[i]) * f
    };
    let ts = t_start(std);
    let idx = |t: f64| ((t0 + t * fs).max(0.0) as usize).min(n - 1);
    let (ka, kb) = (idx(ts - 1.0e-6), idx(ts + (N_BITS as f64 + 1.0) * tb));
    // peak via a short average (robust to noise spikes): max of 3-sample means
    let peak = x[ka..kb].windows(3).map(|w| (w[0] + w[1] + w[2]) / 3.0).fold(f32::MIN, f32::max);
    if peak - blank < 0.1 * white {
        return None;
    }
    let thr = blank + 0.5 * (peak - blank);
    // first threshold crossing (rising or falling) in [ta, tz]
    let crossing = |ta: f64, tz: f64, rising: bool| -> Option<f64> {
        let step = 1.0 / fs;
        let mut t = ta;
        let mut prev = at(t) - thr;
        while t < tz {
            let t1 = t + step;
            let v = at(t1) - thr;
            if (rising && prev <= 0.0 && v > 0.0) || (!rising && prev > 0.0 && v <= 0.0) {
                return Some(t + step * (prev / (prev - v)) as f64);
            }
            prev = v;
            t = t1;
        }
        None
    };
    let mut origin = crossing(ts - 2.0e-6, ts + 2.0e-6, true)?;
    let mut w = [0u8; N_BITS];
    let mut sync_ok = 0;
    for g in 0..9 {
        // sync '1'→'0' edge at the start of bit 10g+1
        let te = origin + (10 * g + 1) as f64 * tb;
        if let Some(e) = crossing(te - 0.5 * tb, te + 0.5 * tb, false) {
            origin = e - (10 * g + 1) as f64 * tb;
        }
        for i in 0..10 {
            let k = 10 * g + i;
            let tc = origin + (k as f64 + 0.5) * tb;
            // average of 3 points across the bit centre (± tb/6)
            let v = (at(tc - tb / 6.0) + at(tc) + at(tc + tb / 6.0)) / 3.0;
            w[k] = (v > thr) as u8;
        }
        if w[10 * g] == 1 && w[10 * g + 1] == 0 {
            sync_ok += 1;
        }
    }
    Some(VitcLine { sync_ok, word: w })
}

/// "HH:MM:SS:FF".
pub fn tc_string(tc: [u8; 4]) -> String {
    format!("{:02}:{:02}:{:02}:{:02}", tc[0], tc[1], tc[2], tc[3])
}

#[cfg(test)]
mod tests {
    use super::*;
    use ntsc_base::standard::System;

    #[test]
    fn crc_round_trip() {
        let std = Standard::new(System::NtscM);
        for frame in [0u64, 1, 29, 30, 1799, 107_999, 2_589_407] {
            for f2 in [false, true] {
                let tc = timecode(&std, frame);
                let mut w = word(&std, tc, f2);
                assert!(crc_ok(&w), "frame {frame}");
                assert_eq!(decode_tc(&w), tc);
                // any single-bit error (data or CRC) is detected
                for i in 0..N_BITS {
                    w[i] ^= 1;
                    assert!(!crc_ok(&w), "undetected flip {i}");
                    w[i] ^= 1;
                }
            }
        }
        assert_eq!(tc_string(timecode(&std, 30 * 3723 + 4)), "01:02:03:04");
    }

    #[test]
    fn line_round_trip() {
        for sys in [System::NtscM, System::PalBG] {
            let std = Standard::new(sys);
            let t = VitcTmpl::build(&std);
            let mut rng = ntsc_base::dsp::Rng(7);
            for frame in [0u64, 12345, 98_765] {
                let ln = lines(&std)[2];
                let mut line = vec![0f32; std.spl];
                t.render(&std, frame, ln, &mut line);
                // receiver: gain, offset, noise, sub-sample shift
                let shift = 2.6;
                let n = std.spl;
                let rx: Vec<f32> = (0..n)
                    .map(|k| {
                        let p = (k as f64 - shift).clamp(0.0, (n - 2) as f64);
                        let i = p as usize;
                        let fr = (p - i as f64) as f32;
                        0.03 + 0.9 * (line[i] + (line[i + 1] - line[i]) * fr) + 0.02 * rng.gauss()
                    })
                    .collect();
                let r = slice(&std, &rx, std.lead as f64 + shift, 0.03, std.v_white).expect("vitc found");
                assert_eq!(r.sync_ok, 9);
                assert!(crc_ok(&r.word));
                assert_eq!(decode_tc(&r.word), timecode(&std, frame));
                // field mark set on field 2
                let fm = if std.scan == Scan::L525 { 27 } else { 59 };
                assert_eq!(r.word[(fm / 8) * 10 + 2 + fm % 8], 1);
            }
        }
    }
}
