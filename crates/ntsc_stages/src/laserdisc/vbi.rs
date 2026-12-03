//! (v0.8.127) The disc's own codes in the vertical interval, put on at mastering: the "Philips
//! code" — 24 bits, biphase (Manchester: a 1 black then white, a 0 white then black, the
//! transition mid-cell), 2 µs a bit cell, blanking to white (0 to 100 IRE), MSB first, the first
//! cell 0.188 H after the line sync (the programme status code 0.172 H), edges 225 ns (10–90 %)
//! — and, on NTSC discs, the white flag (line 11: the first field of a frame; PAL has none).
//! The player reads them for its frame / time display, search, still frames and its CX
//! expander; on a TV they show as the rows of dashes at the top of a rolled picture. Codes (IEC
//! 60857 NTSC / 60856 PAL; decode-orc's and ld-decode's decoders), the second field's lines
//! being the first's + 263 (NTSC) / + 313 (PAL):
//! * CAV: the programme status code on line 16 of both fields; the picture number `F X1..X5`
//!   (BCD, 1–79999) on lines 17 and 18 of the first field; the chapter `8 X1 X2 DDD` (its stop
//!   bit, bit 19, set: chapter 1 after the lead-in) on the second field's 17 / 18.
//! * CLV: the first field — the picture carrying the address — has the CLV picture number `8
//!   (A + s/10) E (s%10) FF` (seconds, frame in the second) on line 16 and the programme time `F
//!   H DD MM` on 17 / 18; the second has the programme status code on 16, the CLV code `87FFFF`
//!   on 17, the chapter on 18.
//! * The programme status code: `8 DC` (CX on) / `8 BA` (CX off), X3 (12-inch, side 1, no
//!   teletext: 0), X4 the sound mode (stereo 0000; 0010 "audio subcarriers off": a PAL disc with
//!   the EFM only), X5 its parity (X51 = X41⊕X42⊕X44, X52 = X41⊕X43⊕X44, X53 = X42⊕X43⊕X44).
//!
//! Not cut: the NTSC FM code on lines 10 / 273 (where it starts in the line was not found), the
//! lead-in / lead-out codes (the disc here is all programme).

use ntsc_base::standard::{Scan, Standard};

/// Where the first bit cell begins (lines after the line's 0H): the codes, the programme
/// status code; a half cell (s).
const T0_H: f64 = 0.188;
const T0_STATUS_H: f64 = 0.172;
const HALF: f64 = 1.0e-6;
/// The edges' full width (s): raised cosine, 225 ns 10–90 %.
const RISE: f64 = 0.38e-6;

/// What the programme status code says of the disc: CX on its analog sound; its analog sound
/// carriers there.
pub struct Status {
    pub cx: bool,
    pub analog: bool,
}

/// The programme status code (24 bits).
pub fn status_code(st: &Status) -> u32 {
    let x4: u32 = if st.analog { 0b0000 } else { 0b0010 };
    let b = |k: u32| (x4 >> (3 - k)) & 1;
    let x5 = ((b(0) ^ b(1) ^ b(3)) << 3) | ((b(0) ^ b(2) ^ b(3)) << 2) | ((b(1) ^ b(2) ^ b(3)) << 1);
    let key = if st.cx { 0xDC } else { 0xBA };
    (0x8 << 20) | (key << 12) | (x4 << 4) | x5
}

fn bcd(v: u32, digits: u32) -> u32 {
    let mut out = 0;
    for k in 0..digits {
        out |= ((v / 10u32.pow(k)) % 10) << (4 * k);
    }
    out
}

/// The CAV picture number of frame `f` (from 0) as the disc's code counts it: 1 … 79999.
pub fn picture_number(f: u64) -> u32 {
    (f % 79_999) as u32 + 1
}

/// The CLV programme time of frame `f` (from 0) as the disc's code counts it — seconds of 30
/// frames (525) / 25 (625), not of the 29.97 of real time —: (hours, minutes, seconds, frame
/// in its second).
pub fn clv_time(std: &Standard, f: u64) -> (u64, u64, u64, u64) {
    let fps = if std.scan == Scan::L525 { 30 } else { 25 };
    let secs = f / fps;
    ((secs / 3600) % 10, (secs / 60) % 60, secs % 60, f % fps)
}

/// The codes of one frame (absolute frame `f`): (line, 24-bit code) for each coded line, and
/// whether the white flag goes on line 11.
pub fn codes(std: &Standard, f: u64, cav: bool, st: &Status) -> (Vec<(usize, u32)>, bool) {
    let ntsc = std.scan == Scan::L525;
    // the second field's lines: field 1's + 263 (525) / + 313 (625)
    let f2 = if ntsc { 263 } else { 313 };
    // (chapter 1, its stop bit set)
    let chapter = 0x880DDD | (bcd(1, 2) << 12);
    let status = status_code(st);
    if cav {
        let pic = 0xF00000 | bcd(picture_number(f), 5);
        (vec![(16, status), (17, pic), (18, pic), (16 + f2, status), (17 + f2, chapter), (18 + f2, chapter)], ntsc)
    } else {
        let (h, m, s, fr) = clv_time(std, f);
        let time = 0xF0DD00 | ((h as u32) << 16) | bcd(m as u32, 2);
        let clv_pic = 0x80E000 | ((0xA + (s / 10) as u32) << 16) | (((s % 10) as u32) << 8) | bcd(fr as u32, 2);
        (vec![(16, clv_pic), (17, time), (18, time), (16 + f2, status), (17 + f2, 0x87FFFF), (18 + f2, chapter)], false)
    }
}

/// Writes the codes of the frames the block `v` (absolute samples from `abs0`) overlaps.
pub fn insert(v: &mut [f32], std: &Standard, abs0: u64, cav: bool, st: &Status) {
    let (spl, fl) = (std.spl as u64, std.samples_per_frame() as u64);
    let n = v.len() as u64;
    let (lo, hi) = (abs0, abs0 + n);
    let fs = std.fs;
    let (low, high) = (0.0f32, std.v_white);
    let line_s = 1.0 / std.fh;
    // the level a code line holds at time t (s after its 0H), its first cell at t0: half cell
    // h's level, and across each boundary between halves a raised-cosine edge RISE wide
    let level = |code: u32, t0: f64, t: f64| -> f32 {
        let half_lv = |h: i64| -> f32 {
            // half h (2 a cell): a 1 is black then white, a 0 white then black; outside the
            // 24 cells, black
            let k = h.div_euclid(2);
            if !(0..24).contains(&k) {
                return low;
            }
            let b = (code >> (23 - k)) & 1 == 1;
            if (h.rem_euclid(2) == 1) == b {
                high
            } else {
                low
            }
        };
        let hpos = (t - t0) / HALF;
        let b = hpos.round() as i64;
        let d = (hpos - b as f64) * HALF;
        if d.abs() < 0.5 * RISE {
            let (l0, l1) = (half_lv(b - 1), half_lv(b));
            let w = 0.5 + 0.5 * (std::f64::consts::PI * d / RISE).sin();
            l0 + (l1 - l0) * w as f32
        } else {
            half_lv(hpos.floor() as i64)
        }
    };
    for f in lo / fl..=(hi.saturating_sub(1)) / fl {
        let (lines, flag) = codes(std, f, cav, st);
        let base = f * fl;
        let mut put = |line: usize, g: &dyn Fn(f64) -> f32| {
            let l0 = base + (line as u64 - 1) * spl;
            for k in 0..spl {
                let a = l0 + k;
                if a < lo || a >= hi {
                    continue;
                }
                let t = (k as f64 - std.lead as f64) / fs;
                if t < 9.0e-6 || t > 63.0e-6 {
                    continue;
                }
                v[(a - lo) as usize] = g(t);
            }
        };
        let f2 = if std.scan == Scan::L525 { 263 } else { 313 };
        for (line, code) in lines {
            // (the programme status code starts earlier: on CAV line 16 of both fields, on CLV
            // the second field's)
            let status = line == 16 + f2 || (cav && line == 16);
            let t0 = line_s * if status { T0_STATUS_H } else { T0_H };
            put(line, &|t| level(code, t0, t));
        }
        if flag {
            // the white flag: white across the active line
            let (a0, a1) = (std.active_start, std.active_end);
            put(11, &|t| {
                let e = ((t - a0).min(a1 - t) / RISE).clamp(0.0, 1.0);
                low + (high - low) * (0.5 - 0.5 * (std::f64::consts::PI * e).cos()) as f32
            });
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use ntsc_base::standard::System;

    /// Reads a code line back the way a player's decoder does: the level at each half cell's
    /// middle, a cell's transition low → high a 1.
    fn read(v: &[f32], std: &Standard, line: usize, cav: bool) -> u32 {
        let l0 = (line - 1) * std.spl + std.lead;
        let thr = 0.5 * std.v_white;
        let f2 = if std.scan == Scan::L525 { 263 } else { 313 };
        let t0 = if line == 16 + f2 || line == 16 && cav { T0_STATUS_H } else { T0_H } / std.fh;
        (0..24).fold(0u32, |acc, k| {
            let at = |h: f64| v[l0 + ((t0 + h * HALF) * std.fs).round() as usize] > thr;
            let (a, b) = (at(2.0 * k as f64 + 0.5), at(2.0 * k as f64 + 1.5));
            assert_ne!(a, b, "line {line} bit {k}: no transition mid-cell");
            (acc << 1) | b as u32
        })
    }

    /// The codes go where the standard puts them and read back: CAV — the programme status
    /// code on both fields' line 16, the picture numbers (frame 0 is picture 1), the chapter
    /// (its stop bit set), the white flag (NTSC); CLV — the picture number with the time in the
    /// first field, the status code, the CLV code and the chapter in the second. The status code
    /// as the standard gives it: CX on 8DC000, a disc with only the EFM 8BA026.
    #[test]
    fn codes_read_back() {
        let st = Status { cx: true, analog: true };
        assert_eq!(status_code(&st), 0x8DC000);
        assert_eq!(status_code(&Status { cx: false, analog: false }), 0x8BA026);
        for sys in [System::NtscM, System::PalBG] {
            let std = Standard::new(sys);
            let fl = std.samples_per_frame();
            let f2 = if std.scan == Scan::L525 { 263 } else { 313 };
            let mut v = vec![0.0f32; fl];
            insert(&mut v, &std, 1233 * fl as u64, true, &st);
            assert_eq!(read(&v, &std, 16, true), 0x8DC000, "{sys:?}");
            assert_eq!(read(&v, &std, 17, true), 0xF01234, "{sys:?}");
            assert_eq!(read(&v, &std, 18, true), 0xF01234);
            assert_eq!(read(&v, &std, 16 + f2, true), 0x8DC000);
            assert_eq!(read(&v, &std, 17 + f2, true), 0x881DDD);
            let w = v[10 * std.spl + std.lead + (30e-6 * std.fs) as usize];
            assert_eq!(w == std.v_white, std.scan == Scan::L525, "white flag");
            // CLV: frame 1 h 2 min 3 s + 4 frames
            let fps = if std.scan == Scan::L525 { 30 } else { 25 };
            let f = (3600 + 2 * 60 + 3) * fps + 4;
            let mut v = vec![0.0f32; fl];
            insert(&mut v, &std, f * fl as u64, false, &st);
            assert_eq!(read(&v, &std, 16, false), 0x80E304 | (0xA << 16));
            assert_eq!(read(&v, &std, 17, false), 0xF1DD02);
            assert_eq!(read(&v, &std, 16 + f2, false), 0x8DC000);
            assert_eq!(read(&v, &std, 17 + f2, false), 0x87FFFF);
            assert_eq!(read(&v, &std, 18 + f2, false), 0x881DDD);
            assert_eq!(clv_time(&std, f), (1, 2, 3, 4));
        }
    }
}
