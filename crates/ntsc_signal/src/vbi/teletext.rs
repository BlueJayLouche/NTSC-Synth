//! World System Teletext (ETS 300 706) level 1, 625-line System B.
//!
//! 444·fH = 6.9375 Mbit/s NRZ, '1' = 66 % of white (462 mV), '0' =
//! blanking. Each bit is a Nyquist raised-cosine pulse (roll-off 0.4, so the
//! spectrum ends at (1+α)·Rb/2 ≈ 4.86 MHz, inside the 5 MHz video band).
//! Packet = clock run-in 0x55 0x55, framing code 0x27, magazine/row address
//! (2 Hamming 8/4 bytes), 40 data bytes; first bit centre ≈ 10.37 µs after 0H.
//!
//! Page 100 (magazine 1) is transmitted continuously: header (row 0, with
//! a running clock derived from the frame counter at 25 fps) then rows
//! 1..23, one packet per VBI line, cycling across lines and fields like a
//! simple inserter would.

use super::{odd_parity, sample_times, Pulse};
use ntsc_base::standard::Standard;
use std::f64::consts::PI;

const N_BITS: usize = 45 * 8;
const ROLLOFF: f64 = 0.4;
const SPAN: f64 = 4.0; // pulse truncation, ± bits
/// Clock run-in detection: the Rb/2 tone must carry this share of the
/// run-in window's AC power (measured: a clean run-in ≈ 1 at any level;
/// the ITS lines 17/18/330/331 0.01–0.14; 0.1 V of white noise ≈ 0.65,
/// 0.2 V ≈ 0.4: most run-ins missed, counted as lost packets by the
/// monitor) ...
const RUNIN_COH: f64 = 0.5;
/// ... and be above the slicer's sensitivity (tone amplitude, of nominal
/// white: the nominal run-in ≈ 0.34; −21 dB here. A VHS recording leaves
/// ≈ 0.005 of the 3.47 MHz tone: no teletext, as a real decoder sees it).
const RUNIN_MIN: f64 = 0.03;

pub struct TtxTmpl {
    bits: Vec<Pulse>,
}

/// Hamming 8/4 (ETS 300 706 §8.2): bits P1 D1 P2 D2 P3 D3 P4 D4, LSB first.
pub fn ham84(d: u8) -> u8 {
    let b = |i: u8| (d >> i) & 1;
    let (d1, d2, d3, d4) = (b(0), b(1), b(2), b(3));
    let p1 = 1 ^ d1 ^ d3 ^ d4;
    let p2 = 1 ^ d1 ^ d2 ^ d4;
    let p3 = 1 ^ d1 ^ d2 ^ d3;
    let p4 = 1 ^ p1 ^ d1 ^ p2 ^ d2 ^ p3 ^ d3 ^ d4;
    p1 | d1 << 1 | p2 << 2 | d2 << 3 | p3 << 4 | d3 << 5 | p4 << 6 | d4 << 7
}

fn nyquist(x: f64) -> f64 {
    let sinc = |x: f64| if x.abs() < 1e-9 { 1.0 } else { (PI * x).sin() / (PI * x) };
    let d = 1.0 - (2.0 * ROLLOFF * x).powi(2);
    if d.abs() < 1e-6 {
        0.25 * PI * sinc(0.5 / ROLLOFF)
    } else {
        sinc(x) * (PI * ROLLOFF * x).cos() / d
    }
}

impl TtxTmpl {
    pub fn build(std: &Standard) -> Self {
        let tb = 1.0 / (444.0 * std.fh);
        let t_first = 10.3e-6;
        let amp = 0.66 * std.v_white as f64;
        let ts = sample_times(std);
        let bits = (0..N_BITS)
            .map(|i| {
                let tc = t_first + (i as f64 + 0.5) * tb;
                let k0 = ts.iter().position(|&t| t > tc - SPAN * tb).unwrap_or(ts.len());
                let k1 = ts.iter().position(|&t| t >= tc + SPAN * tb).unwrap_or(ts.len());
                let vals = ts[k0..k1].iter().map(|&t| (amp * nyquist((t - tc) / tb)) as f32).collect();
                Pulse { k0, vals }
            })
            .collect();
        TtxTmpl { bits }
    }

    pub fn render(&self, std: &Standard, cfg: &super::VbiSettings, frame: u64, line_no: usize, line: &mut [f32]) {
        let skip = |l: usize| super::ttx_reserved(std, cfg, l);
        let Some((field, slot, per_field)) = slot_of(line_no, &skip) else { return };
        let n = (frame * 2 + field as u64) * per_field as u64 + slot as u64;
        let row = (n % 24) as u8;
        let pkt = packet(cfg, frame, row);
        for (i, &byte) in pkt.iter().enumerate() {
            for b in 0..8 {
                if (byte >> b) & 1 != 0 {
                    self.bits[i * 8 + b].add_to(line);
                }
            }
        }
    }
}

/// Teletext lines: 7..=22 (field 1) and 320..=335 (field 2), skipping the
/// lines reserved for other services (`skip`: ITS 17/18/330/331 when test
/// signals are on, copy-protection AGC lines, VITC lines — see
/// `vbi::ttx_reserved`). Returns (field, slot within field, slots per field).
pub fn slot_of(line_no: usize, skip: &dyn Fn(usize) -> bool) -> Option<(usize, usize, usize)> {
    let (field, first) = match line_no {
        7..=22 => (0, 7),
        320..=335 => (1, 320),
        _ => return None,
    };
    let its = |l: usize| skip(l);
    if its(line_no) {
        return None;
    }
    let slot = (first..line_no).filter(|&l| !its(l)).count();
    let per = (first..first + 16).filter(|&l| !its(l)).count();
    Some((field, slot, per))
}

/// 45-byte packet (transmission order, each byte sent LSB first).
pub fn packet(cfg: &super::VbiSettings, frame: u64, row: u8) -> [u8; 45] {
    let mut p = [0u8; 45];
    p[0] = 0x55;
    p[1] = 0x55;
    p[2] = 0x27;
    let mag = 1u8; // magazine 1 (page 1xx)
    p[3] = ham84((mag & 7) | (row & 1) << 3);
    p[4] = ham84(row >> 1);
    if row == 0 {
        // page 00, subcode 0000, C4..C10 = 0, C11 = 1 (serial), C12..C14 = 0 (English)
        let h = [0u8, 0, 0, 0, 0, 0, 0, 0x1];
        for (i, &d) in h.iter().enumerate() {
            p[5 + i] = ham84(d);
        }
        let text = header_text(frame);
        for (i, &c) in text.iter().enumerate() {
            p[13 + i] = odd_parity(c);
        }
    } else {
        let r = row_content(cfg, row);
        for (i, &c) in r.iter().enumerate() {
            p[5 + i] = odd_parity(c);
        }
    }
    p
}

/// 32 displayable header characters: "NTSC SYNTH 100" ... "Day hh:mm:ss".
fn header_text(frame: u64) -> [u8; 32] {
    let secs = frame / 25;
    let days = ["Mon", "Tue", "Wed", "Thu", "Fri", "Sat", "Sun"];
    let d = days[((secs / 86400) % 7) as usize];
    let (h, m, s) = ((secs / 3600) % 24, (secs / 60) % 60, secs % 60);
    let right = format!("{d} {h:02}:{m:02}:{s:02}");
    let mut out = [b' '; 32];
    out[..14].copy_from_slice(b"NTSC SYNTH 100");
    let rb = right.as_bytes();
    out[32 - rb.len()..].copy_from_slice(rb);
    out
}

fn row_content(cfg: &super::VbiSettings, row: u8) -> [u8; 40] {
    let mut r = [b' '; 40];
    let put = |r: &mut [u8; 40], col: usize, s: &[u8]| {
        for (i, &c) in s.iter().enumerate() {
            if col + i < 40 {
                r[col + i] = c & 0x7F;
            }
        }
    };
    match row {
        1 => {
            // blue background, double height, yellow title
            put(&mut r, 0, &[0x04, 0x1D, 0x0D, 0x03]);
            put(&mut r, 5, b"NTSC SYNTH  TELETEXT  P100");
        }
        3 => {
            put(&mut r, 0, &[0x07]);
            put(&mut r, 1, b"WST level 1 test page - magazine 1");
        }
        5..=7 => {
            // colour bars as solid mosaics (W Y C G M R B)
            for (i, &c) in [7u8, 3, 6, 2, 5, 1, 4].iter().enumerate() {
                put(&mut r, 2 + 5 * i, &[0x10 + c, 0x7F, 0x7F, 0x7F, 0x7F]);
            }
        }
        9 => {
            put(&mut r, 0, &[0x06]);
            put(&mut r, 1, b"Contiguous / separated mosaics:");
        }
        10..=13 => {
            let base: u8 = if row.is_multiple_of(2) { 0x20 } else { 0x60 };
            let sep = row >= 12;
            put(&mut r, 1, &[0x17]);
            if sep {
                put(&mut r, 2, &[0x1A]);
            }
            let s: Vec<u8> = (base..base + 32).collect();
            put(&mut r, 4, &s);
        }
        15 => {
            put(&mut r, 0, &[0x02]);
            put(&mut r, 1, b"Character set:");
        }
        16..=18 => {
            let a = 0x20 + 40 * (row as usize - 16);
            let s: Vec<u8> = (a..(a + 40).min(0x80)).map(|c| c as u8).collect();
            put(&mut r, 0, &s);
        }
        19 => {
            let mut s = Vec::new();
            for (c, n) in [(1u8, "RED"), (2, "GREEN"), (3, "YELLOW"), (4, "BLUE"), (5, "MAG"), (6, "CYAN"), (7, "WHITE")] {
                s.push(c);
                s.extend_from_slice(n.as_bytes());
            }
            put(&mut r, 0, &s);
        }
        20 => {
            put(&mut r, 0, &[0x08]);
            put(&mut r, 1, b"FLASH");
            put(&mut r, 6, &[0x09]);
            put(&mut r, 7, b"steady");
            put(&mut r, 14, &[0x01, 0x1D, 0x07]);
            put(&mut r, 17, b"WHITE ON RED ");
            put(&mut r, 30, &[0x1C]);
        }
        21 => {
            put(&mut r, 0, &[0x07]);
            let t: Vec<u8> = cfg.cc_text.chars().map(|c| if c.is_ascii() && !c.is_ascii_control() { c as u8 } else { b'?' }).take(38).collect();
            put(&mut r, 1, &t);
        }
        23 => {
            put(&mut r, 0, &[0x01]);
            put(&mut r, 1, b"Index");
            put(&mut r, 10, &[0x02]);
            put(&mut r, 11, b"News");
            put(&mut r, 20, &[0x03]);
            put(&mut r, 21, b"Sport");
            put(&mut r, 30, &[0x06]);
            put(&mut r, 31, b"Weather");
        }
        _ => {}
    }
    r
}

// ---------------------------------------------------------------------------
// reception statistics (no page decoding)

/// Outcome of looking at one candidate teletext line.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum TtxLine {
    /// No data-like signal on the line (blank, or another service).
    NoData,
    /// A coherent tone where the clock run-in belongs, but no framing code
    /// after it: not (yet) a packet — band-limited noise or picture
    /// content can look like a run-in for 2 µs; a decoder only takes a line
    /// as teletext once the framing code confirms it (US4638497).
    NoFraming,
    /// Framing code 0x27 found, but an address byte failed Hamming 8/4.
    Bad,
    /// Clock run-in found, framing code 0x27 and both Hamming 8/4 address
    /// bytes decodable (≤ 1 bit error each).
    Ok,
}

/// Hamming 8/4 byte decodable (equal to a codeword or 1 bit away from one)?
pub fn ham84_ok(b: u8) -> bool {
    (0..16u8).any(|d| (ham84(d) ^ b).count_ones() <= 1)
}

/// Look at one 625-line VBI line as a teletext receiver's data slicer would.
/// `x`: line samples, `t0`: fractional index of 0H, `blank`: blanking level
/// (V), `white`: nominal white − blanking (V; only for the slicer's
/// sensitivity floor).
///
/// Like a real slicer (SAA5231-type) nothing depends on the absolute
/// signal level: a packet is recognised by its own clock run-in and framing
/// code, so a signal 6 dB hot or low decodes the same.
/// 1. Clock run-in: least-squares fit of a sinusoid at Rb/2 over bits
///    1..15 of the 0x55 0x55 run-in gives the bit phase and (its mean) the
///    slicing level — the classic teletext slicer. The line carries data
///    when that sinusoid is most of the window's signal (`RUNIN_COH` of
///    its AC power) and above the slicer's sensitivity; test lines (ITS
///    bars, multiburst), pseudo-syncs or a blank line have no coherent
///    Rb/2 tone there.
/// 2. Framing code 0x27 and the two Hamming 8/4 magazine/row bytes are
///    sliced at the bit centres (3-point average). No framing code: the
///    run-in was not a packet's (`NoFraming`).
pub fn check_line(std: &Standard, x: &[f32], t0: f64, blank: f32, white: f32) -> TtxLine {
    let fs = std.fs;
    let n = x.len();
    if n < 8 {
        return TtxLine::NoData;
    }
    let tb = 1.0 / (444.0 * std.fh);
    let tc0 = 10.3e-6 + 0.5 * tb; // centre of bit 0 (a '1')
    // run-in fit over bits 1..15 (7 periods of 2 bits)
    let i0 = (t0 + (tc0 + 0.5 * tb) * fs).ceil().max(0.0) as usize;
    let i1 = ((t0 + (tc0 + 14.5 * tb) * fs).floor().max(0.0) as usize).min(n);
    if i1 <= i0 + 8 {
        return TtxLine::NoData;
    }
    let m = (i1 - i0) as f64;
    let mean = x[i0..i1].iter().sum::<f32>() / m as f32;
    // rotation recurrence for cos/sin(w·u), u = t − tc0 (no per-sample trig)
    let w = std::f64::consts::PI / tb / fs; // rad per sample
    let u0 = (i0 as f64 - t0) / fs - tc0;
    let ph0 = std::f64::consts::PI / tb * u0;
    let (mut sn, mut cs) = ph0.sin_cos();
    let (sw, cw) = w.sin_cos();
    let (mut c, mut s, mut pw) = (0.0f64, 0.0f64, 0.0f64);
    for &v in &x[i0..i1] {
        let d = (v - mean) as f64;
        c += d * cs;
        s += d * sn;
        pw += d * d;
        let ncs = cs * cw - sn * sw;
        sn = sn * cw + cs * sw;
        cs = ncs;
    }
    let amp = 2.0 * (c * c + s * s).sqrt() / m;
    // (the window spans whole periods of the tone: its power is amp²/2)
    if amp < RUNIN_MIN * white as f64 || 0.5 * amp * amp < RUNIN_COH * pw / m {
        return TtxLine::NoData;
    }
    // v − mean ≈ amp·cos(π/tb·(u − δ))
    let delta = s.atan2(c) * tb / std::f64::consts::PI;
    let at = |t: f64| -> f32 {
        let p = t0 + t * fs;
        if p < 0.0 || p >= (n - 1) as f64 {
            return blank;
        }
        let i = p as usize;
        let f = (p - i as f64) as f32;
        x[i] + (x[i + 1] - x[i]) * f
    };
    let byte = |j: usize| -> u8 {
        let mut b = 0u8;
        for k in 0..8 {
            let tc = tc0 + delta + (8 * j + k) as f64 * tb;
            let v = (at(tc - tb / 6.0) + at(tc) + at(tc + tb / 6.0)) / 3.0;
            if v > mean {
                b |= 1 << k;
            }
        }
        b
    };
    if byte(2) != 0x27 {
        TtxLine::NoFraming
    } else if ham84_ok(byte(3)) && ham84_ok(byte(4)) {
        TtxLine::Ok
    } else {
        TtxLine::Bad
    }
}
