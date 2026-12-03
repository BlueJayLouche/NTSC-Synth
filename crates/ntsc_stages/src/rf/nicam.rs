//! NICAM-728 digital stereo sound (ETS 300 163 style), transmitter and
//! receiver at the bit/symbol level.
//!
//! # Coding (per 1 ms frame, 728 bits)
//! ```text
//! | FAW 01001110 | C0..C4 | AD0..AD10 | 704 bits: 64 × 11-bit sound words |
//!      8 bits      5 bits    11 bits      (interleaved, then all 720 bits
//!                                           after the FAW scrambled)
//! ```
//! * Audio: 32 kHz, 14-bit two's complement, CCITT J.17 pre-emphasis.
//! * Near-instantaneous companding: per channel and 1 ms block of 32
//!   samples, the smallest of 5 coding ranges is chosen so every sample fits
//!   in 10 bits after dropping 0…4 LSBs (the dropped MSBs are redundant sign
//!   bits). Each 10-bit word gets an even parity bit over its 6 MSBs.
//! * The 3-bit scale factor (range code 111/110/101/011/000 for 4…0 dropped
//!   LSBs) is not sent explicitly: bit R2 inverts the parity bits of samples
//!   0–8, R1 of 9–17, R0 of 18–26 (per channel). The decoder recovers each
//!   bit by majority vote over its 9 parity checks; the parity checks that
//!   still fail flag damaged samples, which are concealed (previous sample
//!   held).
//! * Words alternate A (L) / B (R). The 704 data bits are bit-interleaved
//!   (data bit i goes to position 16·(i mod 44) + i div 44, so neighbouring
//!   bits of one word are 16 bits apart on air), then bits 9…728 are XORed
//!   with the 511-bit PRBS x⁹ + x⁴ + 1 restarted (all ones) every frame.
//!   C0 = frame flag (8 frames 1, 8 frames 0), C1..C3 = 000 (stereo), C4 = 1
//!   (FM/AM carrier carries the same programme). AD0..AD10 carry a frame
//!   counter here (used by the debug bit-error counter, see `NicamRx`).
//! * Modulation: differential QPSK at 364 kbaud, Gray-coded phase steps
//!   ((v0.8.136, critic: EN 300 163) 00 → 0°, 01 → −90°, 11 → −180°, 10 → −270°), root-raised-cosine pulse
//!   shaping split equally between transmitter and receiver: roll-off 100 %
//!   for System I, 40 % for B/G, D/K, L.
//!
//! # Receiver
//! Matched RRC filter (in the main RF code) → Gardner symbol-timing loop with
//! cubic interpolation → decision-directed carrier PLL + AGC → coherent QPSK
//! decisions → differential decoding (quadrant steps, so the PLL's 4-fold
//! ambiguity does not matter) → FAW search / frame lock (FAW in 16
//! consecutive frames plus the C0 multiframe pattern to lock, 3 consecutive
//! misses to lose) → descrambling, de-interleaving, scale
//! factor majority vote, parity check and concealment → 14-bit samples.
//! Bit errors therefore produce the real NICAM failure modes: LSB errors pass
//! as faint noise, MSB errors are concealed (sample repeats), scale-factor
//! errors give loud clicks, FAW loss mutes; the main RF code mutes NICAM and
//! falls back to the FM/AM mono carrier when the error rate gets too high.

use std::collections::VecDeque;

pub const FRAME_BITS: usize = 728;
/// Frames per C0 multiframe (8 × C0 = 1, 8 × C0 = 0).
const MULTIFRAME: usize = 16;
pub const SYMBOL_RATE: f64 = 364_000.0;
const FAW: [u8; 8] = [0, 1, 0, 0, 1, 1, 1, 0];
/// Scale-factor code for 0..=4 dropped LSBs ((v0.8.136, critic: EN 300 163) coding range 5 —
/// none dropped — is 100; 000 is a protection range).
const SCALE_CODE: [u8; 5] = [0b100, 0b011, 0b101, 0b110, 0b111];

fn decode_scale(code: u8) -> u32 {
    match code {
        0b111 => 4,
        0b110 => 3,
        0b101 => 2,
        0b011 => 1,
        _ => 0,
    }
}

/// PRBS x⁹ + x⁴ + 1, all-ones start, 720 bits.
fn prbs720() -> Vec<u8> {
    let mut st: u16 = 0x1FF;
    (0..720)
        .map(|_| {
            let b = (((st >> 8) ^ (st >> 3)) & 1) as u8;
            st = ((st << 1) | b as u16) & 0x1FF;
            b
        })
        .collect()
}

/// Catmull-Rom read of a complex stream at fractional index `p` (≥ 1,
/// < len − 2: guaranteed by the caller's strobe bookkeeping).
#[inline]
fn cubic2(xr: &[f32], xi: &[f32], p: f64) -> (f32, f32) {
    let i = p as usize;
    let t = (p - i as f64) as f32;
    let c = |a: &[f32]| {
        let (y0, y1, y2, y3) = (a[i - 1], a[i], a[i + 1], a[i + 2]);
        let c1 = 0.5 * (y2 - y0);
        let c2 = y0 - 2.5 * y1 + 2.0 * y2 - 0.5 * y3;
        let c3 = 0.5 * (y3 - y0) + 1.5 * (y1 - y2);
        ((c3 * t + c2) * t + c1) * t + y1
    };
    (c(xr), c(xi))
}

#[inline]
fn ilv(i: usize) -> usize {
    16 * (i % 44) + i / 44
}

/// Even parity over the 6 MSBs of a 10-bit word.
#[inline]
fn parity6(w: u16) -> u8 {
    (((w >> 4) & 0x3F).count_ones() & 1) as u8
}

/// Group (scale-factor bit index 2,1,0) signalled in sample j's parity ((v0.8.136, critic: EN
/// 300 163) interleaved — R2 on samples 1, 4, 7 …, R1 on 2, 5, …, R0 on 3, 6, … of the first 27:
/// a burst error no longer wrecks one scale-factor bit).
#[inline]
fn sig_bit(j: usize) -> Option<u32> {
    (j < 27).then(|| 2 - (j % 3) as u32)
}

// ---------------------------------------------------------------------------
// Rational resampler (48 ↔ 32 kHz)
// ---------------------------------------------------------------------------

/// Streaming polyphase resampler by L/M (up by L, FIR, down by M).
pub struct RatResampler {
    l: u64,
    m: u64,
    h: Vec<f32>,
    x: Vec<f32>,
    /// Absolute index of x[0].
    x0: u64,
    /// Next output index.
    o: u64,
}

impl RatResampler {
    /// `fc`: cut-off (Hz) at the up-sampled rate `fs_up`; `taps` odd.
    pub fn new(l: usize, m: usize, fc: f64, fs_up: f64, taps: usize) -> Self {
        let h = ntsc_base::dsp::lowpass(fc, fs_up, taps)
            .into_iter()
            .map(|v| v * l as f32)
            .collect();
        RatResampler {
            l: l as u64,
            m: m as u64,
            h,
            x: Vec::new(),
            x0: 0,
            o: 0,
        }
    }
    pub fn push(&mut self, input: &[f32], out: &mut Vec<f32>) {
        self.x.extend_from_slice(input);
        let end = self.x0 + self.x.len() as u64;
        let taps = self.h.len() as u64;
        loop {
            let j = self.o * self.m;
            let inew = j / self.l;
            if inew >= end {
                break;
            }
            let mut acc = 0.0f32;
            let mut i = inew as i64;
            loop {
                let k = j as i64 - self.l as i64 * i;
                if k >= taps as i64 || i < 0 {
                    break;
                }
                if i as u64 >= self.x0 {
                    acc += self.h[k as usize] * self.x[(i as u64 - self.x0) as usize];
                }
                i -= 1;
            }
            out.push(acc);
            self.o += 1;
        }
        // keep inputs still needed by the next output
        let j = self.o * self.m;
        let need = (j.saturating_sub(taps)) / self.l;
        if need > self.x0 {
            let k = ((need - self.x0) as usize).min(self.x.len());
            self.x.drain(..k);
            self.x0 += k as u64;
        }
    }
}

// ---------------------------------------------------------------------------
// Transmitter: frames → quadrant symbols
// ---------------------------------------------------------------------------

pub struct NicamEncoder {
    prbs: Vec<u8>,
    pub frame: u64,
    q: u8,
    /// (v0.8.136) Dual mono (C1..C3 = 010): two programmes, M1 in the even frames of the C0
    /// multiframe, M2 in the odd ones, each frame 64 samples (two 32-sample blocks) of one.
    pub dual: bool,
    /// Debug: payload (720 bits after the FAW, unscrambled) by AD counter.
    pub sent: VecDeque<(u16, Vec<u8>)>,
}

impl NicamEncoder {
    pub fn new() -> Self {
        NicamEncoder {
            prbs: prbs720(),
            frame: 0,
            q: 0,
            dual: false,
            sent: VecDeque::new(),
        }
    }

    /// Encode one frame from 32 + 32 14-bit samples; append 364 quadrant
    /// symbols (0..3, absolute phase π/4 + q·π/2) to `syms`.
    pub fn encode(&mut self, a: &[i16], b: &[i16], syms: &mut VecDeque<u8>, keep_debug: bool) {
        let mut bits = [0u8; FRAME_BITS];
        bits[..8].copy_from_slice(&FAW);
        let mut p = [0u8; 720];
        p[0] = (((self.frame / 8) & 1) == 0) as u8; // C0 frame flag
                                                    // C1..C3 = 000 stereo (010 dual mono); C4 = 1
        if self.dual {
            p[2] = 1;
        }
        p[4] = 1;
        let ad = (self.frame & 0x7FF) as u16;
        for k in 0..11 {
            p[5 + k] = ((ad >> k) & 1) as u8;
        }
        let mut d = [0u8; 704];
        for (ch, blk) in [a, b].iter().enumerate() {
            let shift = (0..=4u32)
                .find(|&s| {
                    let lim = 1i32 << (9 + s);
                    blk.iter().all(|&v| (v as i32) >= -lim && (v as i32) < lim)
                })
                .unwrap_or(4);
            let code = SCALE_CODE[shift as usize];
            for j in 0..32 {
                let w = (((blk[j] as i32) >> shift) & 0x3FF) as u16;
                let mut par = parity6(w);
                if let Some(g) = sig_bit(j) {
                    par ^= (code >> g) & 1;
                }
                let word = 2 * j + ch;
                for k in 0..10 {
                    d[word * 11 + k] = ((w >> k) & 1) as u8;
                }
                d[word * 11 + 10] = par;
            }
        }
        for i in 0..704 {
            p[16 + ilv(i)] = d[i];
        }
        if keep_debug {
            self.sent.push_back((ad, p.to_vec()));
            while self.sent.len() > 256 {
                self.sent.pop_front();
            }
        }
        for k in 0..720 {
            bits[8 + k] = p[k] ^ self.prbs[k];
        }
        for k in 0..FRAME_BITS / 2 {
            // (quadrant steps of +90°: 01 = −90° is three of them, 10 = −270° one)
            let dq = match (bits[2 * k], bits[2 * k + 1]) {
                (0, 0) => 0,
                (0, 1) => 3,
                (1, 1) => 2,
                _ => 1,
            };
            self.q = (self.q + dq) & 3;
            syms.push_back(self.q);
        }
        self.frame += 1;
    }
}

// ---------------------------------------------------------------------------
// Receiver: matched-filter samples → bits → frames → samples
// ---------------------------------------------------------------------------

#[derive(Default, Clone, Copy, Debug)]
pub struct NicamStats {
    pub frames: u64,
    pub parity_errors: u64,
    pub bit_errors: u64,
    pub bits_checked: u64,
    pub faw_misses: u64,
    pub unmatched: u64,
}

pub struct NicamRx {
    prbs: Vec<u8>,
    /// Matched-filter output (complex), absolute index `x0` for element 0.
    xr: Vec<f32>,
    xi: Vec<f32>,
    x0: u64,
    /// Next strobe position (absolute fractional sample index).
    t: f64,
    sps: f64,
    t_int: f64,
    prev: (f32, f32),
    phase: f32,
    freq: f32,
    agc: f32,
    q_prev: u8,
    bits: Vec<u8>,
    /// Frame lock: start of the next frame in `bits`.
    locked: bool,
    pos: usize,
    misses: u32,
    search: usize,
    /// Concealment memory per channel.
    last: [i32; 2],
    /// Decoded 14-bit samples (scaled to ±1) ready for the caller.
    pub out_l: Vec<f32>,
    pub out_r: Vec<f32>,
    pub stats: NicamStats,
    /// Smoothed parity errors per frame.
    pub err_rate: f32,
    /// Constellation quality: mean |error vector|² (normalised).
    pub evm: f32,
    /// (v0.8.136) The last frame said dual mono; the frame's place in the C0 multiframe, the
    /// last C0.
    pub dual: bool,
    mf_pos: usize,
    c0_prev: u8,
}

impl NicamRx {
    /// `rate`: matched-filter output sample rate.
    pub fn new(rate: f64) -> Self {
        NicamRx {
            prbs: prbs720(),
            xr: vec![0.0; 8],
            xi: vec![0.0; 8],
            x0: 0,
            t: 4.0,
            sps: rate / SYMBOL_RATE,
            t_int: 0.0,
            prev: (0.0, 0.0),
            phase: 0.0,
            freq: 0.0,
            agc: 0.0,
            q_prev: 0,
            bits: Vec::with_capacity(4 * FRAME_BITS),
            locked: false,
            pos: 0,
            misses: 0,
            search: 0,
            last: [0; 2],
            out_l: Vec::new(),
            out_r: Vec::new(),
            stats: NicamStats::default(),
            dual: false,
            mf_pos: 0,
            c0_prev: 0,
            err_rate: 0.0,
            evm: 1.0,
        }
    }

    pub fn locked(&self) -> bool {
        self.locked
    }

    /// Feed matched-filter samples; decodes every complete frame.
    /// `sent`: transmitter's debug payload log (bit-error counter).
    pub fn feed(&mut self, r: &[f32], i: &[f32], sent: Option<&VecDeque<(u16, Vec<u8>)>>) {
        self.xr.extend_from_slice(r);
        self.xi.extend_from_slice(i);
        let end = self.x0 as f64 + self.xr.len() as f64;
        let half = 0.5 * self.sps;
        while self.t + 3.0 < end {
            let p = self.t - self.x0 as f64;
            let (yr, yi) = cubic2(&self.xr, &self.xi, p);
            let (mr, mi) = cubic2(&self.xr, &self.xi, p - half);
            // AGC on the strobe magnitude
            let mag = (yr * yr + yi * yi).sqrt();
            if self.agc <= 0.0 {
                self.agc = mag.max(1e-6);
            }
            self.agc += 0.003 * (mag - self.agc);
            let g = 1.0 / self.agc.max(1e-9);
            // Gardner timing error (normalised)
            let e_t = ((yr - self.prev.0) * mr + (yi - self.prev.1) * mi) * g * g;
            self.prev = (yr, yi);
            // e_t > 0: strobes late → sample earlier
            let e_t = e_t.clamp(-1.0, 1.0) as f64;
            self.t_int -= 2e-5 * e_t;
            self.t_int = self.t_int.clamp(-0.01 * self.sps, 0.01 * self.sps);
            self.t += self.sps + self.t_int - 0.02 * e_t;
            // carrier: de-rotate, decide, phase error
            let (c, s) = super::sincos_poly(-self.phase);
            let zr = (yr * c - yi * s) * g;
            let zi = (yr * s + yi * c) * g;
            let (dr, di) = (zr.signum(), zi.signum());
            let k = std::f32::consts::FRAC_1_SQRT_2;
            let pe = (zi * dr - zr * di) * k; // ≈ sin(phase error)
            let (er, ei) = (zr - dr * k, zi - di * k);
            self.evm += 0.002 * ((er * er + ei * ei) - self.evm);
            self.freq += 2e-5 * pe;
            self.freq = self.freq.clamp(-0.05, 0.05);
            let ph = self.phase + self.freq + 0.02 * pe;
            self.phase = ph - ph.floor();
            let q = match (dr > 0.0, di > 0.0) {
                (true, true) => 0u8,
                (false, true) => 1,
                (false, false) => 2,
                (true, false) => 3,
            };
            let dq = (q.wrapping_sub(self.q_prev)) & 3;
            self.q_prev = q;
            let (b0, b1) = match dq {
                0 => (0, 0),
                3 => (0, 1),
                2 => (1, 1),
                _ => (1, 0),
            };
            self.bits.push(b0);
            self.bits.push(b1);
        }
        // trim consumed samples (keep a few for the interpolator)
        let keep_from = (self.t - self.sps - 4.0).floor().max(self.x0 as f64) as u64;
        let k = (keep_from - self.x0) as usize;
        if k > 0 && k < self.xr.len() {
            self.xr.drain(..k);
            self.xi.drain(..k);
            self.x0 += k as u64;
        }
        self.frames(sent);
    }

    fn faw_at(&self, p: usize) -> bool {
        self.bits[p..p + 8] == FAW
    }

    fn frames(&mut self, sent: Option<&VecDeque<(u16, Vec<u8>)>>) {
        loop {
            if !self.locked {
                // Search: FAW in 16 consecutive frames AND the frame flag C0
                // (first bit after the FAW, descrambled) showing its 8 × 1 /
                // 8 × 0 multiframe pattern. FAW alone is not enough: a
                // constant programme (silence, or a tone whose period divides
                // 1 ms) gives identical scrambled bits in every frame, which
                // can contain FAW look-alikes at a fixed offset.
                let mut found = None;
                let span = MULTIFRAME * FRAME_BITS + 8;
                while self.search + span <= self.bits.len() {
                    let p = self.search;
                    if (0..MULTIFRAME).all(|j| self.faw_at(p + j * FRAME_BITS)) {
                        let c0: Vec<u8> = (0..MULTIFRAME)
                            .map(|j| self.bits[p + j * FRAME_BITS + 8] ^ self.prbs[0])
                            .collect();
                        let ones = c0.iter().filter(|&&b| b == 1).count();
                        let edges = (0..MULTIFRAME)
                            .filter(|&j| c0[j] != c0[(j + 1) % MULTIFRAME])
                            .count();
                        if ones == MULTIFRAME / 2 && edges == 2 {
                            found = Some(p);
                            break;
                        }
                    }
                    self.search += 1;
                }
                match found {
                    Some(p) => {
                        self.locked = true;
                        self.pos = p;
                        self.misses = 0;
                    }
                    None => break,
                }
            }
            if self.pos + FRAME_BITS > self.bits.len() {
                break;
            }
            if self.faw_at(self.pos) {
                self.misses = 0;
            } else {
                self.misses += 1;
                self.stats.faw_misses += 1;
                if self.misses >= 3 {
                    self.locked = false;
                    self.search = self.pos + 1;
                    continue;
                }
            }
            let p = self.pos;
            self.decode_frame(p, sent);
            self.pos += FRAME_BITS;
        }
        // trim the bit buffer
        let used = if self.locked { self.pos } else { self.search };
        if used > 4 * FRAME_BITS {
            let k = used - FRAME_BITS;
            self.bits.drain(..k);
            self.pos = self.pos.saturating_sub(k);
            self.search = self.search.saturating_sub(k);
        }
    }

    fn decode_frame(&mut self, p0: usize, sent: Option<&VecDeque<(u16, Vec<u8>)>>) {
        let mut p = [0u8; 720];
        for k in 0..720 {
            p[k] = self.bits[p0 + 8 + k] ^ self.prbs[k];
        }
        self.stats.frames += 1;
        // debug: compare with the transmitter's payload (by AD counter)
        if let Some(log) = sent {
            let ad = (0..11).fold(0u16, |a, k| a | ((p[5 + k] as u16) << k));
            match log.iter().rev().find(|e| e.0 == ad) {
                Some((_, tx)) => {
                    let e = tx.iter().zip(p.iter()).filter(|(a, b)| a != b).count();
                    self.stats.bit_errors += e as u64;
                    self.stats.bits_checked += 720;
                }
                None => self.stats.unmatched += 1,
            }
        }
        let mut errs = 0u32;
        // (v0.8.136) the control bits (C1..C3 = 010: dual mono) and the frame's place in the C0
        // multiframe (it starts on the first frame flagged 1 after 0s)
        let dual = (p[1], p[2], p[3]) == (0, 1, 0);
        self.dual = dual;
        self.mf_pos = if p[0] == 1 && self.c0_prev == 0 { 0 } else { self.mf_pos + 1 };
        self.c0_prev = p[0];
        for ch in 0..2 {
            let mut w = [0u16; 32];
            let mut fail = [false; 32];
            for j in 0..32 {
                let word = 2 * j + ch;
                let mut v = 0u16;
                for k in 0..10 {
                    v |= (p[16 + ilv(word * 11 + k)] as u16) << k;
                }
                let par = p[16 + ilv(word * 11 + 10)];
                w[j] = v;
                fail[j] = parity6(v) != par;
            }
            // scale factor: majority vote of the 9 parity checks per bit ((v0.8.136) bit g on
            // samples j ≡ 2 − g (mod 3) of the first 27)
            let mut code = 0u8;
            for g in 0..3u32 {
                let r = (2 - g) as usize;
                let n = (0..27).filter(|&j| j % 3 == r && fail[j]).count();
                if n >= 5 {
                    code |= 1 << g;
                    for j in (0..27).filter(|&j| j % 3 == r) {
                        fail[j] = !fail[j];
                    }
                }
            }
            let shift = decode_scale(code);
            for j in 0..32 {
                let v = if fail[j] {
                    errs += 1;
                    self.last[ch]
                } else {
                    // sign-extend 10 bits, restore the dropped LSBs' weight
                    (((w[j] as i32) << 22) >> 22) << shift
                };
                self.last[ch] = v;
                let x = v as f32 * (1.0 / 8192.0);
                // (v0.8.136) dual mono: the whole frame is one programme's — M1 in the even
                // frames of the multiframe (its two blocks in turn), M2 in the odd ones
                let to_l = if dual { self.mf_pos % 2 == 0 } else { ch == 0 };
                if to_l {
                    self.out_l.push(x);
                } else {
                    self.out_r.push(x);
                }
            }
        }
        self.stats.parity_errors += errs as u64;
        self.err_rate += 0.1 * (errs as f32 - self.err_rate);
    }

    /// Frame lost: drop partial output alignment (called by the owner).
    pub fn clear_output(&mut self) {
        self.out_l.clear();
        self.out_r.clear();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Encoder → ideal symbols (4 samples/symbol, rectangular) → receiver:
    /// bit-exact samples, FAW lock, zero parity errors.
    #[test]
    fn loopback_bit_exact() {
        let mut enc = NicamEncoder::new();
        let mut syms = VecDeque::new();
        let mut l_all = Vec::new();
        let mut r_all = Vec::new();
        for f in 0..40 {
            let a: Vec<i16> = (0..32)
                .map(|j| (((f * 32 + j) as f64 * 0.19).sin() * 2000.0 * (f % 5) as f64) as i16)
                .collect();
            let b: Vec<i16> = (0..32)
                .map(|j| (((f * 32 + j) as f64 * 0.07).cos() * 8000.0) as i16)
                .collect();
            l_all.extend_from_slice(&a);
            r_all.extend_from_slice(&b);
            enc.encode(&a, &b, &mut syms, true);
        }
        // ideal channel: 4 samples per symbol, constant within the symbol,
        // arbitrary carrier phase 0.3 rad
        let rate = 4.0 * SYMBOL_RATE;
        let (mut xr, mut xi) = (Vec::new(), Vec::new());
        for &q in syms.iter() {
            let a = std::f32::consts::FRAC_PI_4 + q as f32 * std::f32::consts::FRAC_PI_2 + 0.3;
            for _ in 0..4 {
                xr.push(a.cos());
                xi.push(a.sin());
            }
        }
        let mut rx = NicamRx::new(rate);
        rx.feed(&xr, &xi, Some(&enc.sent));
        assert!(rx.locked());
        assert!(rx.stats.frames >= 30, "frames {}", rx.stats.frames);
        assert_eq!(rx.stats.bit_errors, 0);
        assert_eq!(rx.stats.parity_errors, 0);
        // decoded samples = transmitted ones with the block's dropped LSBs
        let n = rx.out_l.len();
        assert!(n >= 30 * 32);
        let trunc = |all: &[i16], f: usize| -> Vec<f32> {
            let blk = &all[f * 32..f * 32 + 32];
            let s = (0..=4u32)
                .find(|&s| {
                    blk.iter()
                        .all(|&v| (v as i32) >= -(1 << (9 + s)) && (v as i32) < (1 << (9 + s)))
                })
                .unwrap();
            blk.iter()
                .map(|&v| (((v as i32) >> s) << s) as f32 / 8192.0)
                .collect()
        };
        let f0 = (0..8)
            .find(|&f0| rx.out_l[..32] == trunc(&l_all, f0)[..])
            .expect("alignment");
        for k in 0..n / 32 {
            assert_eq!(
                rx.out_l[k * 32..k * 32 + 32],
                trunc(&l_all, f0 + k)[..],
                "L frame {k}"
            );
            assert_eq!(
                rx.out_r[k * 32..k * 32 + 32],
                trunc(&r_all, f0 + k)[..],
                "R frame {k}"
            );
        }
    }
}
