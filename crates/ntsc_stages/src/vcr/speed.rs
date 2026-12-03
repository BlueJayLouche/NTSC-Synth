//! (v0.8.124) A tape played on a deck of the other field rate (525 lines / 60 fields against
//! 625 / 50), DECISIONS 338.
//!
//! The playback deck's drum turns at its own rate and its capstan follows the control track
//! (one mark a frame: the tape moves as many frames a second as the drum reads), so the heads
//! stay on the tracks and the whole recording comes off `r` = the deck's field rate / the
//! recording's times as fast: the lines (15 625 Hz × 1.2 = 18 750 Hz from a 625-line tape on a
//! 525-line deck; 15 734 Hz × 0.83 = 13 125 Hz the other way), the fields (each still 312.5 or
//! 262.5 lines), the FM carriers (the deck model reads them with the playback deck's figures
//! restated in the tape's time base, `format::time_scaled`) and the sound (its pitch × r).
//!
//! `TimeScale` plays the deck chain's output r× fast (cubic interpolation, per signal: the
//! composite and the S-Video pair). A deck playing the input live cannot read what is not
//! recorded yet, nor fall behind for ever: the read position, gaining (r > 1) or losing
//! (r < 1) on the recording, jumps back or forward `LOOP_S` of whole frames of the recording
//! (the line and field timing carries on, the picture jumps in time) at the start of one of
//! its fields; the sound (`AudioScale`) jumps with it, cross-faded — as the wrong-speed linear
//! track already loops over its last half second (`audio`). A real tape holds the programme:
//! it plays on, r× fast, without the jumps.

/// The jump: about half a second of whole frames of the recording.
pub const LOOP_S: f64 = 0.5;
/// Cross-fade of the sound at a jump (s).
const XFADE_S: f64 = 0.005;

#[inline]
fn cubic(y0: f32, y1: f32, y2: f32, y3: f32, t: f32) -> f32 {
    // Catmull-Rom
    let a = -0.5 * y0 + 1.5 * y1 - 1.5 * y2 + 0.5 * y3;
    let b = y0 - 2.5 * y1 + 2.0 * y2 - 0.5 * y3;
    let c = -0.5 * y0 + 0.5 * y2;
    ((a * t + b) * t + c) * t + y1
}

/// A ring of the sound (a power of two long), written from sample 0 on (a running count),
/// read at fractional positions.
struct Ring {
    buf: Vec<f32>,
    mask: usize,
}

impl Ring {
    fn new(len: usize) -> Self {
        let n = len.next_power_of_two().max(1024);
        Ring { buf: vec![0.0; n], mask: n - 1 }
    }
    fn write(&mut self, w: u64, x: &[f32]) {
        let n = self.buf.len();
        let mut i = (w as usize) & self.mask;
        let mut k = 0;
        while k < x.len() {
            let m = (x.len() - k).min(n - i);
            self.buf[i..i + m].copy_from_slice(&x[k..k + m]);
            k += m;
            i = (i + m) & self.mask;
        }
    }
    #[inline]
    fn at(&self, i: i64) -> f32 {
        self.buf[(i as usize) & self.mask]
    }
    /// Linear between the samples (the sound).
    #[inline]
    fn read_lin(&self, x: f64) -> f32 {
        let i = x.floor();
        let t = (x - i) as f32;
        let i = i as i64;
        let (a, b) = (self.at(i), self.at(i + 1));
        a + t * (b - a)
    }
}

/// A ring of a picture signal: exactly as long as needed (half a second of samples is ~9 M:
/// a power of two would nearly double it), its first 3 samples repeated after its end so the
/// cubic's 4 taps from any start never wrap.
struct VRing {
    buf: Vec<f32>,
    len: usize,
}

impl VRing {
    fn new(len: usize) -> Self {
        VRing { buf: vec![0.0; len + 3], len }
    }
    fn write(&mut self, w: u64, x: &[f32]) {
        let n = self.len;
        let mut i = (w % n as u64) as usize;
        let mut k = 0;
        while k < x.len() {
            let m = (x.len() - k).min(n - i);
            self.buf[i..i + m].copy_from_slice(&x[k..k + m]);
            k += m;
            i = (i + m) % n;
        }
        let (head, tail) = self.buf.split_at_mut(n);
        tail.copy_from_slice(&head[..3]);
    }
    /// The signal at `t` past the sample whose tap window starts at `b` (wrapped index of
    /// the sample before it).
    #[inline]
    fn read(&self, b: usize, t: f32) -> f32 {
        let y = &self.buf[b..b + 4];
        cubic(y[0], y[1], y[2], y[3], t)
    }
}

/// A jump the picture made in a block: where (the fraction of the block, 0 … 1) and by how
/// much (s of the recording: + back, − forward).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Jump {
    pub at: f64,
    pub by_s: f64,
}

/// The picture played r× fast (see the module docs).
pub struct TimeScale {
    r: f64,
    fs: f64,
    /// The jump (samples: whole frames of the recording) and its field (samples), where its
    /// fields start (the first block's first sample's distance past one).
    jump: f64,
    field: f64,
    phase0: f64,
    rings: Vec<VRing>,
    /// Samples written so far, the read position (same count).
    w: u64,
    rd: f64,
    started: bool,
    /// The lag the read keeps at least (samples): a block and a field.
    lag_min: f64,
    pub jumps: usize,
    /// The stream's sample number of the first sample written.
    abs0: u64,
}

impl TimeScale {
    /// `r`: the speed; `fs`: the sample rate; `frame`: one frame of the recording (samples);
    /// `block`: the longest block; `chans`: the signals played (the composite, then Y / C).
    pub fn new(r: f64, fs: f64, frame: usize, block: usize, chans: usize) -> Self {
        let frames = (LOOP_S * fs / frame as f64).round().max(1.0);
        let jump = frames * frame as f64;
        let field = 0.5 * frame as f64;
        let lag_min = block as f64 * r.max(1.0) + field + 16.0;
        let len = (lag_min + jump + block as f64 * 2.0 + field + 64.0) as usize;
        TimeScale { r, fs, jump, field, phase0: 0.0, rings: (0..chans.max(1)).map(|_| VRing::new(len)).collect(), w: 0, rd: 0.0, started: false, lag_min, jumps: 0, abs0: 0 }
    }

    /// Starting at the stream's sample `abs`.
    pub fn at(mut self, abs: u64) -> Self {
        self.abs0 = abs;
        self
    }

    pub fn r(&self) -> f64 {
        self.r
    }

    pub fn chans(&self) -> usize {
        self.rings.len()
    }

    /// The stream's sample the next block must start at (a continuous stream).
    pub fn next_abs(&self) -> u64 {
        self.abs0 + self.w
    }

    /// The lag now (s): how far the read is behind the recording.
    pub fn lag_s(&self) -> f64 {
        (self.w as f64 - self.rd) / self.fs
    }

    /// One block: every signal (the same length) in, played r× fast, out in place.
    /// `field_phase`: samples from the block's first sample back to the start of the
    /// recording's field it is in (its fields start there, every `field`). Returns the jump
    /// made in it, if one was.
    pub fn process(&mut self, sigs: &mut [&mut [f32]], field_phase: f64) -> Option<Jump> {
        let n = sigs.first().map_or(0, |s| s.len());
        if n == 0 {
            return None;
        }
        if !self.started {
            self.started = true;
            self.phase0 = field_phase;
            // (the read starts at the far end of its range: it then runs a whole jump's worth
            // before the first one)
            self.rd = if self.r > 1.0 { -(self.lag_min + self.jump) } else { -self.lag_min };
        }
        for (ring, s) in self.rings.iter_mut().zip(sigs.iter()) {
            ring.write(self.w, s);
        }
        let w_end = (self.w + n as u64) as f64;
        let lag = w_end - self.rd;
        // a jump due in this block: back while the read is too close to the recording, forward
        // while too far behind it (at its first field start, see below)
        let mut due = if self.r > 1.0 && lag < self.lag_min + n as f64 * (self.r - 1.0) {
            self.jump
        } else if self.r < 1.0 && lag > self.lag_min + self.jump {
            -self.jump
        } else {
            0.0
        };
        let mut made = None;
        let fieldl = self.field;
        // the next field start at or after the read (the recording's count)
        let grid = |x: f64, p0: f64| -> f64 { ((x + p0) / fieldl).ceil() * fieldl - p0 };
        let mut next = grid(self.rd, self.phase0);
        let rd0 = self.rd;
        let r = self.r;
        let len = self.rings[0].len as i64;
        // the wrapped index of the sample before floor(x) (the cubic's first tap), kept along
        // as x moves on (one division a jump, not one a sample)
        let wrap = |fl: i64| (fl - 1).rem_euclid(len) as usize;
        let mut outs: Vec<f32> = Vec::with_capacity(n * self.rings.len());
        let mut x = rd0;
        let mut fl = x.min(w_end - 3.0).floor() as i64;
        let mut b = wrap(fl);
        for i in 0..n {
            if due != 0.0 && x >= next {
                x -= due;
                made = Some(Jump { at: i as f64 / n as f64, by_s: due / self.fs });
                due = 0.0;
                self.jumps += 1;
            }
            if x >= next {
                next = grid(x, self.phase0);
                if next <= x {
                    next += fieldl;
                }
            }
            // (never past what is written: a block can hold no field start — then the read
            // waits, a still)
            let xr = x.min(w_end - 3.0);
            let f2 = xr.floor() as i64;
            let d = f2 - fl;
            if (0..=3).contains(&d) {
                b += d as usize;
                if b >= len as usize {
                    b -= len as usize;
                }
            } else {
                b = wrap(f2);
            }
            fl = f2;
            let t = (xr - f2 as f64) as f32;
            for ring in &self.rings {
                outs.push(ring.read(b, t));
            }
            x += r;
        }
        self.rd = x;
        let k = self.rings.len();
        for (c, s) in sigs.iter_mut().enumerate() {
            for (i, v) in s.iter_mut().enumerate() {
                *v = outs[i * k + c];
            }
        }
        self.w += n as u64;
        made
    }
}

/// The sound played r× fast, jumping with the picture (cross-faded).
pub struct AudioScale {
    r: f64,
    fs: f64,
    rings: [Ring; 2],
    w: u64,
    rd: f64,
    /// A cross-fade running: the old read position, samples left.
    fade: Option<(f64, usize)>,
    started: bool,
}

impl AudioScale {
    pub fn new(r: f64, fs: f64) -> Self {
        let len = ((LOOP_S + 1.0) * fs * 2.0) as usize;
        AudioScale { r, fs, rings: [Ring::new(len), Ring::new(len)], w: 0, rd: 0.0, fade: None, started: false }
    }

    /// One block of the sound (L, R the same length), r× fast; `lag_s` the picture's lag (the
    /// sound keeps the same: lip sync), `jump` the picture's jump in this block.
    pub fn process(&mut self, l: &mut [f32], r: &mut [f32], lag_s: f64, jump: Option<Jump>) {
        let n = l.len().min(r.len());
        if n == 0 {
            return;
        }
        self.rings[0].write(self.w, &l[..n]);
        self.rings[1].write(self.w, &r[..n]);
        let w_end = (self.w + n as u64) as f64;
        if !self.started {
            self.started = true;
            self.rd = self.w as f64 - lag_s * self.fs;
        }
        let xf = (XFADE_S * self.fs).max(1.0) as usize;
        let j_at = jump.map(|j| ((j.at * n as f64) as usize).min(n - 1));
        let mut x = self.rd;
        for i in 0..n {
            if let (Some(a), Some(j)) = (j_at, jump) {
                if i == a {
                    self.fade = Some((x, xf));
                    x -= j.by_s * self.fs;
                }
            }
            let xr = x.min(w_end - 2.0);
            let (mut a, mut b) = (self.rings[0].read_lin(xr), self.rings[1].read_lin(xr));
            if let Some((xo, left)) = self.fade {
                let g = left as f32 / xf as f32;
                let xo2 = xo.min(w_end - 2.0);
                a = g * self.rings[0].read_lin(xo2) + (1.0 - g) * a;
                b = g * self.rings[1].read_lin(xo2) + (1.0 - g) * b;
                self.fade = if left > 1 { Some((xo + self.r, left - 1)) } else { None };
            }
            l[i] = a;
            r[i] = b;
            x += self.r;
        }
        self.rd = x;
        self.w += n as u64;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A ramp played 1.2× fast: the output's slope is 1.2 (the cubic is exact on a line), the
    /// read stays behind what is written, and it jumps back whole frames at field starts; at
    /// 0.83× it jumps forward.
    #[test]
    fn plays_fast_and_jumps_back_whole_frames() {
        for r in [60.0 / 1.001 / 50.0, 50.0 / (60.0 / 1.001)] {
            let (fs, frame, n) = (1000.0, 400usize, 400usize);
            let mut ts = TimeScale::new(r, fs, frame, n, 1);
            let mut t = 0u64;
            let mut jumps = Vec::new();
            for blk in 0..200 {
                let mut x: Vec<f32> = (0..n).map(|i| (t + i as u64) as f32).collect();
                t += n as u64;
                if let Some(j) = ts.process(&mut [&mut x[..]], 0.0) {
                    jumps.push((blk, j));
                    continue;
                }
                // (the first blocks read before the recording began: nothing)
                if x[0] < 2.0 {
                    continue;
                }
                // (f32 holds the ramp's values to ~0.01: the slope over the block, and each step)
                let slope = (x[n - 1] - x[0]) as f64 / (n - 1) as f64;
                assert!((slope - r).abs() < 1e-4, "r {r}: slope {slope}");
                for w in x.windows(2) {
                    assert!((w[1] - w[0] - r as f32).abs() < 0.02, "r {r}: step {}", w[1] - w[0]);
                }
                assert!(*x.last().unwrap() < t as f32, "read past the recording");
            }
            assert!(!jumps.is_empty(), "r {r}: no jump");
            for (_, j) in &jumps {
                let frames = j.by_s * fs / frame as f64;
                assert!((frames.abs() - frames.abs().round()).abs() < 1e-9 && frames.abs() >= 1.0, "{j:?}");
                assert_eq!(j.by_s > 0.0, r > 1.0, "{j:?}");
            }
        }
    }
}
