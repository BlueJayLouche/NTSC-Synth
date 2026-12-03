//! (v0.8.127) CX noise reduction, the LaserDisc variant, on the analog sound tracks.
//!
//! CBS's CX (1981, for LP records) adapted by the LaserDisc makers: a 2:1 compander above a
//! knee, 1:1 below it — the encoder (at mastering) raises the quiet passages, the decoder (in
//! the player) brings them down again and the disc's hiss with them. LaserDisc figures (Pioneer,
//! "The Audio Side of the Laser Videodisc", AES 1982): 14 dB of noise reduction (LP CX: 20 dB),
//! the knee 28 dB under the 0 dB reference (40 % modulation, ±40 kHz at 1 kHz; LP: −40 dB) —
//! 22 dB under 100 % on the disc, the decoder's knee —, the control signal high-passed at 500 Hz
//! (LP: 100 Hz), a fast detector (attack 1 ms, release 10 ms) and a slow one (attack 30 ms,
//! release 200 ms), 16 dB of headroom.
//!
//! The encoder is a feedback compressor (its detector reads its own output), the decoder a
//! feed-forward expander reading the same signal: their detectors see the same samples, so
//! the decoder undoes the encoder exactly when the disc adds nothing; the disc's noise and
//! errors pass through the expander's gain. Played without decoding the sound is compressed
//! (quiet parts 14 dB up, the dynamics halved above the knee); a non-CX disc decoded loses
//! its quiet parts (14 dB down) and pumps.
//!
//! Simplified: the paper's low-level integrator (2 s) and attack compensator (30 ms) are not
//! modelled; the larger of the two detectors rules.

/// The 0 dB reference's peak (40 % of the ±100 kHz deviation; 1.0 = 100 %).
#[cfg(test)]
const REF: f32 = 0.4;
/// What the detector reads of the 0 dB reference (a 1 kHz tone at `REF`): the 500 Hz control
/// high-pass passes 0.894 of it, the fast follower rides 0.85 of the rectified peak — 0.764 of
/// the peak in all. The static curve is set by steady 1 kHz tones (the paper's appendix): with
/// this the reference comes out at 0 dB and the knee 28 dB under it ((v0.8.127) critic: the
/// tone's peak taken for the reading raised the reference 1.2 dB and put the knee at −30 dB).
const REF_DET: f32 = 0.4 * 0.764;
/// Noise reduction below the knee (dB): the encoder's gain there.
#[cfg(test)]
pub const CX_DB: f32 = 14.0;
/// The encoder's gain at the top of the 16 dB headroom: −8 dB (2:1), and below the knee
/// (+CX_DB), as linear gains.
const G_MIN: f32 = 0.398_107_17;
const G_MAX: f32 = 5.011_872_3;

#[derive(Clone, Debug)]
pub struct Cx {
    /// control high-pass (500 Hz, first order): coefficient, last input, last output
    hp_a: f32,
    hp_x: f32,
    hp_y: f32,
    /// detector coefficients (per sample: 1 − e^(−1/(τ fs))): fast attack / release, slow
    /// attack / release
    k: [f32; 4],
    fast: f32,
    slow: f32,
}

impl Cx {
    pub fn new(fs: f64) -> Self {
        let k = |tau: f64| (1.0 - (-1.0 / (tau * fs)).exp()) as f32;
        let w = 2.0 * std::f64::consts::PI * 500.0 / fs;
        Cx {
            hp_a: (1.0 / (1.0 + w)) as f32,
            hp_x: 0.0,
            hp_y: 0.0,
            k: [k(1e-3), k(10e-3), k(30e-3), k(200e-3)],
            // (at rest: the level of a silent disc, below the knee)
            fast: 0.0,
            slow: 0.0,
        }
    }

    /// The compressor's gain (linear) for the detector's present level of the compressed
    /// signal: its level Y (dB re the reference) above the disc's knee (−14 dB) came from an
    /// input level 2Y — a gain of −Y dB, the reference over the level; below the knee +CX_DB; at
    /// most 8 dB down (the 16 dB headroom halved). (Linear: no log / power a sample.)
    #[inline]
    fn gain(&self) -> f32 {
        (REF_DET / self.fast.max(self.slow).max(1e-9)).clamp(G_MIN, G_MAX)
    }

    /// The detector takes one sample of the compressed signal.
    #[inline]
    fn detect(&mut self, y: f32) {
        self.hp_y = self.hp_a * (self.hp_y + y - self.hp_x);
        self.hp_x = y;
        let r = self.hp_y.abs();
        let kf = if r > self.fast { self.k[0] } else { self.k[1] };
        self.fast += kf * (r - self.fast);
        let ks = if r > self.slow { self.k[2] } else { self.k[3] };
        self.slow += ks * (r - self.slow);
    }

    /// Encodes one sample (mastering).
    #[inline]
    pub fn encode(&mut self, x: f32) -> f32 {
        let y = x * self.gain();
        self.detect(y);
        y
    }

    /// Decodes one sample (the player).
    #[inline]
    pub fn decode(&mut self, y: f32) -> f32 {
        let x = y / self.gain();
        self.detect(y);
        x
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tone(a: f32, n: usize) -> Vec<f32> {
        (0..n).map(|i| a * (2.0 * std::f32::consts::PI * 1000.0 * i as f32 / 48000.0).sin()).collect()
    }
    fn rms(x: &[f32]) -> f32 {
        (x.iter().map(|v| v * v).sum::<f32>() / x.len() as f32).sqrt()
    }

    /// The encoder's static curve with steady 1 kHz tones (the paper's appendix): +14 dB below
    /// the knee (28 dB under the 0 dB reference), the reference left, the dB above the knee
    /// halved (−10 dB → +5), −8 dB at the top of the 16 dB headroom; the decoder undoes it
    /// exactly.
    #[test]
    fn cx_compresses_and_expands_back() {
        let db = |a: f32, b: f32| 20.0 * (a / b).log10();
        let at = |d: f32| REF * 10f32.powf(d / 20.0);
        for (amp, want) in [(at(-40.0), CX_DB), (at(-28.0), CX_DB), (at(-20.0), 10.0), (at(-10.0), 5.0), (REF, 0.0), (at(16.0), -8.0)] {
            let x = tone(amp, 48000);
            let mut e = Cx::new(48000.0);
            let y: Vec<f32> = x.iter().map(|&v| e.encode(v)).collect();
            let g = db(rms(&y[24000..]), rms(&x[24000..]));
            assert!((g - want).abs() < 0.3, "{amp}: gain {g} dB, want {want}");
            let mut d = Cx::new(48000.0);
            let z: Vec<f32> = y.iter().map(|&v| d.decode(v)).collect();
            let err = x.iter().zip(&z).map(|(a, b)| (a - b).abs()).fold(0f32, f32::max);
            assert!(err < 1e-4 * amp.max(1e-3), "{amp}: decoded off by {err}");
        }
    }
}
