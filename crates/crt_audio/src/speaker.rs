//! A small speaker in a plastic TV cabinet, for comparison. It shapes the signal before anything
//! else, because it is what the room hears. Nobody seems to have published a measured response of
//! a 1990s set, so this is built from what is known about the same kind of driver:
//!
//! - Low end: oval full range TV drivers of 5 x 9 cm to 7 x 12 cm resonate at 170 to 280 Hz with a
//!   high Q, about 1.25 (Visaton SC 5.9, FR 7.12, SC 5.9 ND). Below that they fall at 12 dB an octave.
//! - High end: makers kept the top weak so the 15.7 kHz line whistle stayed out of the sound.
//! - The box resonance and the cone's peak are estimates, typical of cheap cones in plastic.

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;

#[derive(Clone, Copy, Default)]
struct Section {
    b: [f32; 3],
    a: [f32; 2],
    z: [[f32; 2]; 2],
}

impl Section {
    fn raw(b: [f32; 3], a0: f32, a: [f32; 2]) -> Self {
        Self { b: b.map(|v| v / a0), a: a.map(|v| v / a0), z: [[0.0; 2]; 2] }
    }

    fn high(fc: f32, q: f32, rate: f32) -> Self {
        let (s, c) = (2.0 * std::f32::consts::PI * fc / rate).sin_cos();
        let alpha = s / (2.0 * q);
        Self::raw([(1.0 + c) / 2.0, -(1.0 + c), (1.0 + c) / 2.0], 1.0 + alpha, [-2.0 * c, 1.0 - alpha])
    }

    fn low(fc: f32, q: f32, rate: f32) -> Self {
        let (s, c) = (2.0 * std::f32::consts::PI * fc / rate).sin_cos();
        let alpha = s / (2.0 * q);
        Self::raw([(1.0 - c) / 2.0, 1.0 - c, (1.0 - c) / 2.0], 1.0 + alpha, [-2.0 * c, 1.0 - alpha])
    }

    fn peak(fc: f32, q: f32, db: f32, rate: f32) -> Self {
        let g = 10f32.powf(db / 40.0);
        let (s, c) = (2.0 * std::f32::consts::PI * fc / rate).sin_cos();
        let alpha = s / (2.0 * q);
        Self::raw([1.0 + alpha * g, -2.0 * c, 1.0 - alpha * g], 1.0 + alpha / g, [-2.0 * c, 1.0 - alpha / g])
    }

    #[inline]
    fn run(&mut self, x: f32, side: usize) -> f32 {
        let z = &mut self.z[side];
        let y = self.b[0] * x + z[0];
        z[0] = self.b[1] * x - self.a[0] * y + z[1];
        z[1] = self.b[2] * x - self.a[1] * y;
        y
    }
}

/// Both speakers of the set.
pub struct TvSpeaker {
    on: Arc<AtomicBool>,
    sections: [Section; 5],
    /// Fades between the plain signal and this one, so that the toggle can't click.
    mix: f32,
    step: f32,
}

impl TvSpeaker {
    pub fn new(rate: f32, on: Arc<AtomicBool>) -> Self {
        let sections = [
            // The driver's resonance and the fall below it.
            Section::high(230.0, 1.25, rate),
            // The cabinet's boxy hump.
            Section::peak(420.0, 1.5, 2.5, rate),
            // The cone's own peak, which gives these sets their forward, nasal voice.
            Section::peak(3000.0, 1.2, 4.0, rate),
            // The weak top end.
            Section::low(9000.0, 0.7, rate),
            Section::low(11000.0, 0.7, rate),
        ];
        Self { on, sections, mix: 0.0, step: 1.0 / (rate * 0.02) }
    }

    pub fn process(&mut self, io: &mut [[f32; 2]]) {
        let want = if self.on.load(Ordering::Relaxed) { 1.0 } else { 0.0 };
        if want == 0.0 && self.mix == 0.0 {
            return;
        }
        for s in io.iter_mut() {
            self.mix = if want > self.mix { (self.mix + self.step).min(1.0) } else { (self.mix - self.step).max(0.0) };
            for c in 0..2 {
                let mut v = s[c];
                for f in self.sections.iter_mut() {
                    v = f.run(v, c);
                }
                s[c] += (v - s[c]) * self.mix;
            }
        }
    }
}

/// The plastic case, which the speaker sets ringing. A flat plate's modes follow the numbers of
/// half waves across it (Leissa 1969): this is a 3 mm ABS panel of 40 by 30 cm, four times stiffer
/// for its ribs and curves. Each mode is a narrow ringing band mixed in under the sound.
pub struct Vibration {
    on: Arc<AtomicBool>,
    modes: Vec<Section>,
    mix: f32,
    step: f32,
}

impl Vibration {
    const LEVEL: f32 = 0.16;

    pub fn new(rate: f32, on: Arc<AtomicBool>) -> Self {
        // Hertz of the (1, 1) mode, and the mode numbers that fall in the sound's range.
        let base = 2.1 * 2.0f32;
        let mode = |m: f32, n: f32| base * (m * m / 0.16 + n * n / 0.09);
        let modes = [(2.0, 2.0), (3.0, 3.0), (4.0, 3.0), (3.0, 4.0), (5.0, 4.0), (4.0, 5.0)]
            .iter()
            .map(|(m, n)| {
                let (s, c) = (2.0 * std::f32::consts::PI * mode(*m, *n) / rate).sin_cos();
                let alpha = s / (2.0 * 14.0);
                Section::raw([alpha, 0.0, -alpha], 1.0 + alpha, [-2.0 * c, 1.0 - alpha])
            })
            .collect();
        Self { on, modes, mix: 0.0, step: 1.0 / (rate * 0.02) }
    }

    pub fn process(&mut self, io: &mut [[f32; 2]]) {
        let want = if self.on.load(Ordering::Relaxed) { 1.0 } else { 0.0 };
        if want == 0.0 && self.mix == 0.0 {
            return;
        }
        for s in io.iter_mut() {
            self.mix = if want > self.mix { (self.mix + self.step).min(1.0) } else { (self.mix - self.step).max(0.0) };
            for c in 0..2 {
                let x = s[c];
                let ring: f32 = self.modes.iter_mut().map(|m| m.run(x, c)).sum();
                s[c] += ring * Self::LEVEL * self.mix;
            }
        }
    }
}

/// How much of the sound in each record band gets out through the shell, as energy, against what
/// the front of the cone sends straight ahead. The back of the cone gives the same sound into the
/// hollow set, a little less at the top where the magnet and frame are in its way. In there it either gets
/// out, by the vents or through the plastic, or is absorbed. So the share out is what leaves over
/// all that can take it. The plastic follows the mass law. The sizes are estimates for a 25 inch
/// set: 2.4 m2 of 3 mm ABS with 120 cm2 of vents, and little to absorb inside but the boards.
pub fn shell_leak(decibels: f32) -> [f32; 8] {
    const CENTRES: [f32; 8] = [62.5, 125.0, 250.0, 500.0, 1000.0, 2000.0, 4000.0, 8000.0];
    const REAR_DB: [f32; 8] = [0.0, 0.0, 0.0, 0.0, -1.0, -3.0, -6.0, -10.0];
    const INSIDE: [f32; 8] = [0.04, 0.04, 0.05, 0.06, 0.07, 0.09, 0.12, 0.15];
    const AREA: f32 = 2.4;
    const KG_M2: f32 = 3.2;
    const VENTS: f32 = 0.012;
    let gain = 10f32.powf(decibels / 10.0);
    std::array::from_fn(|b| {
        let loss = (20.0 * (CENTRES[b] * KG_M2).log10() - 47.0).max(1.5);
        let out = AREA * 10f32.powf(-loss / 10.0) + VENTS;
        10f32.powf(REAR_DB[b] / 10.0) * out / (out + INSIDE[b] * AREA) * gain
    })
}

/// Rows and columns of the sphere the cabinet's pattern is read on. Matches cabinet.comp.
pub const PATTERN_ROWS: usize = 9;
pub const PATTERN_ROUND: usize = 18;
const PATTERN_DT: f32 = 40e-6;
const PATTERN_RADIUS: f32 = 0.9;

/// Turns what the sphere heard into energy gains by direction for the eight bands, against the
/// way straight ahead. Only 250 Hz to 1 kHz are read: lower belongs to the wave solver, and the
/// pulse and grid hold nothing reliable higher up.
pub fn cabinet_pattern(heard: &[f32], steps: usize) -> Vec<[f32; 8]> {
    let count = PATTERN_ROWS * PATTERN_ROUND;
    let band = |p: usize, hz: f32| {
        let (mut re, mut im) = (0.0f32, 0.0f32);
        for n in 0..steps {
            let t = n as f32 * PATTERN_DT;
            let (s, c) = (2.0 * std::f32::consts::PI * hz * t).sin_cos();
            let w = 0.5 - 0.5 * (2.0 * std::f32::consts::PI * n as f32 / steps as f32).cos();
            let v = heard[n * count + p] * w;
            re += v * c;
            im += v * s;
        }
        re * re + im * im
    };
    const HZ: [f32; 3] = [250.0, 500.0, 1000.0];
    // Row 0 is straight ahead.
    let ahead: Vec<f32> = HZ.iter().map(|hz| (0..PATTERN_ROUND).map(|k| band(k, *hz)).sum::<f32>() / PATTERN_ROUND as f32).collect();
    (0..count)
        .map(|p| {
            let mut out = [1.0; 8];
            for (i, hz) in HZ.iter().enumerate() {
                out[2 + i] = (band(p, *hz) / ahead[i].max(1e-20)).clamp(0.001, 4.0);
            }
            out
        })
        .collect()
}

/// Steps of the pulse the pattern comes from, and the same for the radius, for cabinet.comp.
pub const PATTERN_STEPS: usize = 200;
pub const PATTERN_R: f32 = PATTERN_RADIUS;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_shell_lets_out_the_lows_and_holds_the_highs() {
        let b = shell_leak(0.0);
        assert!(b.windows(2).all(|w| w[1] <= w[0]), "{b:?}");
        assert!(b[0] <= 1.0 && b[7] > 0.0);
        assert!((shell_leak(10.0)[3] / b[3] - 10.0).abs() < 1e-3);
    }

    #[test]
    fn the_case_rings_on_after_the_sound_stops() {
        let rate = 48_000.0;
        let mut v = Vibration::new(rate, Arc::new(AtomicBool::new(true)));
        v.mix = 1.0;
        let mut io = vec![[0.0f32; 2]; 4800];
        io[0] = [1.0, 1.0];
        v.process(&mut io);
        let late: f32 = io[480..960].iter().map(|s| s[0] * s[0]).sum();
        let later: f32 = io[3840..].iter().map(|s| s[0] * s[0]).sum();
        assert!(late > 1e-5, "it rings at 10 ms: {late}");
        assert!(later < late * 0.05, "and fades: {later} {late}");
    }

    #[test]
    fn it_has_the_shape_of_a_small_speaker() {
        let rate = 48_000.0;
        let mut t = TvSpeaker::new(rate, Arc::new(AtomicBool::new(true)));
        t.mix = 1.0;
        let mut io = vec![[0.0f32; 2]; 1 << 16];
        io[0] = [1.0, 1.0];
        t.process(&mut io);
        let db = |f: f32| {
            let (mut re, mut im) = (0.0f64, 0.0f64);
            for (n, v) in io.iter().enumerate() {
                let p = 2.0 * std::f64::consts::PI * f as f64 * n as f64 / rate as f64;
                re += v[0] as f64 * p.cos();
                im += v[0] as f64 * p.sin();
            }
            10.0 * (re * re + im * im).log10()
        };
        for f in [50.0, 100.0, 200.0, 420.0, 1000.0, 3000.0, 8000.0, 12000.0, 16000.0] {
            println!("{f} Hz: {:.1} dB", db(f));
        }
        assert!(db(100.0) < -8.0 && db(50.0) < -20.0, "the low end falls away");
        assert!(db(3000.0) > 2.0, "the cone's peak");
        assert!(db(16000.0) < -15.0, "the top falls away");
        assert!(db(1000.0).abs() < 2.0, "the middle stays");
    }
}
