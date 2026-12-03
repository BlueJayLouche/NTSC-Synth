//! Ears for the wave solver. Two pressure points in a grid have no head between them, so the
//! bass reaches them with too small a time difference and no filtering by the head. Here the
//! solver is heard on a sphere of points around the head instead, as if by a microphone array
//! (Sheaffer, van Walstijn, Rafaely and Kowalczyk 2015, who did this after the simulation). That
//! sphere's sound is split into spherical harmonics, which say where the sound comes from, and
//! those go through the same head as everything else. All of it runs on the GPU, in the head's
//! own frame, so a turn of the head needs nothing but moving the sphere: see wave.comp and
//! wave_ears.comp. This file only works out the numbers they use.

use crate::head::{Head, HEAD_RADIUS, SPEED_OF_SOUND};
use crate::hrtf::Heads;
use crate::sh::real_sh;
use realfft::num_complex::Complex32;
use realfft::RealFftPlanner;

/// Spherical harmonic order. Up to the solver's 250 Hz a head is a sphere with the sound a little
/// earlier on one side, and that is all in the first order.
pub const ORDER: usize = 1;
pub const CHANNELS: usize = 4;
/// Points on the sphere, the corners of an icosahedron. Evenly spread to this order, so that the
/// sound on the sphere can't leak into the order above it, which is raised a great deal. Matches
/// wave.comp.
pub const POINTS: usize = 12;
/// Radius of the sphere in metres: wide enough to span more than a grid cell or two, and small
/// enough to stay below where the sphere's own first null falls, at 570 Hz.
pub const RADIUS: f32 = 0.3;
/// Length of each filter, in solver steps. Matches wave_ears.comp.
pub const TAPS: usize = 256;
/// Steps of delay in the filters, which the reader of the solver's output takes back.
pub const LEAD: usize = 16;
/// Steps of history the GPU keeps. Matches wave.comp and wave_ears.comp.
pub const RING: usize = 2048;
/// The most each order is raised, by amplitude, where the sphere is too small to tell directions
/// apart: at the lowest frequencies the sound is the same everywhere on it.
const MOST: [f32; ORDER + 1] = [4.0, 30.0];

/// The sphere's points, as unit vectors in the head's frame: x out of the nose, y out of the left
/// ear, z up.
pub fn points() -> [[f32; 3]; POINTS] {
    let t = 1.618_034f32;
    let n = (1.0 + t * t).sqrt();
    [
        [-1.0, t, 0.0], [1.0, t, 0.0], [-1.0, -t, 0.0], [1.0, -t, 0.0], [0.0, -1.0, t], [0.0, 1.0, t],
        [0.0, -1.0, -t], [0.0, 1.0, -t], [t, 0.0, -1.0], [t, 0.0, 1.0], [-t, 0.0, -1.0], [-t, 0.0, 1.0],
    ]
    .map(|c| c.map(|v| v / n))
}

/// What each point adds to each harmonic.
pub fn weights() -> Vec<[f32; 4]> {
    points().iter().map(|p| {
        let y = real_sh(ORDER, *p);
        [y[0], y[1], y[2], y[3]].map(|v| v / POINTS as f32)
    }).collect()
}

/// The spherical Bessel function of the first kind.
fn bessel(n: usize, x: f32) -> f32 {
    if x < 0.3 {
        return if n == 0 { 1.0 - x * x / 6.0 } else { x / 3.0 * (1.0 - x * x / 10.0) };
    }
    let (s, c) = x.sin_cos();
    if n == 0 { s / x } else { s / (x * x) - c / x }
}

/// The order of a harmonic channel.
fn order_of(channel: usize) -> usize {
    (channel as f32).sqrt() as usize
}

/// Filters from each harmonic to each ear, at the solver's step rate: channels by ears by `TAPS`.
/// `rate` is the rate of the heads' responses.
///
/// A plane wave from direction d makes harmonic c equal to j^n j_n(kr) Y_c(d) on the sphere, so
/// dividing by j^n j_n(kr) gives the wave's direction, and multiplying by the head's own
/// harmonics h_c gives what reaches the ear. The division is held back where it would be huge.
pub fn filters(heads: &Heads, set: usize, rate: f32, step_rate: f32) -> Vec<f32> {
    const HEAD_SIZE: usize = 4096;
    const SIZE: usize = 4096;
    let data = &heads.sets[set];
    let mut planner = RealFftPlanner::<f32>::new();
    let fwd = planner.plan_fft_forward(HEAD_SIZE);
    let inv = planner.plan_fft_inverse(SIZE);
    let (mut time, mut spec) = (vec![0.0f32; HEAD_SIZE], fwd.make_output_vec());
    let hz = rate / HEAD_SIZE as f32;
    let top = 700.0f32;
    let kept = (top / hz) as usize + 2;
    // The head's harmonics, by channel, ear and frequency.
    let mut own = vec![Complex32::new(0.0, 0.0); CHANNELS * 2 * kept];
    let directions = data.direction_count();
    for d in 0..directions {
        let y = real_sh(ORDER, data.direction(d));
        for ear in 0..2 {
            time.fill(0.0);
            time[..heads.taps].copy_from_slice(data.response(heads.taps, d, ear));
            fwd.process(&mut time, &mut spec).unwrap();
            for c in 0..CHANNELS {
                let at = (c * 2 + ear) * kept;
                for (o, s) in own[at..at + kept].iter_mut().zip(&spec) {
                    *o += *s * (y[c] / directions as f32);
                }
            }
        }
    }
    // The measured responses are too short to hold anything below a few hundred hertz: they come
    // out several decibels low there, by an amount that wrongly changes with direction. Down there
    // a head is a simple thing, a rigid sphere with the sound a little earlier at the near ear
    // (Rayleigh 1896; Kuhn 1977), which is 3 a / c between the ears, as the measurements have it.
    // So that takes over, with the measured head's own delay kept, below where they can be trusted.
    for k in 0..kept {
        let f = k as f32 * hz;
        let ka = 2.0 * std::f32::consts::PI * f / SPEED_OF_SOUND * HEAD_RADIUS;
        let t = ((f - 280.0) / 120.0).clamp(0.0, 1.0);
        for ear in 0..2 {
            let axis = Head::new([0.0; 3], 0.0, 0.0, 0.175).local(Head::new([0.0; 3], 0.0, 0.0, 0.175).ear_axis(ear));
            let first = own[(ear) * kept + k];
            let unit = first / first.norm().max(1e-9);
            for c in 0..CHANNELS {
                let sphere = match c {
                    0 => unit,
                    _ => {
                        let toward = [axis[1], axis[2], axis[0]][c - 1];
                        unit * Complex32::new(0.0, 0.5 * 3f32.sqrt() * ka * toward)
                    }
                };
                let o = &mut own[(c * 2 + ear) * kept + k];
                *o = sphere + (*o - sphere) * t;
            }
        }
    }
    let mut out = vec![0.0f32; CHANNELS * 2 * TAPS];
    let mut wanted = inv.make_input_vec();
    let mut shaped = inv.make_output_vec();
    let bin = step_rate / SIZE as f32;
    for c in 0..CHANNELS {
        let n = order_of(c);
        for ear in 0..2 {
            let from = &own[(c * 2 + ear) * kept..][..kept];
            for (i, w) in wanted.iter_mut().enumerate() {
                let f = i as f32 * bin;
                let at = f / hz;
                if at as usize + 1 >= kept {
                    *w = Complex32::new(0.0, 0.0);
                    continue;
                }
                let k = at as usize;
                let h = from[k] + (from[k + 1] - from[k]) * (at - k as f32);
                let x = 2.0 * std::f32::consts::PI * f / SPEED_OF_SOUND * RADIUS;
                let b = bessel(n, x);
                let limit = 1.0 / (2.0 * MOST[n]);
                let inverse = b / (b * b + limit * limit);
                let fade = ((top - f) / (top * 0.3)).clamp(0.0, 1.0);
                let fade = 0.5 - 0.5 * (fade * std::f32::consts::PI).cos();
                // Takes off the head's common delay, and adds the filter's own.
                let turn = 2.0 * std::f32::consts::PI * (f * heads.lead / rate - f * LEAD as f32 / step_rate);
                let (s, co) = turn.sin_cos();
                // j to the minus n.
                let quarter = [Complex32::new(1.0, 0.0), Complex32::new(0.0, -1.0)][n];
                *w = h * Complex32::new(co, s) * quarter * (inverse * fade);
            }
            wanted[0].im = 0.0;
            let last = wanted.len() - 1;
            wanted[last].im = 0.0;
            inv.process(&mut wanted, &mut shaped).unwrap();
            let line = &mut out[(c * 2 + ear) * TAPS..][..TAPS];
            for (t, o) in line.iter_mut().enumerate() {
                let end = ((TAPS - t) as f32 / (TAPS as f32 * 0.25)).min(1.0);
                *o = shaped[t] / SIZE as f32 * (0.5 - 0.5 * (end * std::f32::consts::PI).cos());
            }
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A low pulse from one direction, heard on the sphere, through the filters.
    fn hear(heads: &Heads, set: usize, from: [f32; 3], step_rate: f32) -> [Vec<f32>; 2] {
        let filter = filters(heads, set, 48_000.0, step_rate);
        let count = 3000;
        let pulse = |t: f32| {
            let u = (t - 0.1) / 0.0035;
            u * (-u * u).exp()
        };
        let mut channels = vec![[0.0f32; CHANNELS]; count];
        for p in points() {
            let y = real_sh(ORDER, p);
            let ahead = (p[0] * from[0] + p[1] * from[1] + p[2] * from[2]) * RADIUS / SPEED_OF_SOUND;
            for (n, ch) in channels.iter_mut().enumerate() {
                let v = pulse(n as f32 / step_rate + ahead);
                for c in 0..CHANNELS {
                    ch[c] += y[c] * v / POINTS as f32;
                }
            }
        }
        std::array::from_fn(|ear| {
            let mut out = vec![0.0f32; count];
            for c in 0..CHANNELS {
                let f = &filter[(c * 2 + ear) * TAPS..][..TAPS];
                for (n, o) in out.iter_mut().enumerate() {
                    for (t, g) in f.iter().enumerate() {
                        if n >= t {
                            *o += g * channels[n - t][c];
                        }
                    }
                }
            }
            out
        })
    }

    /// The time of the middle crossing of the pulse, between its peaks.
    fn crossing(v: &[f32], step_rate: f32) -> f32 {
        let (mut lo, mut hi) = (0, 0);
        for (i, x) in v.iter().enumerate() {
            if *x < v[lo] { lo = i; }
            if *x > v[hi] { hi = i; }
        }
        let (a, b) = (lo.min(hi), lo.max(hi));
        for i in a..b {
            if v[i] * v[i + 1] <= 0.0 {
                return (i as f32 + v[i] / (v[i] - v[i + 1])) / step_rate;
            }
        }
        panic!("no crossing");
    }

    #[test]
    fn ahead_is_even_and_true_to_the_head() {
        let heads = Heads::load(48_000.0);
        let rate = 5941.0;
        let [l, r] = hear(&heads, 2, [1.0, 0.0, 0.0], rate);
        let peak = |v: &[f32]| v.iter().fold(0.0f32, |a, b| a.max(b.abs()));
        // The pulse's own peak, 0.43, with the head's 0 dB at low frequencies.
        println!("ahead {} {}", peak(&l), peak(&r));
        assert!((peak(&l) / peak(&r) - 1.0).abs() < 0.12);
        assert!((peak(&l) / 0.43 - 1.0).abs() < 0.3, "{}", peak(&l));
        // The head's own filter takes a little over a millisecond at these frequencies, as it does
        // for the direct sound, so the bass stays in step with what is above it.
        let late = crossing(&l, rate) - LEAD as f32 / rate - 0.1;
        assert!(late > 0.0 && late < 0.0025, "{late}");
    }

    #[test]
    fn from_the_left_the_left_ear_leads_by_the_heads_own_time() {
        let heads = Heads::load(48_000.0);
        let rate = 5941.0;
        let [l, r] = hear(&heads, 2, [0.0, 1.0, 0.0], rate);
        let gap = crossing(&r, rate) - crossing(&l, rate);
        println!("left leads by {} us", gap * 1e6);
        assert!(gap > 550e-6 && gap < 900e-6, "{gap}");
    }
}
