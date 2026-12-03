//! Fast trigonometry for per-sample code.
/// Sine of `t` full turns. Per-sample code uses this because `f32::sin` on the
/// Windows GNU target goes through the old x87 unit, which is far slower.
#[inline]
pub fn sin_turns(t: f32) -> f32 {
    let x = t - t.floor();
    let u = if x <= 0.5 { x * 2.0 } else { x * 2.0 - 2.0 };
    let y = 4.0 * u - 4.0 * u * u.abs();
    0.225 * (y * y.abs() - y) + y
}

/// Cosine of `t` full turns. See [`sin_turns`].
#[inline]
pub fn cos_turns(t: f32) -> f32 {
    sin_turns(t + 0.25)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fast_sine_tracks_the_real_one() {
        for i in 0..20000 {
            let t = i as f32 * 0.0137 - 100.0;
            let want = (t as f64 * std::f64::consts::TAU).sin() as f32;
            assert!((sin_turns(t) - want).abs() < 0.0015, "{t}");
        }
    }
}
