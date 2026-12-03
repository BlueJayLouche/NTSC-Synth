//! Real spherical harmonics, in Ambisonic channel order, with N3D scaling: each one's square
//! averages to 1 over the sphere. Matches `real_sh` in tools/bake_heads.py.

/// Highest order used.
pub const MAX_ORDER: usize = 7;
pub const MAX_CHANNELS: usize = (MAX_ORDER + 1) * (MAX_ORDER + 1);

pub fn channels(order: usize) -> usize {
    (order + 1) * (order + 1)
}

/// Harmonics at a unit direction, up to `order`.
pub fn real_sh(order: usize, v: [f32; 3]) -> [f32; MAX_CHANNELS] {
    let (x, y, z) = (v[0], v[1], v[2]);
    let mut p = [[0.0f32; MAX_ORDER + 1]; MAX_ORDER + 1];
    let mut pmm = 1.0f32;
    for m in 0..=order {
        if m > 0 {
            pmm *= (2 * m - 1) as f32;
        }
        p[m][m] = pmm;
        if m < order {
            p[m + 1][m] = z * (2 * m + 1) as f32 * pmm;
        }
        for l in m + 2..=order {
            p[l][m] = ((2 * l - 1) as f32 * z * p[l - 1][m] - (l + m - 1) as f32 * p[l - 2][m]) / (l - m) as f32;
        }
    }
    let (mut c, mut s) = ([1.0f32; MAX_ORDER + 1], [0.0f32; MAX_ORDER + 1]);
    for m in 1..=order {
        c[m] = x * c[m - 1] - y * s[m - 1];
        s[m] = y * c[m - 1] + x * s[m - 1];
    }
    let mut out = [0.0; MAX_CHANNELS];
    for l in 0..=order {
        out[l * l + l] = ((2 * l + 1) as f32).sqrt() * p[l][0];
        for a in 1..=l {
            let mut ratio = 1.0f32;
            for k in l - a + 1..=l + a {
                ratio /= k as f32;
            }
            let k = (2.0 * (2 * l + 1) as f32 * ratio).sqrt();
            out[l * l + l + a] = k * p[l][a] * c[a];
            out[l * l + l - a] = k * p[l][a] * s[a];
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn harmonics_are_orthonormal() {
        // Average over a fine Fibonacci sphere.
        let n = 20000;
        let mut sum = vec![0.0f64; MAX_CHANNELS * MAX_CHANNELS];
        for i in 0..n {
            let z = 1.0 - (2.0 * i as f64 + 1.0) / n as f64;
            let r = (1.0 - z * z).sqrt();
            let (s, c) = (i as f64 * 2.399963229728653).sin_cos();
            let y = real_sh(MAX_ORDER, [(r * c) as f32, (r * s) as f32, z as f32]);
            for a in 0..MAX_CHANNELS {
                for b in 0..MAX_CHANNELS {
                    sum[a * MAX_CHANNELS + b] += (y[a] * y[b]) as f64 / n as f64;
                }
            }
        }
        for a in 0..MAX_CHANNELS {
            for b in 0..MAX_CHANNELS {
                let want = if a == b { 1.0 } else { 0.0 };
                assert!((sum[a * MAX_CHANNELS + b] - want).abs() < 0.01, "{a} {b} {}", sum[a * MAX_CHANNELS + b]);
            }
        }
    }
}
