//! Octave bands, and how much of each the air takes.

/// Bands carried by each sound ray.
pub const BANDS: usize = 8;
/// Centre of each band in Hz. The top band runs on to the end of hearing.
pub const CENTRES: [f32; BANDS] = [62.5, 125.0, 250.0, 500.0, 1000.0, 2000.0, 4000.0, 8000.0];

/// Attenuation of air in dB per metre, from ISO 9613-1, at normal pressure.
pub fn air_db_per_metre(freq: f32, celsius: f32, humidity_percent: f32) -> f32 {
    let t = celsius as f64 + 273.15;
    let (t0, t01) = (293.15_f64, 273.16_f64);
    let f = freq as f64;
    let psat = 10.0_f64.powf(-6.8346 * (t01 / t).powf(1.261) + 4.6151);
    let h = humidity_percent as f64 * psat;
    let fro = 24.0 + 4.04e4 * h * (0.02 + h) / (0.391 + h);
    let frn = (t / t0).powf(-0.5) * (9.0 + 280.0 * h * (-4.17 * ((t / t0).powf(-1.0 / 3.0) - 1.0)).exp());
    let classical = 1.84e-11 * (t / t0).sqrt();
    let oxygen = 0.01275 * (-2239.1 / t).exp() / (fro + f * f / fro);
    let nitrogen = 0.1068 * (-3352.0 / t).exp() / (frn + f * f / frn);
    (8.686 * f * f * (classical + (t / t0).powf(-2.5) * (oxygen + nitrogen))) as f32
}

/// Share of each band's energy lost per metre, as the rate in exp(-rate * metres).
pub fn air_rates() -> [f32; BANDS] {
    CENTRES.map(|f| air_db_per_metre(f, 20.0, 50.0) * std::f32::consts::LN_10 / 10.0)
}

/// Gain of band `band` at `freq`. Bands overlap as raised cosines on a log scale, so the
/// gains of all the bands add up to one at every frequency.
pub fn band_gain(band: usize, freq: f32) -> f32 {
    if freq <= 0.0 {
        return if band == 0 { 1.0 } else { 0.0 };
    }
    let at = (freq / CENTRES[band]).log2();
    if (band == 0 && at < 0.0) || (band + 1 == BANDS && at > 0.0) {
        return 1.0;
    }
    if at.abs() >= 1.0 {
        return 0.0;
    }
    let c = (at * std::f32::consts::FRAC_PI_2).cos();
    c * c
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn air_matches_the_standard_table() {
        // ISO 9613-1 table at 20 C and 50 percent, in dB per km.
        for (f, want) in [(500.0, 2.73), (1000.0, 4.66), (2000.0, 9.86), (4000.0, 29.7), (8000.0, 105.0)] {
            let got = air_db_per_metre(f, 20.0, 50.0) * 1000.0;
            println!("{f} Hz: {got:.2} dB/km, table {want}");
            assert!((got - want).abs() / want < 0.05, "{f}: {got}");
        }
    }

    #[test]
    fn bands_add_up_to_one() {
        for f in [20.0, 80.0, 333.0, 1500.0, 7000.0, 15000.0] {
            let sum: f32 = (0..BANDS).map(|b| band_gain(b, f)).sum();
            assert!((sum - 1.0).abs() < 1e-5, "{f}: {sum}");
        }
    }
}
