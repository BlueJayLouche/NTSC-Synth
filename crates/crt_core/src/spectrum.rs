//! Real light spectra, worked out once into tables for the red, green and blue channels.
//!
//! The film holds three channels, one per P22 phosphor. A coloured surface does not
//! reflect a narrow phosphor line the way plain channel multiplication assumes, so this
//! module integrates the spectra against a smooth reflectance curve and the CIE observer
//! and returns the result as a 3×3 matrix. No rays change and no extra channels are kept.
//!
//! Sources and limits:
//! - Peaks of 450 nm (ZnS:Ag), 530 nm (ZnS:Cu,Al) and 626 nm (Y2O2S:Eu) are published.
//! - Band widths and the red side lines are chosen to land inside measured colour points;
//!   see the tests. They are a fit, not measured curves. The modelled points are about
//!   red (0.650, 0.350), green (0.287, 0.597) and blue (0.142, 0.060).
//! - Measured points used: pigmented Y2O2S:Eu red x 0.643–0.652, y 0.344–0.355
//!   (US4307320); a Toshiba TV tube R (0.657, 0.338) G (0.297, 0.609) B (0.148, 0.054)
//!   (US5301017); a Sony Trinitron measured in 1997 R (0.623, 0.339) G (0.284, 0.590)
//!   B (0.152, 0.067). The renderer takes its primaries from `chromaticity`.
//! - Reflectance is not known for these surfaces, so it is the smoothest curve that gives
//!   the surface's RGB colour under daylight.
use glam::{Mat3, Vec3};

const FROM: f32 = 380.0;
const TO: f32 = 780.0;
const STEP: f32 = 1.0;

fn gauss(l: f32, mu: f32, sigma: f32) -> f32 {
    let t = (l - mu) / sigma;
    (-0.5 * t * t).exp()
}

/// As `gauss`, with a different width each side of the middle.
fn skewed(l: f32, mu: f32, below: f32, above: f32) -> f32 {
    gauss(l, mu, if l < mu { below } else { above })
}

/// CIE 1931 observer, from the multi-lobe fit of Wyman, Sloan and Shirley (2013).
fn observer(l: f32) -> Vec3 {
    Vec3::new(
        1.056 * skewed(l, 599.8, 37.9, 31.0) + 0.362 * skewed(l, 442.0, 16.0, 26.7) - 0.065 * skewed(l, 501.1, 20.4, 26.2),
        0.821 * skewed(l, 568.8, 46.9, 40.5) + 0.286 * skewed(l, 530.9, 16.3, 31.1),
        1.217 * skewed(l, 437.0, 11.8, 36.0) + 0.681 * skewed(l, 459.0, 26.0, 13.8),
    )
}

/// Emission of phosphor 0 (red), 1 (green) or 2 (blue), in relative power.
fn phosphor(which: usize, l: f32) -> f32 {
    match which {
        // Europium in oxysulphide emits in narrow lines around its main peak.
        0 => gauss(l, 626.0, 1.6) + 0.6 * gauss(l, 617.0, 1.6) + 0.4 * gauss(l, 595.0, 2.0) + 0.2 * gauss(l, 586.0, 2.0) + 0.09 * gauss(l, 705.0, 2.0),
        1 => skewed(l, 530.0, 30.0, 38.0),
        _ => skewed(l, 450.0, 20.0, 30.0),
    }
}

/// A black body of this temperature, scaled to 1 at 560 nm.
fn planck(l: f32, kelvin: f32) -> f32 {
    let at = |nm: f32| (1.0 / nm.powi(5)) / ((1.4388e7 / (nm * kelvin)).exp() - 1.0);
    at(l) / at(560.0)
}

fn integrate(f: impl Fn(f32) -> Vec3) -> Vec3 {
    let mut sum = Vec3::ZERO;
    let mut l = FROM;
    while l <= TO {
        sum += f(l);
        l += STEP;
    }
    sum * STEP
}

/// The three smooth curves a reflectance is built from. They always add up to 1, so a
/// grey surface stays exactly flat.
fn basis(l: f32) -> Vec3 {
    let rise = |mid: f32| 1.0 / (1.0 + (-(l - mid) / 18.0).exp());
    let (blue, red) = (1.0 - rise(490.0), rise(585.0));
    Vec3::new(red, 1.0 - blue - red, blue)
}

/// The light that makes one unit of each phosphor's film channel: a film channel counts
/// luminance, so each spectrum is scaled to a luminance of 1.
fn phosphor_scale() -> [f32; 3] {
    [0, 1, 2].map(|p| 1.0 / integrate(|l| observer(l) * phosphor(p, l)).y)
}

/// What each phosphor's light looks like to the observer, as columns.
fn phosphors_seen() -> Mat3 {
    let scale = phosphor_scale();
    let col = |p: usize| integrate(|l| observer(l) * phosphor(p, l)) * scale[p];
    Mat3::from_cols(col(0), col(1), col(2))
}

/// How a surface answers light.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Response {
    /// Columns: what one unit of each phosphor's light comes back as, per channel.
    pub screen: [[f32; 3]; 3],
    /// Colour the surface takes under the lamp or the sun, per channel.
    pub own: [f32; 3],
}

impl Response {
    /// Plain channel multiplication, which is what the picture does without the table.
    pub fn plain(albedo: [f32; 3]) -> Self {
        Self { screen: [[albedo[0], 0.0, 0.0], [0.0, albedo[1], 0.0], [0.0, 0.0, albedo[2]]], own: albedo }
    }
}

/// The table for a surface of this RGB colour, lit by a body of `kelvin`.
pub fn response(albedo: [f32; 3], kelvin: f32) -> Response {
    let seen = phosphors_seen().inverse();
    // Fit the reflectance under daylight, where the colour was judged.
    let day = |l: f32| planck(l, 6500.0);
    let day_white = seen * integrate(|l| observer(l) * day(l));
    let lobe = |k: usize| (seen * integrate(|l| observer(l) * day(l) * basis(l)[k])) / day_white;
    let weights = Mat3::from_cols(lobe(0), lobe(1), lobe(2)).inverse() * Vec3::from(albedo);
    let reflect = |l: f32| basis(l).dot(weights).clamp(0.0, 1.0);

    let scale = phosphor_scale();
    let screen = [0, 1, 2].map(|p: usize| (seen * (integrate(|l| observer(l) * phosphor(p, l) * reflect(l)) * scale[p])).to_array());
    let source_white = seen * integrate(|l| observer(l) * planck(l, kelvin));
    let own = (seen * integrate(|l| observer(l) * planck(l, kelvin) * reflect(l))) / source_white;
    Response { screen, own: own.to_array() }
}

/// CIE xy of a phosphor as this module models it.
pub fn chromaticity(which: usize) -> [f32; 2] {
    let c = integrate(|l| observer(l) * phosphor(which, l));
    let sum = c.x + c.y + c.z;
    [c.x / sum, c.y / sum]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn phosphors_land_on_measured_tubes() {
        // Boxes spanning the measured points listed at the top of this file.
        let boxes = [[0.620, 0.660, 0.335, 0.356], [0.280, 0.300, 0.588, 0.612], [0.140, 0.153, 0.052, 0.068]];
        for (i, b) in boxes.iter().enumerate() {
            let got = chromaticity(i);
            assert!(got[0] >= b[0] && got[0] <= b[1] && got[1] >= b[2] && got[1] <= b[3], "phosphor {i}: {got:?}");
        }
        // Red sits toward orange of the 709 red (higher y), blue toward violet (lower x).
        assert!(chromaticity(0)[1] > 0.33 + 0.01 && chromaticity(2)[0] < 0.15);
    }

    #[test]
    fn grey_surface_changes_nothing() {
        let r = response([0.5, 0.5, 0.5], 2800.0);
        for c in 0..3 {
            for row in 0..3 {
                let want = if c == row { 0.5 } else { 0.0 };
                assert!((r.screen[c][row] - want).abs() < 0.01, "{:?}", r.screen);
            }
            assert!((r.own[c] - 0.5).abs() < 0.01, "{:?}", r.own);
        }
    }

    #[test]
    fn colour_is_kept_under_daylight() {
        let a = [0.42, 0.26, 0.17];
        let r = response(a, 6500.0);
        for c in 0..3 {
            assert!((r.own[c] - a[c]).abs() < 0.02, "{:?}", r.own);
        }
    }
}
