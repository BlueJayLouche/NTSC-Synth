//! LaserVision (LaserDisc) system constants and the optical channel model.
//!
//! Carrier plan (IEC 60857 / 60856 as used by ld-decode):
//! | | NTSC (525) | PAL (625) |
//! |---|---|---|
//! | video FM: sync tip / blanking / peak white | 7.6 / 8.1 / 9.3 MHz | 6.76 / 7.1 / 7.9 MHz |
//! | analog audio FM carriers (L / R) | 2.301 / 2.812 MHz (146.25 / 178.75 fH) | 683.6 / 1066.4 kHz (43.75 / 68.25 fH) |
//! | audio deviation, emphasis | ±100 kHz, 75 µs | ±100 kHz, 75 µs |
//! | digital (EFM) audio | 0 – 1.75 MHz, under the analog carriers | 0 – 1.75 MHz, replaces the analog carriers |
//! | CAV speed | 1800 rpm (1 frame / rev) | 1500 rpm (1 frame / rev) |
//! | CLV linear velocity | ≈ 10.4 m/s (1 frame / rev at the inner radius) | ≈ 8.6 m/s |
//! | programme area | radius 55 … 145 mm, track pitch 1.67 µm | same |
//!
//! The video pre-emphasis ((v0.8.127) critic: ld-decode's, which decodes real discs: NTSC
//! zero 320 ns / pole 120 ns, +8.5 dB; PAL 400 / 100 ns, +12 dB; it had 180 / 80 and 220 / 100
//! ns, "typical values"). The mastering deviation clip is not from a source (PAL's widened in
//! v0.8.127 so the stronger pre-emphasis' black-to-white overshoot, 2.4 MHz, is not clipped).
//!
//! Optical readout: the pit pattern is scanned by a diffraction-limited spot;
//! the tangential transfer function is the incoherent MTF of a circular pupil
//! with cut-off spatial frequency ν_c = 2 NA / λ, so in the time domain the
//! cut-off is f_c = ν_c · v (v = linear velocity). On CLV discs (and at the
//! inner radius of CAV discs) the 9.3 MHz carrier sits at ~70 % of the cut-off,
//! so the readout is strongly low-passed: upper FM sidebands are weak
//! (quasi-vestigial FM) and the player's RF equaliser boosts them back; on a PAL CLV disc
//! the upper chroma sideband (11.5 MHz) lies beyond the cut-off near the hub.

use ntsc_base::standard::{Scan, Standard};

/// Optical cut-off (cycles per metre) of the player's pickup: 2 NA / λ — 1.28/µm for the
/// laser-diode pickups (780 nm, NA 0.5), 1.26/µm for the first He-Ne ones (633 nm, NA 0.40;
/// Braat: nothing above 2 NA / λ is read, whatever the pit depth). CLV NTSC: f_c = 13.2 MHz,
/// PAL 11.0 MHz. ((v0.8.127) critic: it was an "effective" 1.6/µm; ld-decode's MTF compensation
/// sees black/white carrier ratios up to 1.46–1.55 on real discs, which 1.27/µm gives at CLV
/// and 1.6/µm cannot.)
pub const NU_C: f64 = 1.27e6;
/// Radial tilt's coma (waves rms a degree, 780 nm, NA 0.5, the 1.2 mm substrate).
const W_TILT: f64 = 0.08;
/// Programme-area radii (m) (track pitch 1.67 µm: the crosstalk parameter
/// stands for the readout level of the neighbouring track).
pub const R_IN: f64 = 0.055;
pub const R_OUT: f64 = 0.145;

#[derive(Clone, Debug)]
pub struct LdSpec {
    /// Video FM carrier at sync tip and at peak white (Hz).
    pub f_sync: f64,
    pub f_white: f64,
    /// Mastering FM deviation clip, Hz beyond sync tip / peak white.
    pub clip_lo: f64,
    pub clip_hi: f64,
    /// Video pre-emphasis zero / pole time constants (s).
    pub emph_tz: f64,
    pub emph_tp: f64,
    /// Analog audio carriers as rational multiples of fH: (num, den).
    pub f_audio_fh: [(u64, u64); 2],
    pub f_audio: [f64; 2],
    pub audio_dev: f64,
    pub audio_tau: f64,
    /// EFM digital audio replaces the analog carriers (PAL discs).
    pub efm_replaces_analog: bool,
    /// (v0.8.127) The cutting levels against the video carrier at the limiter's input: each
    /// sound carrier (NTSC 0.08, −22 dB, inside Pioneer's 20–26 dB; PAL 0.05, −26 dB, Immink
    /// et al.) and the EFM (−22 dB, Immink; it was −27).
    pub amp_audio: f32,
    pub amp_efm: f32,
    /// Player RF band-pass (video FM channel), Hz.
    pub rf_lo: f64,
    pub rf_hi: f64,
    /// Player output video low-pass (Hz).
    pub video_bw: f64,
    /// CLV linear velocity (m/s); also the CAV velocity at the inner radius.
    pub v_clv: f64,
}

impl LdSpec {
    pub fn new(std: &Standard) -> Self {
        let fh = std.fh;
        if std.scan == Scan::L525 {
            let fa = [(585, 4), (715, 4)];
            LdSpec {
                f_sync: 7.6e6,
                f_white: 9.3e6,
                clip_lo: 1.6e6,
                clip_hi: 2.0e6,
                emph_tz: 0.32e-6,
                emph_tp: 0.12e-6,
                f_audio_fh: fa,
                f_audio: [fh * 585.0 / 4.0, fh * 715.0 / 4.0],
                audio_dev: 100e3,
                audio_tau: 75e-6,
                efm_replaces_analog: false,
                amp_audio: 0.08,
                amp_efm: 0.08,
                rf_lo: 3.0e6,
                rf_hi: 13.8e6,
                video_bw: 4.6e6,
                v_clv: 2.0 * std::f64::consts::PI * R_IN * std.frame_rate,
            }
        } else {
            let fa = [(175, 4), (273, 4)];
            LdSpec {
                f_sync: 6.76e6,
                f_white: 7.9e6,
                clip_lo: 1.8e6,
                clip_hi: 2.5e6,
                emph_tz: 0.40e-6,
                emph_tp: 0.10e-6,
                f_audio_fh: fa,
                f_audio: [fh * 175.0 / 4.0, fh * 273.0 / 4.0],
                audio_dev: 100e3,
                audio_tau: 75e-6,
                efm_replaces_analog: true,
                amp_audio: 0.05,
                amp_efm: 0.08,
                rf_lo: 2.2e6,
                rf_hi: 13.5e6,
                video_bw: 5.5e6,
                v_clv: 2.0 * std::f64::consts::PI * R_IN * std.frame_rate,
            }
        }
    }

    /// Video FM carrier at blanking (0 V).
    pub fn f_blank(&self, std: &Standard) -> f64 {
        self.f_sync + (0.0 - std.v_sync as f64) * (self.f_white - self.f_sync) / (std.v_white - std.v_sync) as f64
    }
}

/// Radius (m) at disc position u (0 = inner edge of the programme area, 1 = outer).
pub fn radius(u: f64) -> f64 {
    R_IN + (R_OUT - R_IN) * u.clamp(0.0, 1.0)
}

/// Tangential MTF of the pickup at temporal frequency f for linear velocity v.
/// `tilt_deg` (radial disc tilt) adds coma. ((v0.8.127) critic: an aberration lowers the
/// mid frequencies and leaves the cut-off and MTF(0) = 1 — Shannon's approximation,
/// MTF · (1 − (W/0.18 λ)² · (1 − 4 (x − ½)²)), W the rms wavefront error; the old model moved
/// the cut-off and scaled every frequency, the sound carriers too.)
pub fn mtf(f: f64, v: f64, tilt_deg: f64) -> f64 {
    let x = f.abs() / (NU_C * v);
    if x >= 1.0 {
        return 0.0;
    }
    let w = W_TILT * tilt_deg.abs() / 0.18;
    let ab = (1.0 - w * w * (1.0 - 4.0 * (x - 0.5) * (x - 0.5))).max(0.0);
    ab * (2.0 / std::f64::consts::PI) * (x.acos() - x * (1.0 - x * x).sqrt())
}

/// Player RF band-pass: 6th-order high-pass at `lo` x 8th-order low-pass at `hi`.
pub fn rf_bpf(f: f64, lo: f64, hi: f64) -> f64 {
    let h = 1.0 / (1.0 + (lo / f.max(1.0)).powi(12)).sqrt();
    let l = 1.0 / (1.0 + (f / hi).powi(16)).sqrt();
    h * l
}
