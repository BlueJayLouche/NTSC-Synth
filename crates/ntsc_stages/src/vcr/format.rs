//! Tape format parameters (helical-scan colour-under formats).
//!
//! Numbers are the published format figures where known (FM sync-tip /
//! peak-white carrier, colour-under frequency, writing speed, track pitch,
//! azimuth); the electrical details that are not fixed by the format
//! (emphasis, clip levels, channel bandwidths, C/N) are typical values.

use ntsc_base::standard::{Scan, Standard};

pub const FORMATS: &[&str] = &["VHS", "S-VHS", "Betamax", "U-matic (low band)", "Video8"];
pub const SPEEDS: &[&str] = &["SP (Beta I)", "LP (Beta II)", "EP / SLP (Beta III)"];

#[derive(Clone, Debug)]
pub struct FormatSpec {
    /// FM carrier at sync tip / peak white (Hz).
    pub f_tip: f64,
    pub f_white: f64,
    /// Recorded luminance bandwidth (Hz).
    pub luma_bw: f64,
    /// Colour-under frequency as a multiple of fH, times 8 (exact phase
    /// arithmetic). Set by `Deck::new` from the playback colour system
    /// (`TapeColour::cu_k8`); 0 here.
    pub cu_k8: i64,
    /// Chroma band half-width (Hz) around fsc / fcu.
    pub chroma_bw: f64,
    /// Chroma phase rotation per line, in quarter cycles, for head A / head B
    /// (crosstalk cancellation: adjacent-track chroma is made to alternate in
    /// phase line by line so the playback comb filter cancels it). Set by
    /// `Deck::new` (`TapeColour::rot_q`); 0 here.
    pub rot_q: [i64; 2],
    /// Comb delay in lines used in playback (0 = no comb). Set by `Deck::new`
    /// (`TapeColour::comb_lines`); 0 here.
    pub comb_lines: usize,
    /// Main emphasis: zero and pole time constants (s).
    pub emph_tz: f64,
    pub emph_tp: f64,
    /// Pre-emphasis clip levels, as a fraction of the sync-tip..white span
    /// above peak white / below sync tip.
    pub white_clip: f32,
    pub dark_clip: f32,
    /// Playback RF channel: high-pass corner (removes colour-under) and the
    /// upper -3 dB edge of head/tape response (spacing + gap loss).
    pub rf_lo: f64,
    pub rf_hi: f64,
    /// Head-to-tape writing speed (m/s), azimuth angle between the two heads
    /// (deg), track pitch at this speed (um).
    pub v_write: f64,
    pub azimuth_deg: f64,
    pub pitch_um: f64,
    /// Video track angle to the tape edge (deg, tape moving): the tape advances pitch / sin(it)
    /// a field (v0.8.116: 5.5° for every format put VHS's tape 9 % fast, U-matic's and
    /// Video8's 10 % slow).
    pub track_deg: f64,
    /// Recorded track width / pitch (< 1 = guard bands) and head width / pitch.
    pub track_frac: f64,
    pub head_frac: f64,
    /// Nominal RF carrier-to-noise (dB, carrier power vs white noise in 0..fs/2).
    pub cn_db: f64,
    /// (v0.8.122) The playback noise canceller (DECISIONS 331): its RC split (Hz) and limiter
    /// (V). VHS: 1 MHz, 20 mV (JVC US4698696: 300 kHz – 1 MHz, 2–5 % of the luma); the others
    /// split in proportion to their luma bandwidth and limit at their own playback noise's
    /// level (Beeching: the limiter clips "to the same level as the noise"; measured, NC off).
    pub nc_fc: f64,
    pub nc_limit: f32,
    /// Colour-under recording level (relative to the FM carrier) for nominal burst.
    pub cu_level: f32,
    /// Linear audio bandwidth (Hz) and S/N (dB) at this speed.
    pub audio_bw: f64,
    pub audio_snr: f64,
    /// The format's colour-under frequencies (×8 fH) for 525 / 625 lines
    /// (used when a tape's colour system differs from the output's).
    pub cu_k8_525: i64,
    pub cu_k8_625: i64,
    /// Betamax-style rotation (alternate tracks inverted) / guard-band
    /// format without azimuth and rotation (U-matic).
    pub beta: bool,
    pub guard_band: bool,
    /// (v0.8.119) The sound tracks: linear tracks (0 Video8, 1 mono, 2 U-matic), their width
    /// (m), the playback chain's low-frequency corner (Hz); AFM carriers (Hz, [head A, head B] ×
    /// [channel 0, 1]; 0 = none), peak deviation (Hz), 2:1 compander, Video8's sum / difference
    /// channels, the carrier-to-noise ratio (dB, see `audio::HIFI_CN_DB`), the Hi-Fi heads'
    /// width (µm; 0 = the AFM rides the video heads, Betamax / Video8).
    pub lin_tracks: u8,
    pub lin_w: f64,
    pub lin_lf: f64,
    pub afm: [[f64; 2]; 2],
    pub afm_dev: f64,
    pub afm_nr: bool,
    pub afm_sum_diff: bool,
    pub afm_cn: f64,
    pub hifi_head_um: f64,
}

pub fn spec(format: usize, speed: usize, std: &Standard) -> FormatSpec {
    let l525 = std.scan == Scan::L525;
    let mhz = 1e6;
    // colour-under (×8 fH) for 525 / 625 lines
    let cu_pair = match format {
        0 | 1 => (320, 321), // 40 fH = 629.4 kHz / 40.125 fH = 626.95 kHz
        2 => (350, 351),     // 43.75 fH = 688.4 kHz / 43.875 fH = 685.5 kHz
        // (v0.8.116: 625 lines was 473 = 923.8 kHz, the high band's (PAL Hi-SP: 924 kHz); low
        //  band PAL is quoted 685.99 kHz (palsite U-matic format page): the nearest ×8 fH,
        //  43.875 fH = 685.5 kHz — the format has guard bands, no crosstalk to cancel)
        3 => (350, 351),     // 688.4 kHz / 685.5 kHz
        _ => (378, 375),     // 47.25 fH = 743.4 kHz / 46.875 fH = 732.4 kHz
    };
    let mut s = match format {
        // ---------------------------------------------------------------- VHS
        0 => FormatSpec {
            f_tip: if l525 { 3.4 * mhz } else { 3.8 * mhz },
            f_white: if l525 { 4.4 * mhz } else { 4.8 * mhz },
            luma_bw: 3.0 * mhz,
            cu_k8: 0,
            chroma_bw: 0.4 * mhz,
            rot_q: [0, 0],
            comb_lines: 0,
            emph_tz: 1.3e-6,
            emph_tp: 0.55e-6,
            white_clip: 1.1,
            dark_clip: 0.7,
            rf_lo: 1.25 * mhz,
            rf_hi: 5.6 * mhz,
            v_write: if l525 { 5.80 } else { 4.85 },
            azimuth_deg: 12.0,
            pitch_um: if l525 { 58.0 } else { 49.0 },
            // (33.35 / 23.39 mm/s at SP)
            track_deg: if l525 { 5.98 } else { 6.01 },
            track_frac: 1.0,
            head_frac: 1.0,
            cn_db: 33.0,
            nc_fc: 1.0e6,
            nc_limit: 0.020,
            cu_level: 0.16,
            audio_bw: 10e3,
            audio_snr: 44.0,
            cu_k8_525: cu_pair.0,
            cu_k8_625: cu_pair.1,
            beta: format == 2,
            guard_band: format == 3,
            // mono linear track 1.0 mm; Hi-Fi: 1.3 / 1.7 MHz (625: 1.4 / 1.8), ±150 kHz, 2:1
            // compander, its own 26 µm heads (±30°) recording deep under the video
            lin_tracks: 1,
            lin_w: 1.0e-3,
            lin_lf: 60.0,
            afm: if l525 { [[1.3e6, 1.7e6]; 2] } else { [[1.4e6, 1.8e6]; 2] },
            afm_dev: 150e3,
            afm_nr: true,
            afm_sum_diff: false,
            afm_cn: super::audio::HIFI_CN_DB,
            hifi_head_um: 26.0,
        },
        // -------------------------------------------------------------- S-VHS
        1 => FormatSpec {
            f_tip: 5.4 * mhz,
            f_white: 7.0 * mhz,
            luma_bw: 5.0 * mhz,
            cu_k8: 0,
            chroma_bw: 0.4 * mhz,
            rot_q: [0, 0],
            comb_lines: 0,
            emph_tz: 1.3e-6,
            emph_tp: 0.5e-6,
            white_clip: 0.9,
            dark_clip: 0.7,
            rf_lo: 2.4 * mhz,
            rf_hi: 8.6 * mhz,
            v_write: if l525 { 5.80 } else { 4.85 },
            azimuth_deg: 12.0,
            pitch_um: if l525 { 58.0 } else { 49.0 },
            track_deg: if l525 { 5.98 } else { 6.01 },
            track_frac: 1.0,
            head_frac: 1.0,
            cn_db: 33.0,
            nc_fc: 1.67e6,
            nc_limit: 0.024,
            cu_level: 0.16,
            audio_bw: 10e3,
            audio_snr: 44.0,
            cu_k8_525: cu_pair.0,
            cu_k8_625: cu_pair.1,
            beta: format == 2,
            guard_band: format == 3,
            lin_tracks: 1,
            lin_w: 1.0e-3,
            lin_lf: 60.0,
            afm: if l525 { [[1.3e6, 1.7e6]; 2] } else { [[1.4e6, 1.8e6]; 2] },
            afm_dev: 150e3,
            afm_nr: true,
            afm_sum_diff: false,
            afm_cn: super::audio::HIFI_CN_DB,
            hifi_head_um: 26.0,
        },
        // ------------------------------------------------------------ Betamax
        2 => FormatSpec {
            f_tip: if l525 { 3.5 * mhz } else { 3.8 * mhz },
            f_white: if l525 { 4.8 * mhz } else { 5.2 * mhz },
            luma_bw: 3.2 * mhz,
            cu_k8: 0,
            chroma_bw: 0.4 * mhz,
            rot_q: [0, 0],
            comb_lines: 0,
            emph_tz: 1.3e-6,
            emph_tp: 0.55e-6,
            white_clip: 1.1,
            dark_clip: 0.7,
            rf_lo: 1.35 * mhz,
            rf_hi: 6.0 * mhz,
            v_write: if l525 { 6.90 } else { 5.83 },
            azimuth_deg: 14.0,
            pitch_um: if l525 { 58.5 } else { 32.8 },
            // (Beta I 40.0 mm/s; 625 lines 18.73 mm/s)
            track_deg: if l525 { 5.03 } else { 5.02 },
            track_frac: 1.0,
            head_frac: 1.0,
            cn_db: 34.0,
            nc_fc: 1.07e6,
            nc_limit: 0.014,
            cu_level: 0.16,
            audio_bw: 10e3,
            audio_snr: 45.0,
            cu_k8_525: cu_pair.0,
            cu_k8_625: cu_pair.1,
            beta: format == 2,
            guard_band: format == 3,
            // mono linear track 1.05 mm; Beta Hi-Fi: four carriers (head A L 1.38 / R 1.68, head
            // B L 1.53 / R 1.83 MHz: neighbouring tracks' carriers differ), written by the video
            // heads between the colour-under and the luminance FM; no compander (Audio, May
            // 1983: 71 dB A-weighted re 0 dB); ±100 kHz (est.)
            lin_tracks: 1,
            lin_w: 1.05e-3,
            lin_lf: 60.0,
            afm: [[1.38e6, 1.68e6], [1.53e6, 1.83e6]],
            afm_dev: 100e3,
            afm_nr: false,
            afm_sum_diff: false,
            afm_cn: super::audio::HIFI_CN_DB + 9.5,
            hifi_head_um: 0.0,
        },
        // ------------------------------------------------- U-matic low band
        3 => FormatSpec {
            f_tip: 3.8 * mhz,
            f_white: 5.4 * mhz,
            // 250 TV lines (Sony VO-9600 / Sencore format table: low band
            // 250, high band 260, SP 300–330) ≈ 3.2 MHz at ~78 TVL/MHz —
            // the same scale as VHS (240 lines, 3.0 MHz). Was 3.5 MHz before
            // v0.8.93, which let teletext (6.94 Mbit/s, needs ≈ 3.5–4 MHz)
            // through almost error-free; real low-band U-matic, like VHS and
            // Betamax, does not carry it usably.
            luma_bw: 3.2 * mhz,
            cu_k8: 0,
            chroma_bw: 0.5 * mhz,
            rot_q: [0, 0],
            comb_lines: 0,
            emph_tz: 1.3e-6,
            emph_tp: 0.6e-6,
            white_clip: 1.1,
            dark_clip: 0.7,
            rf_lo: 1.6 * mhz,
            rf_hi: 6.8 * mhz,
            // 110 mm drum at 1800 / 1500 rpm: 10.26 m/s (525) / 8.54 m/s (625) (v0.8.116: 8.54
            // for both)
            v_write: if l525 { 10.26 } else { 8.54 },
            azimuth_deg: 0.0,
            pitch_um: 137.0,
            // (95.3 mm/s)
            track_deg: if l525 { 4.94 } else { 4.12 },
            track_frac: 85.0 / 137.0,
            head_frac: 85.0 / 137.0,
            cn_db: 38.0,
            nc_fc: 1.07e6,
            nc_limit: 0.012,
            cu_level: 0.16,
            audio_bw: 15e3,
            audio_snr: 48.0,
            cu_k8_525: cu_pair.0,
            cu_k8_625: cu_pair.1,
            beta: format == 2,
            guard_band: format == 3,
            // two linear tracks (0.8 mm), no AFM
            lin_tracks: 2,
            lin_w: 0.8e-3,
            lin_lf: 40.0,
            afm: [[0.0; 2]; 2],
            afm_dev: 0.0,
            afm_nr: false,
            afm_sum_diff: false,
            afm_cn: 0.0,
            hifi_head_um: 0.0,
        },
        // -------------------------------------------------------------- Video8
        _ => FormatSpec {
            f_tip: 4.2 * mhz,
            f_white: 5.4 * mhz,
            luma_bw: 3.2 * mhz,
            cu_k8: 0,
            chroma_bw: 0.4 * mhz,
            rot_q: [0, 0],
            comb_lines: 0,
            emph_tz: 1.3e-6,
            emph_tp: 0.55e-6,
            white_clip: 1.1,
            dark_clip: 0.7,
            rf_lo: 1.5 * mhz,
            rf_hi: 6.6 * mhz,
            // 40 mm drum at 1800 / 1500 rpm: 3.75 / 3.12 m/s (525 / 625);
            // track pitch 20.5 / 34.4 um at SP (LP: half), tape 14.3 / 20.05 mm/s
            v_write: if l525 { 3.75 } else { 3.12 },
            azimuth_deg: 20.0,
            pitch_um: if l525 { 20.5 } else { 34.4 },
            // (14.345 / 20.051 mm/s at SP)
            track_deg: if l525 { 4.91 } else { 4.92 },
            track_frac: 1.0,
            head_frac: 1.25,
            cn_db: 32.0,
            nc_fc: 1.07e6,
            nc_limit: 0.024,
            cu_level: 0.16,
            // (no linear track: AFM only; these are unused)
            audio_bw: 15e3,
            audio_snr: 60.0,
            cu_k8_525: cu_pair.0,
            cu_k8_625: cu_pair.1,
            beta: format == 2,
            guard_band: format == 3,
            // no linear track: AFM by the video heads, L + R at 1.5 MHz (L − R at 1.7 MHz on
            // stereo decks), ±100 kHz (est.), with a compander
            lin_tracks: 0,
            lin_w: 0.0,
            lin_lf: 20.0,
            afm: [[1.5e6, 1.7e6]; 2],
            afm_dev: 100e3,
            afm_nr: true,
            afm_sum_diff: true,
            afm_cn: super::audio::HIFI_CN_DB + 3.5,
            hifi_head_um: 0.0,
        },
    };
    // Tape speed: narrower tracks -> less flux (noise), more crosstalk; decks
    // also narrow the luma bandwidth at the slower speeds.
    let max_speed = match format {
        3 => 0,
        4 => 1,
        _ => 2,
    };
    let sp = speed.min(max_speed);
    if format == 2 && l525 && sp > 0 {
        // Beta II / III: sync tip 3.6 MHz, 1.2 MHz deviation (Beta I 3.5 MHz, 1.3; Sencore
        // TT189, v0.8.116)
        s.f_tip = 3.6 * mhz;
    }
    if sp > 0 {
        let div = (sp + 1) as f64;
        s.pitch_um /= div;
        s.head_frac = if format == 4 { 1.45 } else { [1.0, 1.22, 1.32][sp] };
        s.luma_bw *= [1.0, 0.92, 0.85][sp];
        s.cn_db -= [0.0, 3.0, 5.0][sp];
        if format != 4 {
            // linear track: slower tape -> shorter wavelengths -> less HF and S/N
            s.audio_bw = [s.audio_bw, 7.5e3, 6.0e3][sp];
            s.audio_snr -= [0.0, 3.0, 6.0][sp];
        }
    }
    s
}

/// (v0.8.124) The playback deck's figures as its electronics see a tape played `r` times as
/// fast as it was recorded (a deck of the other field rate, `speed`), restated in the tape's
/// own time base (the deck model runs in it; `speed::TimeScale` then plays the result r× fast):
/// the FM calibration (sync tip, peak white), the RF channel's band edges, the luma band and
/// the noise canceller's split at 1/r of the deck's own frequencies, its de-emphasis time
/// constants r× as long; the recorded wavelengths are the record deck's (`rec`'s writing
/// speed: the head losses go by wavelength), and the head's output follows the head-to-tape
/// speed (C/N + 20 log r). A 625-line VHS tape (sync tip 3.8 MHz, white 4.8) on a 525-line
/// deck (3.4, 4.4) comes off at 4.56 … 5.76 MHz: its picture is 1.2× the contrast (the
/// deviation × 1.2) over a large offset the TV's clamp takes off, the carrier nearer the top of
/// the deck's channel (less C/N, fewer upper sidebands); the other way, 2.84 … 3.67 MHz, the
/// lower sidebands into the deck's high-pass.
pub fn time_scaled(mut s: FormatSpec, r: f64, rec: &FormatSpec) -> FormatSpec {
    if !r.is_finite() || r <= 0.0 || (r - 1.0).abs() < 1e-9 {
        return s;
    }
    s.f_tip /= r;
    s.f_white /= r;
    s.luma_bw /= r;
    s.chroma_bw /= r;
    s.rf_lo /= r;
    s.rf_hi /= r;
    s.nc_fc /= r;
    s.emph_tz *= r;
    s.emph_tp *= r;
    s.v_write = rec.v_write;
    s.cn_db += 20.0 * r.log10();
    s
}
