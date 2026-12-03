//! VCR deck types (record deck / playback deck) and tape colour systems.
//!
//! ## Deck types
//! A deck type bundles what differs between real machines of one format:
//! number of video heads, Hi-Fi audio, multi-standard colour processing,
//! mechanical quality (time-base error, head output), auto-tracking and its
//! hunting, servo lock-up time, the record AGC, a built-in time-base
//! corrector (pro editing decks), and a **mechanical alignment signature**:
//! head height (track pitches), track linearity (straight-line error top →
//! bottom of the field) and bow (parabolic), head A/B skew and head azimuth
//! angle error.
//!
//! **Interchange.** On the deck that recorded it a tape plays with no alignment
//! error: the heads retrace the tracks they wrote, but for the tape's own residual
//! (v0.8.117, the `path_res` setting: tension and stretch differ between recording
//! and playing, a bow down the field). On another deck the
//! difference of the two alignment signatures appears as a tracking offset
//! that varies along the field (noise bands that tracking can only move, not
//! remove, when the curvature differs), an A/B skew step at the head switch
//! and an azimuth error that loses FM output (more noise). The same deck
//! type for recording and playback = the same machine = no interchange
//! error. Auto-tracking removes the constant offset but not the curvature.
//!
//! ## Tape colour systems (colour-under recording method)
//! * NTSC: colour-under at 40 fH, phase rotated ±90°/line on the two heads
//!   (VHS) so a 1H comb cancels adjacent-track crosstalk.
//! * PAL: 40.125 fH, 90°/line rotation on one head, 2H comb.
//! * MESECAM / plain: heterodyne without phase rotation (no comb). Also what
//!   NTSC-4.43 / SECAM decks without ÷4 do.
//! * SECAM ÷4 (French SECAM VHS): the FM chroma is limited and its frequency
//!   divided by 4 (≈ 1.1 MHz) for recording, multiplied by 4 on playback.
//!
//! The record deck records the incoming chroma with the tape's system
//! ("Same as output standard": the record deck's own system for the output
//! standard, so on SECAM a ÷4 deck records ÷4, the others MESECAM); the
//! playback deck decodes with its own: a single-standard deck always uses
//! the system native to the output standard, a multi-standard deck detects
//! and follows the tape. A mismatch therefore behaves like the real thing
//! (wrong de-rotation and comb → garbled / cancelled chroma, then the deck's
//! colour killer gives black-and-white; SECAM ÷4 vs MESECAM → no colour).
//! Deck type always has priority over the tape-system choice.

use ntsc_base::standard::{ColorSystem, Standard};

#[derive(Clone, Copy, Debug)]
pub struct DeckType {
    pub name: &'static str,
    pub heads4: bool,
    pub hifi: bool,
    /// Decodes any tape colour system (else: only the output standard's).
    pub multi_std: bool,
    /// Native SECAM mode is ÷4 (French decks) rather than MESECAM.
    pub secam_div4: bool,
    /// Multipliers on the time-base error parameters (jitter, wow).
    pub jitter_mul: f64,
    pub wow_mul: f64,
    /// Extra head/amp noise (dB) and built-in head wear (0..1).
    pub noise_db: f64,
    pub head_wear: f64,
    pub auto_track: bool,
    /// Auto-tracking hunting amplitude (track pitches, steady state).
    pub hunt: f64,
    /// Servo lock-up time from play start (s).
    pub lock_s: f64,
    pub rec_agc: bool,
    /// Fraction of the playback time-base error removed by a built-in TBC.
    pub tbc: f64,
    // ---- mechanical alignment signature (see module docs)
    pub h_off: f64,
    pub curve: f64,
    pub bow: f64,
    pub skew_us: f64,
    pub az_err_deg: f64,
    /// (v0.8.117) The playback picture control's neutral setting: the deck's own edge
    /// enhancement (the sharpness knob's centre; 0..1 of the knob's sharp half).
    pub sharp0: f64,
    /// (v0.8.119) Sound: the Hi-Fi head-switch point (µs, vs the reference deck: a tape played
    /// on another deck has no carrier for the difference at each switch — buzz), the
    /// transport's wow & flutter (× the setting), the linear audio head's azimuth (deg).
    pub hsw_us: f64,
    pub wf_mul: f64,
    pub ac_az_deg: f64,
    /// Plays the linear track in search, slow motion and shuttle (an editing deck's cue
    /// audio, pitch-shifted; consumer decks mute).
    pub cue_audio: bool,
    /// (v0.8.120) Comb-filter Y/C separation of a composite input at record
    /// (the luma detail around the subcarrier survives; consumer decks notch
    /// it out). S-VHS recordings always comb (see `Deck::record`).
    pub rec_comb: bool,
    /// (v0.8.122) HQ: its line NR on in play (VHS / S-VHS; DECISIONS 331). HQ (1986) was on
    /// nearly every VHS deck after; a deck turned it off only for editing (its Edit switch).
    pub hq: bool,
}

const fn deck(name: &'static str) -> DeckType {
    DeckType {
        name,
        heads4: false,
        hifi: true,
        multi_std: false,
        secam_div4: false,
        jitter_mul: 1.0,
        wow_mul: 1.0,
        noise_db: 0.0,
        head_wear: 0.0,
        auto_track: false,
        hunt: 0.0,
        lock_s: 1.2,
        rec_agc: true,
        tbc: 0.0,
        h_off: 0.0,
        curve: 0.0,
        bow: 0.0,
        skew_us: 0.0,
        az_err_deg: 0.0,
        sharp0: 0.2,
        hsw_us: 0.0,
        wf_mul: 1.0,
        ac_az_deg: 0.0,
        cue_audio: false,
        rec_comb: false,
        hq: true,
    }
}

/// Deck types, in UI order. Index 0 is the neutral reference machine (unit
/// multipliers, no alignment offsets: the other parameters act unmodified).
pub const DECKS: [DeckType; 8] = [
    deck("Standard deck"),
    DeckType {
        hifi: false,
        jitter_mul: 2.0,
        wow_mul: 2.5,
        noise_db: 2.0,
        head_wear: 0.15,
        auto_track: true,
        hunt: 0.07,
        lock_s: 2.0,
        h_off: 0.15,
        curve: -0.30,
        bow: 0.20,
        skew_us: 0.4,
        az_err_deg: 0.15,
        sharp0: 0.3,
        hsw_us: 12.0,
        wf_mul: 2.0,
        ac_az_deg: 0.12,
        ..deck("Budget 2-head mono deck")
    },
    DeckType {
        heads4: true,
        jitter_mul: 0.8,
        wow_mul: 0.8,
        noise_db: -0.5,
        auto_track: true,
        hunt: 0.02,
        lock_s: 1.0,
        h_off: -0.06,
        curve: 0.12,
        bow: -0.08,
        skew_us: -0.15,
        az_err_deg: 0.05,
        hsw_us: -3.0,
        wf_mul: 0.8,
        ac_az_deg: 0.03,
        ..deck("4-head Hi-Fi stereo deck")
    },
    DeckType {
        heads4: true,
        noise_db: -1.5,
        auto_track: true,
        lock_s: 0.6,
        tbc: 0.95,
        h_off: 0.02,
        curve: 0.03,
        bow: 0.02,
        skew_us: 0.05,
        az_err_deg: 0.02,
        sharp0: 0.1,
        hsw_us: 1.0,
        wf_mul: 0.7,
        ac_az_deg: 0.01,
        cue_audio: true,
        rec_comb: true,
        ..deck("Pro editing deck (built-in TBC)")
    },
    DeckType {
        heads4: true,
        multi_std: true,
        secam_div4: true,
        jitter_mul: 1.2,
        wow_mul: 1.2,
        auto_track: true,
        hunt: 0.03,
        lock_s: 1.3,
        h_off: -0.10,
        curve: -0.15,
        bow: 0.12,
        skew_us: 0.2,
        az_err_deg: 0.08,
        hsw_us: 8.0,
        wf_mul: 1.2,
        ac_az_deg: 0.06,
        ..deck("Multi-standard deck")
    },
    DeckType {
        hifi: false,
        jitter_mul: 3.0,
        wow_mul: 6.0,
        noise_db: 1.0,
        lock_s: 0.8,
        h_off: 0.25,
        curve: 0.35,
        bow: -0.25,
        skew_us: -0.5,
        az_err_deg: 0.2,
        hsw_us: 15.0,
        wf_mul: 2.5,
        ac_az_deg: 0.15,
        ..deck("Portable / camcorder")
    },
    DeckType {
        jitter_mul: 2.5,
        wow_mul: 3.0,
        noise_db: 3.0,
        head_wear: 0.5,
        auto_track: true,
        hunt: 0.12,
        lock_s: 2.5,
        h_off: -0.28,
        curve: -0.40,
        bow: 0.30,
        skew_us: 0.6,
        az_err_deg: 0.3,
        sharp0: 0.3,
        hsw_us: 22.0,
        wf_mul: 2.5,
        ac_az_deg: -0.2,
        ..deck("Worn rental-store deck")
    },
    DeckType {
        secam_div4: true,
        h_off: 0.08,
        curve: 0.10,
        bow: -0.06,
        skew_us: 0.1,
        az_err_deg: 0.06,
        hsw_us: 5.0,
        wf_mul: 1.0,
        ac_az_deg: 0.04,
        ..deck("SECAM ÷4 deck (France)")
    },
];

/// Deck names for the UI (same order as `DECKS`).
pub const DECK_NAMES: [&str; 8] = [
    DECKS[0].name,
    DECKS[1].name,
    DECKS[2].name,
    DECKS[3].name,
    DECKS[4].name,
    DECKS[5].name,
    DECKS[6].name,
    DECKS[7].name,
];

/// Colour-under recording method.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Hash)]
pub enum TapeColour {
    Ntsc,
    Pal,
    /// Heterodyne without phase rotation (MESECAM, NTSC-4.43, U-matic).
    Plain,
    /// SECAM frequency division by 4.
    Secam4,
}

pub const TAPE_COLOURS: &[&str] = &["Same as output standard", "NTSC (±90°/line)", "PAL (90°/line)", "MESECAM (no rotation)", "SECAM (÷4)"];

impl TapeColour {
    /// The system a deck native to `std` uses (`div4`: French SECAM deck).
    /// For NTSC-4.43 (no half-line-offset subcarrier, no comb possible) the
    /// legacy plain heterodyne is used.
    pub fn native(std: &Standard, div4: bool) -> Self {
        match std.color {
            ColorSystem::Secam => {
                if div4 {
                    TapeColour::Secam4
                } else {
                    TapeColour::Plain
                }
            }
            _ => match std.comb_lines {
                1 => TapeColour::Ntsc,
                2 => TapeColour::Pal,
                _ => TapeColour::Plain,
            },
        }
    }

    /// From the UI choice. 0 = "same as output standard": the system the
    /// *record* deck uses natively for the output standard (`rec_div4`: a
    /// French ÷4 deck records SECAM ÷4, others MESECAM). Before v0.8.93 it
    /// was always MESECAM on SECAM, so a ÷4 deck pair (record and play
    /// deck "SECAM ÷4 deck") gave no colour: the play deck, single-standard,
    /// decodes ÷4 (deck type has priority) a tape recorded MESECAM.
    pub fn from_choice(i: usize, std: &Standard, rec_div4: bool) -> Self {
        match i {
            1 => TapeColour::Ntsc,
            2 => TapeColour::Pal,
            3 => TapeColour::Plain,
            4 => TapeColour::Secam4,
            _ => Self::native(std, rec_div4),
        }
    }

    /// Colour-under frequency (×8 fH, exact phase arithmetic) for a format
    /// whose native values are `k525` / `k625`: NTSC tapes use the 525-line
    /// value, PAL tapes the 625-line structure (40.125 fH) on 625 lines and
    /// the 525 value on PAL-M, the others follow the output's line count.
    pub fn cu_k8(self, std: &Standard, k525: i64, k625: i64) -> i64 {
        let l525 = std.scan == ntsc_base::standard::Scan::L525;
        match self {
            TapeColour::Ntsc => k525,
            _ => {
                if l525 {
                    k525
                } else {
                    k625
                }
            }
        }
    }

    /// Per-line chroma rotation (quarter cycles per line) for head A / B.
    pub fn rot_q(self, beta: bool) -> [i64; 2] {
        match (self, beta) {
            (TapeColour::Ntsc, false) => [1, -1],
            (TapeColour::Pal, false) => [1, 0],
            (TapeColour::Ntsc, true) => [0, 2],
            (TapeColour::Pal, true) => [0, 1],
            _ => [0, 0],
        }
    }

    /// Comb delay (lines) usable on playback: only when the rotation scheme
    /// matches the output subcarrier's line structure (NTSC 1H ↔ fsc of
    /// half-line offset, PAL 2H ↔ quarter-line offset).
    pub fn comb_lines(self, std: &Standard) -> usize {
        match (self, std.comb_lines) {
            (TapeColour::Ntsc, 1) => 1,
            (TapeColour::Pal, 2) => 2,
            _ => 0,
        }
    }
}
