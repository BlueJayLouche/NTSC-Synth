//! (v0.8.164) The recording and transmission devices' help pages: LaserDisc, Satellite FM link.
//! Written from their stages (`ntsc_stages`: `laserdisc/`, `satellite.rs`) and README
//! *LaserDisc*, *Satellite FM link*.

use super::{Chain, Curve, Fig, Page, Pic, Pics, Plot, Section, Setting, B};
use ntsc_core::stage::ParamSet;
use ntsc_core::stages::catv;
use ntsc_core::standard::{Standard, System};
use std::sync::OnceLock;

/// The sound jacks the devices whose sound shares their channel or medium have (README: RF link,
/// Satellite, LaserDisc, CATV, VCR).
pub(super) static AUDIO_JACKS_NOTE: &str = "Sound patched into Audio L / R in replaces the programme sound riding with the video (one alone feeds both sides); Audio L / R out give the sound after the device, at the video rate: into the TV's audio inputs, or as a modulation signal.";

// ---------------------------------------------------------------------------
// LaserDisc
// ---------------------------------------------------------------------------

pub static LASERDISC: Page = Page {
    tagline: "The LaserDisc: the composite signal cut onto an optical disc as an FM carrier and played back by a laser, with the disc's noise, crosstalk and defects and the player's optics, servos and dropout compensator.",
    intro: &[
        Section {
            id: "overview",
            head: "What it does",
            body: &[
                B::P("A **LaserDisc** (LaserVision, from 1978) holds the picture as an analog signal, not as digital data. The whole composite signal frequency-modulates a carrier (on NTSC it swings between 7.6 MHz at the sync tip and 9.3 MHz at peak white; on PAL between 6.76 and 7.9 MHz); two FM sound carriers and, on later discs, the CD's digital sound are added; the sum, clipped to two levels, is cut into the disc as pits of varying length along a spiral track. The player focuses a laser on the track, reads the light the pits reflect, equalises and demodulates it back into the composite signal."),
                B::P("The module does all of it: the mastering, the disc (its noise, the neighbouring tracks' crosstalk, dropouts, laser rot, scratches) and the player (its optics, tracking and tilt, its time base, its dropout compensator, still frame and scan). What the player does now (play, still, pause, scan; the disc's picture number or time; the sound heard) shows on the module's face; its figures (the disc's speed, the carriers, the C/N where the pickup plays, the optics' response) under *Figures now* at the top of this page."),
                B::Fig(Fig::Chain(&LD_CHAIN), "From the signal to the pits and back."),
                B::Fig(Fig::Plot(&LD_PLAN), "What is cut on an NTSC disc, before the limiter (drawn, not measured): the picture's FM carrier and its sidebands, the two analog sound carriers (2.30 and 2.81 MHz) and, with Digital audio on, the digital sound's band. PAL discs: the picture 6.76 to 7.9 MHz, the sound 0.68 and 1.07 MHz."),
                B::P(AUDIO_JACKS_NOTE),
            ],
        },
        Section {
            id: "terms",
            head: "Words",
            body: &[B::Terms(&[
                ("CAV", "Constant angular velocity: the disc turns at a fixed speed, one frame per revolution (30 minutes a side on NTSC, 36 on PAL): still frame, frame by frame and scan by jumping tracks."),
                ("CLV", "Constant linear velocity: the track passes the laser at a fixed speed, the disc slowing as the pickup moves out (1 to 2.6 frames a revolution): about an hour a side, but no still frame without a frame memory."),
                ("Crosstalk", "The neighbouring tracks read faintly along with the one played. On CAV they hold the frames before and after (nearly the same picture); on CLV other places of other pictures: beat patterns."),
                ("Dropout", "A spot where the disc's reflection fails (a flaw in the layer, a speck): a flash of noise, patched by the player."),
                ("Laser rot", "The disc's aluminium layer corroding with age: patches where the signal weakens, sparkling specks, growing dropouts."),
                ("CX", "A noise reduction for the analog sound (CBS): compressed when the disc is cut, expanded by the player: up to 14 dB less hiss."),
            ])],
        },
    ],
    groups: &[],
    settings: &[
        Setting {
            key: "format",
            does: "How the disc turns.",
            about: "",
            choices: &[
                ("CAV (standard play)", "One frame per revolution: still frame and scan by jumping tracks; the neighbouring tracks hold the frames before and after."),
                ("CLV (extended play)", "The track at a constant speed, 1 to 2.6 frames per revolution: a longer side; the neighbours' pictures misaligned (beat patterns)."),
            ],
            figs: &[(Fig::Pics(&LD_DISCS), "The disc from above, its tracks drawn far apart (a real side has some 54 000 turns): where each frame starts (red) and the play position (orange). CAV: the frames start on one line. CLV: they spread round as the turns get longer.")],
        },
        Setting { key: "position", does: "Where the pickup plays, from the inner edge (0: 55 mm from the centre) to the outer (1: 145 mm). On CAV the track passes 2.6 times faster at the outside: sharper, less noise; on CLV the turns get longer.", about: "", choices: &[], figs: &[] },
        Setting { key: "vcnr", does: "The disc and pickup's carrier-to-noise ratio, in dB (the carrier at blanking against the noise in 30 kHz, as discs are specified; real discs 58 to 63 dB): lower, a noisier picture.", about: "", choices: &[], figs: &[] },
        Setting { key: "crosstalk", does: "How strongly the neighbouring tracks are read along with the track played, in dB (on track).", about: "", choices: &[], figs: &[] },
        Setting { key: "digital", does: "The disc carries digital sound (EFM, as a CD): on PAL it replaces the analog sound carriers, on NTSC it is added below them.", about: "", choices: &[], figs: &[] },
        Setting { key: "lookahead", does: "Reads the true outer neighbour track by delaying the programme by a revolution (otherwise an earlier track stands in for it, with no extra delay).", about: "", choices: &[], figs: &[] },
        Setting { key: "vbi", does: "Cuts the disc's codes into the vertical interval: the picture number (CAV) or time (CLV), the chapter, the programme status code and, on NTSC, the white flag (line 11).", about: "", choices: &[], figs: &[] },
        Setting { key: "cx", does: "The analog sound is cut with CX noise reduction (the status code says so).", about: "", choices: &[], figs: &[] },
        Setting { key: "dropouts", does: "Dropouts a second (at the nominal track speed): flaws in the layer, lying across as many tracks as they are wide.", about: "", choices: &[], figs: &[] },
        Setting { key: "dropout_len", does: "Their typical length, in µs.", about: "", choices: &[], figs: &[] },
        Setting { key: "rot", does: "Laser rot, 0 to 1: weak patches fixed on the disc and its edges, sparkles, growing dropouts.", about: "", choices: &[], figs: &[] },
        Setting { key: "scratches", does: "Radial scratches on the surface. Out of the laser's focus, each dims the signal once a revolution at a fixed angle (on CAV a fixed place in the picture); only one wider than about 0.35 mm makes a dropout.", about: "", choices: &[], figs: &[] },
        Setting { key: "scratch_w", does: "Their width, in µm (150 µm: a 3 dB dip).", about: "", choices: &[], figs: &[] },
        Setting {
            key: "mode",
            does: "What the player does.",
            about: "",
            choices: &[
                ("Play", "Plays on."),
                ("Still frame", "Holds a frame: on CAV the pickup jumps back a track every revolution; on CLV only with the digital frame memory (otherwise the player pauses: a black screen, the sound muted)."),
                ("Scan", "Jumps forward Scan jump tracks at a time: picture search."),
            ],
            figs: &[],
        },
        Setting { key: "scan_n", does: "Scan: tracks per jump.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "tbc",
            does: "How the player steadies the picture's timing.",
            about: "",
            choices: &[("Analog (mirror / CCD servo)", "The servos (a tangential mirror, a CCD delay line) leave some jitter (Residual jitter)."), ("Digital TBC", "The picture re-clocked through a digital store: no jitter.")],
            figs: &[],
        },
        Setting { key: "jitter", does: "Analog time base: the timing error left, in ns.", about: "", choices: &[], figs: &[] },
        Setting { key: "tracking", does: "The laser off the track's centre, in track pitches: more crosstalk, the neighbours' sound carriers interfering.", about: "", choices: &[], figs: &[] },
        Setting { key: "tilt", does: "The disc tilted against the laser (a warped disc), in degrees: a blurred spot (coma), lost sharpness, crosstalk from one side.", about: "", choices: &[], figs: &[] },
        Setting { key: "eq", does: "The RF equaliser: lifts the high frequencies the optics lose.", about: "", choices: &[], figs: &[] },
        Setting { key: "doc", does: "The dropout compensator: a lost stretch of a line is replaced by the same stretch two lines above (on PAL with its colour inverted, to match); a loss longer than two lines repeats the last good line.", about: "", choices: &[], figs: &[] },
        Setting { key: "memory", does: "A digital frame memory: a still frame on CLV (the last frame played, the disc playing on, its sound heard).", about: "", choices: &[], figs: &[] },
        Setting {
            key: "audio_out",
            does: "Which sound the player gives.",
            about: "",
            choices: &[("Analog FM", "The analog sound carriers."), ("Digital (EFM)", "The digital sound."), ("Auto (digital when on the disc)", "The digital sound when the disc has it (a PAL disc with digital sound has no analog carriers).")],
            figs: &[],
        },
        Setting {
            key: "cx_dec",
            does: "The player's CX expander.",
            about: "",
            choices: &[
                ("Auto (disc code)", "On when the disc's status code says CX (off when the disc has no codes)."),
                ("On", "Always: a disc without CX comes out with its loud and quiet parts pushed apart (up to 14 dB)."),
                ("Off", "Never: a CX disc comes out compressed, its quiet parts too loud."),
            ],
            figs: &[],
        },
    ],
    also: &[],
    jacks: &[
        ("in:video", "The composite signal cut onto the disc."),
        ("in:audio_l", "Sound for the disc, left."),
        ("in:audio_r", "Right."),
        ("out:video", "The player's composite out."),
        ("out:audio_l", "The player's sound, left."),
        ("out:audio_r", "Right."),
    ],
    outro: &[],
};

static LD_CHAIN: Chain = Chain {
    boxes: &["Composite", "FM modulator, + sound", "Limiter: pits", "Disc", "Laser pickup", "Equaliser", "FM demodulator", "Dropout comp.", "Time base", "Composite out"],
    words: &["", "", "", "", "", "", "", "", ""],
    lit: usize::MAX,
    back: &[],
};

/// A bump of height `h` centred on `c` (MHz), half-width `w`.
fn bump(x: f32, c: f32, w: f32, h: f32) -> f32 {
    h * (-((x - c) / w).powi(2)).exp()
}
/// The picture's FM signal on an NTSC disc: the carrier between 7.6 and 9.3 MHz, its sidebands
/// falling away to each side.
fn ld_video(x: f32, _: &ParamSet) -> f32 {
    if (7.6..=9.3).contains(&x) {
        1.0
    } else if x < 7.6 {
        (-((7.6 - x) / 2.2).powi(2)).exp()
    } else {
        (-((x - 9.3) / 2.2).powi(2)).exp()
    }
}
fn ld_sound(x: f32, _: &ParamSet) -> f32 {
    bump(x, 2.30, 0.05, 0.4) + bump(x, 2.81, 0.05, 0.4)
}
fn ld_efm(x: f32, ps: &ParamSet) -> f32 {
    if ps.get("digital") < 0.5 {
        return f32::NAN;
    }
    if x <= 1.75 {
        0.3 * (1.0 - (x / 1.75).powi(4))
    } else {
        f32::NAN
    }
}
static LD_PLAN: Plot = Plot {
    curves: &[Curve { name: "Picture (FM)", f: ld_video }, Curve { name: "Analog sound", f: ld_sound }, Curve { name: "Digital sound", f: ld_efm }],
    x: (0.0, 13.0),
    y: (0.0, 1.1),
    log_x: false,
    x_name: "MHz",
    y_name: "",
    x_marks: &[(0.0, "0"), (2.3, "2.3"), (4.0, "4"), (7.6, "7.6"), (9.3, "9.3"), (12.0, "12")],
    y_marks: &[(0.0, "")],
    apart: false,
    stack: false,
    h: 130.0,
};

/// The disc from above: `clv` the format drawn; the play position from the settings.
fn ld_disc(u: f32, v: f32, ps: &ParamSet, clv: bool) -> [f32; 3] {
    let (x, y) = (u - 0.5, v - 0.5);
    let r = (x * x + y * y).sqrt();
    let bg = [0.06, 0.06, 0.07];
    let (r_hole, r_edge) = (0.035, 0.48);
    let (r_in, r_out) = (r_edge * 55.0 / 150.0, r_edge * 145.0 / 150.0);
    if !(r_hole..=r_edge).contains(&r) {
        return bg;
    }
    let th = x.atan2(-y).rem_euclid(std::f32::consts::TAU);
    let sheen = 0.78 + 0.1 * (2.0 * th + 0.6).cos();
    let mut c = [sheen * 0.9, sheen * 0.92, sheen * 0.97];
    if r < r_in * 0.92 {
        c = [c[0] * 0.8, c[1] * 0.8, c[2] * 0.82];
    }
    // the play position, ringed
    let rp = r_in + ps.get("position").clamp(0.0, 1.0) * (r_out - r_in);
    if (r - rp).abs() < 0.007 {
        return [0.98, 0.6, 0.2];
    }
    const N: usize = 11;
    for k in 0..N {
        let rk = r_in + (k as f32 + 0.5) / N as f32 * (r_out - r_in);
        if (r - rk).abs() > 0.011 {
            continue;
        }
        // where frames start on this turn: CAV one a turn at 12 o'clock; CLV r / r_in frames a
        // turn, counted from the first turn
        let len = if clv { rk / r_in } else { 1.0 };
        let before: f32 = if clv { (0..k).map(|j| (r_in + (j as f32 + 0.5) / N as f32 * (r_out - r_in)) / r_in).sum() } else { k as f32 };
        let pos = before + th / std::f32::consts::TAU * len;
        let d = (pos - pos.round()).abs() / len * std::f32::consts::TAU * rk;
        if d < 0.014 {
            return [0.95, 0.12, 0.1];
        }
        if (r - rk).abs() < 0.004 {
            return [c[0] * 0.5, c[1] * 0.5, c[2] * 0.55];
        }
    }
    c
}
fn ld_cav(u: f32, v: f32, ps: &ParamSet) -> [f32; 3] {
    ld_disc(u, v, ps, false)
}
fn ld_clv(u: f32, v: f32, ps: &ParamSet) -> [f32; 3] {
    ld_disc(u, v, ps, true)
}
static LD_DISCS: Pics = Pics { pics: &[Pic { name: "CAV", f: ld_cav, mark: None }, Pic { name: "CLV", f: ld_clv, mark: None }], w: 190.0, aspect: 1.0 };

// ---------------------------------------------------------------------------
// Satellite FM link
// ---------------------------------------------------------------------------

pub static SATELLITE: Page = Page {
    tagline: "An analog satellite TV link: the uplink's FM modulator, the transponder in orbit, rain and interference, the dish and LNB, and the receiver, with the FM threshold's sparklies.",
    intro: &[
        Section {
            id: "overview",
            head: "What it does",
            body: &[
                B::P("Analog satellite television (from the 1970s into the 2000s: Intelsat, the US C band, Astra, Eutelsat) sent each channel as one radio carrier, frequency-modulated by the whole video signal, with the sound on FM subcarriers above the picture. An earth station sends it up (the **uplink**); a **transponder** on the satellite filters it, amplifies it with a travelling-wave tube and sends it back down 36 000 km; a **dish** focuses it onto an **LNB**, which shifts it to a lower frequency for the cable to the **receiver** (a TVRO: TV receive-only), whose FM discriminator turns it back into video and sound."),
                B::P("FM needs a strong enough signal. Above the **FM threshold** the picture is clean but for a fine noise; below it the receiver starts to click and the picture fills with white and black specks (sparklies), then streaks, then is lost. The module simulates the link on the radio carrier itself, so the threshold and its sparklies come out of the receiver by themselves. Its figures (the carrier's bandwidth against the filters, the C/N in the receiver and its margin over the threshold, clear sky and in the deepest fade, the sound's deviation, the LNB and the receiver's polarity) are shown under *Figures now* at the top of this page."),
                B::Fig(Fig::Chain(&SAT_CHAIN), "The link."),
                B::Fig(Fig::Plot(&SAT_BASEBAND), "What modulates the carrier, with the settings now (drawn: levels not to scale): the picture (to 4.2 MHz on 525 lines, about 5 MHz on 625) and the sound subcarriers above it."),
                B::P(AUDIO_JACKS_NOTE),
            ],
        },
        Section {
            id: "terms",
            head: "Words",
            body: &[B::Terms(&[
                ("C/N", "Carrier-to-noise ratio: the signal's power against the noise's, in dB, in a stated bandwidth (here 27 MHz, the EBU's reference)."),
                ("FM threshold", "The C/N (about 10 dB in the receiver's filter) below which an FM receiver stops giving a clean picture: the noise spins the signal round and the discriminator clicks."),
                ("Deviation", "How far the carrier's frequency swings for the signal's full range."),
                ("Energy dispersal", "A slow triangle (at the frame rate) added to the carrier's frequency, so that its power spreads over a wider band and does not disturb ground links; the receiver's clamp takes it out."),
                ("Pre-emphasis", "The high frequencies boosted before modulation and cut after demodulation, so the receiver's noise, strongest at high frequencies in FM, is cut with them."),
                ("Transponder", "The satellite's channel: an input filter (IMUX), a travelling-wave tube amplifier (TWTA), the transmitter back down."),
                ("LNB", "Low-noise block converter: at the dish's focus, it amplifies the signal and shifts it down (about 1 GHz) for the cable to the receiver."),
            ])],
        },
    ],
    groups: &[],
    settings: &[
        Setting {
            key: "audio_mode",
            does: "The sound subcarriers.",
            about: "",
            choices: &[
                ("Mono 6.80 MHz", "One sound at 6.80 MHz (the US C band)."),
                ("Stereo 7.02/7.20 MHz (Wegener)", "Left at 7.02 MHz, right at 7.20 MHz."),
                ("Mono 6.20 MHz", "One sound at 6.20 MHz (US)."),
                ("Mono 6.50 MHz", "6.50 MHz (Astra's main sound)."),
                ("Mono 6.60 MHz", "6.60 MHz (Eutelsat I and II, Intelsat VA)."),
                ("Mono 6.65 MHz", "6.65 MHz (the commonest in Europe)."),
            ],
            figs: &[],
        },
        Setting { key: "preemph", does: "The CCIR 405 video pre-emphasis at the uplink and its de-emphasis in the receiver. Off, at neither end: the whole picture deviates the set amount (with it, the brightness deviates 3.2 to 3.5 times less and the colour about 1.4 times more), and the FM noise, strongest at high frequencies, is no longer cut back.", about: "", choices: &[], figs: &[(Fig::Plot(&SAT_EMPH), "The CCIR 405 pre-emphasis network's gain: 0 dB at its cross-over frequency (0.76 MHz for 525 lines, 1.51 MHz for 625), 10 or 11 dB down at low frequencies, about 3 dB up at the top.")] },
        Setting {
            key: "audio_emph",
            does: "The sound's pre-emphasis (and the receiver's de-emphasis, the same).",
            about: "",
            choices: &[("75 µs", "The time constant of US FM and TV sound."), ("CCITT J.17", "The CCITT's network for sound programme circuits."), ("50 µs", "The time constant of European FM sound.")],
            figs: &[],
        },
        Setting { key: "dev_mhz", does: "The video deviation, in MHz peak to peak for 1 V at the pre-emphasis's cross-over frequency (as CCIR 405 states it): more, a cleaner picture above the threshold but a wider carrier (clipped by narrow filters, an earlier threshold).", about: "", choices: &[], figs: &[] },
        Setting { key: "disp_mhz", does: "The energy dispersal triangle's swing, in MHz peak to peak (0: none).", about: "", choices: &[], figs: &[(Fig::Plot(&SAT_DISP), "The dispersal with the settings now, over two frames: lowest at each frame's start.")] },
        Setting { key: "sub_mhz", does: "How strong each sound subcarrier is, as the main carrier's deviation it causes (MHz peak to peak): stronger, less hiss in the sound.", about: "", choices: &[], figs: &[] },
        Setting { key: "sub_dev_khz", does: "Each subcarrier's own deviation for full-scale sound, in kHz (the receiver's sound channel is ±70 kHz wide).", about: "", choices: &[], figs: &[] },
        Setting { key: "aud_drive_db", does: "The sound driven into the subcarriers hotter or softer than nominal, in dB: hot, over-deviation (distortion in the receiver's channel filter, crosstalk into the other stereo carrier); soft, more hiss.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "tp_bw",
            does: "The transponder's input filter (IMUX): its width.",
            about: "",
            choices: &[
                ("27 MHz", "A narrow transponder: the carrier's widest swings clipped."),
                ("30 MHz", "30 MHz wide."),
                ("33 MHz", "33 MHz wide."),
                ("36 MHz", "The common width: one TV carrier passes nearly whole."),
                ("26 MHz (Astra)", "Astra's transponders: the narrowest."),
            ],
            figs: &[],
        },
        Setting { key: "twta_ampm", does: "The travelling-wave tube's AM-to-PM conversion, in degrees per dB (0: no TWTA). The filter turns the carrier's swings near its edges into ripples of its strength, which the tube turns into phase: picture distortion like differential gain and phase; small in a 36 MHz transponder, more in a narrow one with a high deviation.", about: "", choices: &[], figs: &[] },
        Setting { key: "intf_db", does: "An interfering carrier (the other polarisation, or the next transponder): another FM TV signal carrying another programme, its level against ours in dB (−100: off).", about: "", choices: &[], figs: &[] },
        Setting { key: "intf_mhz", does: "Its frequency offset, in MHz.", about: "", choices: &[], figs: &[] },
        Setting { key: "cnr27_db", does: "The clear-sky carrier-to-noise ratio, in dB in 27 MHz: about 10 dB in the receiver's filter is the threshold.", about: "", choices: &[], figs: &[] },
        Setting { key: "rain_db", does: "Rain fade: the deepest the rain weakens the signal, in dB (0: no rain). Rain also adds noise of its own: on Ku band a 3 dB fade costs about 5.8 dB of C/N.", about: "", choices: &[], figs: &[] },
        Setting { key: "rain_s", does: "How slowly the rain comes and goes, in seconds.", about: "", choices: &[], figs: &[] },
        Setting { key: "scint_db", does: "Scintillation: fast fading (about 0.3 s), in dB rms.", about: "", choices: &[], figs: &[] },
        Setting { key: "ti_db", does: "Terrestrial microwave interference: a steady carrier from a ground link (the C band shares its frequencies with them), its level in dB (−100: off): herringbone beat patterns, an earlier threshold.", about: "", choices: &[], figs: &[] },
        Setting { key: "ti_mhz", does: "Its offset from our carrier, in MHz.", about: "", choices: &[], figs: &[] },
        Setting { key: "imp_rate", does: "Impulse interference (radar, car ignition): bursts a second: black and white dashes, clicks in the sound.", about: "", choices: &[], figs: &[] },
        Setting { key: "imp_db", does: "Their level against the carrier, in dB (in 27 MHz).", about: "", choices: &[], figs: &[] },
        Setting {
            key: "lnb_band",
            does: "The LNB's band.",
            about: "",
            choices: &[
                ("Ku band (LO below the signal)", "Its oscillator (9.75 or 10.6 GHz) below the signal: the spectrum comes out as it went."),
                ("C band (LO above: spectrum inverted)", "Its oscillator (5.15 GHz) above the signal (3.7 to 4.2 GHz): the spectrum comes out mirrored, and the receiver must be set for it (Receiver video polarity)."),
            ],
            figs: &[],
        },
        Setting { key: "wind_db", does: "The dish swaying in the wind: how deep the signal dips, in dB.", about: "", choices: &[], figs: &[] },
        Setting { key: "wind_hz", does: "How fast it sways.", about: "", choices: &[], figs: &[] },
        Setting { key: "lnb_pn_dbc", does: "The LNB oscillator's phase noise at 10 kHz, in dBc/Hz (−100: none): a free-running oscillator's wander, as noise in the picture.", about: "", choices: &[], figs: &[] },
        Setting { key: "lnb_off_mhz", does: "The LNB's frequency error or the receiver's mistuning, in MHz: the carrier runs into one side of the receiver's filter: sparklies and tearing on one polarity (whites or blacks), an earlier threshold.", about: "", choices: &[], figs: &[] },
        Setting { key: "lnb_drift_mhz", does: "A slow wander of the LNB's frequency as it warms and cools, up to this much (over about two minutes).", about: "", choices: &[], figs: &[] },
        Setting {
            key: "rx_bw",
            does: "The receiver's IF filter. Narrower lets in less noise (18 MHz has 1.8 dB more C/N than 27) but clips the carrier's widest swings (saturated colours: sparklies, torn edges).",
            about: "",
            choices: &[
                ("18 MHz", "Narrow: a lower threshold on grey parts, saturated colours clipped."),
                ("22 MHz", "22 MHz."),
                ("27 MHz", "The reference width."),
                ("30 MHz", "30 MHz."),
                ("36 MHz", "As wide as the transponder: nothing clipped, 1.2 dB less C/N than 27 MHz."),
            ],
            figs: &[],
        },
        Setting {
            key: "vid_pol",
            does: "The receiver's video polarity: on real receivers its C / Ku band switch, which must match the LNB.",
            about: "",
            choices: &[("Ku band (normal)", "For a Ku-band LNB."), ("C band (inverted)", "For a C-band LNB. Set wrong: a negative picture whose whites read as sync.")],
            figs: &[],
        },
        Setting {
            key: "os",
            does: "How finely the radio signal is simulated, in times the video sample rate.",
            about: "",
            choices: &[
                ("Auto", "The least that holds the filters (32.2 MHz on 525 lines, 35.5 MHz on 625 at the defaults)."),
                ("2×", "Twice."),
                ("2.25×", "2.25 times."),
                ("2.5×", "2.5 times."),
                ("3×", "Three times: the deepest threshold a little closer to a real receiver's."),
                ("4×", "Four times: closer still, at more cost."),
            ],
            figs: &[],
        },
        Setting { key: "clamp_lines", does: "The receiver's back-porch clamp, its time constant in lines: a hard clamp (small) removes the dispersal triangle; a weak one leaves a 30 or 25 Hz flicker.", about: "", choices: &[], figs: &[] },
        Setting { key: "mute_db", does: "The sound mutes when the receiver's estimate of its C/N falls below this, in dB.", about: "", choices: &[], figs: &[] },
    ],
    also: &[],
    jacks: &[
        ("in:video", "The composite signal sent up."),
        ("in:audio_l", "Sound for the subcarriers, left (mono: both)."),
        ("in:audio_r", "Right."),
        ("out:video", "The receiver's composite out."),
        ("out:audio_l", "The receiver's sound, left."),
        ("out:audio_r", "Right."),
    ],
    outro: &[],
};

static SAT_CHAIN: Chain = Chain {
    boxes: &["Picture + sound subcarriers", "Pre-emphasis", "FM modulator", "Transponder", "Rain, noise, interference", "Dish and LNB", "IF filter", "FM discriminator", "De-emphasis, clamp"],
    words: &["", "", "", "", "", "", "", ""],
    lit: usize::MAX,
    back: &[],
};

/// The sound subcarriers of each Sound subcarriers choice (MHz): `satellite::AUDIO_SUBS`.
const SAT_SUBS: [&[f32]; 6] = [&[6.80], &[7.02, 7.20], &[6.20], &[6.50], &[6.60], &[6.65]];
fn sat_pic(x: f32, _: &ParamSet) -> f32 {
    if x <= 4.2 {
        1.0
    } else {
        f32::NAN
    }
}
fn sat_snd(x: f32, ps: &ParamSet) -> f32 {
    let subs = SAT_SUBS[(ps.get("audio_mode").round() as usize).min(5)];
    subs.iter().map(|&c| bump(x, c, 0.04, 0.45)).sum()
}
static SAT_BASEBAND: Plot = Plot {
    curves: &[Curve { name: "Picture", f: sat_pic }, Curve { name: "Sound", f: sat_snd }],
    x: (0.0, 8.0),
    y: (0.0, 1.1),
    log_x: false,
    x_name: "MHz",
    y_name: "",
    x_marks: &[(0.0, "0"), (2.0, "2"), (4.2, "4.2"), (6.0, "6"), (7.0, "7"), (8.0, "8")],
    y_marks: &[(0.0, "")],
    apart: false,
    stack: false,
    h: 120.0,
};

/// CCIR 405's network in dB at f MHz: `satellite::ccir405` (A, B, C per scan).
fn ccir405_db(f: f32, a: f32, b: f32, c: f32) -> f32 {
    10.0 * ((1.0 + c * f * f) / (1.0 + b * f * f)).log10() - a
}
fn emph525(f: f32, _: &ParamSet) -> f32 {
    ccir405_db(f, 10.0, 1.306, 28.58)
}
fn emph625(f: f32, _: &ParamSet) -> f32 {
    ccir405_db(f, 11.0, 0.4083, 10.21)
}
static SAT_EMPH: Plot = Plot {
    curves: &[Curve { name: "525 lines", f: emph525 }, Curve { name: "625 lines", f: emph625 }],
    x: (0.01, 6.0),
    y: (-12.0, 4.0),
    log_x: true,
    x_name: "MHz",
    y_name: "dB",
    x_marks: &[(0.01, "0.01"), (0.1, "0.1"), (1.0, "1"), (6.0, "6")],
    y_marks: &[(-10.0, "−10"), (0.0, "0"), (3.0, "+3")],
    apart: false,
    stack: false,
    h: 140.0,
};

/// The dispersal triangle over two frames: lowest at a frame's start.
fn sat_disp(x: f32, ps: &ParamSet) -> f32 {
    let d = ps.get("disp_mhz");
    0.5 * d * (1.0 - 4.0 * ((x.rem_euclid(1.0)) - 0.5).abs())
}
static SAT_DISP: Plot = Plot {
    curves: &[Curve { name: "Carrier offset", f: sat_disp }],
    x: (0.0, 2.0),
    y: (-2.2, 2.2),
    log_x: false,
    x_name: "frames",
    y_name: "MHz",
    x_marks: &[(0.0, "0"), (1.0, "1"), (2.0, "2")],
    y_marks: &[(-2.0, "−2"), (0.0, "0"), (2.0, "+2")],
    apart: false,
    stack: false,
    h: 110.0,
};

// ---------------------------------------------------------------------------
// Cable TV plant (CATV)
// ---------------------------------------------------------------------------

pub static CATV: Page = Page {
    tagline: "A cable TV system as one subscriber's channel sees it: the headend's modulator and scrambler, a cascade of amplifiers with their noise and beats, the cable's tilt and echoes, and the set-top box that tunes and descrambles.",
    intro: &[
        Section {
            id: "overview",
            head: "What it does",
            body: &[
                B::P("Cable television carried dozens of analog channels down one coaxial cable, each a broadcast-style TV signal on a frequency of its own. At the **headend** each programme is put on its carrier (and, for pay channels, scrambled); the signal then runs through a chain of **amplifiers** (a trunk and feeder line of up to dozens of them, each making up the loss of the cable before it) to the subscriber's tap, where a **set-top converter** tunes the channel, descrambles it if the subscriber pays, and hands it on."),
                B::P("Every amplifier adds a little noise, and because each carries all the channels at once, its slight nonlinearity mixes them into faint **beats** that fall onto every channel. The module is one channel through such a system: its picture and sound over the cable, the noise and the beats computed from the amplifiers' level, their number and the channel lineup, and drawn into the signal. Its face shows the figures at the tap against the FCC's limits, the operating window and the channel as a spectrum analyser shows it."),
                B::Fig(Fig::Chain(&CATV_CHAIN), "One channel through the cable system."),
                B::P("Sound patched into Audio L / R in replaces the programme sound riding with the video (one alone feeds both sides; Audio mono in feeds the sides left unpatched); the sound comes out of Audio L / R out and Audio mono out ((L + R) / 2) after the cable, at the video rate."),
            ],
        },
        Section {
            id: "terms",
            head: "Words",
            body: &[B::Terms(&[
                ("Headend", "The cable company's site where the channels are received, put on their carriers and combined onto the cable."),
                ("Cascade", "The amplifiers one after another along the cable, each making up the loss of the span before it: their noise and distortion add up."),
                ("dBmV", "The cable industry's signal level: decibels above 1 millivolt across 75 Ω."),
                ("CTB", "Composite triple beat: products of every three carriers (f1 + f2 − f3) piling up close to each vision carrier: slowly moving horizontal bands."),
                ("CSO", "Composite second order: products of every two carriers piling up 1.25 MHz either side of the carriers (on 6 MHz plans): fine diagonal lines."),
                ("XMOD", "Cross-modulation: the other channels' modulation (mostly their sync pulses) printed onto ours by the amplifiers' gain compression: a faint moving bar."),
                ("Channel plan", "How the carriers are spaced. On a plan locked to a comb (IRC, HRC) the beats fall exactly on the carriers, where they do not show."),
            ])],
        },
    ],
    groups: &[],
    settings: &[
        Setting {
            key: "scramble",
            does: "How the headend scrambles the channel (a pay channel).",
            about: "",
            choices: &[
                ("Off", "No scrambling."),
                ("Gated sync −6 dB", "During every line's horizontal blanking (where the sync is) the carrier is cut by 6 dB: the sync tips sit at a grey level and an ordinary TV cannot lock (the picture tears). The descrambler finds the timing in a tag on the sound carrier."),
                ("Gated sync −10 dB", "The same, by 10 dB."),
                ("Gated sync 6/10 dB", "By 6 or 10 dB, chosen field by field."),
                ("SSAVI", "Zenith's system: the picture lines' sync pulses removed and keyed fields inverted; the vertical interval keeps its sync."),
            ],
            figs: &[],
        },
        Setting {
            key: "invert",
            does: "Video inversion (with a scrambler, or alone).",
            about: "",
            choices: &[
                ("Off", "None."),
                ("Per field (keyed)", "Whole fields inverted around mid grey by a pseudo-random key (the burst is not: the inverted parts also show complementary hues)."),
                ("Per line (keyed)", "Lines inverted by the key."),
            ],
            figs: &[],
        },
        Setting { key: "depth_pct", does: "The vision carrier's modulation depth, in % (87.5 nominal: the sync tip at full carrier, white at 12.5 %).", about: "", choices: &[], figs: &[] },
        Setting {
            key: "sound",
            does: "The headend's sound modulator.",
            about: "",
            choices: &[("Auto (BTSC stereo on M)", "BTSC stereo on NTSC-M and PAL-M, mono FM on the other standards (AM on SECAM-L)."), ("Mono", "Mono.")],
            figs: &[],
        },
        Setting { key: "snd_db", does: "The sound carrier's level against the vision carrier, in dB (it also carries the scrambler's tag).", about: "", choices: &[], figs: &[] },
        Setting { key: "cnr_he_db", does: "The headend modulator's own carrier-to-noise ratio, in dB: the best C/N the channel can have, whatever the plant (the headend's noise and the amplifiers' add up in power).", about: "", choices: &[], figs: &[] },
        Setting { key: "amps", does: "Amplifiers in the cascade between the headend and the tap: each doubling of their number costs 3 dB of the amplifiers' C/N, 6 dB of CTB and XMOD and 4.5 dB of CSO.", about: "", choices: &[], figs: &[] },
        Setting { key: "out_dbmv", does: "Each amplifier's output level per channel, in dBmV: higher, less of the amplifiers' noise (their C/N up 1 dB a dB, the total held below the headend's own) but more beats (CTB and XMOD up 2 dB a dB, CSO 1 dB): the operating window between them.", about: "", choices: &[], figs: &[(Fig::Plot(&CATV_WINDOW), "The operating window for the settings now, by the module's own figures (NTSC-M): the C/N rises with the amplifiers' level until the headend's own noise (Headend modulator CNR) holds it, the beats' distance falls. The FCC's limits: C/N 43 dB, the beats 51 dB.")] },
        Setting { key: "amp_gain_db", does: "Each amplifier's gain, equal to the loss of the cable span before it, in dB: longer spans, a weaker signal into each amplifier, less C/N.", about: "", choices: &[], figs: &[] },
        Setting { key: "nf_db", does: "Each amplifier's noise figure, in dB: the noise it adds.", about: "", choices: &[], figs: &[] },
        Setting { key: "tilt_db", does: "The cable's slope across the channel, in dB: the channel's upper end (its colour and sound side) raised or lowered against its carrier.", about: "", choices: &[], figs: &[] },
        Setting { key: "refl1_ns", does: "A micro-reflection (an echo from a poorly matched tap or connector): its delay, in ns. Short ones soften or ring; long ones make a ghost.", about: "", choices: &[], figs: &[] },
        Setting { key: "refl1_dbc", does: "Its level against the signal, in dBc (−80: off).", about: "", choices: &[], figs: &[] },
        Setting { key: "refl2_ns", does: "A second micro-reflection: its delay.", about: "", choices: &[], figs: &[] },
        Setting { key: "refl2_dbc", does: "Its level (−80: off).", about: "", choices: &[], figs: &[] },
        Setting { key: "rf_mhz", does: "The channel's frequency, in MHz: it sets the echoes' carrier phase (how their ghosts look).", about: "", choices: &[], figs: &[] },
        Setting { key: "channels", does: "How many channels the cable carries: the beats grow with them (CTB and XMOD by 20 log of the count, CSO by 10 log).", about: "", choices: &[], figs: &[] },
        Setting {
            key: "plan",
            does: "The channel plan (see *Words*).",
            about: "",
            choices: &[
                ("STD (standard)", "The broadcast frequencies: CTB falls near the carrier and drifts (moving bands), CSO at ±1.25 MHz (fine diagonal lines)."),
                ("IRC (incrementally related)", "The carriers locked to a comb: CTB lands on the carrier (unseen), CSO exactly at ±1.25 MHz (a still pattern)."),
                ("HRC (harmonically related)", "The carriers on exact multiples of 6 MHz: CTB and CSO both land on the carrier (unseen)."),
            ],
            figs: &[],
        },
        Setting { key: "ctb_ref_dbc", does: "One amplifier's CTB at 44 dBmV with 77 channels, in dBc: its rating (time-averaged, with modulated carriers).", about: "", choices: &[], figs: &[] },
        Setting { key: "cso_ref_dbc", does: "Its CSO, rated the same way.", about: "", choices: &[], figs: &[] },
        Setting { key: "xmod_ref_db", does: "Its cross-modulation, rated the same way.", about: "", choices: &[], figs: &[] },
        Setting { key: "xmod_drift", does: "How fast the other channel's sync, printed onto ours by cross-modulation, drifts through the picture, in lines a second.", about: "", choices: &[], figs: &[] },
        Setting { key: "beat_drift_hz", does: "How far the beats' frequencies wander, in Hz (the carriers' tolerances): the bands they make move with them.", about: "", choices: &[], figs: &[] },
        Setting { key: "hum_pct", does: "Hum from each amplifier that passes the cable's power on, in % peak to peak, times their number: slow dark and bright bars.", about: "", choices: &[], figs: &[] },
        Setting { key: "ingress_n", does: "Ingress: off-air or shortwave carriers leaking into the cable, how many: beat patterns.", about: "", choices: &[], figs: &[] },
        Setting { key: "ingress_dbc", does: "Their level each, in dBc.", about: "", choices: &[], figs: &[] },
        Setting { key: "descrambler", does: "The set-top's descrambler is authorised (the subscriber pays): it restores the sync and inverts back. Off: the scrambled picture as the TV's own sync separator makes of it (tearing, rolling, inverted fields).", about: "", choices: &[], figs: &[] },
        Setting { key: "desc_skew_ns", does: "The descrambler's timing error, in ns: the sync it restores off against the picture.", about: "", choices: &[], figs: &[] },
        Setting { key: "tune_khz", does: "The converter's fine-tuning error, in kHz (+: the signal moves up the IF curve).", about: "", choices: &[], figs: &[] },
        Setting { key: "pn_deg", does: "The converter oscillator's phase noise, in degrees rms: a shimmer in the picture, the hue flickering.", about: "", choices: &[], figs: &[] },
        Setting { key: "pn_bw_khz", does: "How fast that phase noise moves (its bandwidth), in kHz.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "detector",
            does: "The converter's vision detector.",
            about: "",
            choices: &[("Envelope (diode)", "A diode: its distortion grows when mistuned."), ("Synchronous (PLL)", "A phase-locked detector: it catches the whole ±500 kHz of fine-tuning error.")],
            figs: &[],
        },
        Setting {
            key: "sound_if",
            does: "How the converter takes the sound.",
            about: "",
            choices: &[
                ("Intercarrier", "As the beat between the vision and sound carriers: the picture's line-rate buzz gets into it (more when mistuned, and with the envelope detector)."),
                ("Quasi-split (QSS)", "Through a separate sound IF: no line-rate whine."),
            ],
            figs: &[],
        },
        Setting {
            key: "agc",
            does: "How the converter sets its gain.",
            about: "",
            choices: &[
                ("Peak (sync tip)", "From the sync tips."),
                ("Keyed (back porch)", "From the back porch: it works on SSAVI's lines without sync."),
                ("Off (fixed gain)", "A fixed gain."),
            ],
            figs: &[],
        },
        Setting { key: "agc_attack_ms", does: "The AGC's attack: how fast it takes the gain down, in ms.", about: "", choices: &[], figs: &[] },
        Setting { key: "agc_release_ms", does: "Its release: how fast it lets the gain back up, in ms.", about: "", choices: &[], figs: &[] },
    ],
    also: &[],
    jacks: &[
        ("in:video", "The programme (composite) for the channel."),
        ("in:audio_l", "Sound for the channel, left."),
        ("in:audio_r", "Right."),
        ("in:audio_m", "Mono: the sides left unpatched."),
        ("out:video", "The composite out of the set-top."),
        ("out:audio_l", "The sound out, left."),
        ("out:audio_r", "Right."),
        ("out:audio_m", "Mono: (L + R) / 2."),
    ],
    outro: &[],
};

static CATV_CHAIN: Chain = Chain {
    boxes: &["Composite + sound", "Headend: modulator, scrambler", "Amplifiers: noise, beats", "Cable: tilt, echoes, ingress", "Set-top: tuner, detector", "Descrambler", "Composite + sound out"],
    words: &["", "", "", "", "", ""],
    lit: usize::MAX,
    back: &[],
};

/// NTSC-M, for the figures that need a standard.
fn ntsc_m() -> &'static Standard {
    static S: OnceLock<Standard> = OnceLock::new();
    S.get_or_init(|| Standard::new(System::NtscM))
}
fn catv_cn(x: f32, ps: &ParamSet) -> f32 {
    catv::figures_at(ps, ntsc_m(), x as f64).cnr as f32
}
fn catv_ctb(x: f32, ps: &ParamSet) -> f32 {
    -catv::figures_at(ps, ntsc_m(), x as f64).ctb as f32
}
fn catv_cso(x: f32, ps: &ParamSet) -> f32 {
    -catv::figures_at(ps, ntsc_m(), x as f64).cso as f32
}
static CATV_WINDOW: Plot = Plot {
    curves: &[Curve { name: "C/N", f: catv_cn }, Curve { name: "C/CTB", f: catv_ctb }, Curve { name: "C/CSO", f: catv_cso }],
    x: (24.0, 54.0),
    y: (30.0, 100.0),
    log_x: false,
    x_name: "amplifier output (dBmV)",
    y_name: "dB",
    x_marks: &[(24.0, "24"), (34.0, "34"), (44.0, "44"), (54.0, "54")],
    y_marks: &[(43.0, "43"), (51.0, "51"), (80.0, "80")],
    apart: false,
    stack: false,
    h: 180.0,
};
