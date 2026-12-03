//! (v0.8.163) The signal-chain devices' help pages: Proc amp, Line, Coax cable, and the four
//! archived single-impairment devices (AC coupling, Mains hum, Group delay, Amplifier
//! nonlinearity). Written from the stages' code (`ntsc_stages`: `tbc.rs` `ProcAmp`, `basic.rs`,
//! `cable.rs`) and README *Coax cable*.

use super::{Curve, Fig, Page, Plot, Section, Setting, B};
use ntsc_core::stage::ParamSet;

static VIDEO_JACKS: &[(&str, &str)] = &[("in:video", "The composite signal (or any signal) going in."), ("out:video", "It after the device.")];

// ---------------------------------------------------------------------------
// Proc amp
// ---------------------------------------------------------------------------

pub static PROCAMP: Page = Page {
    tagline: "A studio processing amplifier: adjusts a composite signal's brightness, black level, colour and hue, its sync and burst, clips it, and can regenerate clean sync and burst.",
    intro: &[Section {
        id: "overview",
        head: "What it does",
        body: &[
            B::P("A **proc amp** sits in every studio's video path to put a signal right before it goes on: its picture too dark or too bright, its colour too weak or off in hue, its sync or burst the wrong size or damaged by a tape. It works on the composite waveform itself: it finds each line's sync and back porch (blanking, its reference for black), measures the colour burst (and on PAL the V switch from the burst's swing), then sets the picture's gain around blanking, the black level, the colour's gain and hue against the burst, the sizes of sync and burst, clips whites and blacks, and can replace the sync and burst with clean new ones. With every control at its middle it changes nothing. It runs a frame late (it looks a line ahead)."),
        ],
    }],
    groups: &[],
    settings: &[
        Setting { key: "gain", does: "The picture's gain, around the blanking level: below 1 darker and flatter, above 1 brighter and more contrasty (the sync is not touched).", about: "", choices: &[], figs: &[] },
        Setting { key: "black", does: "Moves the black level up or down, in IRE (the pedestal).", about: "", choices: &[], figs: &[] },
        Setting { key: "chroma", does: "The colour's gain (the subcarrier's size): 0 black and white, 1 as it came, more vivid above.", about: "", choices: &[], figs: &[] },
        Setting { key: "hue", does: "Turns the colours against the burst, in degrees (PAL: turned the right way on both lines, a true hue turn).", about: "", choices: &[], figs: &[] },
        Setting { key: "sync", does: "The sync pulses' size: small sync makes a TV lose lock; large sync eats into the picture's range.", about: "", choices: &[], figs: &[] },
        Setting { key: "burst", does: "The colour burst's size: a TV's ACC sets the colour's strength from it, so a large burst gives weak colour and a small one strong colour (or none, under its killer).", about: "", choices: &[], figs: &[] },
        Setting { key: "white_clip", does: "Clips the picture above this level, in IRE (150: off).", about: "", choices: &[], figs: &[] },
        Setting { key: "black_clip", does: "Clips the picture below this level, in IRE (−50: off; at 0 nothing goes below blanking, the sync excepted).", about: "", choices: &[], figs: &[] },
        Setting {
            key: "regen",
            does: "Replaces the signal's own sync and burst with clean ones at the times and phase it measured (repairing a tape's bent or noisy sync).",
            about: "",
            choices: &[("Off", "The signal's own sync and burst (resized)."), ("Sync", "New sync pulses: clean edges, the standard's shape."), ("Sync + burst", "New sync and a clean burst at the measured phase.")],
            figs: &[],
        },
    ],
    also: &[],
    jacks: VIDEO_JACKS,
    outro: &[],
};

// ---------------------------------------------------------------------------
// Line
// ---------------------------------------------------------------------------

pub static BASIC: Page = Page {
    tagline: "A simple line between two pieces of equipment: its gain and DC level, noise, limited bandwidth and a ghost.",
    intro: &[Section {
        id: "overview",
        head: "What it does",
        body: &[
            B::P("The everyday faults of a video connection in one module: a level too high or low, a DC shift, hiss (white noise: snow on the picture), a limited bandwidth (a long or poor cable, an RC low-pass: the picture softens and the colour weakens) and a **ghost**: a faint copy of the picture a little to the right, from a reflection on a mismatched line or an aerial's second path."),
            B::Fig(Fig::Plot(&LINE_PLOT), "A thin bright line through the module with the settings now: the bandwidth spreads it, the ghost repeats it Ghost delay later (negative: inverted)."),
        ],
    }],
    groups: &[],
    settings: &[
        Setting { key: "gain", does: "The signal's gain (all of it, sync included).", about: "", choices: &[], figs: &[] },
        Setting { key: "dc", does: "Adds a DC offset, in volts: the whole signal moves up or down.", about: "", choices: &[], figs: &[] },
        Setting { key: "noise", does: "White noise added, in volts rms: snow.", about: "", choices: &[], figs: &[] },
        Setting { key: "bw", does: "A one-pole RC low-pass at this frequency, in MHz (0: off): 3 MHz softens a little, 1 MHz smears the picture and kills most of the colour.", about: "", choices: &[], figs: &[] },
        Setting { key: "ghost_amp", does: "The ghost's strength against the signal (negative: an inverted ghost, as from a short circuit rather than an open end).", about: "", choices: &[], figs: &[] },
        Setting { key: "ghost_us", does: "How much later the ghost comes, in µs (1 µs is about a 52nd of the picture's width).", about: "", choices: &[], figs: &[] },
    ],
    also: &[],
    jacks: VIDEO_JACKS,
    outro: &[],
};

/// A 0.2 µs pulse at 2 µs through the line: the RC (one pole at `bw`), then the ghost.
fn line_resp(t: f32, ps: &ParamSet) -> f32 {
    let bw = ps.get("bw");
    let pulse = |t: f32| -> f32 {
        let (t0, t1) = (2.0f32, 2.2f32);
        if bw <= 0.0 {
            return if (t0..t1).contains(&t) { 1.0 } else { 0.0 };
        }
        let tau = 1.0 / (std::f32::consts::TAU * bw);
        let step = |t: f32| if t <= 0.0 { 0.0 } else { 1.0 - (-t / tau).exp() };
        step(t - t0) - step(t - t1)
    };
    let (a, d) = (ps.get("ghost_amp"), ps.get("ghost_us"));
    ps.get("gain") * (pulse(t) + a * pulse(t - d))
}
static LINE_PLOT: Plot = Plot {
    curves: &[Curve { name: "Out", f: line_resp }],
    x: (0.0, 13.0),
    y: (-0.7, 1.4),
    log_x: false,
    x_name: "µs",
    y_name: "",
    x_marks: &[(0.0, "0"), (2.0, "2"), (4.0, "4"), (6.0, "6"), (8.0, "8"), (10.0, "10"), (12.0, "12")],
    y_marks: &[(0.0, "0"), (1.0, "1")],
    apart: false,
    stack: false,
    h: 100.0,
};

// ---------------------------------------------------------------------------
// Coax cable
// ---------------------------------------------------------------------------

pub static COAX: Page = Page {
    tagline: "A run of coaxial video cable, from its manufacturer's data: the loss of the highs with length, the travel time, the echoes of badly matched ends, the equaliser that makes up for it, a ground loop's buzz.",
    intro: &[
        Section {
            id: "overview",
            head: "What it does",
            body: &[
                B::P("Video travels through **coaxial cable**: a centre wire inside a shield, which keeps a fixed impedance (75 Ω for video) along its length. A cable loses more of the high frequencies the longer it is (the skin effect), so a long run softens the picture and weakens the colour; the signal takes time to travel (about 4 ns a metre); and where the ends do not match the cable's impedance, part of the signal bounces back and forth, arriving again later as echoes (ghosts). Studios put a **cable equaliser** at the end of a long run, set for its length, to boost the highs back. The module is one such run, built from the manufacturers' attenuation tables through the transmission-line equations."),
                B::P("Its figures (the loss at chosen frequencies, the travel time, the echoes, the equaliser's state, the buzz) are shown under *Figures now* at the top of this page."),
            ],
        },
        Section {
            id: "terms",
            head: "Words",
            body: &[B::Terms(&[
                ("Impedance", "The ratio of voltage to current a cable carries a signal with, set by its geometry: 75 Ω for video. An end of the same impedance takes the signal in without reflection."),
                ("Return loss", "How well an output matches 75 Ω: the higher, the less it reflects (35 dB: a reflection of 2 %, 20 dB: 10 %)."),
                ("Ground loop", "When two pieces of equipment are earthed at different points, a current flows through the cable's shield between them: its voltage drop adds the mains' buzz (hum bars) to the picture."),
            ])],
        },
    ],
    groups: &[],
    settings: &[
        Setting {
            key: "type",
            does: "The cable, each from its maker's data sheet (Belden).",
            about: "",
            choices: &[
                ("RG-59 precision video (copper, foam)", "The studio's standard video cable (1505A): low loss."),
                ("RG-6 CATV (copper-clad steel, foam)", "Cable-TV drop cable (1189A): thicker but with a steel centre, lossier than copper at video frequencies."),
                ("RG-58 (50 Ω)", "Laboratory and radio cable (8240): the wrong impedance for video, so every end reflects."),
                ("RG-179 thin (copper-clad steel, PTFE)", "Thin, flexible (83264): high loss, slow to settle on long runs."),
                ("RG-59 CCTV (copper-clad steel, semi-foam)", "Cheap security-camera cable (8241): twice a copper RG-59's loss."),
                ("RG-6 precision video (copper, foam)", "Thick studio cable (1694A): the lowest loss here, for long runs."),
            ],
            figs: &[],
        },
        Setting { key: "length", does: "The run's length, in metres (0.1 to 1000): a few metres change little; 100 m of RG-59 softens visibly; 300 m needs an equaliser.", about: "", choices: &[], figs: &[] },
        Setting { key: "eq_m", does: "The equaliser's dial: the length of this cable it makes up for (to 40 dB). Set to the run: the level and the highs come back flat; shorter: still soft; longer: the picture peaks and rings, and the equaliser's amplifier can clip. At the bottom: no equaliser.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "source",
            does: "The output driving the cable.",
            about: "",
            choices: &[
                ("75 Ω studio (return loss 35 dB)", "A studio distribution amplifier's output: matched, echoes barely there."),
                ("75 Ω consumer (return loss 20 dB)", "A home device's output: reflects 10 % of what comes back."),
                ("10 Ω, not back-matched (a low-impedance driver)", "A driver without its 75 Ω series resistor: reflects nearly everything back; with a mismatched far end, the cable rings."),
            ],
            figs: &[],
        },
        Setting {
            key: "term",
            does: "What is at the far end.",
            about: "",
            choices: &[
                ("75 Ω (terminated)", "A proper 75 Ω input: the right level, no echo from this end."),
                ("Open (unterminated loop-through)", "A loop-through left without its terminator: the picture and sync twice their size, and an echo."),
                ("Double (two 75 Ω loads)", "Two terminations: two thirds of the level, and an echo."),
            ],
            figs: &[],
        },
        Setting { key: "hum_ma", does: "A ground loop's current through the shield, in mA rms (as a clamp meter reads it): its buzz adds to the picture (100 mA through 100 m of RG-59: about 0.16 V peak to peak). At the bottom: none (a floating input breaks the loop).", about: "", choices: &[], figs: &[] },
        Setting {
            key: "mains",
            does: "The mains frequency of the ground loop's buzz.",
            about: "",
            choices: &[("Auto (60 Hz for 525, 50 Hz for 625)", "By the standard: 60 Hz with 525 lines, 50 with 625."), ("60 Hz", "The Americas, Japan's west."), ("50 Hz", "Europe and most of the world.")],
            figs: &[],
        },
    ],
    also: &[],
    jacks: VIDEO_JACKS,
    outro: &[],
};

// ---------------------------------------------------------------------------
// AC coupling / tilt
// ---------------------------------------------------------------------------

pub static AC_COUPLING: Page = Page {
    tagline: "A coupling capacitor in the signal path: the picture's DC level is lost, so large bright or dark areas tilt and the level wanders with the picture's content.",
    intro: &[Section {
        id: "overview",
        head: "What it does",
        body: &[
            B::P("Many inputs pass video through a series capacitor, which blocks DC: what comes out is the signal minus its slowly changing average. A field that is mostly white sags back towards the middle across its height (**tilt**), and the black level moves with the picture's average brightness (APL shift) until a clamp puts it back. The module is that capacitor (a first-order high-pass), with an optional slow clamp servo whose loop overshoots and settles: the picture bounces after a sudden change of brightness."),
            B::Fig(Fig::Plot(&AC_PLOT), "A level that jumps from 0 to 1 V through the coupling with the cut-off now: it sags back towards 0."),
            B::Note("Kept for old patches", "This module is no longer offered in the menus (v0.8.136): old patches that use it still load and run unchanged."),
        ],
    }],
    groups: &[("Servo clamp", &[B::P("A slow servo that pulls the back porch back to blanking: a second-order loop, so after a jump in brightness it overshoots and rings before it settles (bounce).")])],
    settings: &[
        Setting { key: "cutoff", does: "The coupling's cut-off (its RC), in Hz: 4.8 Hz tilts a field visibly; below 1 Hz barely; above 100 Hz each line sags.", about: "", choices: &[], figs: &[] },
        Setting { key: "bounce", does: "Adds the slow servo clamp (see the group's text).", about: "", choices: &[], figs: &[] },
        Setting { key: "bounce_hz", does: "The servo loop's natural frequency, in Hz: how fast it bounces.", about: "", choices: &[], figs: &[] },
        Setting { key: "bounce_damp", does: "The loop's damping: low rings long, 1 settles without overshoot.", about: "", choices: &[], figs: &[] },
    ],
    also: &[],
    jacks: VIDEO_JACKS,
    outro: &[],
};

/// A 1 V step at 0 through the coupling (one-pole high-pass at `cutoff`), t in ms.
fn ac_step(t: f32, ps: &ParamSet) -> f32 {
    if t < 0.0 {
        return 0.0;
    }
    let tau = 1000.0 / (std::f32::consts::TAU * ps.get("cutoff").max(1e-3));
    (-t / tau).exp()
}
static AC_PLOT: Plot = Plot {
    curves: &[Curve { name: "Out", f: ac_step }],
    x: (-5.0, 100.0),
    y: (-0.1, 1.1),
    log_x: false,
    x_name: "ms (a field is 16.7 / 20 ms)",
    y_name: "V",
    x_marks: &[(0.0, "0"), (16.7, "16.7"), (33.4, "33.4"), (50.0, "50"), (100.0, "100")],
    y_marks: &[(0.0, "0"), (1.0, "1")],
    apart: false,
    stack: false,
    h: 100.0,
};

// ---------------------------------------------------------------------------
// Mains hum / ground loop
// ---------------------------------------------------------------------------

pub static HUM: Page = Page {
    tagline: "Mains hum on the signal: the slow bars that roll through a picture when equipment shares a bad earth.",
    intro: &[Section {
        id: "overview",
        head: "What it does",
        body: &[
            B::P("A **ground loop** (two pieces of equipment earthed at different points, joined by a video cable) lets the mains' current run through the cable's shield, adding its buzz to the video: broad dark and light bands across the picture (hum bars) that roll slowly when the mains and the field rate are not exactly in step. The hum can also modulate an amplifier's gain. The module adds both."),
            B::Note("Kept for old patches", "This module is no longer offered in the menus (v0.8.136; the Coax cable has a ground loop): old patches that use it still load and run unchanged."),
        ],
    }],
    groups: &[],
    settings: &[
        Setting {
            key: "mains",
            does: "The mains frequency.",
            about: "",
            choices: &[("Auto (60 for 525, 50 for 625)", "By the standard."), ("60 Hz", "60 Hz."), ("50 Hz", "50 Hz.")],
            figs: &[],
        },
        Setting { key: "drift", does: "Puts the mains off its nominal frequency, in Hz. The bars roll through the picture at the difference between the mains and the field rate: on NTSC, 60 Hz against 59.94 fields already rolls them at 0.06 Hz (a bar every 17 s) at 0.", about: "", choices: &[], figs: &[] },
        Setting { key: "level", does: "The hum's level at the mains frequency, in mV.", about: "", choices: &[], figs: &[] },
        Setting { key: "harmonics", does: "How much 2nd and 3rd harmonic it has: a buzz with sharper bars rather than a smooth hum.", about: "", choices: &[], figs: &[] },
        Setting { key: "gain_mod", does: "How much the hum modulates the signal's gain, in %: the picture's contrast swells and shrinks with the bars.", about: "", choices: &[], figs: &[] },
    ],
    also: &[],
    jacks: VIDEO_JACKS,
    outro: &[],
};

// ---------------------------------------------------------------------------
// Group delay
// ---------------------------------------------------------------------------

pub static GROUP_DELAY: Page = Page {
    tagline: "Timing errors between frequencies: the colour arriving earlier or later than the brightness, and the ringing smear of a filter's group-delay distortion.",
    intro: &[Section {
        id: "overview",
        head: "What it does",
        body: &[
            B::P("Every filter delays some frequencies more than others (its **group delay**). In a video chain that shows two ways: the colour, carried at the subcarrier, arriving earlier or later than the brightness (the colour slides off its shapes sideways: a chroma/luma delay error), and edges smearing into a ringing ripple. The module adds a chroma-to-luma delay and an all-pass section, which changes the timing of the frequencies around its centre without changing their levels."),
            B::Note("Kept for old patches", "This module is no longer offered in the menus (v0.8.136): old patches that use it still load and run unchanged."),
        ],
    }],
    groups: &[],
    settings: &[
        Setting { key: "chroma_ns", does: "How much later the colour arrives than the brightness, in ns (negative: earlier): 100 ns moves the colour about 1.4 pixels to the right of its shapes.", about: "", choices: &[], figs: &[] },
        Setting { key: "ap_mhz", does: "The all-pass section's centre frequency, in MHz: the frequencies around it are delayed most.", about: "", choices: &[], figs: &[] },
        Setting { key: "ap_amount", does: "How much of the all-pass is in the path: edges ring before or after themselves.", about: "", choices: &[], figs: &[] },
    ],
    also: &[],
    jacks: VIDEO_JACKS,
    outro: &[],
};

// ---------------------------------------------------------------------------
// Amplifier nonlinearity
// ---------------------------------------------------------------------------

pub static NONLINEAR: Page = Page {
    tagline: "An amplifier that is not quite straight: the colour's strength and hue changing with brightness, clipped whites, crushed blacks and sync.",
    intro: &[Section {
        id: "overview",
        head: "What it does",
        body: &[
            B::P("A perfect amplifier would scale the signal evenly at every level. Real ones bend: their gain depends a little on the level, which makes the colour subcarrier larger or smaller in bright parts (**differential gain**: saturation changing with brightness) and its phase shift with level (**differential phase**: hue changing with brightness, NTSC's \"never twice the same colour\"); and near their limits they flatten the signal: whites clip, blacks and the sync's tips are crushed."),
            B::Note("Kept for old patches", "This module is no longer offered in the menus (v0.8.136): old patches that use it still load and run unchanged."),
        ],
    }],
    groups: &[("Clipping", &[B::P("The amplifier's limits.")])],
    settings: &[
        Setting { key: "dg", does: "Differential gain, in %: how much the colour's size changes from black to white.", about: "", choices: &[], figs: &[] },
        Setting { key: "dp", does: "Differential phase, in degrees: how much the colour's hue turns from black to white.", about: "", choices: &[], figs: &[] },
        Setting { key: "white_clip", does: "The level above which the signal is clipped, in volts.", about: "", choices: &[], figs: &[] },
        Setting { key: "knee", does: "How softly the clip comes in, in volts: a rounded knee rather than a hard flat top.", about: "", choices: &[], figs: &[] },
        Setting { key: "sync_crush", does: "Compresses the sync tips, in %: a smaller sync (a TV may lose lock).", about: "", choices: &[], figs: &[] },
        Setting { key: "black_crush", does: "Compresses the darkest picture levels, in %: shadow detail lost.", about: "", choices: &[], figs: &[] },
    ],
    also: &[],
    jacks: VIDEO_JACKS,
    outro: &[],
};
