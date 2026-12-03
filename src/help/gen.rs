//! (v0.8.162) The Generators' help pages: Sync / ramp generator, Color generator, Oscillator,
//! LFO, ADSR envelope, Noise, Shape, Waveform generator, Polarizer waveform generator, Chemical
//! oscillator, Constant, Phase-locked loop. Written from the modules' code (`gen.rs`,
//! `colorgen.rs`, `adsr.rs`, `digital.rs` `chemical`, `newfreq.rs` `pll`).

use super::{Chain, Curve, Fig, Page, Pic, Pics, Plot, Section, Setting, B};
use ntsc_core::stage::ParamSet;

// ---------------------------------------------------------------------------
// Sync / ramp generator
// ---------------------------------------------------------------------------

pub static SYNCGEN: Page = Page {
    tagline: "The timing of a TV picture as signals: ramps across and down the picture, gates that mark the picture and the blanking, and the sync pulses a TV locks to.",
    intro: &[
        Section {
            id: "overview",
            head: "What it does",
            body: &[
                B::P("A TV picture is drawn line by line, top to bottom, and between the lines and between the fields there are gaps (the **blanking**) that carry timing pulses instead of picture. This module turns that timing into signals you can patch: where the beam is on the line, where it is down the picture, whether it is inside the visible picture, and the pulses that tell a TV when a line or a field starts."),
                B::P("It has no inputs. Everything it makes repeats exactly every frame, locked to the standard the patch runs in, so whatever you build from it stands still on the screen."),
                B::Fig(Fig::Pics(&RAMPS), "The six Ramp shapes as the Ramp output draws them, with the Repeat, Phase and Invert set now (black 0 V, white 1 V)."),
                B::P("The ramps are the raw material of most video-synth patterns: feed one into a Shaper, a Colorizer or a comparator and it becomes stripes, gradients, circles or wipes. The gates switch things on and off at the right moment of the line. **Comp. sync** is the sync a studio sync generator gives: blend it with a picture you generated and a TV locks to the result."),
                B::Fig(Fig::Plot(&LINE_TIMING), "One line of a 525-line picture: the outputs that change along a line. The line starts at the leading edge of its sync pulse (0 µs)."),
            ],
        },
        Section {
            id: "about_sync",
            head: "Sync, blanking and burst",
            body: &[B::Terms(&[
                ("Sync pulse", "A short dip below black at the start of every line (4.7 µs). A TV's sync separator finds these dips and starts a new line on each. Longer pulses in the vertical interval tell it a field starts."),
                ("Blanking", "The stretch around the sync pulse where no picture is sent: the beam is turned off while it flies back. The visible picture is what lies between the blankings (the **active** picture)."),
                ("Burst", "Nine cycles of the colour subcarrier just after the sync pulse, on the blank back porch. A colour TV locks its colour oscillator to it; without it the picture is black and white."),
                ("Field", "A frame is drawn as two fields, each with every other line (interlace). The Field output tells which one is being drawn: 0 for the first, 1 for the second."),
                ("Equalising pulses, serrations", "Narrow and notched pulses around the vertical sync, half a line apart, so both fields' vertical sync look alike to the TV and interlace stays even. Comp. sync has them; the H sync and V sync outputs do not."),
            ])],
        },
    ],
    groups: &[],
    settings: &[
        Setting {
            key: "mode",
            does: "The shape of the **Ramp** output, a value from 0 to 1 that rises across the picture in a chosen direction. The other outputs do not change.",
            about: "",
            choices: &[
                ("H", "Left to right: 0 at the picture's left edge, 1 at its right edge. One ramp per line."),
                ("V", "Top to bottom: 0 at the top line, 1 at the bottom."),
                ("H + V", "Diagonal: the average of the two, 0 at the top left, 1 at the bottom right."),
                ("−(H + V)", "The same diagonal the other way: 1 at the top left, 0 at the bottom right."),
                ("Radial", "The distance from the centre of the picture, measured in square units (a circle stays round on a 4:3 screen): rings."),
                ("Diamond", "The distance from the centre counted along the axes (|x| + |y|): diamonds."),
            ],
            figs: &[],
        },
        Setting {
            key: "rep",
            does: "How many times the ramp repeats over its course: at 4 an H ramp rises from 0 to 1 four times across the picture, a sawtooth of four teeth; at 0.5 it reaches only 0.5. Below 1 the ramp is stretched, above 1 it is repeated.",
            about: "",
            choices: &[],
            figs: &[],
        },
        Setting { key: "phase", does: "Slides the ramp along its course, by this fraction of one repeat. Modulate it with an LFO and the stripes or rings travel.", about: "", choices: &[], figs: &[] },
        Setting { key: "inv", does: "Turns the ramp upside down: 1 − ramp. A rising ramp becomes a falling one; rings that brighten outward darken outward.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "pulses",
            does: "What the **H sync** and **V sync** outputs are.",
            about: "",
            choices: &[
                ("Gates (0 / +1 V)", "Pulses rising from 0 to +1 V during the sync. Use them as triggers: an Oscillator's sync inputs, a Sample & hold, an ADSR, a Sequential switch."),
                ("Sync pulses (below black)", "Pulses falling from 0 V to the standard's sync level (−0.286 V on 525 lines, −0.3 V on 625), as a studio sync generator's pulse outputs. Mixed into a picture they sit below its black, where a TV looks for sync. For a picture a TV must lock to, Comp. sync is still the better choice: it has the equalising pulses and serrations."),
            ],
            figs: &[],
        },
    ],
    also: &[],
    jacks: &[
        ("ramp", "The ramp chosen by the settings: 0 to 1, repeated, shifted, inverted."),
        ("h", "The beam's position across the picture: 0 at the left edge of the visible picture, 1 at its right edge; a little below 0 and above 1 in the blanking either side."),
        ("v", "The position down the picture: 0 at the top line, 1 at the bottom."),
        ("active", "1 inside the visible picture, 0 in the blanking."),
        ("sync", "1 during the sync pulses (every line's, and the vertical interval's), 0 elsewhere."),
        ("field", "0 during the first field of the frame, 1 during the second."),
        ("hsync", "One pulse per line, as a sync separator gives it (see *H / V sync*)."),
        ("vsync", "A pulse during each field's vertical sync interval (see *H / V sync*)."),
        ("burst", "1 while the colour burst would be sent (on the back porch, after each line's sync), 0 elsewhere."),
        ("csync", "Composite sync at video level, as a sync generator gives it: 0 V for blanking and picture, the tips at −0.286 V (525 lines) or −0.3 V (625), with the equalising pulses and serrations of the vertical interval and the standard's edges. Add or blend it with a picture made of these ramps and a TV locks to it."),
    ],
    outro: &[Section {
        id: "tips",
        head: "Good to know",
        body: &[B::List(&[
            "These outputs carry no sync of their own (except Comp. sync and the sync pulses): before a TV, mix Comp. sync in, or go through an Encoder.",
            "The ramps are exact and noise-free, the same every frame. A slow LFO into Phase or Repeat is the quickest way to make them move.",
            "The H and V ramps together give any position on the screen: a Math module computing their distance from a point draws a circle there.",
        ])],
    }],
};

/// The Ramp output's value at picture position (u, v), as `gen.rs` `syncgen_ramp`.
fn ramp_of(mode: usize, u: f32, v: f32, ps: &ParamSet) -> f32 {
    let (h, v) = (u as f64, v as f64);
    let base = match mode {
        0 => h,
        1 => v,
        2 => 0.5 * (h + v),
        3 => 1.0 - 0.5 * (h + v),
        4 => (((h - 0.5) * 4.0 / 3.0).powi(2) + (v - 0.5).powi(2)).sqrt() * 1.2,
        _ => (((h - 0.5) * 4.0 / 3.0).abs() + (v - 0.5).abs()) * 1.2,
    };
    let x = base * ps.get("rep") as f64 + ps.get("phase") as f64;
    let mut r = (x - x.floor()) as f32;
    if ps.on("inv") {
        r = 1.0 - r;
    }
    r
}

fn grey(v: f32) -> [f32; 3] {
    [v, v, v]
}
fn r_h(u: f32, v: f32, ps: &ParamSet) -> [f32; 3] {
    grey(ramp_of(0, u, v, ps))
}
fn r_v(u: f32, v: f32, ps: &ParamSet) -> [f32; 3] {
    grey(ramp_of(1, u, v, ps))
}
fn r_hv(u: f32, v: f32, ps: &ParamSet) -> [f32; 3] {
    grey(ramp_of(2, u, v, ps))
}
fn r_nhv(u: f32, v: f32, ps: &ParamSet) -> [f32; 3] {
    grey(ramp_of(3, u, v, ps))
}
fn r_rad(u: f32, v: f32, ps: &ParamSet) -> [f32; 3] {
    grey(ramp_of(4, u, v, ps))
}
fn r_dia(u: f32, v: f32, ps: &ParamSet) -> [f32; 3] {
    grey(ramp_of(5, u, v, ps))
}

static RAMPS: Pics = Pics {
    pics: &[
        Pic { name: "H", f: r_h, mark: None },
        Pic { name: "V", f: r_v, mark: None },
        Pic { name: "H + V", f: r_hv, mark: None },
        Pic { name: "−(H + V)", f: r_nhv, mark: None },
        Pic { name: "Radial", f: r_rad, mark: None },
        Pic { name: "Diamond", f: r_dia, mark: None },
    ],
    w: 140.0,
    aspect: 4.0 / 3.0,
};

/// 525-line timing (µs from the sync's leading edge): `standard.rs`.
const T_SYNC: f32 = 4.7;
const T_BURST: (f32, f32) = (5.3, 5.3 + 9.0 / 3.579_545);
const T_ACT: (f32, f32) = (9.4, 63.556 - 1.5);

fn lt_csync(t: f32, _: &ParamSet) -> f32 {
    if (0.0..T_SYNC).contains(&t) {
        -0.286
    } else {
        0.0
    }
}
fn lt_hsync(t: f32, _: &ParamSet) -> f32 {
    ((0.0..T_SYNC).contains(&t)) as u8 as f32
}
fn lt_burst(t: f32, _: &ParamSet) -> f32 {
    ((T_BURST.0..T_BURST.1).contains(&t)) as u8 as f32
}
fn lt_active(t: f32, _: &ParamSet) -> f32 {
    ((T_ACT.0..T_ACT.1).contains(&t)) as u8 as f32
}
fn lt_h(t: f32, _: &ParamSet) -> f32 {
    (t - T_ACT.0) / (T_ACT.1 - T_ACT.0)
}

static LINE_TIMING: Plot = Plot {
    curves: &[
        Curve { name: "Comp. sync", f: lt_csync },
        Curve { name: "H sync (gate)", f: lt_hsync },
        Curve { name: "Burst gate", f: lt_burst },
        Curve { name: "Active gate", f: lt_active },
        Curve { name: "H ramp", f: lt_h },
    ],
    x: (-3.0, 66.0),
    y: (-0.45, 1.2),
    log_x: false,
    x_name: "µs",
    y_name: "",
    x_marks: &[(0.0, "0"), (T_SYNC, "4.7"), (T_ACT.0, "9.4"), (T_ACT.1, "62.1"), (63.556, "")],
    y_marks: &[(0.0, "0"), (1.0, "1 V")],
    apart: true,
    stack: true,
    h: 46.0,
};

// ---------------------------------------------------------------------------
// Color generator
// ---------------------------------------------------------------------------

pub static COLORGEN: Page = Page {
    tagline: "Makes the colour signal of one chosen colour, exactly as an Encoder would send it: the subcarrier, the burst it is read against, and the colour's brightness.",
    intro: &[
        Section {
            id: "overview",
            head: "What it does",
            body: &[
                B::P("Analog colour TV does not send red, green and blue. It sends the brightness of the picture (**luma**) and, on top of it, a fast sine wave called the **colour subcarrier** that carries the colour: on NTSC and PAL the wave's timing (its **phase**) is the hue and its size (its **amplitude**) is the saturation; on SECAM its frequency is. This module makes that signal for one colour, picked on a colour field, locked to the patch's subcarrier exactly as the Encoder makes it."),
                B::Fig(Fig::Pics(&COLOUR_FIELD), "The colour field. Across: the hue, red at both edges. Down: white at the top, full colour in the middle, black at the bottom. The ring is the colour picked now (X, Y)."),
                B::P("**Chroma + Burst + Luma**, with the Sync / ramp generator's **Comp. sync** added, is what an Encoder sends for a screen filled with that colour. Patched apart, the pieces show what each one does: send Luma alone and the TV shows grey; send Chroma without Burst and a colour TV shows no colour at all, because it has nothing to read the subcarrier's phase against."),
            ],
        },
        Section {
            id: "about",
            head: "The colour systems",
            body: &[B::Terms(&[
                ("NTSC", "The colour is the subcarrier's phase against the burst (hue) and its amplitude (saturation). A phase error on the way turns every hue: the famous \"tint\" knob of NTSC sets."),
                ("PAL", "As NTSC, but the V part of the colour flips sign on every other line. The receiver averages two lines through a delay line, so a phase error that both lines share cancels out: it costs saturation instead of turning the hue."),
                ("SECAM", "The colour is a frequency: an FM carrier resting at 4.250 MHz on one line and 4.406 MHz on the next, the blue difference (Db) on one line and the red difference (Dr) on the next. A steady phase shift means nothing to FM."),
            ])],
        },
    ],
    groups: &[],
    settings: &[
        Setting {
            key: "x",
            does: "The colour's hue, a position across the colour field: 0 is red, then through yellow, green, cyan, blue and magenta back to red at 1.",
            about: "On NTSC and PAL the hue becomes the angle of the subcarrier against the burst, so this knob turns the wave's timing. Modulate it with a ramp and the colour runs through the rainbow across the picture.",
            choices: &[],
            figs: &[],
        },
        Setting {
            key: "y",
            does: "The colour's tone, a position down the colour field: 0 is white, 0.5 the full colour, 1 black. Towards white the colour pales (less subcarrier, more luma); towards black it darkens (less of both).",
            about: "",
            choices: &[],
            figs: &[],
        },
        Setting {
            key: "phase",
            does: "Shifts the colour's subcarrier against the burst, in degrees. The burst stays where it is.",
            about: "This is what a phase error on the way does to a colour signal. **NTSC**: the hue turns by the angle (red goes orange or magenta). **PAL**: the delay line in the receiver averages two lines whose errors point opposite ways, so the hue holds and the colour loses saturation instead. **SECAM**: a steady shift does nothing; a shift that keeps changing is a change of frequency, which is a change of colour.",
            choices: &[],
            figs: &[],
        },
    ],
    also: &[],
    jacks: &[
        ("chroma", "The colour's subcarrier, in the visible picture only (blanked as the Encoder blanks it), in volts as it rides on a composite signal."),
        ("burst", "The colour burst on each line's back porch: the reference a TV reads the colour against (NTSC at 180°, PAL alternating ±135°, SECAM the carriers at rest)."),
        ("luma", "The colour's brightness as a video level, black level included."),
    ],
    outro: &[],
};

/// The colour field (`colorgen.rs` `field_rgb`: hue across, white → colour → black down).
fn field_rgb(u: f32, v: f32, _: &ParamSet) -> [f32; 3] {
    let v = v.clamp(0.0, 1.0);
    let (s, val) = if v < 0.5 { (2.0 * v, 1.0) } else { (1.0, 2.0 - 2.0 * v) };
    hsv(u, s, val)
}

/// HSV (hue in turns) to R, G, B.
pub(super) fn hsv(h: f32, s: f32, v: f32) -> [f32; 3] {
    let h = (h - h.floor()) * 6.0;
    let i = h.floor() as i32;
    let f = h - i as f32;
    let (p, q, t) = (v * (1.0 - s), v * (1.0 - s * f), v * (1.0 - s * (1.0 - f)));
    match i {
        0 => [v, t, p],
        1 => [q, v, p],
        2 => [p, v, t],
        3 => [p, q, v],
        4 => [t, p, v],
        _ => [v, p, q],
    }
}

fn colorgen_mark(ps: &ParamSet) -> (f32, f32) {
    (ps.get("x"), ps.get("y"))
}

static COLOUR_FIELD: Pics = Pics { pics: &[Pic { name: "", f: field_rgb, mark: Some(colorgen_mark) }], w: 320.0, aspect: 2.0 };

// ---------------------------------------------------------------------------
// Oscillator
// ---------------------------------------------------------------------------

pub static OSC: Page = Page {
    tagline: "A waveform at video speed, from 1 Hz to 7 MHz, locked to the lines and fields so its pattern stands on the screen as bars, stripes or diagonals.",
    intro: &[Section {
        id: "overview",
        head: "What it does",
        body: &[
            B::P("A video oscillator draws on the screen because the screen is drawn in time: a wave that goes up and down while the beam crosses a line becomes light and dark across that line. At 150 kHz (the default) the wave goes up and down about nine times per line, about eight of them in the visible picture: eight vertical bars. Raise the frequency and the bars get finer; lower it and they get wider."),
            B::P("What decides whether the pattern stands still is **Lock**: restarting the wave at the start of every line makes every line the same (still vertical bars); letting it run free makes each line start where the last one stopped, so the bars lean and drift."),
            B::Fig(Fig::Plot(&OSC_WAVES), "The five waves over one cycle (Pulse width as set now). The Out jack sends Offset + Amplitude/2 × the wave."),
            B::P("The output is a plain signal from **Offset − Amplitude/2** to **Offset + Amplitude/2** (0 to 1 V at the defaults): black to white on a picture input. It carries no sync, so before a TV send it through an Encoder (as R, G and B, or into a Colorizer first), or mix sync back in."),
        ],
    }],
    groups: &[],
    settings: &[
        Setting {
            key: "wave",
            does: "The shape of the wave. On the screen a sine gives soft bars, a triangle evenly shaded ones, a saw a gradient with a sharp edge, a square hard black and white bars.",
            about: "",
            choices: &[
                ("Sine", "The smoothest wave: no harmonics, the softest bars."),
                ("Triangle", "Rises and falls in straight lines."),
                ("Saw up", "Rises steadily, then drops at once: a gradient bar with a hard edge on its right."),
                ("Saw down", "The reverse: drops steadily, then jumps up."),
                ("Square / pulse", "High for part of the cycle (Pulse width), low for the rest: hard-edged bars."),
            ],
            figs: &[],
        },
        Setting {
            key: "freq",
            does: "How many cycles a second. One line of video lasts 63.6 µs (525 lines) or 64 µs (625), so the number of cycles per line is this frequency × 64 µs: 15.7 kHz is about one cycle per line, 150 kHz about nine, 1 MHz about 64. The FM jack and FM depth move it from here.",
            about: "Frequencies near a multiple of the line rate (15 734 Hz on 525 lines, 15 625 Hz on 625) give patterns that stand almost still even without a lock; just off them, the pattern leans and crawls. Near 3.58 MHz (4.43 MHz on PAL) a colour TV takes the bars for colour (cross-colour); above about 4.2 MHz (5 to 6 MHz on 625 lines) they are finer than broadcast video carries.",
            choices: &[],
            figs: &[],
        },
        Setting {
            key: "lock",
            does: "When the wave starts again from its beginning (from the Phase setting).",
            about: "",
            choices: &[
                ("Free", "Never: the wave runs on from line to line and field to field, so the pattern leans and rolls unless the frequency is an exact multiple of the line rate. Use it for slow modulation too (an Oscillator at a few Hz used as an LFO needs Free)."),
                ("H (every line)", "At the start of every line: every line is the same, so the bars stand straight up and still."),
                ("V (every field)", "At the start of every field: the pattern runs on across the lines (leaning stripes) but starts the same way every field, so it holds still."),
                ("H + V (diagonal)", "At every line, each line starting a little later than the one above by Slant: diagonal stripes leaning one way, still."),
                ("H − V (diagonal)", "The same with the slant reversed: diagonals leaning the other way."),
            ],
            figs: &[],
        },
        Setting { key: "slant", does: "With Lock on H + V or H − V: how far each line's start moves along the wave, in cycles per line. 0 gives straight bars; 0.1 shifts each line by a tenth of a cycle, a gentle diagonal; larger values lean harder. Negative values lean the other way.", about: "", choices: &[], figs: &[] },
        Setting { key: "phase", does: "Where in its cycle the wave starts, as a fraction of a cycle (0.5 starts it half-way: the bars move half a bar along). Modulate it and the bars slide.", about: "", choices: &[], figs: &[] },
        Setting { key: "pw", does: "For the square wave: the share of the cycle spent high. 0.5 gives equal black and white bars; 0.1 thin white lines on black; 0.9 thin black lines on white. Other waves ignore it.", about: "", choices: &[], figs: &[] },
        Setting { key: "amp", does: "The wave's swing from its lowest to its highest point, in volts (peak to peak). 1 V spans black to white on a picture input.", about: "", choices: &[], figs: &[] },
        Setting { key: "offset", does: "The middle of the swing, in volts. With Amplitude 1 and Offset 0.5 the wave runs from 0 to 1 V; with Offset 0 from −0.5 to +0.5 V (for modulating something around its setting).", about: "", choices: &[], figs: &[] },
        Setting {
            key: "fm_amt",
            does: "How far the FM input moves the frequency: this many Hz per volt at the jack. At 100 000 Hz/V, a 1 V signal at FM raises the frequency by 100 kHz.",
            about: "**Frequency modulation** (FM) changes the speed of the wave with another signal. On the screen, the bars bunch up where the modulating signal is high and spread out where it is low: patch a picture into FM and its shapes appear as warps in the bars.",
            choices: &[],
            figs: &[],
        },
        Setting {
            key: "pm_amt",
            does: "How far the PM input shifts the wave along its cycle: this many cycles per volt. At 0.25, a 1 V signal at PM pushes the wave a quarter of a cycle ahead.",
            about: "**Phase modulation** (PM) moves the wave along without changing its speed. Bars shift sideways where the modulating signal is high: a picture into PM appears as a relief in the bars, its edges pushing them aside.",
            choices: &[],
            figs: &[],
        },
        Setting {
            key: "sync_in",
            does: "What counts as a pulse at the **H sync** input, the hard sync that restarts the wave.",
            about: "",
            choices: &[
                ("Gate: rising through +0.5 V", "A positive gate, as the Sync / ramp generator's or the Sync splitter's H sync (set to Gates) gives it, or any square wave."),
                ("Video sync: falling through −0.1 V", "A real sync pulse going below black: a composite video signal itself, or the Sync splitter's Sync output. Lets the oscillator lock to the lines of a video source."),
            ],
            figs: &[],
        },
    ],
    also: &[],
    jacks: &[
        ("fm", "Frequency modulation: adds FM depth × this voltage (Hz) to the frequency."),
        ("pm", "Phase modulation: shifts the wave by PM depth × this voltage (cycles)."),
        ("sync", "Hard sync: each pulse (see *Sync input reacts to*) restarts the wave. With an H ± V lock the restart follows the slant, counted in lines from the last V sync pulse, so diagonals lock to an external source."),
        ("vsync", "A gate rising through +0.5 V restarts the wave and the line count: the start of a field from another source."),
        ("out", "The wave: Offset + Amplitude/2 × the wave shape."),
        ("inv", "The same wave upside down: Offset − Amplitude/2 × the wave shape."),
    ],
    outro: &[Section {
        id: "tips",
        head: "Good to know",
        body: &[B::List(&[
            "Two Oscillators, one locked H and one locked V at a low frequency, multiplied in a VCA, make a checkerboard.",
            "For moving patterns, modulate Phase or Slant slowly rather than detuning the frequency: the pattern then moves smoothly instead of rolling.",
            "To lock to a camera or a file instead of the patch's own timing, patch the Sync splitter's H sync into H sync and its V sync into V sync.",
        ])],
    }],
};

/// The Oscillator's waves (`gen.rs` `wave`), one cycle.
fn w_sine(u: f32, _: &ParamSet) -> f32 {
    (std::f32::consts::TAU * (u - 0.25)).cos()
}
fn w_tri(u: f32, _: &ParamSet) -> f32 {
    1.0 - 4.0 * (u - 0.5).abs()
}
fn w_saw_up(u: f32, _: &ParamSet) -> f32 {
    2.0 * u - 1.0
}
fn w_saw_down(u: f32, _: &ParamSet) -> f32 {
    1.0 - 2.0 * u
}
fn w_square(u: f32, ps: &ParamSet) -> f32 {
    if u < ps.get("pw") {
        1.0
    } else {
        -1.0
    }
}

static OSC_WAVES: Plot = Plot {
    curves: &[
        Curve { name: "Sine", f: w_sine },
        Curve { name: "Triangle", f: w_tri },
        Curve { name: "Saw up", f: w_saw_up },
        Curve { name: "Saw down", f: w_saw_down },
        Curve { name: "Square / pulse", f: w_square },
    ],
    x: (0.0, 1.0),
    y: (-1.25, 1.25),
    log_x: false,
    x_name: "",
    y_name: "",
    x_marks: &[],
    y_marks: &[(0.0, "")],
    apart: true,
    stack: false,
    h: 70.0,
};

// ---------------------------------------------------------------------------
// LFO
// ---------------------------------------------------------------------------

pub static LFO: Page = Page {
    tagline: "A slow wave to move other settings with: patch it into any setting's jack and the setting sways back and forth on its own.",
    intro: &[Section {
        id: "overview",
        head: "What it does",
        body: &[
            B::P("LFO stands for **low-frequency oscillator**. It makes the same kinds of waves as the Oscillator, but slowly (from one cycle every 100 seconds to 500 cycles a second) and it is meant for steering things rather than for drawing on the screen: a hue that drifts, a shape that moves across the picture, a blur that breathes."),
            B::P("The output swings around **Offset**, by **Amplitude** either way: at the defaults from −1 V to +1 V. A setting's jack moves the setting by its depth per volt, so the LFO's swing and the knob's depth together decide how far the setting travels."),
            B::Fig(Fig::Plot(&LFO_WAVES), "The seven waves over four cycles. Out = Offset + Amplitude × the wave."),
        ],
    }],
    groups: &[],
    settings: &[
        Setting {
            key: "wave",
            does: "The shape of the movement.",
            about: "",
            choices: &[
                ("Sine", "Smooth back and forth, slowing at the ends: the most natural sway."),
                ("Triangle", "Back and forth at a steady speed, turning sharply at the ends."),
                ("Saw up", "Rises steadily, then jumps back: something that drifts one way and resets."),
                ("Saw down", "Falls steadily, then jumps back up."),
                ("Square / pulse", "Jumps between two values, half the cycle at each: a switch flipping on its own."),
                ("Random steps", "A new random value every cycle, held until the next (sample and hold on noise)."),
                ("Smooth random", "A new random value every cycle, glided to smoothly: wandering without a pattern."),
            ],
            figs: &[],
        },
        Setting { key: "rate", does: "Cycles per second, from 0.01 Hz (one cycle in 100 s) to 500 Hz. 0.5 Hz, the default, is one cycle every 2 seconds. At tens of Hz and more a setting changes within a single picture, so instead of moving, the picture shows the change as horizontal bands; modules that take their settings once per frame average such fast movement away.", about: "", choices: &[], figs: &[] },
        Setting { key: "amp", does: "How far the output swings either side of Offset, in volts: at 1 V it goes 1 V above and 1 V below.", about: "", choices: &[], figs: &[] },
        Setting { key: "offset", does: "The middle of the swing, in volts. With Offset 0.5 and Amplitude 0.5 the output runs from 0 to 1 V (only upward).", about: "", choices: &[], figs: &[] },
        Setting { key: "phase", does: "Where in its cycle the LFO starts after a restart, as a fraction of a cycle. Two LFOs at the same rate, one at phase 0 and one at 0.25, move a quarter of a cycle apart (with sines: a circle, patched into X and Y).", about: "", choices: &[], figs: &[] },
        Setting {
            key: "retrig",
            does: "Whether the LFO starts its cycle again with the picture.",
            about: "",
            choices: &[
                ("Free", "Never: it runs on its own. A fast LFO then lands differently on each frame."),
                ("Every field", "Back to Phase at the start of every field: a fast LFO draws the same horizontal bands on every field."),
                ("Every frame", "Back to Phase at the start of every frame (every other field)."),
            ],
            figs: &[],
        },
    ],
    also: &[],
    jacks: &[
        ("reset", "A rising edge through +0.5 V starts the cycle again from Phase (a beat, a bar pulse, a trigger)."),
        ("out", "Offset + Amplitude × the wave (−1 to 1)."),
    ],
    outro: &[],
};

fn l_rand(u: f32) -> f32 {
    let k = u.floor() as u64;
    let h = (k.wrapping_mul(0x9E37_79B9_7F4A_7C15) ^ 0x5bd1_e995).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    ((h >> 40) as f32 / (1u64 << 24) as f32) * 2.0 - 1.0
}
fn l_sine(x: f32, ps: &ParamSet) -> f32 {
    w_sine(x - x.floor(), ps)
}
fn l_tri(x: f32, ps: &ParamSet) -> f32 {
    w_tri(x - x.floor(), ps)
}
fn l_saw_up(x: f32, ps: &ParamSet) -> f32 {
    w_saw_up(x - x.floor(), ps)
}
fn l_saw_down(x: f32, ps: &ParamSet) -> f32 {
    w_saw_down(x - x.floor(), ps)
}
fn l_square(x: f32, _: &ParamSet) -> f32 {
    if x - x.floor() < 0.5 {
        1.0
    } else {
        -1.0
    }
}
fn l_steps(x: f32, _: &ParamSet) -> f32 {
    l_rand(x)
}
fn l_smooth(x: f32, _: &ParamSet) -> f32 {
    let (a, b) = (l_rand(x), l_rand(x + 1.0));
    let u = x - x.floor();
    let s = 0.5 - 0.5 * (std::f32::consts::PI * u).cos();
    a + (b - a) * s
}

static LFO_WAVES: Plot = Plot {
    curves: &[
        Curve { name: "Sine", f: l_sine },
        Curve { name: "Triangle", f: l_tri },
        Curve { name: "Saw up", f: l_saw_up },
        Curve { name: "Saw down", f: l_saw_down },
        Curve { name: "Square / pulse", f: l_square },
        Curve { name: "Random steps", f: l_steps },
        Curve { name: "Smooth random", f: l_smooth },
    ],
    x: (0.0, 4.0),
    y: (-1.25, 1.25),
    log_x: false,
    x_name: "",
    y_name: "",
    x_marks: &[],
    y_marks: &[(0.0, "")],
    apart: true,
    stack: false,
    h: 60.0,
};

// ---------------------------------------------------------------------------
// ADSR envelope
// ---------------------------------------------------------------------------

pub static ADSR: Page = Page {
    tagline: "A shape in time, started by a pulse: it rises, falls back to a level, holds, then dies away. Patch it into a setting and each beat or trigger makes the setting jump and settle.",
    intro: &[Section {
        id: "overview",
        head: "What it does",
        body: &[
            B::P("An **envelope** is how a sound or a movement starts and ends. A plucked string jumps up and dies away; a held organ note comes up, stays, and stops when the key is let go. Synthesizers describe such a shape with four numbers, **A**ttack, **D**ecay, **S**ustain and **R**elease, and this module makes that shape as a voltage each time its trigger input fires."),
            B::Fig(Fig::Plot(&ADSR_SHAPE), "The envelope with the settings now, for a gate held for the Gate time; peak 1 (no velocity patched)."),
            B::Terms(&[
                ("Attack", "The rise from where it is to the peak, when the trigger arrives."),
                ("Decay", "The fall from the peak to the sustain level."),
                ("Sustain", "The level held for as long as the gate lasts."),
                ("Release", "The fall from there to zero once the gate ends."),
            ]),
            B::P("The trigger can be anything that rises: a beat or onset pulse from the Envelope follower, an LFO's square, a sync pulse. A rising edge through the **Trigger threshold** starts the envelope, however short the pulse is."),
        ],
    }],
    groups: &[],
    settings: &[
        Setting {
            key: "mode",
            does: "How long the gate (the \"key held down\") lasts.",
            about: "",
            choices: &[
                ("Trigger (gate time)", "The gate lasts for the Gate time from each trigger, whatever the length of the pulse that started it. A one-sample pulse gives the whole envelope."),
                ("Gate (held while the input is high)", "The gate lasts while the input stays above the threshold; the release starts when it falls below. Use it with a square wave or a held gate."),
            ],
            figs: &[],
        },
        Setting { key: "attack", does: "The time to rise to the peak, from 0.1 ms to 10 s.", about: "", choices: &[], figs: &[] },
        Setting { key: "decay", does: "The time to fall from the peak to the sustain level, from 1 ms to 10 s. With the exponential curve the fall is quick at first and slows down; it is about 98 % of the way there after this time.", about: "", choices: &[], figs: &[] },
        Setting { key: "sustain", does: "The level held while the gate lasts, as a fraction of the peak: 0 lets the envelope fall to nothing after the decay (a pluck); 1 holds it at the peak.", about: "", choices: &[], figs: &[] },
        Setting { key: "release", does: "The time to fall from wherever the envelope is to zero once the gate ends, from 1 ms to 20 s. With the exponential curve it is about 98 % of the way down after this time.", about: "", choices: &[], figs: &[] },
        Setting { key: "gate", does: "In Trigger mode: how long the gate lasts after each trigger, from 1 ms to 10 s. If it ends before the attack and decay are done, the release starts from wherever the envelope has got to.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "curve",
            does: "The shape of the rises and falls.",
            about: "",
            choices: &[
                ("Linear", "Straight lines: the level changes at a steady rate."),
                ("Exponential", "Curves, as analog envelope circuits charge and discharge a capacitor: the attack aims past the peak and arrives there in the attack time, the decay and release start fast and slow down. Sounds and looks more natural."),
            ],
            figs: &[],
        },
        Setting {
            key: "retrig",
            does: "What a new trigger does while the envelope is still running.",
            about: "",
            choices: &[
                ("From current level", "The attack starts from wherever the envelope is: no jump, a smooth new rise."),
                ("From zero", "The envelope drops to zero and attacks again: every trigger gives the full shape, with a hard cut."),
            ],
            figs: &[],
        },
        Setting { key: "thresh", does: "The level the trigger input must rise through to start the envelope (and, in Gate mode, stay above to hold it). 0.5 V suits gates of 0 to 1 V; set it lower for weak signals or below zero for sync pulses that go negative.", about: "", choices: &[], figs: &[] },
        Setting { key: "out_min", does: "The output's level at zero envelope, in volts.", about: "", choices: &[], figs: &[] },
        Setting { key: "out_max", does: "The output's level at the envelope's full peak, in volts. Setting it below Output min turns the envelope upside down.", about: "", choices: &[], figs: &[] },
    ],
    also: &[],
    jacks: &[
        ("trig", "The trigger: a rising edge through the Trigger threshold starts the envelope (in Gate mode, it lasts while the input stays above)."),
        ("vel", "Velocity: if patched, the envelope's peak is this input's level at the moment of the trigger (0 to 1), as a harder key strike gives a louder note."),
        ("env", "The envelope, from Output min (zero) to Output max (peak)."),
        ("inv", "The envelope upside down: from Output max to Output min."),
    ],
    outro: &[],
};

/// The envelope at fraction `x` of its whole course (the gate held for the Gate time, then the
/// release), as `adsr.rs` `Adsr::step` runs it.
fn adsr_at(x: f32, ps: &ParamSet) -> f32 {
    let (a, d, s, r, g) = (ps.get("attack").max(0.1) as f64, ps.get("decay").max(1.0) as f64, ps.get("sustain").clamp(0.0, 1.0) as f64, ps.get("release").max(1.0) as f64, ps.get("gate").max(1.0) as f64);
    let exp = ps.idx("curve") == 1;
    let on = |t: f64| -> f64 {
        if t < a {
            if exp {
                (1.2 * (1.0 - 6f64.powf(-t / a))).min(1.0)
            } else {
                t / a
            }
        } else if exp {
            s + (1.0 - s) * (-4.0 * (t - a) / d).exp()
        } else {
            (1.0 - (1.0 - s) * (t - a) / d).max(s)
        }
    };
    let total = g + r * 1.1;
    let t = x as f64 * total;
    let y = if t <= g {
        on(t)
    } else {
        let y0 = on(g);
        let tr = t - g;
        if exp {
            y0 * (-4.0 * tr / r).exp()
        } else {
            (y0 * (1.0 - tr / r)).max(0.0)
        }
    };
    y as f32
}

static ADSR_SHAPE: Plot = Plot {
    curves: &[Curve { name: "Envelope", f: adsr_at }],
    x: (0.0, 1.0),
    y: (-0.05, 1.1),
    log_x: false,
    x_name: "time: attack, decay, sustain until the gate ends, release",
    y_name: "",
    x_marks: &[],
    y_marks: &[(0.0, "0"), (1.0, "peak")],
    apart: false,
    stack: false,
    h: 120.0,
};

// ---------------------------------------------------------------------------
// Noise
// ---------------------------------------------------------------------------

pub static NOISE: Page = Page {
    tagline: "Random values: TV snow, random blocks, flickering lines, or a field that jumps to a new level every field.",
    intro: &[Section {
        id: "overview",
        head: "What it does",
        body: &[
            B::P("Makes a random value between 0 and 1, scaled by **Amplitude** and moved by **Offset**. How often a new value is drawn decides what it looks like: every sample gives fine snow; every block of pixels gives a mosaic of random squares; every line gives horizontal streaks; every field makes the whole picture jump in level."),
            B::Fig(Fig::Pics(&NOISE_TYPES), "The four types (Block width and height as set now; Smoothing 0)."),
            B::P("Patched into a picture it is grain or snow; patched into a setting's jack it makes the setting jitter at random."),
        ],
    }],
    groups: &[],
    settings: &[
        Setting {
            key: "type",
            does: "How often a new random value is drawn.",
            about: "",
            choices: &[
                ("White", "A new value every sample: fine snow, as an untuned TV. \"White\" because every frequency is present equally."),
                ("Blocks", "A new value for each block of Block width × Block height: random squares or bars, a coarse digital look."),
                ("Per line", "One value for a whole line: horizontal streaks, like interference."),
                ("Per field", "One value for a whole field: the whole picture flickers from field to field."),
            ],
            figs: &[],
        },
        Setting { key: "sx", does: "With Blocks: each block's width, in samples (a line has about 750 in the visible picture on 525 lines, about 920 on 625).", about: "", choices: &[], figs: &[] },
        Setting { key: "sy", does: "With Blocks: each block's height, in picture rows.", about: "", choices: &[], figs: &[] },
        Setting { key: "amp", does: "How strong the noise is: the values run from Offset to Offset + Amplitude, in volts.", about: "", choices: &[], figs: &[] },
        Setting { key: "offset", does: "The lowest value of the noise, in volts. With Offset −0.5 and Amplitude 1 the noise is centred on zero, from −0.5 to +0.5 V.", about: "", choices: &[], figs: &[] },
        Setting { key: "anim", does: "On: the noise changes every frame, as live snow. Off: it is frozen, the same pattern on every frame.", about: "", choices: &[], figs: &[] },
        Setting { key: "seed", does: "Which random pattern: each seed gives a different one, and the same seed always gives the same one. Two Noise modules with different seeds are independent.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "smooth",
            does: "Softens the noise along the line, from 0 (sharp) to 0.99 (smeared): each value is drawn towards the one before it. Fine white noise turns into soft, horizontally streaky grain, like the snow of a real analog receiver.",
            about: "This is a **low-pass filter**: it keeps the slow changes and removes the fast ones. Real TV snow is not white: the receiver's limited bandwidth smooths it along the line in just this way.",
            choices: &[],
            figs: &[],
        },
    ],
    also: &[],
    jacks: &[("out", "The noise: Offset + Amplitude × a random value from 0 to 1.")],
    outro: &[],
};

/// A random value 0…1 from an integer key (for the noise figures).
fn h01(k: u64) -> f32 {
    let h = (k ^ 0x9E37_79B9_7F4A_7C15).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    let h = (h ^ (h >> 31)).wrapping_mul(0x94D0_49BB_1331_11EB);
    ((h >> 40) as f32) / (1u64 << 24) as f32
}
fn n_white(u: f32, v: f32, _: &ParamSet) -> [f32; 3] {
    grey(h01(((v * 120.0) as u64) << 20 | (u * 160.0) as u64))
}
fn n_blocks(u: f32, v: f32, ps: &ParamSet) -> [f32; 3] {
    // the figure is 160 wide (of ~750 samples) and 120 high (of 480 rows)
    let bx = (u * 750.0 / ps.get("sx").max(1.0)).floor() as u64;
    let by = (v * 480.0 / ps.get("sy").max(1.0)).floor() as u64;
    grey(h01(by << 24 | bx))
}
fn n_line(_: f32, v: f32, _: &ParamSet) -> [f32; 3] {
    grey(h01((v * 120.0) as u64 + 7777))
}
fn n_field(_: f32, _: f32, _: &ParamSet) -> [f32; 3] {
    grey(0.62)
}

static NOISE_TYPES: Pics = Pics {
    pics: &[
        Pic { name: "White", f: n_white, mark: None },
        Pic { name: "Blocks", f: n_blocks, mark: None },
        Pic { name: "Per line", f: n_line, mark: None },
        Pic { name: "Per field (one level a field)", f: n_field, mark: None },
    ],
    w: 150.0,
    aspect: 4.0 / 3.0,
};

// ---------------------------------------------------------------------------
// Shape
// ---------------------------------------------------------------------------

pub static SHAPE: Page = Page {
    tagline: "A white shape on black: a circle, rectangle, diamond, ring, cross or star, placed, sized and turned by its settings.",
    intro: &[Section {
        id: "overview",
        head: "What it does",
        body: &[
            B::P("Draws one shape as a signal: **Level** inside it, 0 V outside, with a soft edge between. On its own it is a white shape on black; as a key or a mask it cuts a window into another picture (a Keyer, a VCA or a Blend's mix input)."),
            B::Fig(Fig::Pics(&SHAPES), "The six shapes with the position, size, aspect, softness and rotation set now; the last picture is the shape chosen now."),
            B::P("Every setting can be modulated, which is how shapes move: an LFO into X sends the shape side to side, a slow ramp into Rotation spins it, an envelope into Size makes it pulse with a beat."),
        ],
    }],
    groups: &[],
    settings: &[
        Setting {
            key: "shape",
            does: "Which shape.",
            about: "",
            choices: &[
                ("Circle", "A disc of radius Size."),
                ("Rectangle", "A square of half-width Size (Aspect stretches it into a rectangle)."),
                ("Diamond", "A square turned 45°, its points Size from the centre."),
                ("Ring", "A ring from half of Size to all of Size from the centre."),
                ("Cross", "A plus sign: two bars two thirds of Size wide, reaching Size from the centre."),
                ("Star", "A five-pointed star."),
            ],
            figs: &[],
        },
        Setting { key: "x", does: "The shape's centre across the picture: 0 is the left edge, 1 the right edge. Values below 0 or above 1 put it partly or wholly off the screen (for shapes that slide in).", about: "", choices: &[], figs: &[] },
        Setting { key: "y", does: "The shape's centre down the picture: 0 is the top, 1 the bottom.", about: "", choices: &[], figs: &[] },
        Setting { key: "size", does: "How big the shape is, in picture heights: at 0.5 a circle's radius is half the picture's height, so it touches the top and bottom.", about: "", choices: &[], figs: &[] },
        Setting { key: "aspect", does: "Stretches the shape: above 1 wider (a circle becomes a horizontal ellipse), below 1 taller.", about: "", choices: &[], figs: &[] },
        Setting { key: "soft", does: "The width of the edge, in picture heights: at 0.001 it is sharp; at 0.2 the shape fades out over a fifth of the picture, a soft glow. With Ring and Cross the softness eats into thin parts first.", about: "", choices: &[], figs: &[] },
        Setting { key: "rot", does: "Turns the shape around its centre, in degrees (a circle looks the same; an ellipse, a rectangle or a star turns).", about: "", choices: &[], figs: &[] },
        Setting { key: "inv", does: "Swaps inside and outside: black shape on a Level background. As a mask, it keeps everything except the shape.", about: "", choices: &[], figs: &[] },
        Setting { key: "level", does: "The value inside the shape, in volts (1 V is white on a picture input).", about: "", choices: &[], figs: &[] },
    ],
    also: &[],
    jacks: &[("out", "The shape: Level inside, 0 V outside, the soft edge between (inverted if Invert is on).")],
    outro: &[],
};

/// The Shape module's value at (u, v) with the settings, the shape `kind` (`gen.rs` `ShapeC::at`).
fn shape_at(kind: usize, u: f32, v: f32, ps: &ParamSet) -> f32 {
    let (cx, cy, size, aspect, soft, rot, inv, level) = (ps.get("x"), ps.get("y"), ps.get("size").max(1e-4), ps.get("aspect"), ps.get("soft").max(1e-4), ps.get("rot"), ps.on("inv"), ps.get("level"));
    let (s, c) = rot.to_radians().sin_cos();
    let sa = aspect.sqrt();
    let x = (u - cx) * (4.0 / 3.0);
    let y = v - cy;
    let (x, y) = (c * x + s * y, -s * x + c * y);
    let (x, y) = (x / sa, y * sa);
    let d = match kind {
        0 => (x * x + y * y).sqrt(),
        1 => x.abs().max(y.abs()),
        2 => x.abs() + y.abs(),
        3 => ((x * x + y * y).sqrt() - size * 0.75).abs(),
        4 => x.abs().min(y.abs()) * 3.0 + (x.abs().max(y.abs()) - size).max(0.0) * 3.0,
        _ => {
            let a = y.atan2(x);
            let rr = (x * x + y * y).sqrt();
            rr * (0.6 + 0.4 * (a * 5.0 / 2.0).cos().abs())
        }
    };
    let edge = if kind == 3 { size * 0.25 } else { size };
    let mut g = ((edge - d) / soft + 0.5).clamp(0.0, 1.0);
    if inv {
        g = 1.0 - g;
    }
    (level * g).clamp(0.0, 1.0)
}
fn sh_circle(u: f32, v: f32, ps: &ParamSet) -> [f32; 3] {
    grey(shape_at(0, u, v, ps))
}
fn sh_rect(u: f32, v: f32, ps: &ParamSet) -> [f32; 3] {
    grey(shape_at(1, u, v, ps))
}
fn sh_diamond(u: f32, v: f32, ps: &ParamSet) -> [f32; 3] {
    grey(shape_at(2, u, v, ps))
}
fn sh_ring(u: f32, v: f32, ps: &ParamSet) -> [f32; 3] {
    grey(shape_at(3, u, v, ps))
}
fn sh_cross(u: f32, v: f32, ps: &ParamSet) -> [f32; 3] {
    grey(shape_at(4, u, v, ps))
}
fn sh_star(u: f32, v: f32, ps: &ParamSet) -> [f32; 3] {
    grey(shape_at(5, u, v, ps))
}
fn sh_now(u: f32, v: f32, ps: &ParamSet) -> [f32; 3] {
    grey(shape_at(ps.idx("shape"), u, v, ps))
}

static SHAPES: Pics = Pics {
    pics: &[
        Pic { name: "Circle", f: sh_circle, mark: None },
        Pic { name: "Rectangle", f: sh_rect, mark: None },
        Pic { name: "Diamond", f: sh_diamond, mark: None },
        Pic { name: "Ring", f: sh_ring, mark: None },
        Pic { name: "Cross", f: sh_cross, mark: None },
        Pic { name: "Star", f: sh_star, mark: None },
        Pic { name: "Now", f: sh_now, mark: None },
    ],
    w: 120.0,
    aspect: 4.0 / 3.0,
};

// ---------------------------------------------------------------------------
// Waveform generator
// ---------------------------------------------------------------------------

pub static WFG: Page = Page {
    tagline: "Draws a wave straight onto the picture as bars, stripes or diagonals, by position rather than by time, in the manner of Vsynth's Waveform Generator 2.",
    intro: &[Section {
        id: "overview",
        head: "What it does",
        body: &[
            B::P("Where the Oscillator is a real oscillator running in time, this module works out a value for each point of the picture from where the point is: the wave lies across the screen in the chosen direction, at any frequency, always still unless Time scrolls it. Its output is a grey picture (R = G = B, 0 to 1), ready for a Colorizer, a mixer or an Encoder."),
            B::Fig(Fig::Pics(&WFG_PICS), "The four directions with the frequency, wave and pulse width set now (no FM, PM or PWM patched)."),
            B::P("The FM, PM and PWM inputs bend the wave point by point: patch a picture's luma into PM and the picture appears as a relief pushing the stripes aside; patch another Waveform generator into FM and the stripes bunch and spread in bands."),
        ],
    }],
    groups: &[],
    settings: &[
        Setting {
            key: "dir",
            does: "Which way the wave runs on the picture.",
            about: "",
            choices: &[
                ("V", "Across the picture, left to right: vertical bars."),
                ("V+H", "Along the diagonal from the top left: stripes leaning one way."),
                ("H", "Down the picture: horizontal bars."),
                ("−H+V", "Along the other diagonal: stripes leaning the other way."),
            ],
            figs: &[],
        },
        Setting { key: "time", does: "Scrolls the wave along its direction, in cycles per second: at 1 the pattern moves by one whole cycle each second, at −1 the other way, at 0 it stands still. It steps once per field.", about: "", choices: &[], figs: &[] },
        Setting { key: "freq", does: "How many cycles fit on the picture, given as Vsynth gives it: 60 Hz is one cycle across the picture (its width for V, its height for H), 120 Hz two, 600 Hz ten. Below 60 Hz less than one cycle shows.", about: "", choices: &[], figs: &[] },
        Setting { key: "fm", does: "How much the FM input changes the frequency, point by point: the frequency is multiplied by 1 + FM × the input. At 1, an input of 1 V doubles the frequency there.", about: "", choices: &[], figs: &[] },
        Setting { key: "pm", does: "How much the PM input shifts the wave, point by point, in cycles per volt.", about: "", choices: &[], figs: &[] },
        Setting { key: "pw", does: "For the Square wave: the share of each cycle that is white, from 1 % (thin white lines) to 99 % (thin black lines).", about: "", choices: &[], figs: &[] },
        Setting { key: "pwm", does: "How much the PWM input changes the pulse width, point by point (Square wave only): the width becomes PW + PWM × the input.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "wave",
            does: "The wave's shape across one cycle.",
            about: "",
            choices: &[
                ("Sine", "Soft bars."),
                ("Triangle", "Evenly shaded bars."),
                ("Ramp down", "Each bar bright at its start, fading out, with a hard edge."),
                ("Ramp up", "Each bar fading in, ending in a hard edge."),
                ("Square", "Hard black and white bars (PW sets their widths)."),
                ("Noise", "64 random levels per cycle: random stripes."),
            ],
            figs: &[],
        },
    ],
    also: &[],
    jacks: &[
        ("fm", "Frequency modulation, point by point (FM sets how much)."),
        ("pm", "Phase modulation, point by point (PM sets how much)."),
        ("pwm", "Pulse-width modulation of the square wave (PWM sets how much)."),
        ("r", "The wave as a grey picture, 0 to 1 (R, G and B carry the same)."),
        ("g", "The same as R."),
        ("b", "The same as R."),
    ],
    outro: &[],
};

/// A picture wave (`gen.rs` `wave01`), 0…1.
fn wave01(kind: usize, ph: f32, pw: f32, total: f64) -> f32 {
    match kind {
        0 => 0.5 - 0.5 * (std::f32::consts::TAU * ph).cos(),
        1 => 1.0 - (2.0 * ph - 1.0).abs(),
        2 => 1.0 - ph,
        3 => ph,
        4 => (ph < pw) as u8 as f32,
        _ => h01((total * 64.0).floor() as i64 as u64),
    }
}
fn wfg_at(dir: usize, u: f32, v: f32, ps: &ParamSet) -> [f32; 3] {
    let (u, v) = (u as f64, v as f64);
    let base = match dir {
        0 => u,
        1 => u + v,
        2 => v,
        _ => u - v,
    };
    let total = base * ps.get("freq") as f64 / 60.0;
    let ph = (total - total.floor()) as f32;
    grey(wave01(ps.idx("wave"), ph, (ps.get("pw") * 0.01).clamp(0.01, 0.99), total))
}
fn wfg_v(u: f32, v: f32, ps: &ParamSet) -> [f32; 3] {
    wfg_at(0, u, v, ps)
}
fn wfg_vh(u: f32, v: f32, ps: &ParamSet) -> [f32; 3] {
    wfg_at(1, u, v, ps)
}
fn wfg_h(u: f32, v: f32, ps: &ParamSet) -> [f32; 3] {
    wfg_at(2, u, v, ps)
}
fn wfg_hv(u: f32, v: f32, ps: &ParamSet) -> [f32; 3] {
    wfg_at(3, u, v, ps)
}

static WFG_PICS: Pics = Pics {
    pics: &[Pic { name: "V", f: wfg_v, mark: None }, Pic { name: "V+H", f: wfg_vh, mark: None }, Pic { name: "H", f: wfg_h, mark: None }, Pic { name: "−H+V", f: wfg_hv, mark: None }],
    w: 140.0,
    aspect: 4.0 / 3.0,
};

// ---------------------------------------------------------------------------
// Polarizer waveform generator
// ---------------------------------------------------------------------------

pub static POLARIZER: Page = Page {
    tagline: "Draws a wave as rings around a centre, or as bars, or anything between; the rings can turn into diamonds or squares and twist into spirals. After Vsynth's Polarizer.",
    intro: &[Section {
        id: "overview",
        head: "What it does",
        body: &[
            B::P("Like the Waveform generator, it computes a value for every point of the picture from its position. The wave runs along a coordinate that the **Polarizer** setting blends from straight across the picture (vertical bars) to the distance from the centre (rings). **Morph** squares or sharpens the rings, **Angle** winds them into spirals, **Bias** makes each ring's light and dark parts unequal."),
            B::Fig(Fig::Pics(&POL_PICS), "With the frequency and wave set now: bars (Polarizer 0), rings (Polarizer 1), diamonds (Morph −1), squares (Morph +1), a spiral (Angle 360°), and the settings now."),
            B::P("Its output is a grey picture (R = G = B, 0 to 1)."),
        ],
    }],
    groups: &[],
    settings: &[
        Setting { key: "freq", does: "How many cycles fit on the picture: 60 Hz is one cycle per picture height, so with Polarizer at 1 the rings are a picture height apart at 60 Hz, a tenth of it at 600 Hz.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "shape",
            does: "The wave's shape across one cycle (one ring or bar).",
            about: "",
            choices: &[
                ("Sine", "Soft rings."),
                ("Triangle", "Evenly shaded rings."),
                ("Ramp down", "Each ring bright on its inner side, fading outward."),
                ("Ramp up", "Each ring fading in outward, ending in a hard edge."),
                ("Square", "Hard black and white rings."),
                ("Noise", "64 random levels per cycle."),
            ],
            figs: &[],
        },
        Setting { key: "bias", does: "Skews each cycle: the first half of the wave takes this share of the cycle and the second half the rest. At 50 % the wave is even; at 20 % its rising half is squeezed into a fifth of the ring. With the square wave it is the share of white.", about: "", choices: &[], figs: &[] },
        Setting { key: "angle", does: "Adds a turn of phase going around the centre: at 360° the rings join into a single spiral arm without a seam, at 720° two arms. Other values leave a seam to the left of the centre. Only with Polarizer above 0 (it is scaled by it).", about: "", choices: &[], figs: &[] },
        Setting { key: "morph", does: "The rings' shape: −1 diamonds, 0 circles, +1 squares, and blends between.", about: "", choices: &[], figs: &[] },
        Setting { key: "speed", does: "Moves the pattern, in cycles per second: rings travel inward for positive values and outward for negative ones (bars travel left or right). It steps once per field.", about: "", choices: &[], figs: &[] },
        Setting { key: "pm", does: "How much the PM input shifts the wave, point by point, in cycles per volt.", about: "", choices: &[], figs: &[] },
        Setting { key: "bm", does: "How much the BM input changes the Bias, point by point (bias modulation).", about: "", choices: &[], figs: &[] },
        Setting { key: "pol", does: "Blends the wave's coordinate from straight across the picture (0: vertical bars) to the distance from the centre (1: rings). Between, the bars bend into arcs.", about: "", choices: &[], figs: &[] },
        Setting { key: "cx", does: "The centre across the picture (0 left edge, 1 right edge; beyond, off the screen).", about: "", choices: &[], figs: &[] },
        Setting { key: "cy", does: "The centre down the picture (0 top, 1 bottom).", about: "", choices: &[], figs: &[] },
    ],
    also: &[],
    jacks: &[
        ("pm", "Phase modulation, point by point (PM sets how much)."),
        ("bm", "Bias modulation, point by point (BM sets how much)."),
        ("r", "The pattern as a grey picture, 0 to 1 (R, G and B carry the same)."),
        ("g", "The same as R."),
        ("b", "The same as R."),
    ],
    outro: &[],
};

/// The polarizer's value at (u, v) (`gen.rs` `PolC::at`, time 0, no modulation), with
/// polarizer, morph and angle given.
fn pol_at(u: f32, v: f32, ps: &ParamSet, pol: f32, morph: f32, angle: f32) -> [f32; 3] {
    let (x, y) = ((u - ps.get("cx")) * (4.0 / 3.0), v - ps.get("cy"));
    let e = (x * x + y * y).sqrt();
    let d = if morph < 0.0 { e + (x.abs() + y.abs() - e) * -morph } else { e + (x.abs().max(y.abs()) - e) * morph };
    let c = x + (d - x) * pol;
    let a = (y as f64).atan2(x as f64) * (0.5 / std::f64::consts::PI);
    let total = c as f64 * ps.get("freq") as f64 / 60.0 + pol as f64 * (angle as f64 / 360.0) * a;
    let ph = (total - total.floor()) as f32;
    let b = (ps.get("bias") * 0.01).clamp(0.01, 0.99);
    let ph = if ph < b { 0.5 * ph / b } else { 0.5 + 0.5 * (ph - b) / (1.0 - b) };
    grey(wave01(ps.idx("shape"), ph, 0.5, total))
}
fn pol_bars(u: f32, v: f32, ps: &ParamSet) -> [f32; 3] {
    pol_at(u, v, ps, 0.0, 0.0, 0.0)
}
fn pol_rings(u: f32, v: f32, ps: &ParamSet) -> [f32; 3] {
    pol_at(u, v, ps, 1.0, 0.0, 0.0)
}
fn pol_diam(u: f32, v: f32, ps: &ParamSet) -> [f32; 3] {
    pol_at(u, v, ps, 1.0, -1.0, 0.0)
}
fn pol_sq(u: f32, v: f32, ps: &ParamSet) -> [f32; 3] {
    pol_at(u, v, ps, 1.0, 1.0, 0.0)
}
fn pol_spiral(u: f32, v: f32, ps: &ParamSet) -> [f32; 3] {
    pol_at(u, v, ps, 1.0, 0.0, 360.0)
}
fn pol_now(u: f32, v: f32, ps: &ParamSet) -> [f32; 3] {
    pol_at(u, v, ps, ps.get("pol").clamp(0.0, 1.0), ps.get("morph").clamp(-1.0, 1.0), ps.get("angle"))
}

static POL_PICS: Pics = Pics {
    pics: &[
        Pic { name: "Bars", f: pol_bars, mark: None },
        Pic { name: "Rings", f: pol_rings, mark: None },
        Pic { name: "Diamonds", f: pol_diam, mark: None },
        Pic { name: "Squares", f: pol_sq, mark: None },
        Pic { name: "Spiral", f: pol_spiral, mark: None },
        Pic { name: "Now", f: pol_now, mark: None },
    ],
    w: 120.0,
    aspect: 4.0 / 3.0,
};

// ---------------------------------------------------------------------------
// Chemical oscillator
// ---------------------------------------------------------------------------

pub static CHEM: Page = Page {
    tagline: "A chemical reaction that never settles, simulated on the picture: three substances eat each other in a circle and draw travelling waves, rings and spirals.",
    intro: &[Section {
        id: "overview",
        head: "What it does",
        body: &[
            B::P("In the **Belousov–Zhabotinsky reaction**, a mixture in a dish keeps changing colour in waves and spirals instead of settling down, because each of its substances is made by one of the others and used up by the third. This module simulates three such chemicals on the picture, one per colour: every frame, each point looks at its neighbours, and wherever the chemical that eats another is plentiful, that other one dies back. The result is a picture that moves on its own forever."),
            B::Fig(Fig::Chain(&CHEM_LOOP), "Each frame: the last state is moved (X, Y, Rot, Zoom), the chemicals react with their neighbours (Speed, Disrupt, Speedlim), and the result is shown and kept for the next frame."),
            B::P("It starts from random noise. The first seconds are a speckled mess; organised waves and spirals grow out of it. Moving the last frame before each step (X, Y, Rot, Zoom) drags the waves into drifts, swirls and tunnels, the way video feedback does."),
        ],
    }],
    groups: &[],
    settings: &[
        Setting { key: "speed", does: "How fast the chemicals react: at 0 nothing changes, at 1 the normal rate, up to 3 for fast, harsh waves.", about: "", choices: &[], figs: &[] },
        Setting { key: "disrupt", does: "Random noise added to the chemicals every frame. A little keeps the pattern from settling into one large spiral; a lot breaks it into churning grain.", about: "", choices: &[], figs: &[] },
        Setting { key: "x", does: "Moves the last frame sideways before each step, in pixels: the waves drift across the screen and stream.", about: "", choices: &[], figs: &[] },
        Setting { key: "y", does: "Moves the last frame up or down before each step, in pixels.", about: "", choices: &[], figs: &[] },
        Setting { key: "rot", does: "Turns the last frame around the centre before each step, in degrees per frame: the pattern swirls.", about: "", choices: &[], figs: &[] },
        Setting { key: "zoom", does: "Scales the last frame around the centre before each step: above 1 the pattern streams outward from the centre, below 1 it is drawn inward (a tunnel).", about: "", choices: &[], figs: &[] },
        Setting { key: "speedlim", does: "The most any point may change in one frame (1 = no limit). Lower values slow down sharp fronts and make the waves smoother and more liquid.", about: "", choices: &[], figs: &[] },
        Setting { key: "rgb", does: "On: the three chemicals as R, G and B (colour). Off: the first chemical alone, as grey on all three outputs.", about: "", choices: &[], figs: &[] },
        Setting { key: "re", does: "Flip it (either way) to start the reaction again from fresh random noise.", about: "", choices: &[], figs: &[] },
    ],
    also: &[],
    jacks: &[
        ("reset", "A rising edge starts the reaction again from fresh noise."),
        ("r", "The first chemical (0 to 1)."),
        ("g", "The second chemical (the first, with RGB off)."),
        ("b", "The third chemical (the first, with RGB off)."),
    ],
    outro: &[],
};

static CHEM_LOOP: Chain = Chain { boxes: &["Last frame", "Move", "React", "Out"], words: &["", "X, Y, Rot, Zoom", "Speed, Disrupt"], lit: 2, back: &[(3, 0, "kept for the next frame")] };

// ---------------------------------------------------------------------------
// Constant
// ---------------------------------------------------------------------------

pub static CONST: Page = Page {
    tagline: "A steady voltage, or a random one that jumps to a new value on each trigger.",
    intro: &[Section {
        id: "overview",
        head: "What it does",
        body: &[
            B::P("In **Fixed value** mode it puts out one voltage, the Value, and nothing else. That is more useful than it sounds: patched into a setting's jack it moves the setting by a fixed amount, and patched into a mixer it adds a fixed level (a brightness offset, a flat colour)."),
            B::P("In **Random** mode it picks a new random value between Min and Max each time its Sync input rises through +0.5 V (a beat, an onset, the square of an LFO) and, if Auto rate is set, that many times a second on its own. With Glide it slides to each new value instead of jumping."),
        ],
    }],
    groups: &[],
    settings: &[
        Setting { key: "value", does: "The voltage put out in Fixed value mode, from −2 to +2 V.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "mode",
            does: "Whether the output is fixed or random.",
            about: "",
            choices: &[
                ("Fixed value", "Always the Value."),
                ("Random (new value on each trigger)", "A random value between Min and Max, drawn again on each rising edge at Sync in and at the Auto rate."),
            ],
            figs: &[],
        },
        Setting { key: "r_min", does: "The lowest random value, in volts.", about: "", choices: &[], figs: &[] },
        Setting { key: "r_max", does: "The highest random value, in volts.", about: "", choices: &[], figs: &[] },
        Setting { key: "steps", does: "With 2 or more, the random value is one of this many evenly spaced levels between Min and Max (at 5: Min, a quarter, half, three quarters, Max), and never the same level twice running. 0 or 1: any value in between.", about: "", choices: &[], figs: &[] },
        Setting { key: "glide", does: "How long the output takes to slide to a new value, in milliseconds (0: it jumps). The slide slows as it arrives, as a capacitor charging.", about: "", choices: &[], figs: &[] },
        Setting { key: "rate", does: "In Random mode: new values on its own this many times a second (0: only on Sync in).", about: "", choices: &[], figs: &[] },
        Setting { key: "seed", does: "Which random sequence: the same seed gives the same values in the same order.", about: "", choices: &[], figs: &[] },
    ],
    also: &[],
    jacks: &[
        ("sync", "In Random mode: a rising edge through +0.5 V draws a new value."),
        ("out", "The value."),
    ],
    outro: &[],
};

// ---------------------------------------------------------------------------
// Phase-locked loop
// ---------------------------------------------------------------------------

pub static PLL: Page = Page {
    tagline: "An oscillator that follows another signal: it locks onto the input's rhythm and runs at that rate, or at a multiple of it, as the classic CD4046 chip does.",
    intro: &[
        Section {
            id: "overview",
            head: "What it does",
            body: &[
                B::P("A **phase-locked loop** compares its own oscillator (the **VCO**, voltage-controlled oscillator) with an incoming signal, and nudges the oscillator faster or slower until the two run in step. Once locked, the VCO follows the input: if the input speeds up, so does the VCO."),
                B::Fig(Fig::Chain(&PLL_LOOP), "The loop: the phase detector compares the input with the divided VCO; the loop filter turns the difference into a steering voltage; the VCO follows it."),
                B::P("With **÷ N** set to N, the VCO must run N times faster than the input for the divided VCO to match it: the loop multiplies the frequency. That is how a video synth makes patterns locked to a source's lines: feed it H sync and set N to 12, and the VCO makes exactly twelve cycles per line, twelve bars that stay put even if the source wobbles (as far as the loop can follow)."),
                B::P("TVs use the same idea to lock their line oscillator to the sync pulses, and their colour oscillator to the burst."),
            ],
        },
        Section {
            id: "about",
            head: "Lock range and loop speed",
            body: &[B::Terms(&[
                ("Lock range", "The VCO can only go so far from its centre (VCO range). An input whose rate × N lies outside that range cannot be locked."),
                ("Loop bandwidth", "How quickly the loop reacts. A narrow loop is slow to lock and lets the input's quick wobbles through to the VCO unfollowed (the VCO stays steady); a wide one locks fast and follows everything, wobbles included."),
                ("Damping", "Whether the loop settles calmly or overshoots and hunts back and forth before it locks."),
            ])],
        },
    ],
    groups: &[],
    settings: &[
        Setting { key: "f0", does: "The VCO's centre frequency: where it rests without input (PC1), and the middle of its range. Set it near N × the input's frequency: with H sync in (15 734 Hz on 525 lines) and N = 1, the default 15 734 Hz.", about: "", choices: &[], figs: &[] },
        Setting { key: "range", does: "How far the VCO can move from its centre, as a percentage of it either way. Wide ranges lock to more but steer more loosely.", about: "", choices: &[], figs: &[] },
        Setting { key: "n", does: "The divider: the VCO is divided by N before it is compared with the input, so when locked it runs at N × the input's frequency.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "pd",
            does: "How the loop compares the two signals; the CD4046 has both.",
            about: "",
            choices: &[
                ("PC1 (XOR)", "Compares the two as squares: wants a square-ish input of even duty, can lock to harmonics (a multiple or a fraction of the right rate), locks 90° apart at the centre and nearer 0° or 180° towards the ends of its range. Without input the VCO rests at its centre."),
                ("PC2 (phase-frequency)", "Looks only at rising edges: locks with the edges lined up (0°) anywhere in the range and never to a harmonic, so it suits pulses such as sync. Without input the VCO runs down to the bottom of its range."),
            ],
            figs: &[],
        },
        Setting { key: "bw", does: "The loop's natural frequency, which sets how fast it reacts (its −3 dB bandwidth is about twice this at damping 0.7). Hundreds of Hz lock to H sync within a few lines; a few Hz smooth out a wobbly input but take seconds to lock.", about: "", choices: &[], figs: &[] },
        Setting { key: "damp", does: "How calmly the loop settles: 0.7 is the usual choice; below about 0.4 it overshoots and hunts; above 1 it is sluggish. Very wide loops (past range × the input's frequency ÷ (4π × damping)) run out of damping.", about: "", choices: &[], figs: &[] },
        Setting { key: "thr", does: "The level the input must cross to count as an edge. 0.5 V suits gates; for the Sync splitter's sync pulses, which go below black, about −0.15 V.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "edge",
            does: "Which edge of the input the loop locks to.",
            about: "",
            choices: &[("Rising", "Where the input crosses the threshold going up: gates, clock pulses."), ("Falling", "Where it crosses going down: negative-going pulses, such as the leading edges of sync pulses.")],
            figs: &[],
        },
    ],
    also: &[],
    jacks: &[
        ("in", "The signal to lock to: H sync, a square wave, a beat, any rhythm."),
        ("vco", "The VCO: a square wave from 0 to 1 V at N × the input's frequency when locked. Edges are placed between samples, so bars made from it land to a fraction of a pixel."),
        ("div", "The VCO divided by N: the square compared with the input."),
        ("ramp", "The divided VCO's phase, 0 to 1 V: a ramp locked to the input's period."),
        ("ctl", "The VCO's steering voltage (−1 to 1 V): how hard the loop pushes it from its centre. Its wobble is the input's jitter as the loop sees it."),
        ("lock", "1 V while locked: the input's edges find the divided VCO at a steady phase, and the VCO is inside its range."),
    ],
    outro: &[],
};

static PLL_LOOP: Chain = Chain {
    boxes: &["Input", "Phase detector", "Loop filter", "VCO", "÷ N"],
    words: &["", "error", "steering", ""],
    lit: usize::MAX,
    back: &[(4, 1, "the divided VCO, compared")],
};
