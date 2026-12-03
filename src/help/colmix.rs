//! (v0.8.163) The Colour and Mixers help pages: Colorizer, RGB colorizer, Cosine palettes,
//! HSV → RGB, RGB → HSV / luma, RGB levels; Mixer (4 ch), Blend (A/B), VCA / ring mod, Keyer,
//! Keyer (RGB), Picture in picture, Quad square fader, Sequential switch. Written from the
//! modules' code (`color.rs`, `mix.rs`, `vfeedback.rs` `pip`, `quadfade.rs`, `newproc.rs`
//! `seqswitch`).

use super::gen::hsv;
use super::{Curve, Fig, Page, Pic, Pics, Plot, Section, Setting, B};
use ntsc_core::stage::ParamSet;

fn grey(v: f32) -> [f32; 3] {
    [v, v, v]
}

/// The colour the field picks at (u, v): hue across, white → colour → black down.
fn field(u: f32, v: f32) -> [f32; 3] {
    let v = v.clamp(0.0, 1.0);
    let (s, val) = if v < 0.5 { (2.0 * v, 1.0) } else { (1.0, 2.0 - 2.0 * v) };
    hsv(u, s, val)
}

// ---------------------------------------------------------------------------
// Colorizer
// ---------------------------------------------------------------------------

pub static COLORIZER: Page = Page {
    tagline: "Turns one signal into colour: each level of the input becomes a colour on the colour circle.",
    intro: &[Section {
        id: "overview",
        head: "What it does",
        body: &[
            B::P("Most video-synth signals are a single voltage: a ramp, an oscillator, a shape, a picture's brightness. The Colorizer gives such a signal colour. It starts at the colour you pick (**Hue**) and walks around the colour circle as the input rises (**Spread**): with Spread at 1, an input going from 0 to 1 V passes through every hue once, so a ramp becomes a rainbow and an oscillator becomes coloured bars."),
            B::Fig(Fig::Pics(&COLORIZER_PICS), "A ramp from 0 V (left) to 1 V (right) through the Colorizer with the settings now; under it, with Brightness from the input."),
            B::P("Its outputs are R, G and B (0 to 1 V): patch them into an Encoder's R, G, B to see the colours on a TV."),
        ],
    }],
    groups: &[],
    settings: &[
        Setting { key: "hue", does: "The colour for an input of 0 V, as a position on the colour circle: 0 red, 0.17 yellow, 0.33 green, 0.5 cyan, 0.67 blue, 0.83 magenta, 1 red again. The colour field on the module's face sets it with Saturation and Brightness.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "spread",
            does: "How far around the colour circle the input moves the hue, in turns per volt: at 1, every volt is one full turn; at 0.25, a 1 V input covers only a quarter (red to yellow-green); at 0, every level gets the same colour; negative values go round the other way.",
            about: "The **hue** is which colour it is (red, yellow, green…), **saturation** how strong the colour is (0 is grey), **brightness** (value) how light. These three together describe any colour, and video synths use them because a single voltage can turn the hue.",
            choices: &[],
            figs: &[],
        },
        Setting { key: "sat", does: "How strong the colours are: 1 full colour, 0 grey (then only the brightness is left).", about: "", choices: &[], figs: &[] },
        Setting { key: "bright", does: "How light the colours are (0 black, 1 full); up to 2 overdrives them beyond white.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "vmode",
            does: "Where the brightness comes from.",
            about: "",
            choices: &[
                ("Constant", "Every level at the Brightness: a flat, fully lit colour picture (black parts of the input become the Hue colour, not black)."),
                ("Input", "Brightness × the input (0 to 1): dark parts of the input stay dark, bright parts are coloured."),
                ("Inverted input", "Brightness × (1 − the input): the bright parts go dark."),
            ],
            figs: &[],
        },
    ],
    also: &[],
    jacks: &[
        ("in", "The signal to colour (any voltage; values above 1 or below 0 keep turning the hue)."),
        ("r", "Red of the colour (0 to the Brightness)."),
        ("g", "Green."),
        ("b", "Blue."),
    ],
    outro: &[],
};

fn colorize(x: f32, ps: &ParamSet, mode: usize) -> [f32; 3] {
    let v = match mode {
        0 => ps.get("bright"),
        1 => ps.get("bright") * x.clamp(0.0, 1.0),
        _ => ps.get("bright") * (1.0 - x.clamp(0.0, 1.0)),
    };
    hsv(ps.get("hue") + ps.get("spread") * x, ps.get("sat").clamp(0.0, 1.0), v)
}
fn col_now(u: f32, _v: f32, ps: &ParamSet) -> [f32; 3] {
    colorize(u, ps, ps.idx("vmode"))
}
fn col_input(u: f32, _v: f32, ps: &ParamSet) -> [f32; 3] {
    colorize(u, ps, 1)
}

static COLORIZER_PICS: Pics = Pics { pics: &[Pic { name: "Now", f: col_now, mark: None }, Pic { name: "Brightness from the input", f: col_input, mark: None }], w: 300.0, aspect: 6.0 };

// ---------------------------------------------------------------------------
// RGB colorizer
// ---------------------------------------------------------------------------

pub static RGB_COLORIZER: Page = Page {
    tagline: "Colours a whole picture: maps its brightness onto colours, tints it with one colour, or turns its own colours around the colour circle.",
    intro: &[Section {
        id: "overview",
        head: "What it does",
        body: &[
            B::P("Takes an R, G, B picture and recolours it in one of three ways: **Gradient** maps the picture's brightness onto a run of colours (false colour, as thermal cameras show heat), **Tint** gives the whole picture one colour at its own brightness (as a sepia or a cyanotype), and **Hue shift** keeps the picture's colours but turns them around the colour circle and scales their saturation and brightness. **Mix** blends the result with the original."),
            B::Fig(Fig::Pics(&RGBCOL_PICS), "With the settings now: a grey ramp in Gradient and Tint, and a band of every hue in Hue shift (top: the input, bottom: the result)."),
        ],
    }],
    groups: &[],
    settings: &[
        Setting {
            key: "mode",
            does: "How the picture is recoloured.",
            about: "",
            choices: &[
                ("Gradient", "The picture's brightness (luma) picks the colour: the Hue colour for black, turning by Spread per volt as it brightens."),
                ("Tint", "One colour, the Hue colour, at the picture's brightness: a monochrome picture in that colour."),
                ("Hue shift", "The picture's own colours with their hue turned by Hue, their saturation × Saturation and their brightness × Brightness."),
            ],
            figs: &[],
        },
        Setting { key: "hue", does: "The colour (Gradient, Tint), in degrees around the colour circle: 0 red, 60 yellow, 120 green, 180 cyan, 240 blue, 300 magenta. In Hue shift: how far the picture's colours turn.", about: "", choices: &[], figs: &[] },
        Setting { key: "sat", does: "How strong the colours are (0 grey, 1 full). In Hue shift it scales the picture's own saturation.", about: "", choices: &[], figs: &[] },
        Setting { key: "bright", does: "How light the result is (up to 2 overdrives it). In Hue shift it scales the picture's own brightness.", about: "", choices: &[], figs: &[] },
        Setting { key: "spread", does: "In Gradient: how far around the colour circle the picture's brightness moves the colour, in turns per volt (1: black to white passes through every hue once).", about: "", choices: &[], figs: &[] },
        Setting { key: "mix", does: "Blends the recoloured picture with the input: 1 all recoloured, 0 the input unchanged, 0.5 half and half.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "vmode",
            does: "In Gradient and Tint: where the brightness comes from.",
            about: "",
            choices: &[("Input", "The picture's brightness × Brightness: the picture keeps its light and shade."), ("Constant", "Brightness everywhere: a flat colour map, the picture's shapes shown only by the colours.")],
            figs: &[],
        },
    ],
    also: &[],
    jacks: &[
        ("in:r", "Red of the picture to recolour."),
        ("in:g", "Green."),
        ("in:b", "Blue."),
        ("out:r", "Red of the result."),
        ("out:g", "Green."),
        ("out:b", "Blue."),
    ],
    outro: &[],
};

/// `color.rs` `rgb_to_hsv` (h in turns, s, v).
fn rgb_hsv(r: f32, g: f32, b: f32) -> (f32, f32, f32) {
    let mx = r.max(g).max(b);
    let mn = r.min(g).min(b);
    let d = mx - mn;
    let h = if d <= 1e-9 {
        0.0
    } else if mx == r {
        ((g - b) / d).rem_euclid(6.0) / 6.0
    } else if mx == g {
        ((b - r) / d + 2.0) / 6.0
    } else {
        ((r - g) / d + 4.0) / 6.0
    };
    (h, if mx > 1e-9 { d / mx } else { 0.0 }, mx)
}
/// `color.rs` `rgb_colorize_in`.
fn rgbcol(mode: usize, c: [f32; 3], ps: &ParamSet) -> [f32; 3] {
    let (hue, sat, bright, spread, mix, vmode) = (ps.get("hue") / 360.0, ps.get("sat").clamp(0.0, 1.0), ps.get("bright"), ps.get("spread"), ps.get("mix"), ps.idx("vmode"));
    let y = 0.299 * c[0] + 0.587 * c[1] + 0.114 * c[2];
    let v = if vmode == 0 { bright * y.clamp(0.0, 1.0) } else { bright };
    let o = match mode {
        0 => hsv(hue + spread * y, sat, v),
        1 => hsv(hue, sat, v),
        _ => {
            let (h, s0, v0) = rgb_hsv(c[0], c[1], c[2]);
            hsv(h + hue, s0 * sat, v0 * bright)
        }
    };
    [c[0] + mix * (o[0] - c[0]), c[1] + mix * (o[1] - c[1]), c[2] + mix * (o[2] - c[2])]
}
fn rc_grad(u: f32, v: f32, ps: &ParamSet) -> [f32; 3] {
    if v < 0.5 {
        grey(u)
    } else {
        rgbcol(0, grey(u), ps)
    }
}
fn rc_tint(u: f32, v: f32, ps: &ParamSet) -> [f32; 3] {
    if v < 0.5 {
        grey(u)
    } else {
        rgbcol(1, grey(u), ps)
    }
}
fn rc_shift(u: f32, v: f32, ps: &ParamSet) -> [f32; 3] {
    let c = hsv(u, 1.0, 1.0);
    if v < 0.5 {
        c
    } else {
        rgbcol(2, c, ps)
    }
}

static RGBCOL_PICS: Pics = Pics {
    pics: &[Pic { name: "Gradient", f: rc_grad, mark: None }, Pic { name: "Tint", f: rc_tint, mark: None }, Pic { name: "Hue shift", f: rc_shift, mark: None }],
    w: 200.0,
    aspect: 2.5,
};

// ---------------------------------------------------------------------------
// Cosine palettes
// ---------------------------------------------------------------------------

pub static COSPAL: Page = Page {
    tagline: "Colours from a formula of four numbers per colour, the cosine palettes of Iñigo Quílez: smooth, looping gradients that you can shape coefficient by coefficient.",
    intro: &[
        Section {
            id: "overview",
            head: "What it does",
            body: &[
                B::P("Each of red, green and blue follows a cosine wave along a position **t**: colour(t) = **a** + **b** × cos(2π (**c** × t + **d**)). Because the three waves can be out of step, the colour changes as t moves, and because cosines repeat, the colours loop smoothly. The seven presets are classic sets; every coefficient can then be edited."),
                B::Fig(Fig::Pics(&COSPAL_PICS), "The seven presets for t from 0 (left) to 1 (right), and the palette now (coefficients and Phase as set)."),
                B::Fig(Fig::Plot(&COSPAL_CURVES), "The palette now: red, green and blue against t (Phase included)."),
                B::P("What t is: the **Phase**, plus the picture's brightness if anything is patched into R, G, B (the picture is recoloured by its brightness), plus the position across the picture if **Grad** is on (a gradient). With nothing patched and Grad off, the output is one solid colour, and turning Phase runs it through the palette."),
            ],
        },
        Section {
            id: "coeffs",
            head: "The four coefficients",
            body: &[B::Terms(&[
                ("a (offset)", "The middle of each channel's wave: its average level. Raising a for one channel tints the whole palette towards that colour."),
                ("b (amplitude)", "How far each channel swings either side of a: the palette's contrast. 0 makes that channel flat."),
                ("c (frequency)", "How many times each channel's wave repeats as t goes from 0 to 1. 1 gives one loop; 2 makes that channel cycle twice as fast, giving more varied colours."),
                ("d (phase)", "Where each channel's wave starts. Differences in d between R, G and B decide which colours follow which: equal d's give greys, spread d's give rainbows."),
            ])],
        },
    ],
    groups: &[],
    settings: &[
        Setting {
            key: "preset",
            does: "Loads one of the seven classic coefficient sets into the twelve coefficients below (they can be edited afterwards). The arrows on the module's face step through them. As t goes from 0 to 1:",
            about: "",
            choices: &[
                ("Palette 1", "The rainbow: every hue in turn at full strength (red, violet, blue, cyan, green, yellow, back to red)."),
                ("Palette 2", "Warm to cold: peach, brown, a dark navy, sky blue, nearly white, back to peach."),
                ("Palette 3", "Teal into black, then dark red, rose and white, back to teal."),
                ("Palette 4", "Lime and yellow, through orange and brown into near black, then teal and pale green."),
                ("Palette 5", "Peach and mauve into near black, then brown, orange and gold: embers."),
                ("Palette 6", "Vivid and busy (red cycles twice, blue stays at half): green-teal, magenta, blue, yellow, green."),
                ("Palette 7", "Soft, small swings around a pinkish grey: coral, crimson, coral, pale green."),
            ],
            figs: &[],
        },
        Setting { key: "ar", does: "Red's offset (see *The four coefficients*): the middle of the red wave.", about: "", choices: &[], figs: &[] },
        Setting { key: "ag", does: "Green's offset: the middle of the green wave.", about: "", choices: &[], figs: &[] },
        Setting { key: "ab", does: "Blue's offset: the middle of the blue wave.", about: "", choices: &[], figs: &[] },
        Setting { key: "br", does: "Red's amplitude: how far the red wave swings.", about: "", choices: &[], figs: &[] },
        Setting { key: "bg", does: "Green's amplitude.", about: "", choices: &[], figs: &[] },
        Setting { key: "bb", does: "Blue's amplitude.", about: "", choices: &[], figs: &[] },
        Setting { key: "cr", does: "Red's frequency: how many red cycles over t from 0 to 1.", about: "", choices: &[], figs: &[] },
        Setting { key: "cg", does: "Green's frequency.", about: "", choices: &[], figs: &[] },
        Setting { key: "cb", does: "Blue's frequency.", about: "", choices: &[], figs: &[] },
        Setting { key: "dr", does: "Red's phase: where the red wave starts, in turns.", about: "", choices: &[], figs: &[] },
        Setting { key: "dg", does: "Green's phase.", about: "", choices: &[], figs: &[] },
        Setting { key: "db", does: "Blue's phase.", about: "", choices: &[], figs: &[] },
        Setting { key: "grad", does: "Adds the position across the picture (0 at the left edge, 1 at the right) to t: the palette is laid out as a horizontal gradient (on top of the picture's brightness, if a picture is patched).", about: "", choices: &[], figs: &[] },
        Setting { key: "phase", does: "Shifts t: the colours slide along the palette. Modulate it and the colours cycle.", about: "", choices: &[], figs: &[] },
    ],
    also: &[],
    jacks: &[
        ("in:r", "The picture to colour by its brightness, red (with G and B: its luma is added to t). Unpatched (all three): a solid colour or the Grad."),
        ("in:g", "The picture's green."),
        ("in:b", "The picture's blue."),
        ("out:r", "Red of the palette's colour."),
        ("out:g", "Green."),
        ("out:b", "Blue."),
    ],
    outro: &[],
};

/// `color.rs` `COS_PRESETS` (a, b, c, d; each R, G, B).
const COS_PRESETS: [[[f32; 3]; 4]; 7] = [
    [[0.5, 0.5, 0.5], [0.5, 0.5, 0.5], [1.0, 1.0, 1.0], [0.00, 0.33, 0.67]],
    [[0.5, 0.5, 0.5], [0.5, 0.5, 0.5], [1.0, 1.0, 1.0], [0.00, 0.10, 0.20]],
    [[0.5, 0.5, 0.5], [0.5, 0.5, 0.5], [1.0, 1.0, 1.0], [0.30, 0.20, 0.20]],
    [[0.5, 0.5, 0.5], [0.5, 0.5, 0.5], [1.0, 1.0, 0.5], [0.80, 0.90, 0.30]],
    [[0.5, 0.5, 0.5], [0.5, 0.5, 0.5], [1.0, 0.7, 0.4], [0.00, 0.15, 0.20]],
    [[0.5, 0.5, 0.5], [0.5, 0.5, 0.5], [2.0, 1.0, 0.0], [0.50, 0.20, 0.25]],
    [[0.8, 0.5, 0.4], [0.2, 0.4, 0.2], [2.0, 1.0, 1.0], [0.00, 0.25, 0.25]],
];
fn cos_ch(k: &[[f32; 3]; 4], c: usize, t: f32) -> f32 {
    k[0][c] + k[1][c] * (std::f32::consts::TAU * (k[2][c] * t + k[3][c])).cos()
}
fn cos_preset(i: usize, u: f32) -> [f32; 3] {
    let k = &COS_PRESETS[i];
    [cos_ch(k, 0, u), cos_ch(k, 1, u), cos_ch(k, 2, u)]
}
fn cos_now_k(ps: &ParamSet) -> [[f32; 3]; 4] {
    let g = |k: &str| ps.get(k);
    [[g("ar"), g("ag"), g("ab")], [g("br"), g("bg"), g("bb")], [g("cr"), g("cg"), g("cb")], [g("dr"), g("dg"), g("db")]]
}
fn cp0(u: f32, _: f32, _: &ParamSet) -> [f32; 3] {
    cos_preset(0, u)
}
fn cp1(u: f32, _: f32, _: &ParamSet) -> [f32; 3] {
    cos_preset(1, u)
}
fn cp2(u: f32, _: f32, _: &ParamSet) -> [f32; 3] {
    cos_preset(2, u)
}
fn cp3(u: f32, _: f32, _: &ParamSet) -> [f32; 3] {
    cos_preset(3, u)
}
fn cp4(u: f32, _: f32, _: &ParamSet) -> [f32; 3] {
    cos_preset(4, u)
}
fn cp5(u: f32, _: f32, _: &ParamSet) -> [f32; 3] {
    cos_preset(5, u)
}
fn cp6(u: f32, _: f32, _: &ParamSet) -> [f32; 3] {
    cos_preset(6, u)
}
fn cp_now(u: f32, _: f32, ps: &ParamSet) -> [f32; 3] {
    let k = cos_now_k(ps);
    let t = u + ps.get("phase");
    [cos_ch(&k, 0, t), cos_ch(&k, 1, t), cos_ch(&k, 2, t)]
}
fn cc_r(t: f32, ps: &ParamSet) -> f32 {
    cos_ch(&cos_now_k(ps), 0, t + ps.get("phase"))
}
fn cc_g(t: f32, ps: &ParamSet) -> f32 {
    cos_ch(&cos_now_k(ps), 1, t + ps.get("phase"))
}
fn cc_b(t: f32, ps: &ParamSet) -> f32 {
    cos_ch(&cos_now_k(ps), 2, t + ps.get("phase"))
}

static COSPAL_PICS: Pics = Pics {
    pics: &[
        Pic { name: "Palette 1", f: cp0, mark: None },
        Pic { name: "Palette 2", f: cp1, mark: None },
        Pic { name: "Palette 3", f: cp2, mark: None },
        Pic { name: "Palette 4", f: cp3, mark: None },
        Pic { name: "Palette 5", f: cp4, mark: None },
        Pic { name: "Palette 6", f: cp5, mark: None },
        Pic { name: "Palette 7", f: cp6, mark: None },
        Pic { name: "Now", f: cp_now, mark: None },
    ],
    w: 150.0,
    aspect: 5.0,
};

static COSPAL_CURVES: Plot = Plot {
    curves: &[Curve { name: "R", f: cc_r }, Curve { name: "G", f: cc_g }, Curve { name: "B", f: cc_b }],
    x: (0.0, 1.0),
    y: (-0.1, 1.1),
    log_x: false,
    x_name: "t",
    y_name: "",
    x_marks: &[(0.0, "0"), (0.5, "0.5"), (1.0, "1")],
    y_marks: &[(0.0, "0"), (1.0, "1")],
    apart: false,
    stack: false,
    h: 110.0,
};

// ---------------------------------------------------------------------------
// HSV → RGB, RGB → HSV / luma, RGB levels
// ---------------------------------------------------------------------------

pub static HSV2RGB: Page = Page {
    tagline: "Builds a colour from three signals: hue, saturation and value.",
    intro: &[Section {
        id: "overview",
        head: "What it does",
        body: &[
            B::P("Hue, saturation and value (HSV) describe a colour the way people think of it: **which** colour (the hue, going round the colour circle), **how strong** (the saturation, from grey to vivid) and **how light** (the value, from black to full). This module turns three such signals into R, G and B. Patch a ramp or an oscillator into Hue and every level becomes a different colour; patch a shape into Value and the colour shows only inside the shape."),
            B::Fig(Fig::Pics(&HSV_PICS), "Hue across (one turn, 0 to 1 V), value down (1 at the top, 0 at the bottom), with the Saturation and Hue shift set now."),
        ],
    }],
    groups: &[],
    settings: &[
        Setting { key: "s", does: "The saturation when nothing is patched into Sat: 1 full colour, 0 grey.", about: "", choices: &[], figs: &[] },
        Setting { key: "v", does: "The value (brightness) when nothing is patched into Value: 1 full, 0 black, up to 2 beyond white.", about: "", choices: &[], figs: &[] },
        Setting { key: "hue", does: "Added to the Hue input, in turns: 0.5 turns every colour to its opposite (red to cyan). Modulate it and all colours cycle.", about: "", choices: &[], figs: &[] },
    ],
    also: &[],
    jacks: &[
        ("h", "The hue: 1 V is one turn of the colour circle (0 red, 0.33 green, 0.67 blue, 1 red again); it keeps going round past 1."),
        ("s", "The saturation, 0 to 1 (unpatched: the Saturation knob)."),
        ("v", "The value, 0 to 2 (unpatched: the Value knob)."),
        ("r", "Red."),
        ("g", "Green."),
        ("b", "Blue."),
    ],
    outro: &[],
};

fn hsv_pic(u: f32, v: f32, ps: &ParamSet) -> [f32; 3] {
    hsv(u + ps.get("hue"), ps.get("s").clamp(0.0, 1.0), 1.0 - v)
}

static HSV_PICS: Pics = Pics { pics: &[Pic { name: "", f: hsv_pic, mark: None }], w: 320.0, aspect: 2.0 };

pub static RGB2HSV: Page = Page {
    tagline: "Takes a colour picture apart into hue, saturation, value and luma.",
    intro: &[Section {
        id: "overview",
        head: "What it does",
        body: &[
            B::P("The reverse of HSV → RGB, plus the brightness a TV sees. Each output is a signal you can work on separately: turn the hue with a mixer or an offset and rebuild the picture with HSV → RGB; key on the saturation (pick out only the vivid parts); use the luma as a black-and-white version of the picture."),
            B::Terms(&[
                ("Hue", "Which colour, 0 to 1 around the colour circle (0 red, 0.33 green, 0.67 blue). Greys have no hue and give 0."),
                ("Saturation", "How strong the colour is: (max − min) ÷ max of R, G, B, from 0 (grey) to 1."),
                ("Value", "The largest of R, G and B: a pure red and a white have the same value."),
                ("Luma", "The brightness as a TV weighs it: 0.299 R + 0.587 G + 0.114 B (ITU-R BT.601). A pure blue has a low luma, a pure green a high one, although both have value 1."),
            ]),
        ],
    }],
    groups: &[],
    settings: &[],
    also: &[],
    jacks: &[
        ("r", "Red of the picture."),
        ("g", "Green of the picture."),
        ("b", "Blue of the picture."),
        ("h", "Hue, 0 to 1."),
        ("s", "Saturation, 0 to 1."),
        ("v", "Value (the largest channel)."),
        ("y", "Luma (BT.601)."),
    ],
    outro: &[],
};

pub static RGB_LEVELS: Page = Page {
    tagline: "Gain and offset for each of red, green and blue, then one master level: colour balance, inversion, contrast.",
    intro: &[Section {
        id: "overview",
        head: "What it does",
        body: &[
            B::P("Each channel is multiplied by its gain and shifted by its offset, then all three are multiplied by Master: out = Master × (gain × in + offset). It is the simplest colour corrector: lower blue's gain to warm a picture, raise one channel's offset to tint the blacks, set a gain to −1 and its offset to 1 to invert that channel."),
            B::Fig(Fig::Plot(&LEVELS_PLOT), "Each channel's output against its input, with the settings now."),
        ],
    }],
    groups: &[],
    settings: &[
        Setting { key: "gr", does: "Red's gain: 1 unchanged, 2 twice as strong, 0 no red, negative inverted (−1 with offset 1 turns red upside down: 0 becomes 1).", about: "", choices: &[], figs: &[] },
        Setting { key: "gg", does: "Green's gain.", about: "", choices: &[], figs: &[] },
        Setting { key: "gb", does: "Blue's gain.", about: "", choices: &[], figs: &[] },
        Setting { key: "or", does: "Red's offset, added after the gain: lifts (or lowers) red everywhere, blacks included.", about: "", choices: &[], figs: &[] },
        Setting { key: "og", does: "Green's offset.", about: "", choices: &[], figs: &[] },
        Setting { key: "ob", does: "Blue's offset.", about: "", choices: &[], figs: &[] },
        Setting { key: "master", does: "Multiplies all three channels at the end: 0.5 halves the picture's level, 0 makes it black.", about: "", choices: &[], figs: &[] },
    ],
    also: &[],
    jacks: &[("in:r", "Red of the picture."), ("in:g", "Green."), ("in:b", "Blue."), ("out:r", "Red: Master × (R gain × R + R offset)."), ("out:g", "Green, the same with G's settings."), ("out:b", "Blue, with B's.")],
    outro: &[],
};

fn lv_r(x: f32, ps: &ParamSet) -> f32 {
    ps.get("master") * (ps.get("gr") * x + ps.get("or"))
}
fn lv_g(x: f32, ps: &ParamSet) -> f32 {
    ps.get("master") * (ps.get("gg") * x + ps.get("og"))
}
fn lv_b(x: f32, ps: &ParamSet) -> f32 {
    ps.get("master") * (ps.get("gb") * x + ps.get("ob"))
}

static LEVELS_PLOT: Plot = Plot {
    curves: &[Curve { name: "R", f: lv_r }, Curve { name: "G", f: lv_g }, Curve { name: "B", f: lv_b }],
    x: (0.0, 1.0),
    y: (-0.2, 1.2),
    log_x: false,
    x_name: "in (V)",
    y_name: "out (V)",
    x_marks: &[(0.0, "0"), (0.5, "0.5"), (1.0, "1")],
    y_marks: &[(0.0, "0"), (0.5, "0.5"), (1.0, "1")],
    apart: false,
    stack: false,
    h: 120.0,
};

// ---------------------------------------------------------------------------
// Mixer (4 ch)
// ---------------------------------------------------------------------------

pub static MIXER: Page = Page {
    tagline: "Adds up to four signals, each at its own level, with a master level and an offset.",
    intro: &[Section {
        id: "overview",
        head: "What it does",
        body: &[
            B::P("out = Master × (Level 1 × In 1 + Level 2 × In 2 + Level 3 × In 3 + Level 4 × In 4) + Offset. A level can be negative, which subtracts that input (an inverted copy). It works on any signals: pictures (overlaid like double exposures), ramps and oscillators (combined into new patterns), control signals (summed modulation)."),
            B::P("Mixing pictures adds their light: two full-white inputs at level 0.5 make white; at level 1 they go beyond white. The default levels (0.5) keep two full-range inputs in range."),
            B::P("Patching the output back into an input makes a feedback loop: every pass adds the signal to itself, a sample later."),
        ],
    }],
    groups: &[],
    settings: &[
        Setting { key: "l#", does: "This input's level: 1 as it comes, 0.5 half, 0 off, negative subtracted (inverted).", about: "", choices: &[], figs: &[] },
        Setting { key: "master", does: "Multiplies the sum: 0 silences everything, 2 doubles it.", about: "", choices: &[], figs: &[] },
        Setting { key: "offset", does: "A fixed voltage added at the end, after Master: lifts the whole result (a brighter black on a picture).", about: "", choices: &[], figs: &[] },
    ],
    also: &[],
    jacks: &[("in#", "An input, at its Level."), ("out", "The sum.")],
    outro: &[],
};

// ---------------------------------------------------------------------------
// Blend (A/B)
// ---------------------------------------------------------------------------

pub static BLEND: Page = Page {
    tagline: "Combines two signals A and B: a crossfade, or one of the blend modes of image editors (multiply, screen, overlay…), by an amount.",
    intro: &[Section {
        id: "overview",
        head: "What it does",
        body: &[
            B::P("Works out a combination of A and B (the **Mode**) and fades from A to that combination by **Amount**: 0 gives A unchanged, 1 the full effect. The Fade input adds to Amount point by point, so a shape or a ramp patched there makes a wipe or a key between A and the effect."),
            B::Fig(Fig::Pics(&BLEND_PICS), "Each mode at full amount with A a ramp left to right and B a ramp top to bottom (both 0 to 1), and the mode and amount now."),
        ],
    }],
    groups: &[],
    settings: &[
        Setting {
            key: "mode",
            does: "How A and B are combined.",
            about: "",
            choices: &[
                ("Crossfade", "B itself: Amount fades from A to B (a dissolve)."),
                ("Add", "A + B: the light of both, burning out to beyond white where both are bright."),
                ("Subtract", "A − B: B takes away from A (can go below black)."),
                ("Multiply", "A × B: each darkens the other, as two slides stacked in a projector; black in either gives black."),
                ("Difference", "|A − B|: black where they are alike, bright where they differ (useful to compare two pictures)."),
                ("Screen", "1 − (1 − A)(1 − B): each lightens the other, as two projectors on one screen; white in either gives white."),
                ("Lighten (max)", "The brighter of A and B at each point."),
                ("Darken (min)", "The darker of A and B at each point."),
                ("Overlay", "Multiply where A is dark, screen where A is light: B adds contrast and texture to A."),
            ],
            figs: &[],
        },
        Setting { key: "amount", does: "How far from A towards the blended result: 0 A only, 1 the full blend, 0.5 halfway. The Fade input adds to it.", about: "", choices: &[], figs: &[] },
    ],
    also: &[],
    jacks: &[
        ("a", "The first signal (what Amount 0 gives)."),
        ("b", "The second signal."),
        ("fade", "Added to Amount point by point (the sum kept between 0 and 1): a key or wipe signal."),
        ("out", "The blend."),
    ],
    outro: &[],
};

/// `mix.rs` `blend_op`.
fn blend_op(mode: usize, a: f32, b: f32) -> f32 {
    match mode {
        1 => a + b,
        2 => a - b,
        3 => a * b,
        4 => (a - b).abs(),
        5 => 1.0 - (1.0 - a) * (1.0 - b),
        6 => a.max(b),
        7 => a.min(b),
        8 => {
            if a < 0.5 {
                2.0 * a * b
            } else {
                1.0 - 2.0 * (1.0 - a) * (1.0 - b)
            }
        }
        _ => b,
    }
}
fn bl(mode: usize, u: f32, v: f32) -> [f32; 3] {
    grey(blend_op(mode, u, v))
}
fn b0(u: f32, v: f32, _: &ParamSet) -> [f32; 3] {
    grey(u + 0.5 * (v - u))
}
fn b1(u: f32, v: f32, _: &ParamSet) -> [f32; 3] {
    bl(1, u, v)
}
fn b2(u: f32, v: f32, _: &ParamSet) -> [f32; 3] {
    bl(2, u, v)
}
fn b3(u: f32, v: f32, _: &ParamSet) -> [f32; 3] {
    bl(3, u, v)
}
fn b4(u: f32, v: f32, _: &ParamSet) -> [f32; 3] {
    bl(4, u, v)
}
fn b5(u: f32, v: f32, _: &ParamSet) -> [f32; 3] {
    bl(5, u, v)
}
fn b6(u: f32, v: f32, _: &ParamSet) -> [f32; 3] {
    bl(6, u, v)
}
fn b7(u: f32, v: f32, _: &ParamSet) -> [f32; 3] {
    bl(7, u, v)
}
fn b8(u: f32, v: f32, _: &ParamSet) -> [f32; 3] {
    bl(8, u, v)
}
fn b_now(u: f32, v: f32, ps: &ParamSet) -> [f32; 3] {
    let k = ps.get("amount").clamp(0.0, 1.0);
    grey(u + k * (blend_op(ps.idx("mode"), u, v) - u))
}

static BLEND_PICS: Pics = Pics {
    pics: &[
        Pic { name: "Crossfade (at 0.5)", f: b0, mark: None },
        Pic { name: "Add", f: b1, mark: None },
        Pic { name: "Subtract", f: b2, mark: None },
        Pic { name: "Multiply", f: b3, mark: None },
        Pic { name: "Difference", f: b4, mark: None },
        Pic { name: "Screen", f: b5, mark: None },
        Pic { name: "Lighten", f: b6, mark: None },
        Pic { name: "Darken", f: b7, mark: None },
        Pic { name: "Overlay", f: b8, mark: None },
        Pic { name: "Now", f: b_now, mark: None },
    ],
    w: 110.0,
    aspect: 4.0 / 3.0,
};

// ---------------------------------------------------------------------------
// VCA / ring mod
// ---------------------------------------------------------------------------

pub static VCA: Page = Page {
    tagline: "Multiplies a signal by a control voltage: a volume knob that another signal turns, or, with Bias at 0, a ring modulator.",
    intro: &[Section {
        id: "overview",
        head: "What it does",
        body: &[
            B::P("A **VCA** (voltage-controlled amplifier) sets a signal's level with another signal: out = In × (Bias + Gain × CV). With a shape patched into CV, the input shows only inside the shape (a mask); with an envelope, the picture flashes up and fades on each beat; with an LFO, it pulses."),
            B::P("With Bias at 0 and a CV that goes negative as well as positive, the module multiplies the two signals outright, sign included: a **ring modulator**. Two oscillators multiplied give a checkerboard or a moiré; on sound, the sum and difference of the two frequencies (the metallic tone of early electronic music)."),
            B::P("With CV unpatched it counts as 1 V: the module is then a fixed amplifier, out = In × (Bias + Gain)."),
        ],
    }],
    groups: &[],
    settings: &[
        Setting { key: "gain", does: "How much the CV changes the level: with Gain 1, Bias 0 and CV going from 0 to 1 V, the output goes from silent to the full input. Negative values invert the effect.", about: "", choices: &[], figs: &[] },
        Setting { key: "bias", does: "A level the CV is added to: with Bias 0.5 the input never drops below half, whatever the CV does. 0 for a full mask or a ring modulator.", about: "", choices: &[], figs: &[] },
    ],
    also: &[],
    jacks: &[("in", "The signal to set the level of."), ("cv", "The control voltage (unpatched: 1 V)."), ("out", "In × (Bias + Gain × CV).")],
    outro: &[],
};

// ---------------------------------------------------------------------------
// Keyer, Keyer (RGB)
// ---------------------------------------------------------------------------

pub static KEYER: Page = Page {
    tagline: "Cuts one signal into another where a key signal is bright: the foreground over the background, as a TV studio's keyer puts a caption or a weather map behind a presenter.",
    intro: &[Section {
        id: "overview",
        head: "What it does",
        body: &[
            B::P("A **key** decides, point by point, which of two pictures shows. Where the key signal is above the **Threshold**, the foreground shows; below it, the background; within **Softness** of the threshold, a mix of the two, so the edge is smooth. With nothing patched into Key, the foreground keys itself: its own bright parts cut into the background (a **luma key**: white text over a picture)."),
            B::Fig(Fig::Plot(&KEY_CURVE), "How much foreground shows (the key out) against the key signal, with the threshold, softness and invert set now."),
        ],
    }],
    groups: &[],
    settings: &[
        Setting { key: "thr", does: "The key level where foreground and background are half and half. Above it, more foreground; below, more background.", about: "", choices: &[], figs: &[] },
        Setting { key: "soft", does: "How wide the change from background to foreground is, in volts of the key signal: small values give a hard edge, large ones a gentle blend (and let parts of the background through the foreground).", about: "", choices: &[], figs: &[] },
        Setting { key: "inv", does: "Swaps the sides: the foreground shows where the key is below the threshold (the dark parts key in).", about: "", choices: &[], figs: &[] },
    ],
    also: &[],
    jacks: &[
        ("fg", "The foreground: what shows where the key is high."),
        ("bg", "The background: what shows where the key is low."),
        ("in:key", "The key signal (unpatched: the foreground itself)."),
        ("out", "The keyed result."),
        ("out:key", "How much foreground shows, 0 to 1: the key, usable as a mask for other modules."),
    ],
    outro: &[],
};

fn key_amt(k: f32, ps: &ParamSet) -> f32 {
    let a = ((k - ps.get("thr")) / ps.get("soft").max(1e-4) + 0.5).clamp(0.0, 1.0);
    if ps.on("inv") {
        1.0 - a
    } else {
        a
    }
}

static KEY_CURVE: Plot = Plot {
    curves: &[Curve { name: "Foreground", f: key_amt }],
    x: (-0.5, 1.5),
    y: (-0.1, 1.1),
    log_x: false,
    x_name: "key signal (V)",
    y_name: "",
    x_marks: &[(0.0, "0"), (0.5, "0.5"), (1.0, "1")],
    y_marks: &[(0.0, "BG"), (1.0, "FG")],
    apart: false,
    stack: false,
    h: 100.0,
};

pub static KEYER_RGB: Page = Page {
    tagline: "The Keyer for colour pictures: an R, G, B foreground keyed over an R, G, B background.",
    intro: &[Section {
        id: "overview",
        head: "What it does",
        body: &[
            B::P("The same key as the Keyer, applied to all three colour channels at once: where the key signal is above the Threshold the foreground picture shows, below it the background, with a soft edge of Softness. With nothing patched into Key, the foreground's own brightness (its luma, 0.299 R + 0.587 G + 0.114 B) is the key."),
            B::Fig(Fig::Plot(&KEY_CURVE), "How much foreground shows against the key signal, with the settings now."),
        ],
    }],
    groups: &[],
    settings: &[
        Setting { key: "thr", does: "The key level where the two pictures are half and half.", about: "", choices: &[], figs: &[] },
        Setting { key: "soft", does: "How wide the change from background to foreground is, in volts of the key signal.", about: "", choices: &[], figs: &[] },
        Setting { key: "inv", does: "Swaps the sides: the foreground shows where the key is low.", about: "", choices: &[], figs: &[] },
    ],
    also: &[],
    jacks: &[
        ("fr", "Foreground red."),
        ("fg", "Foreground green."),
        ("fb", "Foreground blue."),
        ("br", "Background red."),
        ("bg", "Background green."),
        ("bb", "Background blue."),
        ("in:key", "The key signal (unpatched: the foreground's luma)."),
        ("r", "The keyed result's red."),
        ("g", "Green."),
        ("b", "Blue."),
        ("out:key", "How much foreground shows, 0 to 1."),
    ],
    outro: &[],
};

// ---------------------------------------------------------------------------
// Picture in picture
// ---------------------------------------------------------------------------

pub static PIP: Page = Page {
    tagline: "A small picture inset over a large one, in a box you place, size, crop and frame, as a vision mixer's picture-in-picture.",
    intro: &[Section {
        id: "overview",
        head: "What it does",
        body: &[
            B::P("Shrinks the **Inset** picture into a box and lays it over the **Background**: a news anchor's corner window, a video call's self view. The box can be cropped (the box shrinks while the picture inside stays put, as on a studio mixer), its content zoomed and moved, its shape rounded, and it can have a border and a drop shadow."),
            B::Fig(Fig::Pics(&PIP_PICS), "With the settings now: a colour field as the background and a grey grid as the inset (Crop, View, border and shadow included)."),
            B::P("It works a frame at a time on whole pictures, like the Digital FX: its settings are read once per frame. **px** below are pixels of the 720-wide picture."),
        ],
    }],
    groups: &[
        ("Position", &[B::P("Where the inset is and how big. The box's height is Size × the picture's height; its width follows the 4:3 shape × Aspect.")]),
        ("Crop", &[B::P("Cut the inset's edges off. The box shrinks from that side; the picture inside does not move or rescale.")]),
        ("View", &[B::P("What part of the inset picture shows inside the box: zoom into it and move around, the box itself staying where it is.")]),
        ("Border", &[B::P("A frame of solid colour around the box, outside it.")]),
        ("Shadow", &[B::P("A soft, darkened copy of the box (and border) moved behind it, as if the inset floated above the background.")]),
    ],
    settings: &[
        Setting { key: "size", does: "The inset's height as a share of the picture's height: 0.35 is a little over a third; 1 fills the height.", about: "", choices: &[], figs: &[] },
        Setting { key: "x", does: "The inset's centre across the picture (0 left edge, 1 right edge; beyond, partly off the screen).", about: "", choices: &[], figs: &[] },
        Setting { key: "y", does: "The inset's centre down the picture (0 top, 1 bottom).", about: "", choices: &[], figs: &[] },
        Setting { key: "aspect", does: "Stretches the inset's width: 1 keeps the 4:3 shape, 1.33 makes it 16:9, below 1 narrower.", about: "", choices: &[], figs: &[] },
        Setting { key: "crop_l", does: "Cuts this share of the inset's width off its left side.", about: "", choices: &[], figs: &[] },
        Setting { key: "crop_r", does: "Cuts this share off its right side.", about: "", choices: &[], figs: &[] },
        Setting { key: "crop_t", does: "Cuts this share of its height off the top.", about: "", choices: &[], figs: &[] },
        Setting { key: "crop_b", does: "Cuts this share off the bottom.", about: "", choices: &[], figs: &[] },
        Setting { key: "vzoom", does: "Zooms into the inset picture inside its box, about its centre (1 to 8 times).", about: "", choices: &[], figs: &[] },
        Setting { key: "vx", does: "Moves the zoomed view across the inset picture (−0.5 to 0.5 of its width).", about: "", choices: &[], figs: &[] },
        Setting { key: "vy", does: "Moves the zoomed view up or down the inset picture.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "shape",
            does: "The box's shape.",
            about: "",
            choices: &[
                ("Rectangle", "Square corners."),
                ("Rounded rectangle", "Rounded corners (Corner radius)."),
                ("Ellipse", "An oval filling the box."),
                ("Diamond", "A rhombus touching the middle of each side."),
            ],
            figs: &[],
        },
        Setting { key: "corner", does: "For the rounded rectangle: the corners' radius as a share of the box's half-size (1 makes the short sides fully round).", about: "", choices: &[], figs: &[] },
        Setting { key: "esoft", does: "Softens the box's edge, in pixels (0 hard).", about: "", choices: &[], figs: &[] },
        Setting { key: "bw", does: "The border's width in pixels, outside the box (0 none).", about: "", choices: &[], figs: &[] },
        Setting { key: "bh", does: "The border's hue, in degrees (0 red, 120 green, 240 blue).", about: "", choices: &[], figs: &[] },
        Setting { key: "bs", does: "The border's saturation (0 grey or white, 1 full colour).", about: "", choices: &[], figs: &[] },
        Setting { key: "bl", does: "The border's lightness (0 black, 0.5 the full colour, 1 white).", about: "", choices: &[], figs: &[] },
        Setting { key: "sx", does: "How far the shadow is moved to the right (negative: left), in pixels.", about: "", choices: &[], figs: &[] },
        Setting { key: "sy", does: "How far the shadow is moved down (negative: up), in pixels.", about: "", choices: &[], figs: &[] },
        Setting { key: "ssoft", does: "How blurred the shadow's edge is, in pixels.", about: "", choices: &[], figs: &[] },
        Setting { key: "sop", does: "How dark the shadow is: 0 none, 1 solid.", about: "", choices: &[], figs: &[] },
        Setting { key: "sh", does: "The shadow's hue, in degrees.", about: "", choices: &[], figs: &[] },
        Setting { key: "ss", does: "The shadow's saturation (0: a grey or black shadow).", about: "", choices: &[], figs: &[] },
        Setting { key: "sl", does: "The shadow's lightness (0 black).", about: "", choices: &[], figs: &[] },
        Setting { key: "opac", does: "The whole inset's opacity (box, border and shadow): 1 solid, 0.5 half see-through, 0 gone.", about: "", choices: &[], figs: &[] },
    ],
    also: &[],
    jacks: &[
        ("in:r", "The background's red."),
        ("in:g", "The background's green."),
        ("in:b", "The background's blue."),
        ("out:r", "The result's red."),
        ("out:g", "Green."),
        ("out:b", "Blue."),
        ("ir", "The inset's red."),
        ("ig", "The inset's green."),
        ("ib", "The inset's blue."),
        ("k", "The inset's key: 1 over the box and its border, 0 elsewhere (for keying other modules to it)."),
    ],
    outro: &[],
};

/// `vfeedback.rs` `shape_sd`.
fn shape_sd(shape: usize, x: f32, y: f32, hx: f32, hy: f32, rad: f32) -> f32 {
    let (ax, ay) = (x.abs(), y.abs());
    match shape {
        1 => {
            let r = rad.min(hx).min(hy).max(0.0);
            let (qx, qy) = (ax - hx + r, ay - hy + r);
            (qx.max(0.0).powi(2) + qy.max(0.0).powi(2)).sqrt() + qx.max(qy).min(0.0) - r
        }
        2 => {
            let (u, v) = (ax / hx.max(1e-6), ay / hy.max(1e-6));
            let k = (u * u + v * v).sqrt();
            let g = ((u / hx.max(1e-6)).powi(2) + (v / hy.max(1e-6)).powi(2)).sqrt().max(1e-6) / k.max(1e-6);
            (k - 1.0) / g
        }
        3 => {
            let n = (hx * hx + hy * hy).sqrt().max(1e-6);
            (ax * hy + ay * hx - hx * hy) / n
        }
        _ => {
            let (qx, qy) = (ax - hx, ay - hy);
            (qx.max(0.0).powi(2) + qy.max(0.0).powi(2)).sqrt() + qx.max(qy).min(0.0)
        }
    }
}
/// The Picture in picture's result at (u, v) (`vfeedback.rs` `Pip::run`, a 480-row picture),
/// over the colour field, the inset a grey grid.
fn pip_pic(u: f32, v: f32, ps: &ParamSet) -> [f32; 3] {
    const ASPECT: f32 = 4.0 / 3.0;
    let hf = 480.0;
    let g = |k: &str| ps.get(k);
    let (size, px, py, asp) = (g("size").max(0.0), g("x"), g("y"), g("aspect").max(0.05));
    let (cl, cr, ct, cb) = (g("crop_l").clamp(0.0, 0.49), g("crop_r").clamp(0.0, 0.49), g("crop_t").clamp(0.0, 0.49), g("crop_b").clamp(0.0, 0.49));
    let (vz, vx, vy) = (g("vzoom").max(0.05), g("vx"), g("vy"));
    let (shape, rad, soft) = (ps.idx("shape").min(3), g("corner").max(0.0), g("esoft").max(0.01) / hf);
    let bw = g("bw").max(0.0) / hf;
    let hsl = |h: f32, s: f32, l: f32| -> [f32; 3] {
        let c = hsv(h, 1.0, 1.0);
        let k = |x: f32| {
            let x = l + s * (x - 0.5) * (1.0 - (2.0 * l - 1.0).abs());
            x.clamp(0.0, 1.0)
        };
        [k(c[0]), k(c[1]), k(c[2])]
    };
    let bcol = hsl(g("bh") / 360.0, g("bs"), g("bl"));
    let (sx, sy, ssoft, sop) = (g("sx") / hf, g("sy") / hf, g("ssoft").max(0.0) / hf, g("sop").clamp(0.0, 1.0));
    let scol = hsl(g("sh") / 360.0, g("ss"), g("sl"));
    let opac = g("opac").clamp(0.0, 1.0);
    let (iw, ih) = (size * ASPECT * asp, size);
    let (x0, y0) = (px * ASPECT - iw * 0.5, py - ih * 0.5);
    let (bx0, bx1, by0, by1) = (x0 + cl * iw, x0 + (1.0 - cr) * iw, y0 + ct * ih, y0 + (1.0 - cb) * ih);
    let (bcx, bcy, hx, hy) = (0.5 * (bx0 + bx1), 0.5 * (by0 + by1), 0.5 * (bx1 - bx0).max(0.0), 0.5 * (by1 - by0).max(0.0));
    let rad_u = rad * hx.min(hy);
    let cov = |d: f32, e: f32| (0.5 - d / e.max(1e-6)).clamp(0.0, 1.0);
    let (xx, yy) = (u * ASPECT, v);
    let mut o = field(u, 0.25 + 0.5 * v);
    let d = shape_sd(shape, xx - bcx, yy - bcy, hx, hy, rad_u);
    let ok = hx > 0.0 && hy > 0.0;
    let a_box = if ok { cov(d, soft) } else { 0.0 };
    let a_all = if ok { cov(d - bw, soft) } else { 0.0 };
    if sop > 0.0 && ok {
        let ds = shape_sd(shape, xx - bcx - sx, yy - bcy - sy, hx, hy, rad_u) - bw;
        let a_sh = cov(ds, soft + 2.0 * ssoft) * sop * opac * (1.0 - a_all);
        for k in 0..3 {
            o[k] += a_sh * (scol[k] - o[k]);
        }
    }
    if a_all > 0.0 {
        let ab = (a_all - a_box) * opac;
        for k in 0..3 {
            o[k] += ab * (bcol[k] - o[k]);
        }
        if a_box > 0.0 {
            let (iu, iv) = ((xx - x0) / iw.max(1e-6), (yy - y0) / ih.max(1e-6));
            let (cu, cv) = (0.5 + (iu - 0.5) / vz + vx, 0.5 + (iv - 0.5) / vz + vy);
            let src = if (0.0..=1.0).contains(&cu) && (0.0..=1.0).contains(&cv) {
                let gx = ((cu * 8.0).fract() < 0.08) || ((cv * 6.0).fract() < 0.1);
                grey(if gx { 0.95 } else { 0.25 + 0.4 * cu })
            } else {
                [0.0; 3]
            };
            let a = a_box * opac;
            for k in 0..3 {
                o[k] += a * (src[k] - o[k]);
            }
        }
    }
    o
}

static PIP_PICS: Pics = Pics { pics: &[Pic { name: "", f: pip_pic, mark: None }], w: 360.0, aspect: 4.0 / 3.0 };

// ---------------------------------------------------------------------------
// Quad square fader
// ---------------------------------------------------------------------------

pub static QUADFADE: Page = Page {
    tagline: "Mixes four colour pictures by moving one point between them, as the joystick of a vector synthesizer mixes four sounds.",
    intro: &[Section {
        id: "overview",
        head: "What it does",
        body: &[
            B::P("The four inputs A, B, C and D sit at the corners of a square (or the points of a diamond). A point inside it, set by X and Y, by dragging on the pad on the module's face, or by the automatic Motion, decides the mix: at a corner you see only that input; in between, a blend weighted by how close the point is to each corner."),
            B::Fig(Fig::Pics(&QUAD_PICS), "The weight of each input over the pad (white = 1) for the layout and law set now; the ring is the point now (X, Y; Motion not shown)."),
            B::P("The four weights are outputs too, so the point can steer anything else at the same time: four levels that always add up to one (with the linear law)."),
        ],
    }],
    groups: &[],
    settings: &[
        Setting { key: "x", does: "The point's position left to right (0 the left side, 1 the right).", about: "", choices: &[], figs: &[] },
        Setting { key: "y", does: "The point's position bottom to top (0 the bottom, 1 the top).", about: "", choices: &[], figs: &[] },
        Setting {
            key: "layout",
            does: "Where the four inputs sit.",
            about: "",
            choices: &[
                ("Corners (A top left, B top right, C bottom left, D bottom right)", "A square with an input at each corner: the centre is an equal mix of all four."),
                ("Diamond (A left, B top, C right, D bottom)", "The square turned 45°, as a vector synth's joystick: pushing the point to one edge gives one input alone."),
            ],
            figs: &[],
        },
        Setting {
            key: "law",
            does: "How the weights change as the point moves.",
            about: "",
            choices: &[
                ("Linear", "Straight crossfades: the weights always add up to 1, so four identical pictures give the same picture anywhere."),
                ("Equal power", "The square roots of the linear weights: the total power stays constant, which keeps the loudness of four different sounds steady. For pictures the mix gets brighter between the corners (up to twice at the centre)."),
                ("Sharp", "The weights raised to the Sharpness and rescaled: the nearest input dominates and the blend zones narrow."),
                ("Nearest (cut)", "Only the nearest input, nothing mixed: the pad becomes a four-way switch."),
            ],
            figs: &[],
        },
        Setting { key: "sharp", does: "For the Sharp law: how strongly the nearest input wins (1 like Linear, 8 almost a cut).", about: "", choices: &[], figs: &[] },
        Setting { key: "glide", does: "Smooths moves of the X / Y knobs and the pad: the point follows them over this many milliseconds instead of jumping.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "motion",
            does: "Moves the point by itself around the X / Y position.",
            about: "",
            choices: &[
                ("Off", "The point stays where X and Y put it."),
                ("Circle", "Round and round."),
                ("Figure 8", "Along a figure eight (twice as fast up and down as across)."),
                ("Square path", "Along the edges of a square, one side per quarter cycle."),
                ("Random walk", "Wandering smoothly at random."),
            ],
            figs: &[],
        },
        Setting { key: "speed", does: "Cycles of the Motion per second (negative: the other way round).", about: "", choices: &[], figs: &[] },
        Setting { key: "size", does: "How far the Motion takes the point: at 1 it swings half the pad's width either side of X / Y (from the centre, to the edges).", about: "", choices: &[], figs: &[] },
    ],
    also: &[],
    jacks: &[
        ("ar", "Input A's red."),
        ("ag", "Input A's green."),
        ("ab", "Input A's blue."),
        ("br", "Input B's red."),
        ("bg", "Input B's green."),
        ("bb", "Input B's blue."),
        ("cr", "Input C's red."),
        ("cg", "Input C's green."),
        ("cb", "Input C's blue."),
        ("dr", "Input D's red."),
        ("dg", "Input D's green."),
        ("db", "Input D's blue."),
        ("r", "The mix's red."),
        ("g", "The mix's green."),
        ("b", "The mix's blue."),
        ("wa", "Input A's weight (0 to 1)."),
        ("wb", "Input B's weight."),
        ("wc", "Input C's weight."),
        ("wd", "Input D's weight."),
    ],
    outro: &[],
};

/// `quadfade.rs` `weights` (y up).
fn qweights(x: f32, y: f32, layout: usize, law: usize, sharp: f32) -> [f32; 4] {
    let (x, y) = (x.clamp(0.0, 1.0), y.clamp(0.0, 1.0));
    let w = if layout == 1 {
        let (p, q) = (x - 0.5, y - 0.5);
        let (u, v) = ((p + q + 0.5).clamp(0.0, 1.0), (q - p + 0.5).clamp(0.0, 1.0));
        [(1.0 - u) * v, u * v, u * (1.0 - v), (1.0 - u) * (1.0 - v)]
    } else {
        [(1.0 - x) * y, x * y, (1.0 - x) * (1.0 - y), x * (1.0 - y)]
    };
    match law {
        1 => w.map(|v| v.max(0.0).sqrt()),
        2 => {
            let p = w.map(|v| v.max(0.0).powf(sharp.max(1.0)));
            let s: f32 = p.iter().sum();
            if s > 0.0 {
                p.map(|v| v / s)
            } else {
                w
            }
        }
        3 => {
            let mut k = 0;
            for i in 1..4 {
                if w[i] > w[k] {
                    k = i;
                }
            }
            let mut o = [0.0; 4];
            o[k] = 1.0;
            o
        }
        _ => w,
    }
}
fn qw(k: usize, u: f32, v: f32, ps: &ParamSet) -> [f32; 3] {
    grey(qweights(u, 1.0 - v, ps.idx("layout"), ps.idx("law"), ps.get("sharp"))[k].clamp(0.0, 1.0))
}
fn qa(u: f32, v: f32, ps: &ParamSet) -> [f32; 3] {
    qw(0, u, v, ps)
}
fn qb(u: f32, v: f32, ps: &ParamSet) -> [f32; 3] {
    qw(1, u, v, ps)
}
fn qc(u: f32, v: f32, ps: &ParamSet) -> [f32; 3] {
    qw(2, u, v, ps)
}
fn qd(u: f32, v: f32, ps: &ParamSet) -> [f32; 3] {
    qw(3, u, v, ps)
}
fn q_mark(ps: &ParamSet) -> (f32, f32) {
    (ps.get("x"), 1.0 - ps.get("y"))
}

static QUAD_PICS: Pics = Pics {
    pics: &[
        Pic { name: "A", f: qa, mark: Some(q_mark) },
        Pic { name: "B", f: qb, mark: Some(q_mark) },
        Pic { name: "C", f: qc, mark: Some(q_mark) },
        Pic { name: "D", f: qd, mark: Some(q_mark) },
    ],
    w: 120.0,
    aspect: 1.0,
};

// ---------------------------------------------------------------------------
// Sequential switch
// ---------------------------------------------------------------------------

pub static SEQSWITCH: Page = Page {
    tagline: "A rotary switch that a clock turns: each pulse moves it to the next of up to four inputs (or outputs), as the Doepfer A-151.",
    intro: &[Section {
        id: "overview",
        head: "What it does",
        body: &[
            B::P("Works both ways at once. **Four to one**: Out carries one of In 1 to In 4, the one the switch points at. **One to four**: the Common input goes out on the output the switch points at (Out 1 to Out 4), the others sit at 0 V. Each rising edge at Clock moves the switch one step; Reset brings it back to step 1."),
            B::P("Clocked fast, it cuts pictures together line by line or field by field: with H sync as the clock, every line shows the next input in turn (four pictures interleaved in stripes); with V sync, every field; with a divided clock, bands of lines. Clocked by a beat, it switches between scenes on the music."),
        ],
    }],
    groups: &[],
    settings: &[
        Setting { key: "steps", does: "How many positions the switch cycles through, 2 to 4. With fewer steps than the position it is in, it goes back to step 1.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "dir",
            does: "Which way each clock pulse moves the switch.",
            about: "",
            choices: &[
                ("Up", "1, 2, 3, 4, 1, 2… (the A-151's only way)."),
                ("Down", "4, 3, 2, 1, 4…"),
                ("Pendulum", "1, 2, 3, 4, 3, 2, 1, 2… back and forth."),
            ],
            figs: &[],
        },
        Setting { key: "thr", does: "The level Clock and Reset must rise through to count (a Schmitt trigger: ± 0.05 V around it, so a noisy edge counts once). 0.5 V suits gates; for the Sync splitter's sync pulses, which go below black, about −0.15 V.", about: "", choices: &[], figs: &[] },
    ],
    also: &[],
    jacks: &[
        ("in#", "An input; Out carries it while the switch is at its step."),
        ("clock", "Each rising edge through Threshold moves the switch one step (unpatched: stays low, no steps)."),
        ("reset", "A rising edge brings the switch back to step 1 at once."),
        ("common", "Sent to the output of the step the switch is at."),
        ("out", "The input of the current step."),
        ("out#", "Common while the switch is at this step, 0 V otherwise."),
        ("step", "The position as a voltage: 0, ⅓, ⅔ or 1 V for steps 1 to 4."),
    ],
    outro: &[],
};
