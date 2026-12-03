//! (v0.8.163) The Motion graphics help pages: the scan processor (Raster displacement,
//! Line-only / wireframe, Bend / twist / ripple, Zoom / squash / rotate), Afterglow, the luma
//! processors (Colour by brightness bands, Luma folding, Solarize, Colour background, Pattern
//! wipe), Video feedback, Echo trails, Drop shadow / border / outline, and the generators
//! (Lissajous, Moiré, Tunnel, Starfield). Written from the modules' code (`scanproc.rs`,
//! `phosphor.rs`, `lumafx.rs`, `vfeedback.rs`, `mograph.rs`).

use super::digital::ramps;
use super::spacetime::{moving_disc, test_pic_t};
use super::{pm5544, Curve, Fig, Fx, Page, Pic, Pics, Plot, Run, Section, Setting, B};
use ntsc_core::patch::modules::lumafx::{fold, palette, pattern};
use ntsc_core::patch::modules::phosphor::SCREENS;
use ntsc_core::stage::ParamSet;

/// Nothing fed in (the generators).
fn black(_u: f32, _v: f32, _t: u32) -> [f32; 3] {
    [0.0; 3]
}
/// White shapes on black (a title's letters stand in): a bar, a disc, a triangle.
fn shapes(u: f32, v: f32, _t: u32) -> [f32; 3] {
    let (x, y) = ((u - 0.68) * 4.0 / 3.0, v - 0.42);
    let disc = x * x + y * y < 0.022;
    let bar = (0.12..0.5).contains(&u) && (0.3..0.45).contains(&v);
    let tri = (0.5..0.75).contains(&v) && (u - 0.31).abs() < (v - 0.5) * 0.6;
    if disc || bar || tri {
        [1.0; 3]
    } else {
        [0.0; 3]
    }
}

// ---------------------------------------------------------------------------
// The scan processor: what the four share
// ---------------------------------------------------------------------------

const SCAN_ABOUT: Section = Section {
    id: "scan",
    head: "The scan processor",
    body: &[
        B::P("The **Rutt/Etra Scan Processor** (1972) and **Scanimate** (1969) made moving graphics by redrawing a picture on a cathode-ray tube whose beam they steered, and filming the tube. The video only set the beam's brightness; the sweeps that move the beam across and down, normally fixed ramps, went through the machine's processing first: added to other voltages, to the picture itself (Rutt/Etra: bright parts lift the scan lines), multiplied by sines and cosines (rotation), scaled (zoom, squash, flip), bent by function generators. Fewer, spaced sweeps left the lines visible. Colour came after, from a colouriser."),
        B::P("Here every scan line is a path of the beam, one point per picture column, placed by the module's deflection and lit by the picture. The beam's energy per point is kept, so where it moves faster it leaves less light (stretched parts dim, bunched-up parts brighten, as on the tube), and overlapping lines add up. For the tube's glow, patch the output into Afterglow."),
    ],
};

/// The beam settings the four share (the last five of each).
static BEAM: &[Setting] = &[
    Setting { key: "lines", does: "How many scan lines the beam draws over the picture: few lines leave black between them (the raster made visible); many fill the picture.", about: "", choices: &[], figs: &[] },
    Setting {
        key: "z",
        does: "What sets the beam's brightness (the Z input of the tube).",
        about: "",
        choices: &[
            ("Video (colour)", "The picture, in its colours."),
            ("Video brightness (monochrome)", "The picture's brightness, in white."),
            ("Constant (solid lines)", "Every line at full brightness: the pure line drawing."),
        ],
        figs: &[],
    },
    Setting { key: "spot", does: "The beam's spot size in pixels: the drawn lines are blurred to it (0: hairlines).", about: "", choices: &[], figs: &[] },
    Setting { key: "gain", does: "The beam current: how bright the lines are drawn (× the picture).", about: "", choices: &[], figs: &[] },
    Setting { key: "sb", does: "How much the beam's speed sets its brightness: 1 as on the tube (stretched parts dim, bunched-up ones bright), 0 every line evenly lit.", about: "", choices: &[], figs: &[] },
];

static RGB_JACKS: &[(&str, &str)] = &[
    ("in:r", "The picture's red. Any signal works: the three inputs are treated alike."),
    ("in:g", "Green."),
    ("in:b", "Blue."),
    ("out:r", "The result, red."),
    ("out:g", "Green."),
    ("out:b", "Blue."),
];

static DRAW_CHOICES: &[(&str, &str)] = &[
    ("Horizontal lines", "Lines across, as the TV's raster."),
    ("Vertical lines", "Lines down the picture."),
    ("Mesh (both)", "Both: a wireframe mesh."),
];

// ---------------------------------------------------------------------------
// Raster displacement (Rutt/Etra)
// ---------------------------------------------------------------------------

pub static RUTT: Page = Page {
    tagline: "The Rutt/Etra look: the picture's brightness lifts the scan lines, so the picture becomes a landscape of glowing lines.",
    intro: &[
        Section {
            id: "overview",
            head: "What it does",
            body: &[
                B::P("Each scan line is pushed up where the picture under it is bright: a face becomes a relief of lines, as if seen as a landscape from slightly above. This is the Rutt/Etra Scan Processor's signature effect, made by adding the video to the tube's vertical deflection."),
                B::Fig(Fig::Fx(&RUTT_FX), "The PM5544 pattern through the module with the settings now, drawn by the module itself."),
            ],
        },
        SCAN_ABOUT,
    ],
    groups: &[],
    settings: &[
        Setting { key: "amt", does: "How far bright parts lift the lines, in picture heights (negative pushes them down).", about: "", choices: &[], figs: &[] },
        Setting {
            key: "src",
            does: "What lifts the lines.",
            about: "",
            choices: &[("Luma", "The brightness."), ("R", "The red."), ("G", "The green."), ("B", "The blue."), ("Inverted luma", "The darkness: dark parts rise.")],
            figs: &[],
        },
        Setting { key: "smooth", does: "Softens the relief, in pixels: fine detail no longer makes the lines jagged.", about: "", choices: &[], figs: &[] },
        Setting { key: "tilt", does: "The angle the plane is seen at: 1 flat on (lines as far apart as usual), smaller a lower view (the lines crowd together vertically, the relief stands out).", about: "", choices: &[], figs: &[] },
        Setting { key: "lean", does: "The lift also pushes the lines sideways (× the lift): the relief leans, as seen from one side.", about: "", choices: &[], figs: &[] },
        Setting { key: "draw", does: "Which lines are drawn.", about: "", choices: DRAW_CHOICES, figs: &[] },
    ],
    also: &[BEAM],
    jacks: RGB_JACKS,
    outro: &[],
};
static RUTT_FX: Fx = Fx { kind: "rutt", src: pm5544, frames: 1, more: false, with_in: false, w: 360.0 };

// ---------------------------------------------------------------------------
// Line-only / wireframe
// ---------------------------------------------------------------------------

pub static SCANLINES: Page = Page {
    tagline: "Draws only some of the scan lines, with black between them: the raster made visible, a wireframe, or lines that travel over the picture.",
    intro: &[
        Section {
            id: "overview",
            head: "What it does",
            body: &[
                B::P("A TV picture is made of lines; here only a few are drawn, each showing the picture where it passes, the rest black. Horizontal lines give the look of a coarse raster or an old vector display; vertical lines or a mesh, a wireframe. The lines can scroll over the still picture, and a key draws them only where the picture is bright enough."),
                B::Fig(Fig::Fx(&LINES_FX), "The PM5544 pattern through the module with the settings now, drawn by the module itself."),
            ],
        },
        SCAN_ABOUT,
    ],
    groups: &[],
    settings: &[
        Setting { key: "draw", does: "Which lines are drawn.", about: "", choices: DRAW_CHOICES, figs: &[] },
        Setting { key: "key", does: "The lines are drawn only where the picture is brighter than this (0: everywhere): bright shapes in lines, the rest black.", about: "", choices: &[], figs: &[] },
        Setting { key: "scroll", does: "The lines travel over the still picture, in line spacings per second (negative: the other way), each showing the picture where it is now.", about: "", choices: &[], figs: &[] },
        Setting { key: "snap", does: "On: each line sits on a whole row of pixels: crisp, but a scrolling line steps a row at a time. Off: at its exact place, moving smoothly (between two rows it is shared by both, softer).", about: "", choices: &[], figs: &[] },
    ],
    also: &[BEAM],
    jacks: RGB_JACKS,
    outro: &[],
};
static LINES_FX: Fx = Fx { kind: "scanlines", src: pm5544, frames: 1, more: false, with_in: false, w: 360.0 };

// ---------------------------------------------------------------------------
// Bend / twist / ripple
// ---------------------------------------------------------------------------

pub static BEND: Page = Page {
    tagline: "Scanimate's deflection shapes: the scan lines bent into curves, twisted, rippled by travelling waves.",
    intro: &[
        Section {
            id: "overview",
            head: "What it does",
            body: &[
                B::P("Scanimate animated logos and artwork by adding waveforms to the beam's sweeps: a bend curves every line, a twist turns each line a little more than the one above, ripples push the lines with waves that travel. The picture follows the bent raster, and where the lines bunch up it brightens, where they spread it dims."),
                B::Fig(Fig::Fx(&BEND_FX), "The PM5544 pattern through the module with the settings now, drawn by the module itself (the ripples at their start)."),
            ],
        },
        SCAN_ABOUT,
    ],
    groups: &[],
    settings: &[
        Setting { key: "bend", does: "How far the lines curve, in picture heights (negative: the other way).", about: "", choices: &[], figs: &[] },
        Setting {
            key: "shape",
            does: "The curve of the bend along each line.",
            about: "",
            choices: &[
                ("Arc (half sine)", "A smooth arch, highest in the middle."),
                ("Parabola", "A rounder arch with steeper ends."),
                ("S-curve (full sine)", "Up on one half, down on the other."),
                ("Corner (V)", "Straight to a point in the middle: a chevron."),
            ],
            figs: &[],
        },
        Setting { key: "twist", does: "Each line turned about the centre, the angle growing from the top line to the bottom one: in degrees from top to bottom. The picture twists like a ribbon.", about: "", choices: &[], figs: &[] },
        Setting { key: "spin", does: "Turns the whole raster continuously, in degrees per second.", about: "", choices: &[], figs: &[] },
        Setting { key: "rx", does: "Ripple X: how far a wave travelling down the picture pushes the lines sideways (0.1: a twentieth of the picture's height each way).", about: "", choices: &[], figs: &[] },
        Setting { key: "rxf", does: "Ripple X: how many waves down the picture.", about: "", choices: &[], figs: &[] },
        Setting { key: "rxs", does: "Ripple X: how fast the waves travel, in cycles per second (negative: upwards).", about: "", choices: &[], figs: &[] },
        Setting { key: "ry", does: "Ripple Y: how far a wave travelling across the picture pushes the columns up and down (0.1: a twentieth of the picture's height each way).", about: "", choices: &[], figs: &[] },
        Setting { key: "ryf", does: "Ripple Y: how many waves across the picture.", about: "", choices: &[], figs: &[] },
        Setting { key: "rys", does: "Ripple Y: how fast they travel, in cycles per second.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "wave",
            does: "The ripples' waveform.",
            about: "",
            choices: &[("Sine", "Smooth waves."), ("Triangle", "Straight zigzags."), ("Square", "Jumps: the picture torn into shifted bands."), ("Sawtooth", "Slopes and jumps: a shear in steps.")],
            figs: &[],
        },
    ],
    also: &[BEAM],
    jacks: RGB_JACKS,
    outro: &[],
};
static BEND_FX: Fx = Fx { kind: "bend", src: pm5544, frames: 1, more: false, with_in: false, w: 360.0 };

// ---------------------------------------------------------------------------
// Zoom / squash / rotate (deflection)
// ---------------------------------------------------------------------------

pub static DEFLECT: Page = Page {
    tagline: "Zooms, squashes, flips and turns the picture the analog way: by changing the beam's sweeps, so the lines stay lines and the brightness follows.",
    intro: &[
        Section {
            id: "overview",
            head: "What it does",
            body: &[
                B::P("On a tube, the size of the picture is the size of the sweeps that move the beam: shrink the horizontal sweep and the picture squashes; reverse it and it flips; multiply both by a sine and a cosine and it turns. Unlike a digital zoom, the beam keeps its energy: a squashed raster gets brighter and a stretched one dimmer, and zooming in spreads the scan lines apart instead of making pixels bigger. Linearity bends the sweeps' ramps, crowding the picture at the middle or at the edges, as a badly adjusted TV does."),
                B::Fig(Fig::Fx(&DEFLECT_FX), "The PM5544 pattern through the module with the settings now, drawn by the module itself."),
            ],
        },
        SCAN_ABOUT,
    ],
    groups: &[],
    settings: &[
        Setting { key: "hs", does: "The horizontal sweep's size: 1 normal, 0.5 half as wide (and brighter), negative flipped left to right.", about: "", choices: &[], figs: &[] },
        Setting { key: "vs", does: "The vertical sweep's size: 1 normal, negative upside down.", about: "", choices: &[], figs: &[] },
        Setting { key: "rot", does: "Turns the raster, in degrees.", about: "", choices: &[], figs: &[] },
        Setting { key: "spin", does: "Keeps turning it, in degrees per second.", about: "", choices: &[], figs: &[] },
        Setting { key: "x", does: "Moves the raster sideways: 1 is half the picture's width.", about: "", choices: &[], figs: &[] },
        Setting { key: "y", does: "Moves it up or down: 1 is half the picture's height (positive: down).", about: "", choices: &[], figs: &[] },
        Setting { key: "hl", does: "Bends the horizontal sweep: positive crowds the picture in the middle and stretches the sides; negative the other way.", about: "", choices: &[], figs: &[] },
        Setting { key: "vl", does: "Bends the vertical sweep the same way.", about: "", choices: &[], figs: &[] },
    ],
    also: &[BEAM],
    jacks: RGB_JACKS,
    outro: &[],
};
static DEFLECT_FX: Fx = Fx { kind: "deflect", src: pm5544, frames: 1, more: false, with_in: false, w: 360.0 };

// ---------------------------------------------------------------------------
// Afterglow
// ---------------------------------------------------------------------------

pub static AFTERGLOW: Page = Page {
    tagline: "The glow a CRT's phosphor keeps after the beam has passed: moving things leave fading trails, coloured by the phosphor, from a flicker to seconds of radar-screen persistence.",
    intro: &[
        Section {
            id: "overview",
            head: "What it does",
            body: &[
                B::P("A picture tube's screen is coated with a **phosphor**: a material that glows where the electron beam hits it, and keeps glowing for a while after. TV phosphors fade within milliseconds; oscilloscope and radar screens were made to glow for a fraction of a second or many seconds, so a moving dot leaves a trail. The module draws the picture on such a screen, pixel by pixel, and films it the way a camera pointed at the tube would."),
                B::Fig(Fig::Fx(&GLOW_FX), "A white disc moving to the right over ten frames through the module with the settings now, drawn by the module itself."),
                B::P("Phosphors fade by two kinds of law. Some (manganese, europium, terbium activators: P1, P12, P19, P26, P39, P43, the P22 red) fade **exponentially**: the same share of the light is lost in every moment. The zinc sulphides (P2, P4, P7, P11, P20, P31) fade by a **power law**: a bright flash, then a long faint tail, and the brighter the hit, the faster it fades at first. Cascade screens such as P7 have two layers and change colour as they fade: a blue-white flash, then a yellow glow for seconds."),
                B::Fig(Fig::Plot(&GLOW_PLOT), "The light after one full hit of the beam, with the phosphor and Persistence set now (both axes logarithmic: from a millionth of a second to ten seconds, the light down to a millionth)."),
            ],
        },
        Section {
            id: "more",
            head: "What else it models",
            body: &[B::Terms(&[
                ("Saturation", "A screen holds only so much: a beam kept on one place stops brightening it."),
                ("Gun gamma", "The beam current follows the gamma-encoded signal, the light is linear, and the camera encodes it back: a trail at 5 % of the light still reads about 25 % on the signal, as on a real filmed screen."),
                ("Scan timing", "Each row is lit when the beam passes it, the two fields half a frame apart; each frame shows the light given off during it (Exposure shortens the camera's shutter)."),
                ("Halation", "Light scattered in the screen's glass: a soft halo around bright parts."),
            ])],
        },
    ],
    groups: &[(
        "Custom",
        &[B::P("With Phosphor set to Custom: a screen of your own, made of an exponential flash and a glow that fades by a power law, each with its time and colour.")],
    )],
    settings: &[
        Setting {
            key: "screen",
            does: "The phosphor type (the JEDEC P numbers of the tube industry). Times are to 10 % of the light.",
            about: "",
            choices: &[
                ("P1 green, medium (willemite, oscilloscopes)", "Green, exponential, 24 ms: the classic oscilloscope."),
                ("P2 blue-green / green, long (radar)", "A blue-green flash, then a green power-law glow (60 ms)."),
                ("P4 white, medium (B&W TV)", "Blue and yellow layers making white, fast (under a millisecond): black-and-white TV."),
                ("P7 blue-white flash, long yellow glow (radar)", "A blue-white flash (0.05 ms), then a yellow glow fading for seconds: radar screens, the cascade look."),
                ("P11 blue, short (photographic scopes)", "Blue, very fast (0.03 ms): for photographing traces."),
                ("P12 orange, medium-long", "Orange, exponential, 200 ms."),
                ("P19 orange, very long (radar)", "Orange, exponential, 0.7 s: long radar persistence."),
                ("P20 yellow-green, short", "Yellow-green, power law, 1 ms."),
                ("P22 colour TV (R Y2O2S:Eu, G ZnS:Cu, B ZnS:Ag)", "The colour TV screen: red exponential 1.5 ms, green and blue fast power laws. In a colour tube each gun lights its own colour."),
                ("P26 orange, very long (> 1 s)", "Orange, exponential, 1.5 s."),
                ("P31 green, short (oscilloscopes)", "Bright green, fast (0.04 ms): later oscilloscopes, little trail."),
                ("P39 green, long (willemite + As, displays)", "Green, exponential, 150 ms: radar and slow-scan displays."),
                ("P43 yellow-green, medium (Gd2O2S:Tb)", "Yellow-green, exponential, 1.5 ms."),
                ("Custom (flash + glow below)", "Your own: the Custom settings below."),
            ],
            figs: &[],
        },
        Setting {
            key: "tube",
            does: "How the picture excites the screen.",
            about: "",
            choices: &[
                ("Auto (P22 colour, others monochrome)", "A colour tube for P22, a monochrome one for the rest."),
                ("Monochrome (luma, phosphor colour)", "The picture's brightness excites the screen, which glows in the phosphor's own colours."),
                ("Colour (R, G, B guns)", "Each of R, G, B lights its own colour of the phosphor (P22's three; with a single-colour phosphor, its colour three times)."),
            ],
            figs: &[],
        },
        Setting { key: "persist", does: "Scales every decay time: 10 makes the trails ten times longer, 0.1 ten times shorter.", about: "", choices: &[], figs: &[] },
        Setting { key: "beam", does: "The beam current: how hard the picture excites the screen.", about: "", choices: &[], figs: &[] },
        Setting { key: "sat", does: "How quickly the screen fills up: 0 never (a held spot keeps brightening), higher sooner.", about: "", choices: &[], figs: &[] },
        Setting { key: "gamma", does: "The gun's gamma: how the signal's level becomes beam current (2.2 a typical tube).", about: "", choices: &[], figs: &[] },
        Setting { key: "expo", does: "The camera's shutter, as a share of the frame: 1 the whole frame's light; short, with a fast phosphor, shows only the band the beam has just drawn (a rolling bar).", about: "", choices: &[], figs: &[] },
        Setting { key: "halo", does: "How much light scatters in the glass (a halo around bright parts).", about: "", choices: &[], figs: &[] },
        Setting { key: "halo_r", does: "How far the halo spreads, in pixels.", about: "", choices: &[], figs: &[] },
        Setting { key: "cf_t", does: "Custom: the flash's time to 10 %, in ms (exponential).", about: "", choices: &[], figs: &[] },
        Setting { key: "cf_col", does: "Custom: the flash's colour.", about: "", choices: GLOW_COLOURS, figs: &[] },
        Setting { key: "cg_t", does: "Custom: the glow's time to 10 %, in ms.", about: "", choices: &[], figs: &[] },
        Setting { key: "cg_m", does: "Custom: the glow's tail: 1 exponential; above 1 a power law, the higher the shorter its long tail.", about: "", choices: &[], figs: &[] },
        Setting { key: "cg_w", does: "Custom: the glow's share of the light (the flash has the rest).", about: "", choices: &[], figs: &[] },
        Setting { key: "cg_col", does: "Custom: the glow's colour.", about: "", choices: GLOW_COLOURS, figs: &[] },
    ],
    also: &[],
    jacks: &[
        ("in:r", "The picture drawn on the screen, red (or the brightness, on a monochrome tube)."),
        ("in:g", "Green."),
        ("in:b", "Blue."),
        ("trig", "Clear: a rising edge makes the screen dark again."),
        ("out:r", "The filmed screen, red."),
        ("out:g", "Green."),
        ("out:b", "Blue."),
        ("trail", "The trails alone: the light beyond what the current picture excites."),
    ],
    outro: &[],
};
static GLOW_COLOURS: &[(&str, &str)] = &[
    ("Green (525 nm)", "As P1 and P39."),
    ("Yellow-green (555 nm)", "As P20."),
    ("Yellow (560 nm)", "As P7's glow."),
    ("Orange (595 nm)", "As P12, P19 and P26."),
    ("Blue (450 nm)", "As P11."),
    ("Blue-white", "As P7's flash."),
    ("White", "White."),
];
static GLOW_FX: Fx = Fx { kind: "afterglow", src: moving_disc, frames: 10, more: false, with_in: false, w: 360.0 };

/// log10 of the light after a full hit, relative to the light at once, t in ms: each component
/// w·(−dn/dt) (`phosphor::Rt`: exponential, or n-th order kinetics), times × Persistence.
fn glow_decay(t: f32, ps: &ParamSet) -> f32 {
    let scale = ps.get("persist").max(1e-3);
    let si = ps.idx("screen");
    let custom: [(f32, f32, f32); 2];
    let comps: Vec<(f32, f32, f32)> = match SCREENS.get(si) {
        Some(s) if !s.mono.is_empty() => s.mono.iter().map(|c| (c.w, c.t10_ms, c.m)).collect(),
        _ => {
            let gw = ps.get("cg_w").clamp(0.0, 1.0);
            let gm = ps.get("cg_m");
            custom = [(1.0 - gw, ps.get("cf_t"), 0.0), (gw, ps.get("cg_t"), if gm < 1.02 { 0.0 } else { gm })];
            custom.to_vec()
        }
    };
    let light = |t: f32| -> f32 {
        comps
            .iter()
            .map(|&(w, t10, m)| {
                let t10 = (t10 * scale).max(1e-6);
                if m <= 1.0 {
                    let tau = t10 / std::f32::consts::LN_10;
                    w / tau * (-t / tau).exp()
                } else {
                    let a = 1.0 / (m - 1.0);
                    let tau = t10 * a / (10f32.powf(1.0 / m) - 1.0);
                    w / tau * (1.0 + a * t / tau).powf(-m)
                }
            })
            .sum()
    };
    let l0 = light(0.0).max(1e-30);
    (light(t) / l0).max(1e-9).log10()
}
static GLOW_PLOT: Plot = Plot {
    curves: &[Curve { name: "Light", f: glow_decay }],
    x: (0.001, 10_000.0),
    y: (-6.2, 0.3),
    log_x: true,
    x_name: "ms after the hit",
    y_name: "light",
    x_marks: &[(0.001, "1 µs"), (0.01, "10 µs"), (0.1, "0.1 ms"), (1.0, "1 ms"), (10.0, "10 ms"), (100.0, "0.1 s"), (1000.0, "1 s"), (10_000.0, "10 s")],
    y_marks: &[(0.0, "1"), (-2.0, "1 %"), (-4.0, "0.01 %"), (-6.0, "10⁻⁶")],
    apart: false,
    stack: false,
    h: 130.0,
};

// ---------------------------------------------------------------------------
// Colour by brightness bands
// ---------------------------------------------------------------------------

pub static BANDS: Page = Page {
    tagline: "Paints the picture by brightness bands, each a colour of a palette: the colouriser of the analog image processors, thermal-camera colours, colour cycling.",
    intro: &[Section {
        id: "overview",
        head: "What it does",
        body: &[
            B::P("The analog image processors (the Sandin Image Processor, the colourisers behind Scanimate) coloured black-and-white pictures with comparators: each range of brightness switched on its own colour. The module cuts the brightness between Low and High into Bands, each painted a colour from the Palette; Cycle moves the colours through the bands, the classic colour-cycling animation. It works sample by sample, so every setting can be modulated at video rate."),
            B::Fig(Fig::Run(&BANDS_RUN), "Gradients (a grey ramp, a colour sweep, a sky) through the module with the settings now, run by the module itself."),
            B::Fig(Fig::Pics(&PAL_PICS), "The palettes from dark (left) to bright (right), smooth (the bands take colours from them at even steps)."),
        ],
    }],
    groups: &[],
    settings: &[
        Setting { key: "n", does: "How many bands the brightness range is cut into.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "pal",
            does: "The colours the bands take, from the darkest band to the brightest.",
            about: "",
            choices: &[
                ("Rainbow", "Red through yellow, green, blue to violet."),
                ("Thermal (ironbow)", "Black, deep blue, purple, red, orange, yellow, white: a thermal camera."),
                ("Heat", "Black, dark red, orange, yellow, white: glowing metal."),
                ("Scanimate", "Deep blue, cyan, green, yellow, magenta, red, white: the bright colours of 1970s video graphics."),
                ("Neon", "Magenta, cyan, yellow, green, violet."),
                ("Ocean", "Black-blue through blue and teal to white foam."),
                ("Grey steps", "Greys from black to white: posterised black and white."),
                ("Hue span (below)", "A sweep of hues from Hue span start, Hue span width degrees round the colour wheel."),
            ],
            figs: &[],
        },
        Setting { key: "lo", does: "The brightness where the first band starts (darker parts get the first band's colour).", about: "", choices: &[], figs: &[] },
        Setting { key: "hi", does: "The brightness where the last band ends (brighter parts get the last band's colour).", about: "", choices: &[], figs: &[] },
        Setting { key: "off", does: "Turns the palette against the bands, in degrees (360: once round): other colours for the same bands.", about: "", choices: &[], figs: &[] },
        Setting { key: "cyc", does: "Colour cycling: the colours move through the bands, in bands per second (negative: the other way).", about: "", choices: &[], figs: &[] },
        Setting { key: "soft", does: "Blends each band into the next over this share of its width: 0 hard steps, 1 a smooth gradient.", about: "", choices: &[], figs: &[] },
        Setting { key: "sat", does: "The palette's saturation: 0 grey, 1 as designed, above 1 stronger.", about: "", choices: &[], figs: &[] },
        Setting { key: "keep", does: "On: each band's colour at the picture's own brightness (the picture keeps its shading, tinted by bands). Off: flat colours.", about: "", choices: &[], figs: &[] },
        Setting { key: "mix", does: "Dry to wet: 1 the bands, 0 the picture.", about: "", choices: &[], figs: &[] },
        Setting { key: "h0", does: "Hue span: the first band's hue, in degrees.", about: "", choices: &[], figs: &[] },
        Setting { key: "span", does: "Hue span: how far the hues go round the colour wheel from the first band to the last (negative: the other way round; above 360: several times).", about: "", choices: &[], figs: &[] },
    ],
    also: &[],
    jacks: RGB_JACKS,
    outro: &[],
};
static BANDS_RUN: Run = Run { kind: "bands", src: Some(ramps), src2: None, frames: 1, with_in: true, w: 240.0 };

fn pal_at(k: usize, u: f32) -> [f32; 3] {
    palette(k, u * 0.999, 200.0 / 360.0, 0.5, 1.0)
}
fn p0(u: f32, _: f32, _: &ParamSet) -> [f32; 3] {
    pal_at(0, u)
}
fn p1(u: f32, _: f32, _: &ParamSet) -> [f32; 3] {
    pal_at(1, u)
}
fn p2(u: f32, _: f32, _: &ParamSet) -> [f32; 3] {
    pal_at(2, u)
}
fn p3(u: f32, _: f32, _: &ParamSet) -> [f32; 3] {
    pal_at(3, u)
}
fn p4(u: f32, _: f32, _: &ParamSet) -> [f32; 3] {
    pal_at(4, u)
}
fn p5(u: f32, _: f32, _: &ParamSet) -> [f32; 3] {
    pal_at(5, u)
}
fn p6(u: f32, _: f32, _: &ParamSet) -> [f32; 3] {
    pal_at(6, u)
}
fn p7(u: f32, _: f32, ps: &ParamSet) -> [f32; 3] {
    palette(7, u * 0.999, ps.get("h0") / 360.0, ps.get("span") / 360.0, 1.0)
}
static PAL_PICS: Pics = Pics {
    pics: &[
        Pic { name: "Rainbow", f: p0, mark: None },
        Pic { name: "Thermal", f: p1, mark: None },
        Pic { name: "Heat", f: p2, mark: None },
        Pic { name: "Scanimate", f: p3, mark: None },
        Pic { name: "Neon", f: p4, mark: None },
        Pic { name: "Ocean", f: p5, mark: None },
        Pic { name: "Grey steps", f: p6, mark: None },
        Pic { name: "Hue span (now)", f: p7, mark: None },
    ],
    w: 180.0,
    aspect: 6.0,
};

// ---------------------------------------------------------------------------
// Luma folding
// ---------------------------------------------------------------------------

pub static FOLD: Page = Page {
    tagline: "A wavefolder for brightness: gradients turn into several bright and dark bands, contour lines that move as you sweep the bias.",
    intro: &[Section {
        id: "overview",
        head: "What it does",
        body: &[
            B::P("A **wavefolder** (from analog synthesizers) amplifies a signal and, wherever it would go past its limits, folds it back instead of clipping it. On brightness: a smooth gradient, amplified three times, runs up to white, folds back down to black, and up again: three bright and dark bands where there was one ramp. Sweeping the bias moves the folds through the picture: contour lines that crawl over a face."),
            B::Fig(Fig::Plot(&FOLD_PLOT), "The transfer curve with the settings now: the brightness in (across) and out (up)."),
            B::Fig(Fig::Run(&FOLD_RUN), "Gradients through the module with the settings now, run by the module itself."),
        ],
    }],
    groups: &[],
    settings: &[
        Setting { key: "gain", does: "How much the brightness is amplified around Centre before folding: 1 no folds, 3 about three bands, 32 dozens of fine contours.", about: "", choices: &[], figs: &[] },
        Setting { key: "centre", does: "The brightness the amplification is centred on (it stays put).", about: "", choices: &[], figs: &[] },
        Setting { key: "bias", does: "Added after the amplification: shifts the folds through the picture (sweep it for moving contours).", about: "", choices: &[], figs: &[] },
        Setting {
            key: "shape",
            does: "How the brightness folds back at black and white.",
            about: "",
            choices: &[
                ("Triangle (hard fold)", "Straight up and down: sharp-edged contours."),
                ("Sine (soft fold)", "A smooth wave: soft bands."),
                ("Wrap (sawtooth)", "Past white it jumps back to black and climbs again: hard edges on one side."),
                ("Reflect once (clip-fold)", "Folds back once, then holds at black or white."),
            ],
            figs: &[],
        },
        Setting {
            key: "on",
            does: "What is folded.",
            about: "",
            choices: &[
                ("Brightness (colour kept)", "The brightness, the colour differences kept: contours in the picture's own colours."),
                ("R, G, B each", "Each colour on its own: colour contours, psychedelic."),
                ("Brightness -> grey", "The brightness, out in grey."),
            ],
            figs: &[],
        },
        Setting { key: "mix", does: "Dry to wet: 1 folded, 0 the picture.", about: "", choices: &[], figs: &[] },
    ],
    also: &[],
    jacks: RGB_JACKS,
    outro: &[],
};
static FOLD_RUN: Run = Run { kind: "fold", src: Some(ramps), src2: None, frames: 1, with_in: false, w: 300.0 };

fn fold_now(x: f32, ps: &ParamSet) -> f32 {
    let (g, c, b) = (ps.get("gain"), ps.get("centre"), ps.get("bias"));
    fold(ps.idx("shape"), c + g * (x - c) + b)
}
static FOLD_PLOT: Plot = Plot {
    curves: &[Curve { name: "Out", f: fold_now }],
    x: (0.0, 1.0),
    y: (-0.05, 1.05),
    log_x: false,
    x_name: "in",
    y_name: "out",
    x_marks: &[(0.0, "0"), (0.5, "0.5"), (1.0, "1")],
    y_marks: &[(0.0, "0"), (1.0, "1")],
    apart: false,
    stack: false,
    h: 110.0,
};

// ---------------------------------------------------------------------------
// Solarize
// ---------------------------------------------------------------------------

pub static SOLARIZE: Page = Page {
    tagline: "Solarization, the Sabattier effect of the darkroom: the tones bent at a threshold, highlights turned dark or shadows turned light.",
    intro: &[Section {
        id: "overview",
        head: "What it does",
        body: &[
            B::P("Photographers found that exposing a print to light halfway through developing it reverses part of its tones (the **Sabattier effect**, made famous by Man Ray): bright parts turn dark while the shadows stay, with light outlines between. The module bends the tone curve at Threshold: above it (or below it) the tones run backwards, or both sides are stretched into a peak or a dip."),
            B::Fig(Fig::Plot(&SOLAR_PLOT), "The tone curve with the settings now: the level in (across) and out (up)."),
            B::Fig(Fig::Run(&SOLAR_RUN), "Gradients through the module with the settings now, run by the module itself."),
        ],
    }],
    groups: &[],
    settings: &[
        Setting { key: "thr", does: "The level where the curve bends.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "mode",
            does: "The shape of the bent curve.",
            about: "",
            choices: &[
                ("Invert highlights (above)", "Above the threshold the tones run backwards: bright parts turn dark."),
                ("Invert shadows (below)", "Below it they run backwards: dark parts turn light."),
                ("Λ curve (peak at threshold)", "Both sides stretched up to white at the threshold: mid-tones brightest, both ends dark."),
                ("V curve (dip at threshold)", "Both sides stretched down to black at the threshold: mid-tones black, both ends bright."),
            ],
            figs: &[],
        },
        Setting { key: "soft", does: "Rounds the bend: 0 a sharp corner, more a smooth turn.", about: "", choices: &[], figs: &[] },
        Setting { key: "gain", does: "How steep the bent part is: 1 a plain mirror, more a stronger reversal.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "on",
            does: "What is bent.",
            about: "",
            choices: &[("Brightness (colour kept)", "The brightness, the colours kept."), ("R, G, B each", "Each colour on its own: colour solarization, with new hues.")],
            figs: &[],
        },
        Setting { key: "mix", does: "Dry to wet: 1 solarized, 0 the picture.", about: "", choices: &[], figs: &[] },
    ],
    also: &[],
    jacks: RGB_JACKS,
    outro: &[],
};
static SOLAR_RUN: Run = Run { kind: "solarize", src: Some(ramps), src2: None, frames: 1, with_in: false, w: 300.0 };

/// The solarize curve (`lumafx::Solar::px`'s `f`).
fn solar_now(x: f32, ps: &ParamSet) -> f32 {
    let thr = ps.get("thr").clamp(0.0, 1.0);
    let (mode, soft, gain) = (ps.idx("mode"), ps.get("soft").max(0.0), ps.get("gain"));
    let (kl, kh) = (1.0 / thr.max(1e-3), 1.0 / (1.0 - thr).max(1e-3));
    let sabs = |d: f32| if soft > 0.0 { (d * d + soft * soft).sqrt() - soft } else { d.abs() };
    let d = x - thr;
    let k = if d < 0.0 { kl } else { kh };
    match mode {
        0 => thr - gain * sabs(d.max(0.0)) + d.min(0.0),
        1 => thr + gain * sabs(d.min(0.0)) + d.max(0.0),
        2 => 1.0 - gain * k * sabs(d),
        _ => gain * k * sabs(d),
    }
}
static SOLAR_PLOT: Plot = Plot {
    curves: &[Curve { name: "Out", f: solar_now }],
    x: (0.0, 1.0),
    y: (-0.05, 1.05),
    log_x: false,
    x_name: "in",
    y_name: "out",
    x_marks: &[(0.0, "0"), (0.5, "0.5"), (1.0, "1")],
    y_marks: &[(0.0, "0"), (1.0, "1")],
    apart: false,
    stack: false,
    h: 110.0,
};

// ---------------------------------------------------------------------------
// Colour background (matte)
// ---------------------------------------------------------------------------

pub static MATTE: Page = Page {
    tagline: "A colour background, as a vision mixer's matte generator makes: a solid colour or a wash between two colours, linear, radial, diamond, four corners or a rainbow.",
    intro: &[Section {
        id: "overview",
        head: "What it does",
        body: &[
            B::P("Vision mixers have a **matte generator**: a plain colour or a soft wash to key titles over or to fill a background. The module makes one: a solid colour, or a blend of two colours across the picture, around a centre, from the corners, or the whole rainbow; the hues can cycle and the wash can turn. It has no inputs; it works sample by sample, so every setting can be modulated at video rate."),
            B::Fig(Fig::Run(&MATTE_RUN), "The background with the settings now, run by the module itself."),
        ],
    }],
    groups: &[],
    settings: &[
        Setting {
            key: "mode",
            does: "The kind of background.",
            about: "",
            choices: &[
                ("Solid colour", "Colour 1, everywhere."),
                ("Linear wash (two colours)", "Colour 1 to colour 2 across the picture, along Angle."),
                ("Radial wash", "Colour 1 at the centre to colour 2 around it."),
                ("Four corners", "Colour 1 at the top left, colour 2 at the bottom right, and their hues turned a third of the way round at the other two corners."),
                ("Hue sweep (rainbow)", "Colour 1's hue going round the colour wheel along Angle."),
                ("Diamond wash", "Colour 1 at the centre to colour 2 in a diamond around it."),
            ],
            figs: &[],
        },
        Setting { key: "h1", does: "Colour 1's hue, in degrees round the colour wheel (0 red, 120 green, 240 blue).", about: "", choices: &[], figs: &[] },
        Setting { key: "s1", does: "Colour 1's saturation: 0 grey, 1 vivid.", about: "", choices: &[], figs: &[] },
        Setting { key: "l1", does: "Colour 1's lightness: 0 black, 0.5 the pure colour, 1 white.", about: "", choices: &[], figs: &[] },
        Setting { key: "h2", does: "Colour 2's hue.", about: "", choices: &[], figs: &[] },
        Setting { key: "s2", does: "Colour 2's saturation.", about: "", choices: &[], figs: &[] },
        Setting { key: "l2", does: "Colour 2's lightness.", about: "", choices: &[], figs: &[] },
        Setting { key: "cyc", does: "Turns both hues continuously, in degrees per second.", about: "", choices: &[], figs: &[] },
        Setting { key: "angle", does: "Linear wash and hue sweep: the direction, in degrees (0 across, 90 down).", about: "", choices: &[], figs: &[] },
        Setting { key: "spin", does: "Keeps turning the wash, in degrees per second.", about: "", choices: &[], figs: &[] },
        Setting { key: "cx", does: "Radial and diamond washes: the centre across the picture (beyond 0 and 1: off the screen).", about: "", choices: &[], figs: &[] },
        Setting { key: "cy", does: "The centre down the picture.", about: "", choices: &[], figs: &[] },
        Setting { key: "spread", does: "How far the wash reaches: small, a quick change from colour 1 to colour 2; large, a slow one.", about: "", choices: &[], figs: &[] },
        Setting { key: "steps", does: "Cuts the wash into this many flat bands (0: smooth).", about: "", choices: &[], figs: &[] },
    ],
    also: &[],
    jacks: &[("r", "The background, red."), ("g", "Green."), ("b", "Blue.")],
    outro: &[],
};
static MATTE_RUN: Run = Run { kind: "matte", src: None, src2: None, frames: 1, with_in: false, w: 300.0 };

// ---------------------------------------------------------------------------
// Pattern wipe
// ---------------------------------------------------------------------------

pub static WIPE: Page = Page {
    tagline: "The vision mixer's wipe: one picture replaces another through a moving shape (a line, a circle, a star, blinds…), with a soft edge or a coloured border.",
    intro: &[Section {
        id: "overview",
        head: "What it does",
        body: &[
            B::P("A **wipe** is a transition where picture B takes the place of picture A through an edge that moves across the screen: a straight line, an iris opening, a clock hand sweeping round. Vision mixers have a **wipe pattern generator** with dozens of shapes and a positioner. Position 0 shows A, 1 shows B; patch an LFO or a ramp into its jack to make the transition happen. The shapes can be stretched, turned, repeated, softened or edged with a coloured border."),
            B::Fig(Fig::Run(&WIPE_RUN), "A test picture (A) and the PM5544 pattern (B) through the module with the settings now, run by the module itself."),
            B::Fig(Fig::Pics(&WIPE_PICS), "The patterns at Position 0.5 (A dark, B light), centred, without border."),
        ],
    }],
    groups: &[],
    settings: &[
        Setting { key: "pos", does: "How far the wipe has gone: 0 all A, 1 all B.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "pat",
            does: "The shape of the edge (see the figure).",
            about: "",
            choices: &[
                ("Horizontal (left -> right)", "A vertical edge moving from left to right."),
                ("Vertical (top -> bottom)", "A horizontal edge moving down."),
                ("Diagonal (top left -> bottom right)", "A diagonal edge from the top-left corner."),
                ("Diagonal (top right -> bottom left)", "A diagonal edge from the top-right corner."),
                ("Barn doors (vertical split)", "Two edges opening from the middle to the sides."),
                ("Barn doors (horizontal split)", "Two edges opening from the middle up and down."),
                ("Corner (top left)", "A square growing from the top-left corner."),
                ("Corner (top right)", "From the top-right corner."),
                ("Corner (bottom left)", "From the bottom-left corner."),
                ("Corner (bottom right)", "From the bottom-right corner."),
                ("Box (iris)", "A rectangle growing from the centre."),
                ("Diamond", "A diamond growing from the centre."),
                ("Circle / ellipse", "A circle growing from the centre (an ellipse with Aspect)."),
                ("Cross (+)", "A cross growing from the centre."),
                ("Diagonal cross (×)", "An X growing from the centre."),
                ("Triangle", "A triangle growing from the centre."),
                ("Hexagon", "A hexagon growing from the centre."),
                ("Star (5 points)", "A five-pointed star growing from the centre."),
                ("Heart", "A heart growing from the centre."),
                ("Clock (rotary sweep)", "A hand sweeping round from twelve o'clock."),
                ("Fan (two-sided sweep)", "Two hands sweeping down both sides from twelve o'clock."),
                ("Spiral", "A spiral arm unrolling from the centre (Count: its turns)."),
                ("Venetian blinds (horizontal)", "Count horizontal slats opening together."),
                ("Venetian blinds (vertical)", "Count vertical slats opening together."),
                ("Checkerboard", "Squares filling in two passes, as a checkerboard (Count across)."),
                ("Random squares (matrix)", "Squares switching in random order (Count across)."),
                ("Zigzag edge", "A horizontal wipe with a zigzag edge (Count teeth)."),
                ("Wavy edge", "A horizontal wipe with a wavy edge (Count waves)."),
            ],
            figs: &[],
        },
        Setting { key: "soft", does: "Softens the edge: 0 a hard cut, more a gradual blend between A and B.", about: "", choices: &[], figs: &[] },
        Setting { key: "bw", does: "A band of colour along the edge (the border), its width: 0 none.", about: "", choices: &[], figs: &[] },
        Setting { key: "bh", does: "The border's hue, in degrees.", about: "", choices: &[], figs: &[] },
        Setting { key: "bs", does: "The border's saturation.", about: "", choices: &[], figs: &[] },
        Setting { key: "bl", does: "The border's lightness (0 black, 0.5 the pure colour, 1 white).", about: "", choices: &[], figs: &[] },
        Setting { key: "cx", does: "The positioner: the shape's centre across the picture (beyond 0 and 1: off the screen).", about: "", choices: &[], figs: &[] },
        Setting { key: "cy", does: "The shape's centre down the picture.", about: "", choices: &[], figs: &[] },
        Setting { key: "aspect", does: "Stretches the shape: above 1 wider (a circle becomes a flat ellipse), below 1 taller.", about: "", choices: &[], figs: &[] },
        Setting { key: "rot", does: "Turns the shape, in degrees.", about: "", choices: &[], figs: &[] },
        Setting { key: "spin", does: "Keeps turning it, in degrees per second.", about: "", choices: &[], figs: &[] },
        Setting { key: "rx", does: "Repeats the pattern this many times across the picture (many small wipes at once).", about: "", choices: &[], figs: &[] },
        Setting { key: "ry", does: "Repeats it this many times down the picture.", about: "", choices: &[], figs: &[] },
        Setting { key: "n", does: "For the patterns that count: the blinds' slats, the checkerboard's and random squares' columns, the zigzag's teeth, the waves, the spiral's turns.", about: "", choices: &[], figs: &[] },
        Setting { key: "rev", does: "Runs the wipe the other way (the shape shrinks instead of growing; the line comes from the other side).", about: "", choices: &[], figs: &[] },
    ],
    also: &[],
    jacks: &[
        ("ar", "Picture A, red: shown at Position 0."),
        ("ag", "Picture A, green."),
        ("ab", "Picture A, blue."),
        ("br", "Picture B, red: shown at Position 1."),
        ("bg", "Picture B, green."),
        ("bb", "Picture B, blue."),
        ("r", "The wiped picture, red."),
        ("g", "Green."),
        ("b", "Blue."),
        ("key", "The key: 1 where B (and the border) show, 0 where A does."),
    ],
    outro: &[],
};
static WIPE_RUN: Run = Run { kind: "wipe", src: Some(test_pic_t), src2: Some(pm5544), frames: 1, with_in: false, w: 300.0 };

/// The wipe at Position 0.5 with pattern `k`, centred, no border (`lumafx::Wipe::px`).
fn wipe_pat(k: usize, u: f32, v: f32) -> [f32; 3] {
    const A: f32 = 4.0 / 3.0;
    let ext = 1.0;
    let (x, y) = ((u - 0.5) * A, v - 0.5);
    let w = pattern(k, x, y, ext, 8.0);
    let soft = 0.02;
    let e = 0.5 * (1.0 + soft) - soft * 0.5;
    let t = ((w - (e - soft * 0.5)) / soft).clamp(0.0, 1.0);
    let kb = 1.0 - t * t * (3.0 - 2.0 * t);
    let g = 0.2 + 0.6 * kb;
    [g, g * 0.95, g * 0.9]
}
macro_rules! wipe_pics {
    ($($f:ident $k:literal $n:literal),*) => {
        $(fn $f(u: f32, v: f32, _: &ParamSet) -> [f32; 3] { wipe_pat($k, u, v) })*
        static WIPE_PICS: Pics = Pics { pics: &[$(Pic { name: $n, f: $f, mark: None }),*], w: 96.0, aspect: 4.0 / 3.0 };
    };
}
wipe_pics!(w0 0 "Horizontal", w1 1 "Vertical", w2 2 "Diagonal ↘", w3 3 "Diagonal ↙", w4 4 "Barn doors |", w5 5 "Barn doors —", w6 6 "Corner TL", w7 7 "Corner TR", w8 8 "Corner BL", w9 9 "Corner BR",
    w10 10 "Box", w11 11 "Diamond", w12 12 "Circle", w13 13 "Cross +", w14 14 "Cross ×", w15 15 "Triangle", w16 16 "Hexagon", w17 17 "Star", w18 18 "Heart", w19 19 "Clock",
    w20 20 "Fan", w21 21 "Spiral", w22 22 "Blinds —", w23 23 "Blinds |", w24 24 "Checkerboard", w25 25 "Random squares", w26 26 "Zigzag", w27 27 "Wavy");

// ---------------------------------------------------------------------------
// Video feedback
// ---------------------------------------------------------------------------

pub static FEEDBACK: Page = Page {
    tagline: "Video feedback: a camera filming the monitor that shows its own picture, for infinite tunnels, spirals and blooming, organic shapes.",
    intro: &[
        Section {
            id: "overview",
            head: "What it does",
            body: &[
                B::P("Point a video camera at the monitor showing its own picture and the picture contains itself, which contains itself again: an endless tunnel. Turn the camera and the tunnel spirals; zoom in and it grows out of the frame; turn up the brightness and it blooms into living, unpredictable shapes. Video artists of the 1960s and 70s (Nam June Paik, the Vasulkas, Stephen Beck) made whole works this way. The module does it with a camera and a monitor of its own: each pass goes through the camera's view (zoom, roll, pan, the angle to the screen, focus) and the monitor's adjustments (gain, contrast, black level, colour), and is one frame (or more) late."),
                B::Fig(Fig::Fx(&FB_FX), "A test picture fed in for 30 frames through the module with the settings now, drawn by the module itself."),
            ],
        },
        Section {
            id: "dirty",
            head: "The dirty loop",
            body: &[B::P("A real camera-and-monitor loop runs through composite video: the camera's encoder limits the colour's bandwidth, the cable adds noise and softens, the monitor's decoder mixes brightness and colour (dot crawl, rainbows), and its colour is never quite in phase. With **Dirty** on, every pass goes through that chain, so the picture decays as it goes down the tunnel: on NTSC its hue turns pass by pass, on PAL the colour fades instead.")],
        },
    ],
    groups: &[],
    settings: &[
        Setting {
            key: "mix",
            does: "How the input picture goes onto the monitor with the fed-back picture.",
            about: "",
            choices: &[
                ("Add", "Added: the input lights up the tunnel (it can bloom to white)."),
                ("Mix (crossfade)", "Half each: the input and the feedback blend."),
                ("Key over (input's bright parts)", "The input's parts brighter than Key go over the feedback; the rest shows the feedback."),
                ("Lighten (max)", "The brighter of the two at each point: the classic, stable choice."),
            ],
            figs: &[],
        },
        Setting { key: "in", does: "The input picture's level on the monitor.", about: "", choices: &[], figs: &[] },
        Setting { key: "gain", does: "How much of the picture survives each pass: below 1 the tunnel fades away inward; above 1 it blooms to white.", about: "", choices: &[], figs: &[] },
        Setting { key: "delay", does: "Frames per pass: longer, the tunnel's steps come slower and show earlier moments.", about: "", choices: &[], figs: &[] },
        Setting { key: "zoom", does: "The camera's zoom: below 1 the monitor is seen smaller inside itself (a tunnel going in), above 1 the picture grows out of the frame.", about: "", choices: &[], figs: &[] },
        Setting { key: "roll", does: "The camera tilted about its lens, in degrees: each pass turns a little more (a spiral).", about: "", choices: &[], figs: &[] },
        Setting { key: "spin", does: "Keeps rolling the camera, in degrees per second: the spiral turns.", about: "", choices: &[], figs: &[] },
        Setting { key: "x", does: "Pans the camera sideways: the tunnel drifts and curls off to one side.", about: "", choices: &[], figs: &[] },
        Setting { key: "y", does: "Tilts the camera up or down: the tunnel drifts up or down.", about: "", choices: &[], figs: &[] },
        Setting { key: "yaw", does: "The camera's angle to the screen, left or right, in degrees: the monitor seen at a slant (keystoned), the tunnel curving away.", about: "", choices: &[], figs: &[] },
        Setting { key: "pitch", does: "The camera's angle up or down, in degrees.", about: "", choices: &[], figs: &[] },
        Setting { key: "flip", does: "Mirrors the camera's picture: each pass flips (symmetric patterns).", about: "", choices: &[], figs: &[] },
        Setting { key: "focus", does: "Defocuses the camera, in pixels: each pass softer (glowing, smoky shapes).", about: "", choices: &[], figs: &[] },
        Setting { key: "sharp", does: "Sharpens each pass (the camera's aperture correction): crisper, more energetic edges (can ring).", about: "", choices: &[], figs: &[] },
        Setting { key: "hue", does: "Turns the colours by this many degrees each pass: rainbow tunnels.", about: "", choices: &[], figs: &[] },
        Setting { key: "sat", does: "The colours' strength each pass: above 1 they intensify down the tunnel, below 1 they fade to grey.", about: "", choices: &[], figs: &[] },
        Setting { key: "con", does: "The contrast each pass: above 1 the picture hardens into flat bright and dark areas.", about: "", choices: &[], figs: &[] },
        Setting { key: "blk", does: "The black level each pass: positive lifts it (a fog builds up), negative crushes the dark parts.", about: "", choices: &[], figs: &[] },
        Setting { key: "noise", does: "Noise added each pass: the patterns shimmer and keep changing.", about: "", choices: &[], figs: &[] },
        Setting { key: "room", does: "How bright the room around the monitor is, as the camera sees it (0: dark).", about: "", choices: &[], figs: &[] },
        Setting { key: "key", does: "Key over: the input's parts brighter than this go over the feedback.", about: "", choices: &[], figs: &[] },
        Setting { key: "dirty", does: "On: each pass goes through composite video (see *The dirty loop*).", about: "", choices: &[], figs: &[] },
        Setting {
            key: "dec",
            does: "Dirty: the monitor's colour decoder.",
            about: "",
            choices: &[("Notch (cheap set)", "A notch filter: blurry, with cross-colour rainbows and dot crawl that pile up pass after pass."), ("Line comb", "A comb filter: sharper, cleaner separation.")],
            figs: &[],
        },
        Setting { key: "cbw", does: "Dirty: the colour's bandwidth in MHz (narrower: colours smear sideways each pass).", about: "", choices: &[], figs: &[] },
        Setting { key: "ybw", does: "Dirty: the brightness's bandwidth in MHz (narrower: softer each pass).", about: "", choices: &[], figs: &[] },
        Setting { key: "cnoise", does: "Dirty: noise on the composite signal each pass.", about: "", choices: &[], figs: &[] },
        Setting { key: "perr", does: "Dirty: the decoder's phase error in degrees: on NTSC the hue turns this much each pass; on PAL the colour fades instead.", about: "", choices: &[], figs: &[] },
    ],
    also: &[],
    jacks: &[
        ("in:r", "The picture fed onto the monitor, red."),
        ("in:g", "Green."),
        ("in:b", "Blue."),
        ("trig", "Clear: a rising edge blacks the monitor out (the feedback starts again)."),
        ("comp", "Composite in: a composite signal as the input (decoded, locked to its burst), in place of R, G, B."),
        ("out:r", "The camera's picture, red."),
        ("out:g", "Green."),
        ("out:b", "Blue."),
    ],
    outro: &[],
};
static FB_FX: Fx = Fx { kind: "feedback", src: test_pic_t, frames: 30, more: false, with_in: false, w: 360.0 };

// ---------------------------------------------------------------------------
// Echo trails
// ---------------------------------------------------------------------------

pub static ECHO_TRAILS: Page = Page {
    tagline: "Echo trails: a recursive video delay that leaves a trail of copies behind anything that moves, each fainter, optionally moving, zooming, turning and changing colour.",
    intro: &[Section {
        id: "overview",
        head: "What it does",
        body: &[
            B::P("Every Delay frames the module shows an echo of the picture, and the echo has an echo of its own, each Decay times fainter: a dancer leaves a string of ghosts. Each echo can also be moved, zoomed, turned and tinted, so the trail streams off, spirals or turns into a rainbow. Combined by lightening, only what is brighter than the picture shows: the classic trail."),
            B::Fig(Fig::Fx(&ECHO_FX), "A white disc moving to the right over twelve frames through the module with the settings now, drawn by the module itself."),
        ],
    }],
    groups: &[],
    settings: &[
        Setting { key: "delay", does: "Frames between echoes: 1 a smooth smear, more a string of separate copies.", about: "", choices: &[], figs: &[] },
        Setting { key: "decay", does: "How bright each echo is against the one before: 0.8 fades over a few echoes, 0.98 lingers long.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "mode",
            does: "How the echoes combine with the picture.",
            about: "",
            choices: &[
                ("Lighten (max)", "The brighter of picture and echo: trails show where they are brighter (the classic)."),
                ("Add", "Their light adds: glowing, can bloom."),
                ("Mix", "A blend: the trail and the picture half and half."),
                ("Behind (echoes under the picture)", "The echoes only where the picture is dark: trails behind a bright subject."),
            ],
            figs: &[],
        },
        Setting { key: "key", does: "Only the parts brighter than this leave echoes (0: everything).", about: "", choices: &[], figs: &[] },
        Setting { key: "in", does: "The picture's level going in.", about: "", choices: &[], figs: &[] },
        Setting { key: "dx", does: "Moves each echo sideways, in pixels: the trail streams off.", about: "", choices: &[], figs: &[] },
        Setting { key: "dy", does: "Moves each echo up or down, in pixels.", about: "", choices: &[], figs: &[] },
        Setting { key: "zoom", does: "Zooms each echo: above 1 they grow (an explosion of copies), below 1 they shrink into the distance.", about: "", choices: &[], figs: &[] },
        Setting { key: "rot", does: "Turns each echo, in degrees: a spiral of copies.", about: "", choices: &[], figs: &[] },
        Setting { key: "hue", does: "Turns each echo's colours, in degrees: rainbow trails.", about: "", choices: &[], figs: &[] },
    ],
    also: &[],
    jacks: &[
        ("in:r", "The picture, red."),
        ("in:g", "Green."),
        ("in:b", "Blue."),
        ("trig", "Clear: a rising edge forgets the echoes."),
        ("out:r", "The picture with its trails, red."),
        ("out:g", "Green."),
        ("out:b", "Blue."),
    ],
    outro: &[],
};
static ECHO_FX: Fx = Fx { kind: "echo", src: moving_disc, frames: 12, more: false, with_in: false, w: 360.0 };

// ---------------------------------------------------------------------------
// Drop shadow / border / outline
// ---------------------------------------------------------------------------

pub static SHADOW: Page = Page {
    tagline: "A character generator's edge effects for text or any keyed picture: drop shadow, border, outline, or an extruded 3D shadow.",
    intro: &[Section {
        id: "overview",
        head: "What it does",
        body: &[
            B::P("Titles on TV need edges to stand out from busy pictures: a **drop shadow** (the shape repeated dark, a little down and to the side), a **border** (a band of colour around the shape), an **outline** (the band alone, the inside open), or an **extruded** shadow (the shape pulled out into 3D). The module finds the shape from a key: the fill picture's brightness, a separate matte, or the fill's brightest channel, and puts the result over the background."),
            B::Fig(Fig::Fx(&SHADOW_FX), "White shapes on black through the module with the settings now, drawn by the module itself."),
        ],
    }],
    groups: &[],
    settings: &[
        Setting {
            key: "mode",
            does: "Which edge effect.",
            about: "",
            choices: &[
                ("Drop shadow", "A dark copy of the shape behind it, moved by Shadow X and Y, softened."),
                ("Border (outline around)", "A band of the border colour Border width pixels around the shape."),
                ("Shadow + border", "Both."),
                ("Outline only (no fill)", "The border band alone: the shape's inside open to the background."),
                ("Extruded (3D) shadow", "Extrude steps copies along Shadow X, Y, from the shadow colour to the border colour: a solid block letter."),
            ],
            figs: &[],
        },
        Setting {
            key: "ksrc",
            does: "Where the shape (the key) comes from.",
            about: "",
            choices: &[
                ("Fill brightness", "The fill picture's brightness above Threshold: white text on black."),
                ("Matte input", "The Matte input (a Text module's Key, a keyer's output)."),
                ("Fill's brightest channel", "The brightest of the fill's R, G, B above Threshold: coloured text on black counts fully."),
            ],
            figs: &[],
        },
        Setting { key: "thr", does: "Fill keys: the level above which the fill counts as the shape.", about: "", choices: &[], figs: &[] },
        Setting { key: "ksoft", does: "Fill keys: how gradually the key turns on around the threshold (soft edges keep anti-aliased text smooth).", about: "", choices: &[], figs: &[] },
        Setting { key: "bw", does: "The border's width, in pixels.", about: "", choices: &[], figs: &[] },
        Setting { key: "bsoft", does: "Softens the border's outer edge, in pixels.", about: "", choices: &[], figs: &[] },
        Setting { key: "bh", does: "The border colour's hue, in degrees.", about: "", choices: &[], figs: &[] },
        Setting { key: "bs", does: "The border colour's saturation.", about: "", choices: &[], figs: &[] },
        Setting { key: "bl", does: "The border colour's lightness (0 black, 0.5 the pure colour, 1 white).", about: "", choices: &[], figs: &[] },
        Setting { key: "sx", does: "How far the shadow falls to the right (negative: left), in pixels.", about: "", choices: &[], figs: &[] },
        Setting { key: "sy", does: "How far the shadow falls down (negative: up), in pixels.", about: "", choices: &[], figs: &[] },
        Setting { key: "ssoft", does: "Softens the shadow, in pixels.", about: "", choices: &[], figs: &[] },
        Setting { key: "sop", does: "How solid the shadow is (1: opaque).", about: "", choices: &[], figs: &[] },
        Setting { key: "sh", does: "The shadow colour's hue, in degrees.", about: "", choices: &[], figs: &[] },
        Setting { key: "ss", does: "The shadow colour's saturation (0: grey, as a real shadow).", about: "", choices: &[], figs: &[] },
        Setting { key: "sl", does: "The shadow colour's lightness (0: black).", about: "", choices: &[], figs: &[] },
        Setting { key: "steps", does: "Extruded: how many copies make the 3D block (more: smoother sides).", about: "", choices: &[], figs: &[] },
    ],
    also: &[],
    jacks: &[
        ("in:r", "The fill (the text or shape), red."),
        ("in:g", "Green."),
        ("in:b", "Blue."),
        ("matte", "Matte: the shape's key, with Key from: Matte input."),
        ("bgr", "The background, red (black when unpatched)."),
        ("bgg", "Green."),
        ("bgb", "Blue."),
        ("out:r", "The result, red."),
        ("out:g", "Green."),
        ("out:b", "Blue."),
        ("k", "The combined key: the shape with its border and shadow."),
    ],
    outro: &[],
};
static SHADOW_FX: Fx = Fx { kind: "shadow", src: shapes, frames: 1, more: false, with_in: false, w: 360.0 };

// ---------------------------------------------------------------------------
// Lissajous
// ---------------------------------------------------------------------------

pub static LISSAJOUS: Page = Page {
    tagline: "Lissajous figures and oscilloscope graphics: the trace of a beam moved by oscillators, as on an XY oscilloscope or a vector display.",
    intro: &[Section {
        id: "overview",
        head: "What it does",
        body: &[
            B::P("Feed two oscillators into an oscilloscope's X and Y and the dot draws a **Lissajous figure**: at a 1 : 1 ratio an ellipse, 3 : 2 a pretzel, 5 : 4 a dense weave; a slow difference in phase makes it seem to turn in 3D. Before computer graphics, this was how vector displays and early TV titles drew moving line art. The module draws the trace as a beam: where it moves slowly it is brighter, as on a scope. A third oscillator gives depth (Z) for a figure turning in space; damping makes it spiral inward like a harmonograph's pen."),
            B::Fig(Fig::Fx(&LIS_FX), "The figure with the settings now, drawn by the module itself (the phase drift at its start)."),
        ],
    }],
    groups: &[],
    settings: &[
        Setting {
            key: "src",
            does: "What moves the beam.",
            about: "",
            choices: &[("Oscillators", "The module's own oscillators (the ratios below)."), ("X / Y / Z inputs (scope XY mode)", "The X, Y, Z inputs, read in scan order as an XY scope would (0 to 1 V across the screen; Z the brightness): draw any two signals against each other.")],
            figs: &[],
        },
        Setting { key: "rx", does: "The horizontal oscillator's frequency, as a ratio: X 3 and Y 2 draw the 3 : 2 figure. Whole-number ratios close the figure; fractions make it wander.", about: "", choices: &[], figs: &[] },
        Setting { key: "ry", does: "The vertical oscillator's ratio.", about: "", choices: &[], figs: &[] },
        Setting { key: "rz", does: "The depth oscillator's ratio (used by the 3D spin and tilt, and by By depth colour).", about: "", choices: &[], figs: &[] },
        Setting { key: "cyc", does: "How many base periods are drawn in a frame: 1 the whole figure once; more, it is retraced (or, with fractions, drawn further).", about: "", choices: &[], figs: &[] },
        Setting { key: "ph", does: "The phase between X and Y, in degrees: 90 opens a 1 : 1 figure into a circle, 0 closes it into a line.", about: "", choices: &[], figs: &[] },
        Setting { key: "drift", does: "Keeps changing the phase, in degrees per second: the figure seems to turn.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "wave",
            does: "The oscillators' waveform.",
            about: "",
            choices: &[("Sine", "Smooth curves: the classic figures."), ("Triangle", "Straight lines between corners: polygons and stars."), ("Square", "The beam jumps between corners: dots."), ("Sawtooth", "Ramps and jumps: lines and grids.")],
            figs: &[],
        },
        Setting { key: "spin", does: "Turns the figure about its vertical axis in 3D, in degrees per second (with a Z ratio: a solid-looking shape).", about: "", choices: &[], figs: &[] },
        Setting { key: "tilt", does: "Tilts the figure towards you, in degrees.", about: "", choices: &[], figs: &[] },
        Setting { key: "sx", does: "The figure's width: at 1 it spans nine tenths of the picture's height (a square figure, as on a scope's screen).", about: "", choices: &[], figs: &[] },
        Setting { key: "sy", does: "The figure's height.", about: "", choices: &[], figs: &[] },
        Setting { key: "rot", does: "Turns the figure flat on the screen, in degrees.", about: "", choices: &[], figs: &[] },
        Setting { key: "pts", does: "How many points the beam draws per frame: more, a smoother trace (and more work).", about: "", choices: &[], figs: &[] },
        Setting { key: "spot", does: "The beam's spot size in pixels.", about: "", choices: &[], figs: &[] },
        Setting { key: "int", does: "The beam's intensity.", about: "", choices: &[], figs: &[] },
        Setting { key: "sb", does: "How much the beam's speed sets its brightness: 1 as on a scope (slow parts bright, fast parts faint), 0 even.", about: "", choices: &[], figs: &[] },
        Setting { key: "hue", does: "One colour and By depth: the hue, in degrees.", about: "", choices: &[], figs: &[] },
        Setting { key: "sat", does: "The colour's saturation.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "cmode",
            does: "The trace's colour.",
            about: "",
            choices: &[
                ("One colour", "The hue set."),
                ("By depth", "The hue changing with depth: near and far parts in different colours."),
                ("Rainbow along the trace", "The hue running along the trace from its start to its end."),
                ("Phosphor green", "An oscilloscope's green."),
                ("Amber", "An amber display's orange."),
            ],
            figs: &[],
        },
        Setting { key: "damp", does: "Makes the trace shrink along the frame (exp(−Damping × t)): a harmonograph's decaying spiral.", about: "", choices: &[], figs: &[] },
    ],
    also: &[],
    jacks: &[
        ("x", "XY mode: the horizontal position (0 to 1 V: left to right)."),
        ("y", "XY mode: the vertical position."),
        ("z", "XY mode: the brightness (unpatched: full)."),
        ("r", "The trace, red."),
        ("g", "Green."),
        ("b", "Blue."),
    ],
    outro: &[],
};
static LIS_FX: Fx = Fx { kind: "lissajous", src: black, frames: 1, more: false, with_in: false, w: 360.0 };

// ---------------------------------------------------------------------------
// Moiré
// ---------------------------------------------------------------------------

/// Two gratings' settings, A and B.
static GRATING: &[Setting] = &[
    Setting {
        key: "a_type",
        does: "Grating A's pattern.",
        about: "",
        choices: &[
            ("Lines", "Parallel stripes."),
            ("Rings", "Circles around the centre."),
            ("Spokes", "Rays from the centre (Frequency: how many)."),
            ("Grid", "Stripes both ways."),
            ("Dots", "A grid of dots."),
            ("Spiral", "A three-armed spiral."),
        ],
        figs: &[],
    },
    Setting { key: "a_f", does: "Grating A's frequency: stripes (or rings) per picture height; spokes: how many.", about: "", choices: &[], figs: &[] },
    Setting { key: "a_ang", does: "Grating A's angle, in degrees.", about: "", choices: &[], figs: &[] },
    Setting { key: "a_drift", does: "Grating A's stripes move, in cycles per second (rings: grow or shrink).", about: "", choices: &[], figs: &[] },
    Setting { key: "a_spin", does: "Grating A turns, in degrees per second.", about: "", choices: &[], figs: &[] },
    Setting { key: "a_cx", does: "Grating A's centre across the picture (rings, spokes, spiral; lines turn about it).", about: "", choices: &[], figs: &[] },
    Setting { key: "a_cy", does: "Grating A's centre down the picture.", about: "", choices: &[], figs: &[] },
    Setting {
        key: "b_type",
        does: "Grating B's pattern.",
        about: "",
        choices: &[
            ("Lines", "Parallel stripes."),
            ("Rings", "Circles around the centre."),
            ("Spokes", "Rays from the centre."),
            ("Grid", "Stripes both ways."),
            ("Dots", "A grid of dots."),
            ("Spiral", "A three-armed spiral."),
        ],
        figs: &[],
    },
    Setting { key: "b_f", does: "Grating B's frequency.", about: "", choices: &[], figs: &[] },
    Setting { key: "b_ang", does: "Grating B's angle.", about: "", choices: &[], figs: &[] },
    Setting { key: "b_drift", does: "Grating B's drift.", about: "", choices: &[], figs: &[] },
    Setting { key: "b_spin", does: "Grating B's spin.", about: "", choices: &[], figs: &[] },
    Setting { key: "b_cx", does: "Grating B's centre across (0.56 by default: just off A's, the classic two-centre ring moiré).", about: "", choices: &[], figs: &[] },
    Setting { key: "b_cy", does: "Grating B's centre down.", about: "", choices: &[], figs: &[] },
];

pub static MOIRE: Page = Page {
    tagline: "Moiré patterns: two fine gratings laid over each other, whose slight differences make large, moving interference shapes.",
    intro: &[Section {
        id: "overview",
        head: "What it does",
        body: &[
            B::P("Lay two fine patterns over each other (two net curtains, two combs) and large, ghostly shapes appear that are in neither: the **moiré**, where the patterns fall in and out of step. Two sets of rings a little apart make a family of curves; two sets of lines at a slight angle, broad bands. Small changes to either pattern make the moiré move a lot, so drifting or turning one grating slowly animates it. The module makes both gratings and combines them; it has no inputs and works sample by sample."),
            B::Fig(Fig::Run(&MOIRE_RUN), "The moiré with the settings now, run by the module itself."),
        ],
    }],
    groups: &[],
    settings: &[
        Setting {
            key: "comb",
            does: "How the two gratings combine.",
            about: "",
            choices: &[
                ("Multiply (moiré)", "A × B: dark where either is dark: the true moiré of overlaid curtains."),
                ("Add", "Their average: softer, both visible."),
                ("Difference", "|A − B|: bright where they differ."),
                ("XOR (hard)", "White where exactly one of them is light: hard black and white shapes."),
                ("Lighten (max)", "The lighter of the two."),
            ],
            figs: &[],
        },
        Setting { key: "sharp", does: "Hardens the gratings from smooth (sine) stripes to sharp (square) ones.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "cmode",
            does: "The colours.",
            about: "",
            choices: &[("Two colours", "From a dark Hue 1 to a light Hue 2."), ("A red, B cyan", "Grating A in red, B in cyan: which is which shows."), ("Rainbow by value", "The hue following the brightness.")],
            figs: &[],
        },
        Setting { key: "h1", does: "Two colours: the dark colour's hue; Rainbow: the starting hue.", about: "", choices: &[], figs: &[] },
        Setting { key: "h2", does: "Two colours: the light colour's hue.", about: "", choices: &[], figs: &[] },
        Setting { key: "sat", does: "The colours' saturation.", about: "", choices: &[], figs: &[] },
        Setting { key: "bright", does: "The brightness.", about: "", choices: &[], figs: &[] },
    ],
    also: &[GRATING],
    jacks: &[("r", "The pattern, red."), ("g", "Green."), ("b", "Blue.")],
    outro: &[],
};
static MOIRE_RUN: Run = Run { kind: "moire", src: None, src2: None, frames: 1, with_in: false, w: 300.0 };

// ---------------------------------------------------------------------------
// Tunnel
// ---------------------------------------------------------------------------

pub static TUNNEL: Page = Page {
    tagline: "Flying through a tunnel: a ringed, checkered or spiral wall seen from inside, round, square, hexagonal or star-shaped, twisting, with fog or a light at the end.",
    intro: &[Section {
        id: "overview",
        head: "What it does",
        body: &[
            B::P("The demo-scene classic: each point of the screen is a point on a tunnel's wall, its depth one over its distance from the vanishing point, so rings painted on the wall crowd towards the middle and rush outward as you fly. The wall can be ringed, checkered or striped; the tunnel can roll, corkscrew and wander. It has no inputs and works sample by sample."),
            B::Fig(Fig::Run(&TUNNEL_RUN), "The tunnel with the settings now, run by the module itself (the flight at its start)."),
        ],
    }],
    groups: &[],
    settings: &[
        Setting {
            key: "shape",
            does: "The tunnel's cross-section.",
            about: "",
            choices: &[("Round", "A tube."), ("Square", "A square corridor."), ("Hexagon", "Six walls."), ("Diamond", "A square turned on its corner."), ("Star", "Five rounded points.")],
            figs: &[],
        },
        Setting { key: "speed", does: "How fast you fly through, in depth units per second (negative: backwards).", about: "", choices: &[], figs: &[] },
        Setting { key: "turn", does: "The tunnel rolls around you, in degrees per second.", about: "", choices: &[], figs: &[] },
        Setting { key: "twist", does: "The wall's pattern corkscrews, in degrees per depth unit.", about: "", choices: &[], figs: &[] },
        Setting { key: "rings", does: "How many rings (or checker rows) per depth unit.", about: "", choices: &[], figs: &[] },
        Setting { key: "segs", does: "How many segments around (checker, spiral stripes, segments).", about: "", choices: &[], figs: &[] },
        Setting {
            key: "pat",
            does: "The wall's pattern.",
            about: "",
            choices: &[
                ("Rings", "Rings around the tunnel."),
                ("Checker", "A checkerboard of rings and segments."),
                ("Spiral stripes", "Stripes winding round."),
                ("Segments", "Stripes running along the tunnel."),
                ("Smooth (colour only)", "No pattern: only the colour changing with depth."),
            ],
            figs: &[],
        },
        Setting { key: "cx", does: "The vanishing point across the screen.", about: "", choices: &[], figs: &[] },
        Setting { key: "cy", does: "The vanishing point down the screen.", about: "", choices: &[], figs: &[] },
        Setting { key: "wob", does: "How far the vanishing point wanders (a looping path): the tunnel bends this way and that.", about: "", choices: &[], figs: &[] },
        Setting { key: "wobs", does: "How fast it wanders, in cycles per second.", about: "", choices: &[], figs: &[] },
        Setting { key: "fog", does: "Positive: far parts fade into darkness (fog). Negative: a light at the end of the tunnel.", about: "", choices: &[], figs: &[] },
        Setting { key: "hue", does: "The wall's hue, in degrees.", about: "", choices: &[], figs: &[] },
        Setting { key: "hd", does: "How the hue changes with depth: colours that cycle as you fly.", about: "", choices: &[], figs: &[] },
        Setting { key: "sat", does: "The colours' saturation.", about: "", choices: &[], figs: &[] },
        Setting { key: "bright", does: "The brightness.", about: "", choices: &[], figs: &[] },
        Setting { key: "soft", does: "Soft stripes (high) or hard-edged ones (low).", about: "", choices: &[], figs: &[] },
    ],
    also: &[],
    jacks: &[("r", "The tunnel, red."), ("g", "Green."), ("b", "Blue.")],
    outro: &[],
};
static TUNNEL_RUN: Run = Run { kind: "tunnel", src: None, src2: None, frames: 1, with_in: false, w: 300.0 };

// ---------------------------------------------------------------------------
// Starfield
// ---------------------------------------------------------------------------

pub static STARFIELD: Page = Page {
    tagline: "A starfield and particle generator: flying through space at warp speed, falling snow, drifting particles or a burst.",
    intro: &[Section {
        id: "overview",
        head: "What it does",
        body: &[
            B::P("Points of light placed in depth and moved: flying forward, every star streams out of the vanishing point and grows as it nears, the screen saver and science-fiction look; falling, they become snow, the near flakes faster than the far (parallax); drifting, a field of particles; bursting, an explosion from the centre. It has no inputs."),
            B::Fig(Fig::Fx(&STAR_FX), "The field after ten frames with the settings now, drawn by the module itself."),
        ],
    }],
    groups: &[],
    settings: &[
        Setting {
            key: "mode",
            does: "What the points do.",
            about: "",
            choices: &[
                ("Warp (fly through, streaks)", "Stars stream out of the vanishing point, drawn as streaks: warp speed."),
                ("Fly through (dots)", "The same as dots: a calmer flight."),
                ("Snow (falling, parallax)", "Flakes fall in layers, the near ones bigger and faster; Wind blows them sideways."),
                ("Drifting particles", "Points drifting slowly, blown by Wind."),
                ("Burst (from the centre)", "Points flying out from the centre in all directions, as fireworks."),
            ],
            figs: &[],
        },
        Setting { key: "count", does: "How many stars or particles.", about: "", choices: &[], figs: &[] },
        Setting { key: "speed", does: "How fast they move (negative: backwards, falling up).", about: "", choices: &[], figs: &[] },
        Setting { key: "streak", does: "Warp: how long the streaks are.", about: "", choices: &[], figs: &[] },
        Setting { key: "size", does: "The stars' size, in pixels.", about: "", choices: &[], figs: &[] },
        Setting { key: "bright", does: "Their brightness.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "col",
            does: "Their colour.",
            about: "",
            choices: &[("White", "All white."), ("Blue-white (star colours)", "The colours of real stars, from blue-white to yellow-orange."), ("Random tints", "Each a random pastel tint."), ("One hue", "All in the hue set below.")],
            figs: &[],
        },
        Setting { key: "hue", does: "One hue: the colour, in degrees.", about: "", choices: &[], figs: &[] },
        Setting { key: "cx", does: "The vanishing point (or the burst's origin) across the screen.", about: "", choices: &[], figs: &[] },
        Setting { key: "cy", does: "The vanishing point down the screen.", about: "", choices: &[], figs: &[] },
        Setting { key: "depth", does: "How far the field spreads: in depth for the flights (more: a deeper field), in area for the others.", about: "", choices: &[], figs: &[] },
        Setting { key: "twinkle", does: "The stars twinkle (their brightness flickers).", about: "", choices: &[], figs: &[] },
        Setting { key: "wind", does: "Snow and drift: blows them sideways (negative: to the left).", about: "", choices: &[], figs: &[] },
    ],
    also: &[],
    jacks: &[("r", "The field, red."), ("g", "Green."), ("b", "Blue.")],
    outro: &[],
};
static STAR_FX: Fx = Fx { kind: "starfield", src: black, frames: 10, more: false, with_in: false, w: 360.0 };
