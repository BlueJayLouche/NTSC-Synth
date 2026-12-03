//! (v0.8.163) The Text and Visualisers help pages: Text, ASCII art, Oscilloscope, Waterfall.
//! Written from the modules' code (`text.rs`, `viz.rs`) and README.

use super::{pm5544, Curve, Fig, Fx, Page, Pic, Pics, Plot, Section, Setting, B};
use ntsc_core::patch::modules::viz::grad_rgb;
use ntsc_core::stage::ParamSet;

// ---------------------------------------------------------------------------
// Text
// ---------------------------------------------------------------------------

pub static TEXT: Page = Page {
    tagline: "Writes text over the picture, in any installed font, with fill, outline, drop shadow and a background box: titles, captions, lower thirds.",
    intro: &[
        Section {
            id: "overview",
            head: "What it does",
            body: &[
                B::P("The module draws a block of text over the picture patched into it (black when nothing is). Type the text, on several lines if you like, and choose the font in the inspector, under the settings. The letters are drawn in square pixels and placed on the module's 720-pixel picture with its pixel shape, so they keep their proportions on a 4:3 screen."),
                B::Fig(Fig::Fx(&TEXT_FX), "The module's starting text, NTSC SYNTH, over the PM5544 pattern with the settings now, drawn by the module itself (the text and font you choose are not shown here)."),
                B::P("Its fourth output, **Key**, is the text's matte: white where the text (with its outline, shadow and box) is, black elsewhere. Patch it into a Keyer's key input to put the text over another picture, or to cut the picture out through the letters."),
            ],
        },
        Section {
            id: "position",
            head: "Placing the text",
            body: &[B::P("**X** and **Y** set a point on the screen (0 to 1 across and down); the alignments say which point of the text block sits there. Left and Top put the block's top-left corner on the point; Centre and Middle its centre; Right and Bottom its bottom-right corner. Each line of the block is also aligned left, centred or right within it.")],
        },
    ],
    groups: &[],
    settings: &[
        Setting { key: "x", does: "The anchor point across the screen: 0 the left edge, 1 the right.", about: "", choices: &[], figs: &[] },
        Setting { key: "y", does: "The anchor point down the screen: 0 the top, 1 the bottom.", about: "", choices: &[], figs: &[] },
        Setting { key: "size", does: "The font size in pixels of the module's picture, 480 high on 525 lines and 576 on 625 (the font's em: capitals come out about two thirds of it). On 525 lines, 48 is a tenth of the height.", about: "", choices: &[], figs: &[] },
        Setting { key: "track", does: "Extra space between letters, in ems (the font size): 0 the font's own spacing, 0.2 spread out, negative squeezed.", about: "", choices: &[], figs: &[] },
        Setting { key: "line", does: "The distance between lines, × the font's own line height.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "halign",
            does: "Which side of the block is at X, and how its lines line up.",
            about: "",
            choices: &[("Left", "The block's left edge at X; lines flush left."), ("Centre", "Its centre at X; lines centred."), ("Right", "Its right edge at X; lines flush right.")],
            figs: &[],
        },
        Setting {
            key: "valign",
            does: "Which side of the block is at Y.",
            about: "",
            choices: &[("Top", "The block's top at Y: it hangs below the point."), ("Middle", "Its middle at Y."), ("Bottom", "Its bottom at Y: it stands on the point.")],
            figs: &[],
        },
        Setting { key: "bold", does: "Bold letters: the font's bold if it has one, else the letters thickened.", about: "", choices: &[], figs: &[] },
        Setting { key: "italic", does: "Italic letters: the font's italic if it has one, else the letters slanted.", about: "", choices: &[], figs: &[] },
        Setting { key: "fill", does: "Fills the letters with the fill colour. Off, with Outline on: hollow, outlined letters.", about: "", choices: &[], figs: &[] },
        Setting { key: "fill_r", does: "The fill colour's red (0 to 1).", about: "", choices: &[], figs: &[] },
        Setting { key: "fill_g", does: "The fill colour's green.", about: "", choices: &[], figs: &[] },
        Setting { key: "fill_b", does: "The fill colour's blue.", about: "", choices: &[], figs: &[] },
        Setting { key: "opacity", does: "How solid the letters are over the picture: 1 solid, 0.5 see-through.", about: "", choices: &[], figs: &[] },
        Setting { key: "outline", does: "A border around the letters, in the outline colour: keeps light text readable on light pictures.", about: "", choices: &[], figs: &[] },
        Setting { key: "out_w", does: "The outline's thickness in pixels.", about: "", choices: &[], figs: &[] },
        Setting { key: "out_r", does: "The outline colour's red.", about: "", choices: &[], figs: &[] },
        Setting { key: "out_g", does: "The outline colour's green.", about: "", choices: &[], figs: &[] },
        Setting { key: "out_b", does: "The outline colour's blue.", about: "", choices: &[], figs: &[] },
        Setting { key: "shadow", does: "A dark drop shadow behind the letters, as if they floated above the picture.", about: "", choices: &[], figs: &[] },
        Setting { key: "sh_x", does: "How far the shadow falls to the right (negative: left), in pixels.", about: "", choices: &[], figs: &[] },
        Setting { key: "sh_y", does: "How far the shadow falls down (negative: up), in pixels.", about: "", choices: &[], figs: &[] },
        Setting { key: "sh_blur", does: "How soft the shadow's edge is, in pixels (0: sharp).", about: "", choices: &[], figs: &[] },
        Setting { key: "sh_op", does: "How dark the shadow is (1: black).", about: "", choices: &[], figs: &[] },
        Setting { key: "box", does: "A box behind the whole text block, as behind subtitles and lower thirds.", about: "", choices: &[], figs: &[] },
        Setting { key: "box_r", does: "The box colour's red.", about: "", choices: &[], figs: &[] },
        Setting { key: "box_g", does: "The box colour's green.", about: "", choices: &[], figs: &[] },
        Setting { key: "box_b", does: "The box colour's blue.", about: "", choices: &[], figs: &[] },
        Setting { key: "box_op", does: "How solid the box is: 0.6 lets the picture show through dimmed.", about: "", choices: &[], figs: &[] },
        Setting { key: "box_pad", does: "The space between the text and the box's edges, in pixels.", about: "", choices: &[], figs: &[] },
    ],
    also: &[],
    jacks: &[
        ("in:r", "The picture under the text, red (black when nothing is patched)."),
        ("in:g", "Green."),
        ("in:b", "Blue."),
        ("out:r", "The picture with the text, red."),
        ("out:g", "Green."),
        ("out:b", "Blue."),
        ("key", "The text's matte: 1 where the text (and its outline, shadow, box) is, 0 elsewhere."),
    ],
    outro: &[],
};

static TEXT_FX: Fx = Fx { kind: "text", src: pm5544, frames: 1, more: false, with_in: false, w: 360.0 };

// ---------------------------------------------------------------------------
// ASCII art
// ---------------------------------------------------------------------------

pub static ASCII: Page = Page {
    tagline: "Turns the picture into a grid of characters, as ASCII art: letters, digits and symbols picked by how dark they are, or by their shape.",
    intro: &[Section {
        id: "overview",
        head: "What it does",
        body: &[
            B::P("**ASCII art** draws pictures with the characters of a typewriter or a terminal: a dense character such as @ or # where the picture is bright, a light one such as . or : where it is dim. The module cuts the picture into cells the size of a character, measures each cell, and draws the character that matches it, in the picture's colour, a single colour, or the green or amber of an old terminal."),
            B::Fig(Fig::Fx(&ASCII_FX), "The PM5544 pattern through the module with the settings now, drawn by the module itself."),
            B::P("The characters are measured in the font itself: how much ink each one really has, and where. **Brightness** picks the character whose amount of ink matches the cell's brightness; **Shape** compares each character's ink, region by region over a 3 × 3 grid, with the cell's, so lines and edges come out in characters that follow them."),
        ],
    }],
    groups: &[],
    settings: &[
        Setting {
            key: "set",
            does: "The characters used.",
            about: "",
            choices: &[
                ("From the toggles", "The groups switched on below: capitals, small letters, digits, symbols, space."),
                ("Classic ramp  .:-=+*#%@", "The ten classic characters from light to dense."),
                ("Detailed ramp (70 characters)", "The long ramp of 70 characters: finer shades."),
                ("Blocks  ░▒▓█", "Block shades: a smoother, pixel-like look."),
                ("Binary 0 1", "Only 0 and 1 (and space): the \"digital\" look."),
                ("Custom (inspector text)", "The characters you type in the inspector, under the settings (none typed: the classic ramp). They are put in order of ink by the module."),
            ],
            figs: &[],
        },
        Setting { key: "upper", does: "From the toggles: use the capitals A to Z.", about: "", choices: &[], figs: &[] },
        Setting { key: "lower", does: "From the toggles: use the small letters a to z.", about: "", choices: &[], figs: &[] },
        Setting { key: "digits", does: "From the toggles: use the digits 0 to 9.", about: "", choices: &[], figs: &[] },
        Setting { key: "symbols", does: "From the toggles: use symbols and punctuation (. , : ; # @ % and others).", about: "", choices: &[], figs: &[] },
        Setting { key: "space", does: "From the toggles: an empty cell for the darkest areas.", about: "", choices: &[], figs: &[] },
        Setting { key: "size", does: "The character cells' height in pixels of the module's picture (480 high on 525 lines, 576 on 625): smaller cells, more characters and more detail.", about: "", choices: &[], figs: &[] },
        Setting { key: "aspect", does: "The cells' width × their height: 0.6 is a typical monospaced font's shape.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "match",
            does: "How each cell's character is chosen (see *What it does*).",
            about: "",
            choices: &[("Brightness", "By the amount of ink: smooth shading."), ("Shape", "By where the ink is in the cell: edges and lines follow the picture.")],
            figs: &[],
        },
        Setting {
            key: "colour",
            does: "The characters' colour.",
            about: "",
            choices: &[
                ("Picture: cell average", "Each character in the average colour of its cell."),
                ("Picture: cell average, full brightness", "That colour brought to full brightness: the brightness is carried by the characters alone, the colours stay vivid."),
                ("Picture through the letters", "The picture itself shows through the characters' strokes."),
                ("Colour knobs", "One colour for all: Text R, G, B."),
                ("Green phosphor", "The green of an old monochrome terminal."),
                ("Amber", "The amber of an old terminal."),
            ],
            figs: &[],
        },
        Setting { key: "fg_r", does: "Colour knobs: the characters' red.", about: "", choices: &[], figs: &[] },
        Setting { key: "fg_g", does: "Colour knobs: the characters' green.", about: "", choices: &[], figs: &[] },
        Setting { key: "fg_b", does: "Colour knobs: the characters' blue.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "bg",
            does: "What is between and behind the characters.",
            about: "",
            choices: &[
                ("Black", "Black, as a terminal."),
                ("Background colour knobs", "One colour: Background R, G, B."),
                ("Dimmed picture", "The picture, darkened to the dimmed level."),
                ("Picture", "The picture as it is (with Picture through the letters: no difference, so use another)."),
                ("Cell average (dimmed)", "Each cell's average colour, darkened: blocks of colour behind the characters."),
            ],
            figs: &[],
        },
        Setting { key: "bg_r", does: "Background colour knobs: red.", about: "", choices: &[], figs: &[] },
        Setting { key: "bg_g", does: "Background colour knobs: green.", about: "", choices: &[], figs: &[] },
        Setting { key: "bg_b", does: "Background colour knobs: blue.", about: "", choices: &[], figs: &[] },
        Setting { key: "dim", does: "How bright the dimmed backgrounds are (× the picture): 0.25 a quarter.", about: "", choices: &[], figs: &[] },
        Setting { key: "invert", does: "Dense characters for dark areas instead of bright ones: for dark characters on a light background, as printed on paper.", about: "", choices: &[], figs: &[] },
        Setting { key: "contrast", does: "Spreads (above 1) or squeezes (below 1) the brightness around the middle before the characters are chosen.", about: "", choices: &[], figs: &[] },
        Setting { key: "bright", does: "Lightens (positive) or darkens the picture before the characters are chosen.", about: "", choices: &[], figs: &[] },
        Setting { key: "gamma", does: "Bends the brightness before the characters are chosen: above 1 lifts the dark parts (more of them get characters), below 1 deepens them.", about: "", choices: &[], figs: &[] },
        Setting { key: "dither", does: "Brightness matching: each cell's rounding error is passed on to its neighbours (Floyd–Steinberg over the cells), so gradients are not banded into steps of the same character.", about: "", choices: &[], figs: &[] },
        Setting { key: "edges", does: "Where the brightness changes strongly, draws the line character that follows the edge: - / | \\.", about: "", choices: &[], figs: &[] },
        Setting { key: "edge_thr", does: "How strong a change must be to get a line character: lower, more lines.", about: "", choices: &[], figs: &[] },
        Setting { key: "swap", does: "Swaps characters and background: the characters take the background and the space around them the character colour (black characters cut out of the picture, for one).", about: "", choices: &[], figs: &[] },
    ],
    also: &[],
    jacks: &[
        ("in:r", "The picture to draw in characters, red."),
        ("in:g", "Green."),
        ("in:b", "Blue."),
        ("out:r", "The characters, red."),
        ("out:g", "Green."),
        ("out:b", "Blue."),
        ("key", "The characters' matte: 1 on their strokes, 0 between (the other way round with Inverse)."),
    ],
    outro: &[],
};

static ASCII_FX: Fx = Fx { kind: "ascii", src: pm5544, frames: 1, more: false, with_in: false, w: 360.0 };

// ---------------------------------------------------------------------------
// Oscilloscope
// ---------------------------------------------------------------------------

pub static SCOPE: Page = Page {
    tagline: "An oscilloscope anywhere in the patch: shows lines of the signal at its input as a waveform, the way engineers look at video.",
    intro: &[
        Section {
            id: "overview",
            head: "What it does",
            body: &[
                B::P("An **oscilloscope** draws a signal's voltage against time. Shown one line at a time (63.6 µs on 525 lines, 64 µs on 625), a video signal shows its whole structure: the sync pulse that starts the line, the colour burst, then the picture from left to right, bright parts high and dark parts low. The module draws the lines you choose on its face; the signal passes through to Thru unchanged, so it can sit anywhere in a chain."),
                B::Fig(Fig::Plot(&SCOPE_BARS), "One line of 75 % colour bars (525 lines, with 7.5 IRE setup) as the scope shows it with Composite range: the sync pulse, the colour burst, then the seven bars, each a level of brightness with the colour subcarrier riding on it (the denser band: its height is the colour's strength)."),
            ],
        },
        Section {
            id: "reading",
            head: "Reading a composite line",
            body: &[B::Terms(&[
                ("IRE", "The unit of video levels on 525 lines: 0 is blanking (black, without setup), 100 white, −40 the sync tip; 140 IRE make 1 V. 625-line signals are read in millivolts: black 0, white 700 mV, sync −300 mV."),
                ("Sync", "The pulse below black at the start of the line (4.7 µs): the TV's signal to start a new line."),
                ("Burst", "Nine cycles of the colour subcarrier on the back porch, after sync: the reference the TV's colour decoder locks to."),
                ("Picture", "From about 9.4 µs to the end: its height is the brightness, and a fast wave on it (the subcarrier) is the colour: its size the saturation, its timing (phase) against the burst the hue."),
            ])],
        },
    ],
    groups: &[],
    settings: &[
        Setting {
            key: "size",
            does: "The display's size on the module's face.",
            about: "",
            choices: &[("Small", "300 × 150 points."), ("Medium", "420 × 220 points."), ("Large", "640 × 340 points."), ("Huge", "900 × 480 points: to see fine detail.")],
            figs: &[],
        },
        Setting { key: "first", does: "The first line shown, numbered in the frame (1 to 525 or 625). The picture's lines are 23 to 262 and 285 to 524 on 525 lines (23 to 310 and 336 to 623 on 625); the lines before them, the vertical interval, carry the vertical sync and, in many sources, test and data signals.", about: "", choices: &[], figs: &[] },
        Setting { key: "lines", does: "How many lines are shown, one after another (each labelled L and its number): to follow a signal over several lines.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "range",
            does: "The vertical scale.",
            about: "",
            choices: &[
                ("Composite (−0.45…1 V)", "For video signals, with a graticule in IRE (525) or millivolts (625): sync tip to above white."),
                ("Synth (0…1 V)", "For the synth's picture and control signals, which run from 0 to 1 V."),
                ("±1 V", "For signals swinging both ways: audio, colour-difference signals, oscillators."),
                ("Auto (fit the signal)", "Fits the scale to the lines shown, whatever they hold."),
            ],
            figs: &[],
        },
    ],
    also: &[],
    jacks: &[("in", "The signal to look at."), ("thru", "The same signal, unchanged.")],
    outro: &[],
};

/// One line of 75 % SMPTE / EIA colour bars with 7.5 IRE setup (525 lines), in IRE at t µs
/// from the sync's leading edge: sync 0–4.7 µs, the burst (9 cycles, ±20 IRE) from 5.3 µs,
/// the bars from 9.4 to 62.06 µs, each Y + its chroma (amplitude from U, V).
fn bars_line(t: f32, _: &ParamSet) -> f32 {
    const FSC: f32 = 3.579_545;
    let s = |ph: f32| (std::f32::consts::TAU * FSC * t + ph).sin();
    if t < 0.0 {
        return 0.0;
    }
    if t < 4.7 {
        return -40.0;
    }
    if (5.3..5.3 + 9.0 / FSC).contains(&t) {
        return 20.0 * s(std::f32::consts::PI);
    }
    if !(9.4..62.06).contains(&t) {
        return 0.0;
    }
    // (Y, U, V) of the 75 % bars: white, yellow, cyan, green, magenta, red, blue
    const RGB: [[f32; 3]; 7] = [[0.75, 0.75, 0.75], [0.75, 0.75, 0.0], [0.0, 0.75, 0.75], [0.0, 0.75, 0.0], [0.75, 0.0, 0.75], [0.75, 0.0, 0.0], [0.0, 0.0, 0.75]];
    let k = (((t - 9.4) / (62.06 - 9.4) * 7.0) as usize).min(6);
    let [r, g, b] = RGB[k];
    let y = 0.299 * r + 0.587 * g + 0.114 * b;
    let (u, v) = (0.492 * (b - y), 0.877 * (r - y));
    7.5 + 92.5 * y + 92.5 * (u * s(0.0) + v * s(std::f32::consts::FRAC_PI_2))
}
static SCOPE_BARS: Plot = Plot {
    curves: &[Curve { name: "Line", f: bars_line }],
    x: (-1.5, 63.5),
    y: (-48.0, 118.0),
    log_x: false,
    x_name: "µs",
    y_name: "IRE",
    x_marks: &[(0.0, "0"), (4.7, "4.7"), (9.4, "9.4"), (20.0, "20"), (30.0, "30"), (40.0, "40"), (50.0, "50"), (62.06, "62")],
    y_marks: &[(-40.0, "−40"), (0.0, "0"), (7.5, "7.5"), (50.0, "50"), (100.0, "100")],
    apart: false,
    stack: false,
    h: 170.0,
};

// ---------------------------------------------------------------------------
// Waterfall
// ---------------------------------------------------------------------------

pub static WATERFALL: Page = Page {
    tagline: "A spectrum display that scrolls: which frequencies the signal holds, and how strongly, moment by moment, as colours.",
    intro: &[Section {
        id: "overview",
        head: "What it does",
        body: &[
            B::P("A signal can be seen as a mix of frequencies (its **spectrum**): a video signal holds the line rate's harmonics, the colour subcarrier at 3.58 MHz (4.43 on PAL), the picture's detail up to about 4 to 6 MHz. The module measures the spectrum many times a second with an FFT (a fast Fourier transform) and draws each measurement as a row of colours, low frequencies at one side and high at the other, strong parts bright; the rows scroll, so the picture shows how the spectrum changes over time, like falling water. The signal passes through to Thru unchanged."),
            B::Fig(Fig::Pics(&GRAD_PICS), "The colour gradients, from the Floor (left) to the Ceiling (right)."),
            B::P("Levels are in dB against a 1 V sine (0 dB): a signal ten times smaller is −20 dB. Frequencies are as on the wire (the video rate: up to 7.2 MHz on 525 lines, 8.9 on 625)."),
        ],
    }],
    groups: &[],
    settings: &[
        Setting {
            key: "size",
            does: "The display's size on the module's face.",
            about: "",
            choices: &[("Small", "300 × 150 points."), ("Medium", "420 × 220 points."), ("Large", "640 × 340 points."), ("Huge", "900 × 480 points.")],
            figs: &[],
        },
        Setting {
            key: "grad",
            does: "The colours the levels are drawn in.",
            about: "",
            choices: &[
                ("Classic (black, blue, red, yellow, white)", "The radio-receiver look: weak parts dark blue, strong ones yellow and white."),
                ("Viridis", "Purple to green to yellow: even steps of brightness, readable by colour-blind eyes."),
                ("Inferno", "Black through purple and orange to pale yellow: a fire."),
                ("Grey", "Black to white."),
                ("Green phosphor", "Black to green, as an old CRT spectrum analyser."),
                ("Ice", "Black through blue to white."),
            ],
            figs: &[],
        },
        Setting {
            key: "dir",
            does: "Which way the rows scroll.",
            about: "",
            choices: &[("Top to bottom (newest at the top)", "Frequency across, time down: the classic waterfall."), ("Right to left (newest at the right)", "Frequency up, time across: like a scrolling spectrogram of sound.")],
            figs: &[],
        },
        Setting {
            key: "fft",
            does: "How many samples each measurement takes: more samples, finer frequency detail, but each covers more time (a blurred moment). At 14.3 MHz, 4096 samples are 0.29 ms and resolve about 3.5 kHz.",
            about: "",
            choices: &[
                ("1024", "Steps of about 14 kHz: the line-rate harmonics (15.7 kHz apart) blur together; sharp in time."),
                ("2048", "About 7 kHz."),
                ("4096", "About 3.5 kHz: the default; the line-rate harmonics stand apart."),
                ("8192", "About 1.7 kHz: the finest detail, the least sharp in time."),
            ],
            figs: &[],
        },
        Setting { key: "rate", does: "How many rows a second are added (each row averages or peaks the measurements of its slice of time): faster scrolls faster.", about: "", choices: &[], figs: &[] },
        Setting { key: "f_lo", does: "The lowest frequency shown, in MHz.", about: "", choices: &[], figs: &[] },
        Setting { key: "f_hi", does: "The highest frequency shown, in MHz (up to half the sample rate: 7.2 MHz on 525 lines).", about: "", choices: &[], figs: &[] },
        Setting { key: "db_min", does: "The level drawn as the darkest colour (anything weaker too), in dB.", about: "", choices: &[], figs: &[] },
        Setting { key: "db_max", does: "The level drawn as the brightest colour (anything stronger too), in dB.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "avg",
            does: "How the measurements in a row's slice of time make the row.",
            about: "",
            choices: &[("Average of its windows", "Their average: steady, noise smoothed (Welch's method)."), ("Peak hold", "The strongest of them at each frequency: brief signals stand out.")],
            figs: &[],
        },
        Setting {
            key: "win",
            does: "The window each measurement is shaped by (it fades the slice in and out, so its cut ends do not smear the spectrum).",
            about: "",
            choices: &[("Hann", "Sharper peaks, a little leakage around strong ones."), ("Blackman-Harris", "Broader peaks, almost no leakage: weak signals beside strong ones show.")],
            figs: &[],
        },
    ],
    also: &[],
    jacks: &[("in", "The signal to measure."), ("thru", "The same signal, unchanged.")],
    outro: &[],
};

fn grad(k: u8, u: f32) -> [f32; 3] {
    let c = grad_rgb(k, (u.clamp(0.0, 1.0) * 255.0) as u8);
    [c[0] as f32 / 255.0, c[1] as f32 / 255.0, c[2] as f32 / 255.0]
}
fn g0(u: f32, _: f32, _: &ParamSet) -> [f32; 3] {
    grad(0, u)
}
fn g1(u: f32, _: f32, _: &ParamSet) -> [f32; 3] {
    grad(1, u)
}
fn g2(u: f32, _: f32, _: &ParamSet) -> [f32; 3] {
    grad(2, u)
}
fn g3(u: f32, _: f32, _: &ParamSet) -> [f32; 3] {
    grad(3, u)
}
fn g4(u: f32, _: f32, _: &ParamSet) -> [f32; 3] {
    grad(4, u)
}
fn g5(u: f32, _: f32, _: &ParamSet) -> [f32; 3] {
    grad(5, u)
}
static GRAD_PICS: Pics = Pics {
    pics: &[
        Pic { name: "Classic", f: g0, mark: None },
        Pic { name: "Viridis", f: g1, mark: None },
        Pic { name: "Inferno", f: g2, mark: None },
        Pic { name: "Grey", f: g3, mark: None },
        Pic { name: "Green phosphor", f: g4, mark: None },
        Pic { name: "Ice", f: g5, mark: None },
    ],
    w: 180.0,
    aspect: 6.0,
};
