//! (v0.8.163) The Digital FX help pages: Blur, Mosaic, JPEG artefacts, Datamosh, 3×3
//! convolution, Edges, Degrader, Dithering, Statistics / sort, Audio codec. Written from the
//! modules' code (`digital.rs`, `stat.rs`, `codec/`) and README *Audio effects and the audio
//! codec*. The pictures are the modules' own effects run on a test pattern (`Fx`).

use super::figs::pattern_px;
use super::gen::hsv;
use super::process::FX_TIME;
use super::spacetime::test_pic;
use super::{pm5544, Curve, Fig, Fx, Page, Plot, Section, Setting, B};
use ntsc_core::patch::modules::codec::mp3::lame_lowpass;
use ntsc_core::stage::ParamSet;

/// The three picture jacks every Digital FX has (R, G, B in, R, G, B out).
static RGB_JACKS: &[(&str, &str)] = &[
    ("in:r", "The picture's red. Any signal works: the three inputs are treated alike."),
    ("in:g", "Green."),
    ("in:b", "Blue."),
    ("out:r", "The result, red."),
    ("out:g", "Green."),
    ("out:b", "Blue."),
];

/// Gradients for the bit-depth figures: a grey ramp, a colour sweep, a two-colour sky.
pub(super) fn ramps(u: f32, v: f32, _t: u32) -> [f32; 3] {
    if v < 1.0 / 3.0 {
        [u; 3]
    } else if v < 2.0 / 3.0 {
        hsv(u, 0.75, 0.9)
    } else {
        let k = (v - 2.0 / 3.0) * 3.0;
        let a = [0.08, 0.12, 0.35];
        let b = [0.95, 0.6, 0.3];
        let t = (0.6 * u + 0.4 * k).clamp(0.0, 1.0);
        std::array::from_fn(|c| a[c] + (b[c] - a[c]) * t)
    }
}

// ---------------------------------------------------------------------------
// Blur
// ---------------------------------------------------------------------------

pub static BLUR: Page = Page {
    tagline: "Blurs the picture: softly all over (Gaussian, box), in one direction (sideways, up and down, along an angle), as a zoom from a point, or as a spin around it.",
    intro: &[Section {
        id: "overview",
        head: "What it does",
        body: &[
            B::P("A **blur** replaces each pixel with an average of its neighbours, so detail and edges soften. A **Gaussian** blur weighs near neighbours most and fades smoothly with distance, the way an out-of-focus lens or frosted glass spreads light; a **box** blur weighs a square of neighbours equally (with a faintly squarish look). The other types average along a line: **Directional** like a camera moved while its shutter was open, **Radial (zoom)** along lines from a centre as if zooming during the exposure, **Spin** along circles around a centre as if the camera turned."),
            B::Fig(Fig::Fx(&BLUR_FX), "The PM5544 test pattern through the Blur with the settings now, drawn by the module itself."),
            B::P("Like every Digital FX it works on the whole picture once per frame, both fields together, 720 pixels across: sizes in pixels are of that picture."),
        ],
    }],
    groups: &[],
    settings: &[
        Setting {
            key: "mode",
            does: "Which kind of blur.",
            about: "",
            choices: &[
                ("Gaussian", "Soft and natural, the same in every direction (made of three box blurs, which add up to a bell-shaped weighting)."),
                ("Box", "An even average over a square: quicker to soften, a little squarish."),
                ("Horizontal", "A Gaussian blur sideways only: vertical edges soften, horizontal ones stay sharp."),
                ("Vertical", "A Gaussian blur up and down only."),
                ("Directional", "Streaks along Angle: motion blur."),
                ("Radial (zoom)", "Streaks out from the centre (Centre X, Y): a zoom during the exposure. The centre stays sharp."),
                ("Spin", "Arcs around the centre: a turn during the exposure. The centre stays sharp."),
            ],
            figs: &[],
        },
        Setting {
            key: "radius",
            does: "How far the blur reaches, in pixels. Gaussian, Horizontal, Vertical: the spread (most of the blur lies within twice it). Box: the square reaches this far each way (2 × Radius + 1 across). Directional: the streak reaches this far each way. Radial: the zoom, the picture averaged from Radius % smaller to Radius % larger (the edges streak most). Spin: the arc, Radius pixels long half a picture height from the centre.",
            about: "",
            choices: &[],
            figs: &[],
        },
        Setting { key: "angle", does: "Directional: the streaks' direction in degrees: 0 sideways, 90 up and down, 45 diagonal from top left to bottom right.", about: "", choices: &[], figs: &[] },
        Setting { key: "cx", does: "Radial and Spin: the centre across the picture (0 left, 1 right).", about: "", choices: &[], figs: &[] },
        Setting { key: "cy", does: "Radial and Spin: the centre down the picture (0 top, 1 bottom).", about: "", choices: &[], figs: &[] },
        Setting { key: "mix", does: "Dry to wet: 1 the blurred picture, 0.5 half each (a soft glow over the sharp picture), 0 the input.", about: "", choices: &[], figs: &[] },
    ],
    also: &[],
    jacks: RGB_JACKS,
    outro: &[],
};

static BLUR_FX: Fx = Fx { kind: "blur", src: pm5544, frames: 1, more: false, with_in: true, w: 300.0 };

// ---------------------------------------------------------------------------
// Mosaic
// ---------------------------------------------------------------------------

pub static MOSAIC: Page = Page {
    tagline: "Pixelates the picture into tiles of one colour each: squares, hexagons, bricks, or the round dots of an LED wall.",
    intro: &[Section {
        id: "overview",
        head: "What it does",
        body: &[
            B::P("Each tile shows a single colour: the average of the pixels under it, or the colour at its centre. Big tiles hide a face in news footage; small ones give the blocky look of old games and low-resolution screens; round dots with dark gaps look like a stadium's LED screen seen up close."),
            B::Fig(Fig::Fx(&MOSAIC_FX), "The PM5544 test pattern through the Mosaic with the settings now, drawn by the module itself."),
        ],
    }],
    groups: &[],
    settings: &[
        Setting {
            key: "mode",
            does: "The tiles.",
            about: "",
            choices: &[
                ("Squares (average)", "Each tile the average of its pixels: smooth, steady when the picture moves."),
                ("Squares (sample)", "Each tile the colour at its centre: crisper, but fine detail jumps from tile to tile as it moves (aliasing)."),
                ("Hexagons", "Six-sided tiles, pointed at the top (Size is their width). Gap does nothing here."),
                ("Bricks", "Rectangles with every other row shifted half a tile, as a brick wall."),
                ("Dots (LED)", "A round dot per tile on black, as the lamps of an LED wall; Gap makes the dots smaller."),
            ],
            figs: &[],
        },
        Setting { key: "size", does: "The tiles' width in pixels (the picture is 720 across: 12 makes 60 tiles across).", about: "", choices: &[], figs: &[] },
        Setting { key: "aspect", does: "The tiles' height ÷ width: 1 square, 2 twice as tall, 0.5 half as tall.", about: "", choices: &[], figs: &[] },
        Setting { key: "gap", does: "Dark lines between the tiles (the grout), as a share of the tile: 0 none, 0.2 thin lines, 0.9 small tiles in black. With Dots: how much smaller than its tile each dot is.", about: "", choices: &[], figs: &[] },
        Setting { key: "ox", does: "Moves the grid of tiles sideways, in tiles (1 brings it back where it was). Modulated, the tiles slide over a still picture.", about: "", choices: &[], figs: &[] },
        Setting { key: "oy", does: "Moves the grid of tiles up or down, in tiles.", about: "", choices: &[], figs: &[] },
    ],
    also: &[],
    jacks: RGB_JACKS,
    outro: &[],
};

static MOSAIC_FX: Fx = Fx { kind: "mosaic", src: pm5544, frames: 1, more: false, with_in: true, w: 300.0 };

// ---------------------------------------------------------------------------
// JPEG artefacts
// ---------------------------------------------------------------------------

pub static JPEG: Page = Page {
    tagline: "The blocky, smeared look of a heavily compressed JPEG picture, from mild to ruined, with repeated compression and the corrupted blocks of damaged files.",
    intro: &[Section {
        id: "overview",
        head: "What it does",
        body: &[
            B::P("**JPEG** compresses a picture by cutting it into blocks of 8 × 8 pixels and turning each into its frequencies (the **DCT**, discrete cosine transform: how much broad shading and how much fine detail the block holds), then keeping the fine ones only roughly (**quantisation**). At low quality, blocks become flat or show faint stripes, edges ring with \"mosquito noise\", and the grid of blocks shows. The colour is usually kept at a lower resolution than the brightness, so colours bleed past edges. The module does it as a JPEG coder and decoder do, with the standard's tables scaled like libjpeg's quality setting, every frame."),
            B::Fig(Fig::Fx(&JPEG_FX), "The PM5544 test pattern through the JPEG artefacts with the settings now, drawn by the module itself."),
        ],
    }],
    groups: &[],
    settings: &[
        Setting { key: "quality", does: "1 to 100, as in an image editor's JPEG export: 90 looks clean, 50 shows faint blocks up close, 15 (the default) obvious blocks and ringing, below 5 a mess of squares.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "sub",
            does: "How much colour resolution is kept.",
            about: "The eye sees detail in brightness far better than in colour, so coders keep the colour (the two colour-difference planes, Cb and Cr) at a lower resolution: **chroma subsampling**. The figures count the colour samples kept for four brightness samples across, on two lines.",
            choices: &[
                ("4:4:4", "Colour at full resolution: no bleeding."),
                ("4:2:2", "Half the colour resolution across (as studio video)."),
                ("4:2:0", "Half across and half down: the usual JPEG, and DVD's and digital TV's choice."),
                ("4:1:1", "A quarter across (DV video): colours smear sideways."),
            ],
            figs: &[],
        },
        Setting { key: "gens", does: "How many times the picture is compressed in a row: generation loss, as a JPEG saved again and again. Each pass adds its own damage.", about: "", choices: &[], figs: &[] },
        Setting { key: "shift", does: "Moves the 8 × 8 grid this many pixels right and down at each generation, as a picture cropped or moved between saves: the blocks no longer line up, so each generation damages afresh.", about: "", choices: &[], figs: &[] },
        Setting { key: "glitch", does: "The share of blocks corrupted, as in a damaged file: 0 none, 1 every block.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "gtype",
            does: "What happens to a corrupted block.",
            about: "",
            choices: &[
                ("Mixed", "One of the three below, at random for each block."),
                ("DC jumps", "The block's average brightness or colour jumps: flat squares of a wrong shade."),
                ("Garbage coefficients", "Four of the block's frequencies get random values: patterns of stripes and checks."),
                ("Copied blocks", "The block repeats one from 1 to 6 blocks before it (to its left): stuttering copies."),
            ],
            figs: &[],
        },
        Setting { key: "anim", does: "On: other blocks are corrupted every frame (flickering damage). Off: the same blocks every frame (still damage).", about: "", choices: &[], figs: &[] },
    ],
    also: &[],
    jacks: RGB_JACKS,
    outro: &[],
};

static JPEG_FX: Fx = Fx { kind: "jpeg", src: pm5544, frames: 1, more: false, with_in: true, w: 300.0 };

// ---------------------------------------------------------------------------
// Datamosh
// ---------------------------------------------------------------------------

pub static DATAMOSH: Page = Page {
    tagline: "The datamoshing glitch: the motion of the new picture drags the old picture's pixels along instead of showing the new picture, so scenes melt into each other.",
    intro: &[Section {
        id: "overview",
        head: "What it does",
        body: &[
            B::P("Video codecs (MPEG-2, H.264…) send a whole picture only now and then (a **keyframe**, or I-frame). In between they send how each block of the picture moved since the last frame (its **motion vector**) and a small correction (the **residual**). Delete the keyframes and the corrections, and the motion of a new scene moves the pixels of the old one: the picture smears, bleeds and melts. This module does that on purpose: it estimates each block's motion between the input frames as a coder would (a three-step search on the brightness) and moves its own last output along it."),
            B::Fig(Fig::Fx(&MOSH_FX), "A test picture for one frame, then the PM5544 pattern sliding left for seven (In: the last), through the module with the settings now: the first picture's pixels moved by the second's motion."),
            B::Note("Motion needed", "A still picture does not move, so nothing happens: feed it video, or a picture that moves."),
        ],
    }],
    groups: &[],
    settings: &[
        Setting {
            key: "block",
            does: "The size of the blocks whose motion is measured, in pixels.",
            about: "",
            choices: &[("8", "Small blocks: the motion followed in detail, a finer smear."), ("16", "As MPEG's macroblocks: the classic look."), ("32", "Large chunks moving together.")],
            figs: &[],
        },
        Setting { key: "range", does: "How far a block is searched for, in pixels each way: fast motion needs more (and takes longer).", about: "", choices: &[], figs: &[] },
        Setting { key: "interval", does: "A keyframe every this many frames, which shows the clean picture again; 0: never (only a Keyframe pulse does).", about: "", choices: &[], figs: &[] },
        Setting { key: "resid", does: "How much of the real change leaks in: 0 a pure mosh (motion only), 1 the clean picture. Between, the new picture slowly shows through the smear.", about: "", choices: &[], figs: &[] },
        Setting { key: "bloom", does: "On: the motion measured last is used again every frame instead of being measured anew, so the pixels keep flowing the same way and pile up (blooming).", about: "", choices: &[], figs: &[] },
    ],
    also: &[],
    jacks: &[
        ("in:r", "The picture's red."),
        ("in:g", "Green."),
        ("in:b", "Blue."),
        ("key", "Keyframe: a rising edge shows the clean picture again (a new I-frame)."),
        ("out:r", "The moshed picture, red."),
        ("out:g", "Green."),
        ("out:b", "Blue."),
    ],
    outro: &[],
};

/// One frame of the test picture, then the PM5544 pattern sliding left.
fn mosh_src(u: f32, v: f32, t: u32) -> [f32; 3] {
    if t == 0 {
        test_pic(u, v)
    } else {
        pattern_px(3, (u + 0.011 * t as f32).fract(), v)
    }
}
static MOSH_FX: Fx = Fx { kind: "datamosh", src: mosh_src, frames: 8, more: false, with_in: true, w: 300.0 };

// ---------------------------------------------------------------------------
// 3×3 convolution
// ---------------------------------------------------------------------------

pub static CONV3: Page = Page {
    tagline: "A 3 × 3 convolution: each pixel replaced by a weighted sum of itself and its eight neighbours, the basic tool of image processing (blur, sharpen, edges, emboss).",
    intro: &[Section {
        id: "overview",
        head: "What it does",
        body: &[
            B::P("A **convolution kernel** is a small grid of weights laid over every pixel in turn: the output pixel is the sum of the nine pixels under the grid, each times its weight. Positive weights adding up to 1 blur; a large centre with negative neighbours sharpens; weights adding up to 0 keep only the changes, the edges (bright where the picture changes, black where it is flat); weights rising from one corner to the other give an embossed relief. The nine settings are the weights in their places, Top left to Bottom right; Kernel loads a classic set."),
            B::Fig(Fig::Fx(&CONV_FX), "The PM5544 test pattern through the kernel set now, drawn by the module itself."),
            B::Note("Levels", "Weights adding up to more than 1 brighten the picture, less than 1 darken it. Edge kernels give negative values on one side of an edge, which show as black."),
        ],
    }],
    groups: &[],
    settings: &[
        Setting { key: "k#", does: "This place's weight in the 3 × 3 grid (Centre: the pixel itself; Top: the one above it; and so on).", about: "", choices: &[], figs: &[] },
        Setting {
            key: "preset",
            does: "Loads a classic kernel into the nine weights (they can be edited afterwards).",
            about: "",
            choices: &[
                ("Identity", "Centre 1, the rest 0: the picture unchanged (a start for your own)."),
                ("Box Blur", "All nine 1/9: an even blur."),
                ("Gaussian Blur", "1 2 1, 2 4 2, 1 2 1 (÷ 16): a softer, rounder blur."),
                ("Edge 1", "1 and −1 in the corners, crosswise: diagonal edges."),
                ("Edge 2", "Centre 4, the four sides −1: edges in every direction (a Laplacian)."),
                ("Outline", "Centre 8, all around −1: strong outlines."),
                ("Bottom Sobel", "The row below minus the row above: horizontal edges that get lighter downwards."),
                ("Top Sobel", "The row above minus the row below: edges that get lighter upwards."),
                ("Left Sobel", "The left column minus the right: vertical edges lighter on their left."),
                ("Right Sobel", "The right column minus the left: edges lighter on their right."),
                ("Sharpen", "Centre 5, the four sides −1: crisper edges (and more visible noise)."),
                ("Emboss", "−2 −1 0, −1 1 1, 0 1 2: a raised relief, as if lit from one side."),
            ],
            figs: &[],
        },
        Setting { key: "width", does: "How far apart the taps are, in pixels: 1 the next pixels; more reaches further (a wider blur, thicker edges); fractions read between pixels.", about: "", choices: &[], figs: &[] },
    ],
    also: &[],
    jacks: RGB_JACKS,
    outro: &[],
};

static CONV_FX: Fx = Fx { kind: "conv3", src: pm5544, frames: 1, more: false, with_in: true, w: 300.0 };

// ---------------------------------------------------------------------------
// Edges
// ---------------------------------------------------------------------------

pub static EDGES: Page = Page {
    tagline: "Finds the edges in the picture and draws them as lines: white outlines on black, or each colour's own.",
    intro: &[Section {
        id: "overview",
        head: "What it does",
        body: &[
            B::P("An edge is where the brightness or a colour changes sharply. The module first removes the slow changes with a **high-pass** filter (the picture minus a blurred copy of itself), which leaves only the edges, then turns them into clean lines with a **comparator**: where an edge is stronger than Threshold the output is white, elsewhere black, Smooth softening the switch."),
            B::Fig(Fig::Fx(&EDGES_FX), "The PM5544 test pattern through Edges with the settings now, drawn by the module itself."),
        ],
    }],
    groups: &[],
    settings: &[
        Setting { key: "cutoff", does: "Which changes count as edges: higher finds finer edges (the blur it subtracts is narrower: 0.25 ÷ Cutoff pixels); lower finds broad changes, as thick soft outlines.", about: "", choices: &[], figs: &[] },
        Setting { key: "thr", does: "How strong a change must be to draw a line: lower draws more, fainter edges; higher only the strongest. A step of a tenth of the full range reaches 0.5.", about: "", choices: &[], figs: &[] },
        Setting { key: "smooth", does: "How gradually the output goes from black to white around the threshold: 0 hard, jagged lines; more, soft anti-aliased ones.", about: "", choices: &[], figs: &[] },
        Setting { key: "bw", does: "On: the edges of the brightness, white on black. Off: each colour's own edges in its colour (an edge between red and green shows in red and green).", about: "", choices: &[], figs: &[] },
    ],
    also: &[],
    jacks: RGB_JACKS,
    outro: &[],
};

static EDGES_FX: Fx = Fx { kind: "edges", src: pm5544, frames: 1, more: false, with_in: true, w: 300.0 };

// ---------------------------------------------------------------------------
// Degrader
// ---------------------------------------------------------------------------

pub static DEGRADER: Page = Page {
    tagline: "Fewer levels per colour: the banding of low bit depths and old graphics cards.",
    intro: &[Section {
        id: "overview",
        head: "What it does",
        body: &[
            B::P("A digital picture stores each colour as a number with a set count of **bits**: 8 bits give 256 levels, enough for a smooth sky; 4 bits give 16, and the sky shows bands; 1 bit leaves only off or full. The module rounds each colour to 2^Bits levels (fractional bits give the counts between: 4.5 bits, 23 levels). To hide the bands with patterns or noise instead, use Dithering."),
            B::Fig(Fig::Fx(&DEGRADE_FX), "Gradients (a grey ramp, a colour sweep, a sky) through the Degrader with the settings now, drawn by the module itself."),
        ],
    }],
    groups: &[],
    settings: &[
        Setting { key: "bits", does: "Bits per colour, 1 to 16: 2^Bits levels, rounded (1 bit 2 levels, 3 bits 8, 8 bits 256).", about: "", choices: &[], figs: &[] },
        Setting {
            key: "mode",
            does: "What is rounded.",
            about: "",
            choices: &[("RGB", "Each colour on its own: hues shift from band to band (posterised colour)."), ("Luma", "Only the brightness: bands of brightness, the colours kept smooth.")],
            figs: &[],
        },
    ],
    also: &[],
    jacks: RGB_JACKS,
    outro: &[],
};

static DEGRADE_FX: Fx = Fx { kind: "degrader", src: ramps, frames: 1, more: false, with_in: true, w: 300.0 };

// ---------------------------------------------------------------------------
// Dithering
// ---------------------------------------------------------------------------

pub static DITHER: Page = Page {
    tagline: "Reduces the picture to a few levels per colour and hides the steps with patterns or noise: Bayer, halftone dots, blue noise, Floyd–Steinberg, Atkinson and others.",
    intro: &[Section {
        id: "overview",
        head: "What it does",
        body: &[
            B::P("With only a few levels, a smooth gradient falls into bands. **Dithering** spreads the rounding over neighbouring pixels so that the eye, averaging them, sees the shades between: by a fixed pattern of thresholds (**ordered** dithering: Bayer's crosshatch, or the growing dots of printed halftones), by noise, or by **error diffusion**, where each pixel's rounding error is passed on to the pixels not yet done, so the errors never add up (Floyd–Steinberg and its relatives: the grainy, organic look of early Macintosh and GIF pictures)."),
            B::Fig(Fig::Fx(&DITHER_FX), "Gradients (a grey ramp, a colour sweep, a sky) through the Dithering with the settings now, drawn by the module itself."),
        ],
    }],
    groups: &[],
    settings: &[
        Setting {
            key: "algo",
            does: "How the rounding is spread.",
            about: "",
            choices: &[
                ("None (quantise)", "Plain rounding: bands, to compare."),
                ("Bayer 2×2", "An ordered pattern of 4 thresholds: a coarse crosshatch."),
                ("Bayer 4×4", "16 thresholds: the classic crosshatch of early computer graphics."),
                ("Bayer 8×8", "64 thresholds: more shades, a fine regular texture."),
                ("Clustered dot 4×4 (halftone)", "Dots that grow from each cell's centre on a 45° screen, as newspaper photos."),
                ("Clustered dot 8×8 (halftone)", "The same with larger cells: coarser dots, more shades."),
                ("White noise", "A random threshold for every pixel: grain like film's."),
                ("Blue noise (64×64)", "Random-looking but evenly spread, without clumps: the least visible pattern."),
                ("Interleaved gradient noise", "Jorge Jimenez's formula from games: a fine, even diagonal texture."),
                ("Floyd–Steinberg", "Error diffusion to four neighbours (7/16 to the right, 3/16, 5/16, 1/16 on the line below): the classic."),
                ("False Floyd–Steinberg", "A cheaper three-neighbour version (3/8, 3/8, 2/8): a little more patterned."),
                ("Jarvis–Judice–Ninke", "Twelve neighbours over the next two lines: smoother, softer."),
                ("Stucki", "Twelve neighbours with other weights: sharper than Jarvis."),
                ("Burkes", "Seven neighbours over two lines: a quicker Stucki."),
                ("Sierra", "Ten neighbours over three lines."),
                ("Two-row Sierra", "Seven neighbours over two lines."),
                ("Sierra Lite", "Three neighbours: close to Floyd–Steinberg."),
                ("Atkinson", "Six neighbours, but only 6/8 of the error passed on: high contrast, the original Macintosh's look (the darkest and brightest shades clip)."),
            ],
            figs: &[],
        },
        Setting { key: "bits", does: "Bits per colour, 1 to 8: 2^Bits levels (1 bit: off or full only).", about: "", choices: &[], figs: &[] },
        Setting { key: "mono", does: "On: the brightness only, dithered in grey (black and white at 1 bit). Off: each colour on its own (at 1 bit, eight colours).", about: "", choices: &[], figs: &[] },
        Setting { key: "amount", does: "How strong the dither is: 1 full, 0 plain rounding (bands); between, a lighter pattern.", about: "", choices: &[], figs: &[] },
        Setting { key: "serp", does: "Error diffusion: every other line runs right to left (serpentine), which breaks up the diagonal \"worms\" of a one-way scan.", about: "", choices: &[], figs: &[] },
        Setting { key: "anim", does: "On: the White noise, Blue noise and Interleaved gradient patterns change every frame (a live, shimmering grain); off: they stay still. The others do not move.", about: "", choices: &[], figs: &[] },
    ],
    also: &[],
    jacks: RGB_JACKS,
    outro: &[],
};

static DITHER_FX: Fx = Fx { kind: "dither", src: ramps, frames: 1, more: false, with_in: true, w: 300.0 };

// ---------------------------------------------------------------------------
// Statistics / sort
// ---------------------------------------------------------------------------

pub static SORT: Page = Page {
    tagline: "Pixel sorting, the glitch-art effect, and the image-statistics filters: median, erode, dilate, mean, local contrast, percentile.",
    intro: &[Section {
        id: "overview",
        head: "What it does",
        body: &[
            B::P("**Pixel sorting** takes the pixels along a row (or a column) and puts them in order of brightness, or of a colour, hue or saturation: bright pixels gather at one end and dark ones at the other, and the picture streaks into long smears. Sorting only the runs of pixels whose key lies between two thresholds leaves the shadows and highlights in place and smears the midtones (Kim Asendorf's ASDFPixelSort, 2010)."),
            B::P("The other modes look at a small window around each pixel, each colour on its own: its **median** (removes specks and noise, keeps edges), **minimum** (dark areas grow: erode), **maximum** (bright areas grow: dilate), **mean** (a box blur), **standard deviation** and **range** (local contrast: bright on texture and edges, dark on flat areas), or any **percentile** (0 the minimum, 0.5 the median, 1 the maximum)."),
            B::Fig(Fig::Fx(&SORT_FX), "The PM5544 test pattern through the module with the settings now, drawn by the module itself."),
        ],
    }],
    groups: &[],
    settings: &[
        Setting {
            key: "mode",
            does: "Pixel sorting or one of the window statistics.",
            about: "",
            choices: &[
                ("Pixel sort: rows", "Sorts along each row: horizontal streaks."),
                ("Pixel sort: columns", "Sorts along each column: vertical streaks (melting, dripping)."),
                ("Median", "The middle value of the window: noise and specks go, edges stay."),
                ("Minimum (erode)", "The darkest value: dark areas spread, thin bright lines vanish."),
                ("Maximum (dilate)", "The brightest value: bright areas spread, thin dark lines vanish."),
                ("Mean", "The average: a box blur."),
                ("Standard deviation", "How much the window varies (× Gain): bright on texture and edges, black on flat areas."),
                ("Range (max − min)", "The brightest minus the darkest (× Gain): a cruder, stronger local contrast."),
                ("Percentile", "The value at the Percentile rank: from the darkest (0) to the brightest (1)."),
            ],
            figs: &[],
        },
        Setting {
            key: "key",
            does: "Pixel sort: what the pixels are sorted by (and what the thresholds compare). Whole pixels move: their colours stay together.",
            about: "",
            choices: &[
                ("Luma", "Brightness."),
                ("Red", "Their red."),
                ("Green", "Their green."),
                ("Blue", "Their blue."),
                ("Hue", "Their place on the colour wheel: red, yellow, green, cyan, blue, magenta (grey counts as red)."),
                ("Saturation", "How vivid they are: grey 0, pure colour 1."),
            ],
            figs: &[],
        },
        Setting { key: "lo", does: "Pixel sort: the lower threshold of the key (with Key inside, pixels below it stay in place).", about: "", choices: &[], figs: &[] },
        Setting { key: "hi", does: "Pixel sort: the upper threshold of the key.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "spans",
            does: "Pixel sort: which pixels are sorted.",
            about: "",
            choices: &[
                ("Key inside Low…High", "The runs of pixels whose key is between the thresholds: the midtones smear, the shadows and highlights stay."),
                ("Key outside Low…High", "The runs whose key is below Low or above High: the extremes smear."),
                ("Whole line", "Every row (or column) from end to end: a gradient of the line's own colours."),
            ],
            figs: &[],
        },
        Setting {
            key: "dir",
            does: "Pixel sort: the order.",
            about: "",
            choices: &[("Ascending", "Low keys first: on rows dark to the left, bright to the right; on columns dark at the top."), ("Descending", "High keys first.")],
            figs: &[],
        },
        Setting { key: "span", does: "Pixel sort: the longest run sorted, in pixels (longer runs are cut): long runs give long smears, short ones a finer texture.", about: "", choices: &[], figs: &[] },
        Setting { key: "rx", does: "Window statistics: how far the window reaches sideways: (2 × Radius X + 1) pixels across.", about: "", choices: &[], figs: &[] },
        Setting { key: "ry", does: "Window statistics: how far it reaches up and down: (2 × Radius Y + 1) pixels.", about: "", choices: &[], figs: &[] },
        Setting { key: "pct", does: "Percentile: the rank taken in the window, 0 the darkest (Minimum), 0.5 the median, 1 the brightest (Maximum).", about: "", choices: &[], figs: &[] },
        Setting { key: "gain", does: "Standard deviation and Range: their output × this (local contrast is small).", about: "", choices: &[], figs: &[] },
        Setting { key: "mix", does: "Dry to wet: 1 the result, 0 the input.", about: "", choices: &[], figs: &[] },
    ],
    also: &[],
    jacks: RGB_JACKS,
    outro: &[],
};

static SORT_FX: Fx = Fx { kind: "sort", src: pm5544, frames: 1, more: false, with_in: true, w: 300.0 };

// ---------------------------------------------------------------------------
// Audio codec
// ---------------------------------------------------------------------------

pub static ACODEC: Page = Page {
    tagline: "A signal through a lossy audio codec (MP3, MP2, AAC, NICAM, ADPCM, G.711) and back: on sound, the swirling artefacts of low bitrates; on a picture, the codec's damage to its waveform.",
    intro: &[
        Section {
            id: "overview",
            head: "What it does",
            body: &[
                B::P("A **lossy audio coder** keeps what the ear hears and drops what it would not notice: quiet sounds beside loud ones (they are **masked**), the highest frequencies at low bitrates. Its decoder rebuilds a waveform that sounds close but is not the same. Fed a video signal taken as audio (each sample of the wire an audio sample: a **databend**), the coder's choices land on the picture: fine detail lost, ringing and smearing along the lines, patches shifting as the coder's bit budget runs short. Fed sound, it sounds like that codec at that bitrate."),
                B::P("The coders are written into this program (no outside library); the signal goes in as 16-bit audio at the Level, is coded, decoded, and comes out again as a signal."),
            ],
        },
        Section {
            id: "codecs",
            head: "The codecs",
            body: &[
                B::Terms(&[
                    ("MP3", "MPEG-1 Layer III (1993): a filterbank and a transform, a model of hearing, Huffman coding; as the LAME encoder does it, 8 to 320 kbps. Below 64 kbps it codes at a lower sample rate, as LAME does, and the highs go."),
                    ("MP2", "MPEG-1 Layer II: 32 frequency bands with scale factors and a bit allocation; the sound of digital radio (DAB), DVB television and Video CD. 32 to 192 kbps for one channel."),
                    ("AAC-LC", "Advanced Audio Coding, low complexity: MP3's successor (iTunes, YouTube, digital TV); a transform, scale factors and eleven codebooks, 8 to 256 kbps for one channel."),
                    ("NICAM-728", "The digital stereo of analog TV in Europe: 32 kHz, 14-bit samples sent as 10 bits with a scale per millisecond. Its rate is fixed."),
                    ("IMA ADPCM", "Adaptive differential PCM, 4 bits a sample: each sample coded as the step from the last, the step size adapting (early PC games, WAV files)."),
                    ("G.711 μ-law, A-law", "The digital telephone: 8 bits a sample, companded (fine steps near silence, coarse ones for loud sounds); μ-law in North America and Japan, A-law elsewhere. Heard as sound, at the telephone's 8 kHz."),
                ]),
                B::Fig(Fig::Plot(&MP3_LP), "MP3's low-pass by bitrate (LAME's table): the highest frequency kept, for one channel (a wire) and for two (the programme sound), with Low-pass on."),
            ],
        },
    ],
    groups: &[],
    settings: &[
        Setting {
            key: "codec",
            does: "Which coder (see *The codecs*).",
            about: "",
            choices: &[
                ("MP3 (MPEG-1 Layer III)", "Swirly, watery highs at low bitrates; pre-echo before sharp attacks."),
                ("MP2 (MPEG-1 Layer II)", "Coarser than MP3 at the same bitrate: grainy, bands dropping out."),
                ("AAC-LC", "Cleaner than MP3 at the same bitrate; at low ones, a dull, metallic sound."),
                ("NICAM-728", "Near-transparent on sound (a 15 kHz band); on a picture, the 32-sample blocks' scaling."),
                ("IMA ADPCM (4-bit)", "Hiss and grit; it lags on sudden jumps (slope overload)."),
                ("G.711 μ-law", "8-bit companding: noise that rises with the level."),
                ("G.711 A-law", "The same companding with the European curve: much the same sound."),
            ],
            figs: &[],
        },
        Setting { key: "kbps", does: "How many kilobits a second the coder may use: fewer bits, more damage. The knob stops at the codec's own bitrates (MP3 8 to 320, MP2 32 to 192, AAC about every sixth of an octave from 8 to 256). NICAM, IMA ADPCM and G.711 have fixed rates: the knob shows the rate and does nothing.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "srate",
            does: "The audio sample rate the codec runs at. As audio, the rate the wire's samples are taken as; Real time, the rate the wire is heard and coded at.",
            about: "",
            choices: &[("44.1 kHz", "The CD's rate."), ("48 kHz", "The rate of video and DVD sound."), ("32 kHz", "A broadcast rate (NICAM's): the band ends below 16 kHz.")],
            figs: &[],
        },
        Setting { key: "level", does: "How loud the wire is taken: 1 V × Level is full scale. −6 dB (the default) leaves room for peaks; higher levels clip; lower ones sink the signal towards the coder's coarsest steps.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "timing",
            does: "How late the decoded signal comes out (a codec always delays).",
            about: "",
            choices: &[
                ("Frame-aligned (whole frames late)", "Whole frames late, back in step with the frame, as a frame synchroniser would put it: the picture one frame (more only for a slow codec in real time); coded sound as many frames as its codec's delay needs (MP3: two, so it lags the picture by a frame, as an uncompensated codec delay would)."),
                ("Codec delay", "Late by the codec's own delay only (MP3: 1057 samples): on a picture, a shift along the lines."),
            ],
            figs: &[],
        },
        Setting { key: "sound", does: "On: the programme sound riding with the input goes through the same codec (48 kHz stereo). Off: it passes uncoded, kept in step with the signal.", about: "", choices: &[], figs: &[] },
        Setting { key: "lowpass", does: "MP3 and AAC: the coder's low-pass by bitrate (LAME's and FFmpeg's), which removes the highest frequencies before coding so the bits go further. Off: none.", about: "", choices: &[], figs: &[] },
    ],
    also: &[FX_TIME],
    jacks: &[("in:video", "The signal to code: composite, a picture's R, G or B, an audio wire…"), ("out:video", "It decoded again, the codec's damage on it.")],
    outro: &[],
};

fn lp1(k: f32, _: &ParamSet) -> f32 {
    (lame_lowpass(k.round() as u32, 1).min(20500.0) / 1000.0) as f32
}
fn lp2(k: f32, _: &ParamSet) -> f32 {
    (lame_lowpass(k.round() as u32, 2).min(20500.0) / 1000.0) as f32
}
static MP3_LP: Plot = Plot {
    curves: &[Curve { name: "One channel", f: lp1 }, Curve { name: "Two channels", f: lp2 }],
    x: (8.0, 320.0),
    y: (0.0, 22.0),
    log_x: true,
    x_name: "kbps",
    y_name: "kHz",
    x_marks: &[(8.0, "8"), (16.0, "16"), (32.0, "32"), (64.0, "64"), (128.0, "128"), (320.0, "320")],
    y_marks: &[(0.0, "0"), (5.0, "5"), (10.0, "10"), (15.0, "15"), (20.0, "20")],
    apart: false,
    stack: false,
    h: 120.0,
};
