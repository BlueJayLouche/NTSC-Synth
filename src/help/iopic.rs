//! (v0.8.163) The I/O help pages (Encoder, Standards converter, Sync splitter, Audio source,
//! CRTX camera, Chroma demodulator) and the picture devices (Film telecine, Camera). Written
//! from the modules' code (`encoder.rs`, `vbi/`, `io.rs`, `convert.rs`, `syncsep.rs`,
//! `audiosrc.rs`, `crtx_cam.rs`, `newchroma.rs`, `image_stages/`) and README.

use super::spacetime::test_pic_t;
use super::{pm5544, Chain, Fig, Page, Run, Section, Setting, B};

// ---------------------------------------------------------------------------
// Encoder
// ---------------------------------------------------------------------------

pub static ENCODER: Page = Page {
    tagline: "Turns R, G, B into a broadcast video signal: composite with sync, colour burst and the data lines, plus S-Video, component and RGB outputs.",
    intro: &[
        Section {
            id: "overview",
            head: "What it does",
            body: &[
                B::P("An **encoder** is what a camera, a studio or a video game console uses to turn a picture into a TV signal. It puts the brightness and the colour into one wire (**composite video**): the brightness (luma) as the signal's level, the colour as a fast wave (the colour **subcarrier**, 3.58 MHz on NTSC, 4.43 on PAL) riding on it, its strength the saturation and its timing the hue; then it adds the **sync** pulses that tell a TV where lines and fields start, the **colour burst** (a sample of the subcarrier for the TV to lock to), and the data of the vertical interval (test lines, captions, teletext). The standard (NTSC, PAL, SECAM, the line count) is the one the patch runs in."),
                B::Fig(Fig::Chain(&ENC_CHAIN), "Inside the encoder: the matrix to luma and colour difference, their filters, the modulator, then sync, burst and the data lines added."),
                B::P("Patch only R for a black-and-white picture: G and B then follow R. Besides the composite output it gives the same picture as **S-Video** (Y and C on two wires: no cross-talk between them), **component** (Y, Pb, Pr) and **RGB** (with the sync on G), as the better studio and home equipment did."),
            ],
        },
        Section {
            id: "terms",
            head: "Words",
            body: &[B::Terms(&[
                ("Setup", "On NTSC-M in North America (and PAL-M in Brazil), black sits at 7.5 IRE instead of at the blanking level (0 IRE): the pedestal, or setup. Japan's NTSC-J and most 625-line systems put black at blanking."),
                ("SC-H phase", "Where the subcarrier's wave sits against the start of the line (the sync's edge). Studios keep it at 0° so that pictures from different sources can be edited together without a colour jump; a wrong phase shows on a vectorscope and upsets frame-accurate edits."),
                ("VBI", "The vertical blanking interval: the lines between fields, outside the picture, used for sync and for data (test signals, captions, teletext, time code)."),
            ])],
        },
    ],
    groups: &[
        ("VBI data", &[B::P("What goes on the lines of the vertical interval. Each can be decoded further down the chain (the TV's status panel shows captions, teletext and time code received).")]),
        ("Copy protection", &[B::P("The analog copy protection of rented tapes and DVD players (Macrovision): signals in the vertical interval that a TV ignores but that confuse a VCR's recording circuits.")]),
    ],
    settings: &[
        Setting { key: "color", does: "On: the colour is encoded (subcarrier and burst). Off: black and white only, no burst (a TV turns its colour off).", about: "", choices: &[], figs: &[] },
        Setting {
            key: "setup",
            does: "Where black sits (see *Words*).",
            about: "",
            choices: &[("Standard", "The standard's own: 7.5 IRE on NTSC-M, 0 on NTSC-J, PAL and SECAM."), ("0 IRE", "Black at the blanking level."), ("7.5 IRE", "Black 7.5 IRE above blanking.")],
            figs: &[],
        },
        Setting { key: "sch", does: "Shifts the subcarrier against the line's start, in degrees (see *Words*): 0 is correct; a TV does not mind, an editing system does.", about: "", choices: &[], figs: &[] },
        Setting { key: "sc_off", does: "Puts the subcarrier off its exact frequency by this many Hz, as a cheap unlocked source (a home computer, a game console): no longer tied to the line rate, the colour's dots crawl differently and a strict TV or a TBC may lose lock.", about: "", choices: &[], figs: &[] },
        Setting { key: "sync_rise", does: "How long the sync and blanking edges take to rise, in ns (0: the standard's, 140 ns on 525 lines, 200 to 300 on 625): slower edges, as an old or cheap generator, upset sync separators and timing.", about: "", choices: &[], figs: &[] },
        Setting { key: "luma_bw", does: "Limits the luma's bandwidth to this many MHz (0: the standard's): less detail, as a cheap or old encoder.", about: "", choices: &[], figs: &[] },
        Setting { key: "vits", does: "Test signals on vertical-interval lines (NTC-7 on NTSC, ITS on PAL: bars, multiburst, staircase): what engineers measure a chain by.", about: "", choices: &[], figs: &[] },
        Setting { key: "cc", does: "Closed captions on line 21 (EIA-608): the subtitles a TV's caption decoder shows.", about: "", choices: &[], figs: &[] },
        Setting { key: "teletext", does: "Teletext pages on vertical-interval lines: the data service of European TV (news, subtitles), a fast data burst at 6.9 Mbit/s.", about: "", choices: &[], figs: &[] },
        Setting { key: "wss", does: "Wide-screen signalling on line 23 (625 lines): tells a TV the picture's shape (4:3, 16:9).", about: "", choices: &[], figs: &[] },
        Setting { key: "vitc", does: "Vertical interval time code: the hour, minute, second and frame written into the picture, readable even when a tape is still.", about: "", choices: &[], figs: &[] },
        Setting { key: "vir", does: "The vertical interval reference on NTSC line 19 (and 282): a known colour, brightness and black that a VIR-equipped TV steers its hue and colour by.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "cp_mode",
            does: "Which copy protection is added (see the group's text).",
            about: "",
            choices: &[
                ("Off", "None."),
                ("AGC pulses (Type 1)", "False sync pulses followed by peak-white pulses in the vertical interval: a VCR's automatic gain control takes them for the signal's level and records the picture too dark, fading in and out."),
                ("AGC + 2-line colorstripe", "Also the colour burst inverted on a few lines in a 2-line pattern (NTSC): a VCR's colour circuit is upset, the copy's colour stripes."),
                ("AGC + 4-line colorstripe", "The same with a 4-line pattern."),
            ],
            figs: &[],
        },
        Setting { key: "cp_cycle", does: "The AGC pulses' level cycles slowly up and down, so the copy's brightness pumps.", about: "", choices: &[], figs: &[] },
        Setting { key: "cp_bpp", does: "Pulses on the back porch of the last lines of each field: another trap for a VCR's level circuits.", about: "", choices: &[], figs: &[] },
    ],
    also: &[],
    jacks: &[
        ("in:r", "The picture's red (0 to 1 V). Patched alone: a black-and-white picture."),
        ("in:g", "Green."),
        ("in:b", "Blue."),
        ("video", "Composite video: the whole signal on one wire."),
        ("y", "S-Video Y: the luma with sync."),
        ("c", "S-Video C: the colour (the modulated subcarrier, with the burst)."),
        ("y_comp", "Component Y: the luma with sync."),
        ("pb", "Component Pb: the blue colour difference (B − Y, scaled)."),
        ("pr", "Component Pr: the red colour difference (R − Y, scaled)."),
        ("out:r", "RGB red."),
        ("out:g", "RGB green, with the sync on it (sync on green)."),
        ("out:b", "RGB blue."),
    ],
    outro: &[],
};

static ENC_CHAIN: Chain = Chain { boxes: &["R, G, B", "Matrix", "Y; colour difference", "Filters", "Modulator", "+ sync, burst, data", "Composite"], words: &["", "", "", "", "", ""], lit: usize::MAX, back: &[] };

// ---------------------------------------------------------------------------
// Standards converter
// ---------------------------------------------------------------------------

pub static CONVERT: Page = Page {
    tagline: "Converts a video signal from one TV standard to another (NTSC, PAL, SECAM, 525 or 625 lines, 60 or 50 fields a second), as broadcasters did for programmes crossing the ocean.",
    intro: &[Section {
        id: "overview",
        head: "What it does",
        body: &[
            B::P("TV standards differ in their colour system (NTSC, PAL, SECAM), their number of lines (525 or 625) and their field rate (59.94 or 50 a second). A **standards converter** decodes the picture, changes the number of lines and the number of fields a second, and encodes it again in the target standard. Changing the rate is the hard part: 60 fields cannot become 50 without dropping some or blending neighbours, so movement judders or blurs, the classic look of a converted programme. Everything patched after the converter runs in the target standard."),
            B::Fig(Fig::Chain(&CONV_CHAIN), "Inside the converter."),
        ],
    }],
    groups: &[],
    settings: &[
        Setting {
            key: "target",
            does: "The standard it converts to.",
            about: "",
            choices: &[
                ("NTSC-M", "525 lines, 59.94 fields, NTSC colour at 3.58 MHz: North America."),
                ("NTSC-J", "The same without setup (black at 0 IRE): Japan."),
                ("NTSC-4.43", "525 lines with NTSC colour on a 4.43 MHz subcarrier: what European VCRs played NTSC tapes as."),
                ("PAL-B/G", "625 lines, 50 fields, PAL colour at 4.43 MHz: most of Europe."),
                ("PAL-I", "PAL with a 6 MHz sound carrier and wider picture: the UK and Ireland."),
                ("PAL-M", "525 lines, 59.94 fields, PAL colour at 3.58 MHz: Brazil."),
                ("PAL-N (Nc)", "625 lines, PAL colour at 3.58 MHz: Argentina, Uruguay, Paraguay."),
                ("SECAM-B/G", "625 lines, SECAM colour (FM, line-alternate): the Middle East."),
                ("SECAM-D/K", "SECAM with the D/K sound: the Soviet Union and Eastern Europe."),
                ("SECAM-L", "SECAM with positive modulation and AM sound: France."),
            ],
            figs: &[],
        },
        Setting {
            key: "rate",
            does: "How the number of fields a second is changed.",
            about: "",
            choices: &[
                ("Drop / repeat fields", "Fields are dropped (60 to 50) or repeated (50 to 60): sharp, but movement judders."),
                ("Nearest field", "Each output field takes the input field nearest in time: the same judder, more even."),
                ("Field blend", "Each output field blends the two input fields around it: smoother movement, soft double edges on moving things (the classic converter look)."),
            ],
            figs: &[],
        },
        Setting {
            key: "motion",
            does: "How the output's fields carry time.",
            about: "",
            choices: &[
                ("Interlaced (field rate)", "Every field a new moment, as video."),
                ("Progressive (frame rate)", "Both fields of a frame from one moment (29.97p or 25p): the film-like look."),
                ("Interlaced, reversed field order", "The fields in the wrong order: movement jitters back and forth (a classic conversion fault)."),
            ],
            figs: &[],
        },
        Setting {
            key: "pic",
            does: "How the input's picture is taken.",
            about: "",
            choices: &[("Field pairs (weave)", "Two fields woven into a frame: full vertical detail (moving edges can comb)."), ("Single field (line doubled)", "One field with its lines doubled: half the vertical detail, no combing.")],
            figs: &[],
        },
        Setting {
            key: "vscale",
            does: "How the number of lines is changed.",
            about: "",
            choices: &[("Drop / repeat lines", "Lines dropped or repeated: jagged."), ("Linear", "Each new line between the two nearest old ones: smooth."), ("Cubic", "From the four nearest: sharper, a little ringing.")],
            figs: &[],
        },
        Setting {
            key: "yc",
            does: "How the input's brightness and colour are separated.",
            about: "",
            choices: &[("Notch", "A notch filter at the subcarrier: soft, with cross-colour rainbows on fine detail."), ("Comb", "A comb filter using neighbouring lines: sharper, cleaner.")],
            figs: &[],
        },
        Setting { key: "delay", does: "Delays the output by this many fields (as the converter's frame store did).", about: "", choices: &[], figs: &[] },
        Setting { key: "color", does: "Off: converts in black and white.", about: "", choices: &[], figs: &[] },
        Setting { key: "vbi", does: "Passes the vertical interval's data lines (captions, teletext…) through, when the input and output share the line count and colour system.", about: "", choices: &[], figs: &[] },
    ],
    also: &[],
    jacks: &[
        ("in:video", "The composite signal to convert (any standard)."),
        ("out:video", "The signal in the target standard."),
        ("r", "The converted picture, red (before encoding)."),
        ("g", "Green."),
        ("b", "Blue."),
    ],
    outro: &[],
};

static CONV_CHAIN: Chain = Chain { boxes: &["Composite in", "Decode", "Fields → frames", "Rate", "Lines", "Encode", "Composite out"], words: &["", "", "", "", "", ""], lit: usize::MAX, back: &[] };

// ---------------------------------------------------------------------------
// Sync splitter
// ---------------------------------------------------------------------------

pub static SYNC_SPLIT: Page = Page {
    tagline: "A sync separator: takes a composite signal apart into its sync pulses and its picture, and makes H sync, V sync, field and burst-gate timing signals from it.",
    intro: &[Section {
        id: "overview",
        head: "What it does",
        body: &[
            B::P("A video signal carries its own timing: the sync pulses below black. A **sync separator** (in every TV, and as chips such as the LM1881) slices them off at a level just above their tips and works out from them where each line and each field starts. The module gives the sync alone, the picture without it, and the separator's timing signals, which follow the source: an unstable source moves them with it. Patch them into the synth's modules to lock patterns to an outside video."),
        ],
    }],
    groups: &[],
    settings: &[
        Setting {
            key: "slicing",
            does: "Where the sync is sliced from the signal.",
            about: "",
            choices: &[
                ("Sync-tip clamp (LM1881)", "As the LM1881: the input AC-coupled, its sync tips clamped, sliced Above tips mV over them, whatever the signal's level and size (0.5 to 2 V peak to peak)."),
                ("Fixed level", "At Fixed level volts: for a signal whose levels you know."),
            ],
            figs: &[],
        },
        Setting { key: "tip", does: "Sync-tip clamp: how far above the tips the slice is, in mV (70: the LM1881's).", about: "", choices: &[], figs: &[] },
        Setting {
            key: "pulses",
            does: "What the H sync and V sync outputs carry.",
            about: "",
            choices: &[("Gates (0 / +1 V)", "Gates from 0 to +1 V: triggers for the synth's modules."), ("Sync pulses (below black)", "Sync pulses from 0 V down to the sync level: mixed into a picture, they are its sync.")],
            figs: &[],
        },
        Setting { key: "filter", does: "A 500 kHz low-pass before the separator (the LM1881's): the colour and noise near the sync tips are not taken for sync.", about: "", choices: &[], figs: &[] },
        Setting { key: "thr", does: "Fixed level: the slicing level in volts (−0.15: half way down a standard sync pulse).", about: "", choices: &[], figs: &[] },
    ],
    also: &[],
    jacks: &[
        ("in", "The composite signal (or any signal with sync)."),
        ("sync", "The sync pulses alone."),
        ("video", "The signal without its sync (the picture, blanking at 0)."),
        ("gate", "1 during any sync pulse (composite sync)."),
        ("hsync", "One pulse per line, at its start (the equalising pulses and serrations of the vertical interval left out)."),
        ("vsync", "The vertical sync interval of each field."),
        ("field", "Which field: 0 for one, 1 for the other."),
        ("burst", "The burst gate: 1 on the back porch, where the colour burst is."),
    ],
    outro: &[],
};

// ---------------------------------------------------------------------------
// Audio source
// ---------------------------------------------------------------------------

pub static AUDIO_SRC: Page = Page {
    tagline: "Sound as signals: a sound file (or a video's sound) or the computer's own audio, as left, right and mono wires to patch anywhere.",
    intro: &[Section {
        id: "overview",
        head: "What it does",
        body: &[
            B::P("The module plays a sound file, or listens to what the computer plays (Windows), and gives it as three signals at the video sample rate: left, right and mono, 1 V at full scale. Patch them into any modulation jack to make the picture move with the sound, or into an Envelope follower, Spectrum bands or Pitch follower for its level, beat, bands or pitch. Choose the file in the inspector."),
        ],
    }],
    groups: &[],
    settings: &[
        Setting {
            key: "source",
            does: "Where the sound comes from.",
            about: "",
            choices: &[("File", "A sound file, or the sound of a video file (chosen in the inspector)."), ("Desktop audio", "Whatever the computer is playing (Windows: the system's loopback).")],
            figs: &[],
        },
        Setting { key: "gain", does: "Scales every output: 1 gives 1 V at full scale.", about: "", choices: &[], figs: &[] },
        Setting { key: "offset", does: "Added to every output, in volts (to centre the sound on 0.5 V for a 0 to 1 V knob, say).", about: "", choices: &[], figs: &[] },
        Setting { key: "loop", does: "File: start again at the end.", about: "", choices: &[], figs: &[] },
    ],
    also: &[],
    jacks: &[("l", "The left channel."), ("r", "The right channel."), ("m", "Mono: left and right averaged.")],
    outro: &[],
};

// ---------------------------------------------------------------------------
// CRTX camera
// ---------------------------------------------------------------------------

pub static CRTX_CAM: Page = Page {
    tagline: "The CRTX room's virtual camera as a video source: the room and the TV in it as that camera sees them, through a lens or the camera tubes of a 1970s studio camera.",
    intro: &[Section {
        id: "overview",
        head: "What it does",
        body: &[
            B::P("CRTX renders a TV set in a room. Its virtual camera (CRTX tab, Virtual camera: on, then place it with the sliders) films that room, and this module gives its picture as R, G, B. Patch it into an Encoder and a TV whose picture CRTX shows, point the camera at that TV's screen, and you have video feedback with a real screen's glow, curvature and reflections. With Video in patched, the camera films that video instead, as a picture standing in front of the lens, lit from within."),
            B::P("The pickup can be a plain lens picture, or three camera tubes (a Saticon or a Vidicon per colour, as in studio cameras before CCDs), each with its own lag, comet tails, blooming and noise. The loop's delay is the receiver's queue to the screen (8 fields, more while the RTX sound plays) plus a frame or two. The output is black while CRTX is closed or the camera off."),
        ],
    }],
    groups: &[("Tubes", &[B::P("The camera tubes' settings (Pickup: Saticon or Vidicon). A tube stores the light as charge on a target that an electron beam reads once per field; what the beam does not read stays: lag and comet tails behind moving highlights.")])],
    settings: &[
        Setting {
            key: "pickup",
            does: "What turns the light into a signal.",
            about: "",
            choices: &[
                ("Lens picture (no tube)", "The lens's picture as it is: no tube effects."),
                ("Saticon (three tubes)", "Three Saticon tubes (one per colour): clean, a little lag, the 1980s studio camera."),
                ("Vidicon (three tubes)", "Three Vidicons: heavy lag and smear behind moving things, the 1960s–70s look."),
            ],
            figs: &[],
        },
        Setting { key: "exposure", does: "Scales the light, in stops (each stop doubles it).", about: "", choices: &[], figs: &[] },
        Setting { key: "plane_cd", does: "Video in: how bright the video's white is, in cd/m² (a TV screen is about 100).", about: "", choices: &[], figs: &[] },
        Setting { key: "tube_size", does: "The tubes' size: a 2/3-inch tube (portable cameras) or a 1-inch (studio: sharper, less noisy).", about: "", choices: &[("2/3\"", "Portable cameras' size."), ("1\"", "Studio cameras' size: finer detail.")], figs: &[] },
        Setting { key: "iris", does: "The lens's aperture, in f-stops: a lower number lets more light in (and softens less from diffraction).", about: "", choices: &[], figs: &[] },
        Setting { key: "auto_iris", does: "Sets the iris by itself to keep the picture's level.", about: "", choices: &[], figs: &[] },
        Setting { key: "target_v", does: "Vidicon: the target voltage, in volts: higher is more sensitive, with more dark current and lag.", about: "", choices: &[], figs: &[] },
        Setting { key: "beam", does: "The reading beam's current, × the tube's rated: less leaves more charge behind (lag, comet tails), more reads cleaner but softer.", about: "", choices: &[], figs: &[] },
        Setting { key: "focus", does: "The beam's focus, × the best: off 1, the picture softens.", about: "", choices: &[], figs: &[] },
        Setting { key: "bias", does: "Bias light, in nA: a small steady light on the target that shortens lag (studio cameras had it).", about: "", choices: &[], figs: &[] },
        Setting { key: "temp", does: "The faceplate's temperature, in °C: warmer, more dark current and noise.", about: "", choices: &[], figs: &[] },
        Setting { key: "rays", does: "How much of the graphics card's ray tracing is spent on the lens's optics (focus, flare), in %.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "detail",
            does: "How finely the tube's target is simulated.",
            about: "",
            choices: &[("1 element a row (fast)", "Coarse: quickest."), ("2 elements a row", "The default."), ("3 elements a row (fine)", "Finest: the slowest.")],
            figs: &[],
        },
        Setting { key: "noise", does: "The tubes' head-amplifier noise (grain that rises in the dark parts).", about: "", choices: &[], figs: &[] },
        Setting { key: "aperture", does: "Aperture correction: the camera's sharpening of fine detail (0 none).", about: "", choices: &[], figs: &[] },
        Setting { key: "gamma", does: "The camera's gamma correction (Rec.709): on, as a real camera; off, the linear light.", about: "", choices: &[], figs: &[] },
    ],
    also: &[],
    jacks: &[("video", "Video in: a composite signal the camera films instead of the room."), ("r", "The camera's picture, red."), ("g", "Green."), ("b", "Blue.")],
    outro: &[],
};

// ---------------------------------------------------------------------------
// Chroma demodulator
// ---------------------------------------------------------------------------

pub static CHROMADEMOD: Page = Page {
    tagline: "A colour TV's colour decoder on its own: composite in, the colour-difference signals out, with the burst-locked oscillator, the colour killer and the PAL and SECAM decoders.",
    intro: &[
        Section {
            id: "overview",
            head: "What it does",
            body: &[
                B::P("A colour TV finds the colour in the composite signal: it filters out the subcarrier band, locks a crystal oscillator to the colour burst with a phase-locked loop, and demodulates the subcarrier against it along two axes, giving the **colour-difference signals** B − Y and R − Y (added to the luma, they give the colours back). The module is that decoder, as its own patch module: its outputs in volts on the luma's scale (luma + R − Y is the red), so that the synth's modules can work on colour in the middle of a receiver."),
                B::Fig(Fig::Chain(&CDEM_CHAIN), "The NTSC / PAL decoder."),
                B::P("**PAL** flips the R − Y axis every line; the decoder follows with its V switch, set right by the burst's ±45° swing, and averages each line with the one before in a delay line (PAL-D), which turns a phase error into a loss of saturation instead of a wrong hue. **SECAM** sends the two colour differences on alternate lines as frequency modulation; the decoder uses a bell filter, an FM discriminator and a delay line that gives every line both components."),
            ],
        },
        Section {
            id: "terms",
            head: "Words",
            body: &[B::Terms(&[
                ("Colour killer", "A receiver turns its colour off when it finds no usable burst (a black-and-white signal, a weak or unstable one), so that black and white is not covered in coloured noise."),
                ("ACC", "Automatic colour control: the colour's level held to the burst's, so a weak signal's colour is not faint."),
                ("Luma trap", "A notch at the subcarrier in the luma path, so the colour's wave does not show as fine dots on the picture."),
            ])],
        },
    ],
    groups: &[],
    settings: &[
        Setting { key: "hue", does: "Turns the colours, in degrees, as a TV's tint control (NTSC, PAL).", about: "", choices: &[], figs: &[] },
        Setting { key: "sat", does: "The colour's strength: 1 as sent, 0 black and white, 2 doubled.", about: "", choices: &[], figs: &[] },
        Setting { key: "acc", does: "Automatic colour control (see *Words*).", about: "", choices: &[], figs: &[] },
        Setting { key: "kill", does: "The colour killer's threshold: the colour goes off when the burst in phase with the oscillator, averaged over about 8 ms, falls below this × the standard's burst (0: never off).", about: "", choices: &[], figs: &[] },
        Setting { key: "lbw", does: "The phase-locked loop's natural frequency, in Hz (its bandwidth is about twice it): wide follows a wobbly source's colour quickly but passes more noise; narrow is steadier.", about: "", choices: &[], figs: &[] },
        Setting { key: "xtal", does: "The crystal oscillator's own error, in Hz: the loop has to pull it back to the burst.", about: "", choices: &[], figs: &[] },
        Setting { key: "pull", does: "How far the loop can pull the crystal, in Hz: beyond it the colour runs through rainbow bars and the killer takes it off.", about: "", choices: &[], figs: &[] },
        Setting { key: "cbw", does: "The chroma band-pass's width (−3 dB), in Hz: wider keeps more colour detail and lets in more luma (cross-colour).", about: "", choices: &[], figs: &[] },
        Setting { key: "obw", does: "The colour-difference outputs' low-pass, in Hz: the colour's detail.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "pald",
            does: "PAL: whether the delay line averages each line with the last.",
            about: "",
            choices: &[("Off (PAL-S)", "No delay line (simple PAL): a phase error shows as alternating lines of different hue (Hanover bars)."), ("On (PAL-D)", "The delay line: the error becomes a slight loss of saturation instead.")],
            figs: &[],
        },
        Setting { key: "ytrap", does: "The luma trap's half width, in Hz (see *Words*): wider removes more of the subcarrier's dots and more fine detail.", about: "", choices: &[], figs: &[] },
    ],
    also: &[],
    jacks: &[
        ("in", "The composite signal."),
        ("gate", "Optional: a burst gate (1 on the back porch); unpatched, it comes from the input's own sync."),
        ("by", "B − Y in volts, on the luma's scale."),
        ("ry", "R − Y in volts."),
        ("luma", "The luma: the input through the luma trap, delayed to line up with the colour."),
        ("sc", "The regenerated subcarrier (SECAM: the limited carrier)."),
        ("color", "1 while the colour is on (the killer's decision)."),
        ("ident", "1 on PAL's +V lines, on SECAM's Db lines."),
    ],
    outro: &[],
};

static CDEM_CHAIN: Chain = Chain { boxes: &["Composite", "Chroma band-pass", "Demodulators U, V", "Low-pass", "B − Y, R − Y"], words: &["", "", "", ""], lit: usize::MAX, back: &[] };

// ---------------------------------------------------------------------------
// Film telecine
// ---------------------------------------------------------------------------

pub static TELECINE: Page = Page {
    tagline: "The look of film shown on TV: the stock's grain and colours, the projector's weave and flicker, dust and scratches, and the telecine machine that scanned it.",
    intro: &[
        Section {
            id: "overview",
            head: "What it does",
            body: &[
                B::P("Films and filmed programmes reached television through a **telecine**: a machine that scans each film frame into video. The module gives a picture the marks of that chain: the film stock's grain, colour and age, the film's unsteady seating in the gate (weave) and exposure flicker, dust, hairs and scratches, splices, and the scanner's own faults. Each film frame is shown for 3 then 2 fields on 525 lines (3:2 pulldown) or 2 on 625, as a real telecine does; only the scanner's noise is new every field."),
                B::Fig(Fig::Run(&TC_RUN), "The PM5544 pattern through the module with the settings now, run by the module itself."),
            ],
        },
        Section {
            id: "terms",
            head: "Words",
            body: &[B::Terms(&[
                ("Grain", "Film's picture is made of tiny clumps of silver or dye: a fine, ever-changing texture, coarser on fast and small-gauge stocks."),
                ("Gate weave", "Film is never seated exactly the same in the gate: the picture drifts a fraction of a pixel from frame to frame."),
                ("Halation", "Light scattered back from the film's base into the red-sensitive layer: an orange glow around highlights."),
                ("Flying spot", "A scanner whose light source is a CRT's moving spot (Rank Cintel): its phosphor's afterglow smears each point a little to the right."),
            ])],
        },
    ],
    groups: &[
        ("Film stock", &[B::P("The film itself.")]),
        ("Projection / gate", &[B::P("The film moving through the gate.")]),
        ("Dirt", &[B::P("What has collected on the film. Dirt on a print blocks light: dark specks. Dirt on the negative was printed in: white specks. Scratches the other way round.")]),
        ("Scanner", &[B::P("The machine scanning the film.")]),
    ],
    settings: &[
        Setting {
            key: "stock",
            does: "The film stock.",
            about: "",
            choices: &[
                ("35mm slow (50 ASA, fine grain)", "Feature-film quality: grain barely visible."),
                ("35mm medium (250 ASA)", "Typical cinema stock: fine grain."),
                ("35mm fast (500 ASA)", "Low-light stock: visible grain."),
                ("16mm (250 ASA)", "TV documentaries and drama: coarser grain, softer."),
                ("Super 8", "Home movies: coarse grain, soft, warm."),
                ("Super 8 reversal (saturated, contrasty)", "Kodachrome-like reversal film: vivid, hard contrast."),
                ("16mm reversal (cool, contrasty)", "Ektachrome-like news reversal: cool and contrasty."),
                ("35mm black & white", "Black and white feature film."),
                ("16mm black & white newsreel", "Grainy black and white news film."),
            ],
            figs: &[],
        },
        Setting { key: "grain", does: "Scales the stock's grain (1: as the stock has it).", about: "", choices: &[], figs: &[] },
        Setting { key: "grain_chroma", does: "How independent the three dye layers' grain is: 0 grain in grey, 1 coloured grain.", about: "", choices: &[], figs: &[] },
        Setting { key: "fade", does: "Ageing of Eastmancolor prints: the cyan and yellow dyes fade first, leaving a magenta-red picture with weak shadows.", about: "", choices: &[], figs: &[] },
        Setting { key: "halation", does: "Halation (see *Words*).", about: "", choices: &[], figs: &[] },
        Setting { key: "weave", does: "Gate weave, in pixels (rms): the picture's frame-to-frame drift (vertical 0.7 × it).", about: "", choices: &[], figs: &[] },
        Setting { key: "flicker", does: "Frame-to-frame changes in exposure (rms).", about: "", choices: &[], figs: &[] },
        Setting { key: "splice", does: "Splices per minute: the picture jumps with a flash of density as a splice passes the gate.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "dirt_on",
            does: "Where the dirt is (see the Dirt group).",
            about: "",
            choices: &[("Print (dark dirt, light scratches)", "On the print: dark specks, light scratches."), ("Negative (white dirt, dark scratches)", "On the negative: white specks, dark scratches.")],
            figs: &[],
        },
        Setting { key: "dust", does: "How much dust and dirt, new on every frame.", about: "", choices: &[], figs: &[] },
        Setting { key: "scratches", does: "How many lasting vertical scratches (they wander slowly and flicker).", about: "", choices: &[], figs: &[] },
        Setting { key: "scratch_str", does: "How strong the scratches are.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "machine",
            does: "The telecine machine.",
            about: "",
            choices: &[
                ("Flying-spot CRT (Rank Cintel)", "A CRT's spot scanned through the film: a slight horizontal smear from the phosphor's afterglow, photomultiplier noise, shading."),
                ("CCD line array (Bosch FDL 60)", "A CCD line sensor: no smear, faint vertical stripes from its pixels' differences."),
                ("None (gate only)", "Only the film and the gate. For a film chain (a projector into a camera), add a Camera after it."),
            ],
            figs: &[],
        },
        Setting { key: "afterglow", does: "Flying spot: what the afterglow correction leaves of the phosphor's smear.", about: "", choices: &[], figs: &[] },
        Setting { key: "afterglow_us", does: "Flying spot: how long the afterglow lasts, in µs.", about: "", choices: &[], figs: &[] },
        Setting { key: "scan_shading", does: "The scanner's shading: darker towards the corners.", about: "", choices: &[], figs: &[] },
        Setting { key: "ccd_fpn", does: "CCD: the differences between the sensor's columns (vertical stripes).", about: "", choices: &[], figs: &[] },
        Setting { key: "scan_noise", does: "The scanner's electronic noise, new every field (rms).", about: "", choices: &[], figs: &[] },
    ],
    also: &[],
    jacks: &[("in:r", "The picture (the film's image), red."), ("in:g", "Green."), ("in:b", "Blue."), ("out:r", "The telecined picture, red."), ("out:g", "Green."), ("out:b", "Blue.")],
    outro: &[],
};
static TC_RUN: Run = Run { kind: "telecine", src: Some(pm5544), src2: None, frames: 2, with_in: false, w: 360.0 };

// ---------------------------------------------------------------------------
// Camera (tube / CCD)
// ---------------------------------------------------------------------------

pub static CAMERA: Page = Page {
    tagline: "A TV camera's pickup (vidicon, Plumbicon, Saticon tubes or a CCD) applied to a picture: lag and comet tails, blooming, burn-in, misregistered tubes, noise and the camera's processing.",
    intro: &[
        Section {
            id: "overview",
            head: "What it does",
            body: &[
                B::P("Before CCDs, TV cameras turned light into a signal with **camera tubes**: the light charged a target that an electron beam read line by line. The beam never read all the charge, so moving highlights left trails (lag, comet tails); very bright light spread (blooming) and could burn a lasting ghost into the target; colour cameras had three tubes, one per colour, which never lined up perfectly (registration). This module applies a pickup's behaviour to the picture fed in, field by field."),
                B::Fig(Fig::Run(&CAM_RUN), "A test picture through the module with the settings now, run by the module itself."),
                B::Note("Kept for old patches", "This module is no longer offered in the menus: the CRTX camera films a real scene now. Old patches that use it still load and run unchanged."),
            ],
        },
        Section {
            id: "pickups",
            head: "The pickups",
            body: &[B::Terms(&[
                ("Vidicon", "Antimony trisulphide: cheap and sensitive, with heavy lag (smeared motion, worst in the dark). Industrial and early colour cameras."),
                ("Plumbicon", "Lead oxide: little lag, the broadcast studio's tube from the late 1960s."),
                ("Saticon", "Selenium-arsenic-tellurium: sharp, low lag, the 1980s' studio and portable tube."),
                ("CCD", "A chip, no beam: no lag or burn-in; it smears vertically under strong light (frame transfer) and shows fixed-pattern noise."),
            ])],
        },
    ],
    groups: &[],
    settings: &[
        Setting {
            key: "pickup",
            does: "The pickup device (see *The pickups*).",
            about: "",
            choices: &[("Vidicon (Sb2S3)", "Heavy lag."), ("Plumbicon (lead-oxide)", "Little lag."), ("Saticon (Se-As-Te)", "Little lag, sharp."), ("CCD (frame/interline transfer)", "No lag; smear, fixed pattern.")],
            figs: &[],
        },
        Setting { key: "exposure", does: "The iris, in stops: more light (and more overload effects).", about: "", choices: &[], figs: &[] },
        Setting { key: "scene_k", does: "The colour temperature of the light on the scene, in kelvin (3200 K studio lamps, 5600 K daylight).", about: "", choices: &[], figs: &[] },
        Setting { key: "balance_k", does: "The camera's white balance, in kelvin: unlike the scene's, the picture goes blue (balance lower) or orange (higher).", about: "", choices: &[], figs: &[] },
        Setting { key: "lag", does: "The lag, × the pickup's typical: how much charge the beam leaves for the next field.", about: "", choices: &[], figs: &[] },
        Setting { key: "lag_soft", does: "How much the left charge spreads, in pixels: soft trails.", about: "", choices: &[], figs: &[] },
        Setting { key: "beam", does: "The most charge the beam can read in a field (× white); CCD: the full well. Brighter highlights take several fields: comet tails.", about: "", choices: &[], figs: &[] },
        Setting { key: "bloom", does: "How far overload light spreads (tubes: every way; CCD: along the column).", about: "", choices: &[], figs: &[] },
        Setting { key: "bend", does: "Beam bending, in pixels: strong charge deflects the slow beam, pushing the picture to the right of highlights.", about: "", choices: &[], figs: &[] },
        Setting { key: "burn", does: "Burn-in: a ghost of whatever stood still, negative (positive values) or positive (negative values).", about: "", choices: &[], figs: &[] },
        Setting { key: "burn_tau", does: "How long it takes to burn in, in seconds.", about: "", choices: &[], figs: &[] },
        Setting { key: "burn_rec", does: "How long a burn takes to fade, in seconds.", about: "", choices: &[], figs: &[] },
        Setting { key: "burn_soft", does: "How soft the ghost's edges are, in pixels.", about: "", choices: &[], figs: &[] },
        Setting { key: "smear", does: "CCD: frame-transfer smear, vertical streaks above and below bright light.", about: "", choices: &[], figs: &[] },
        Setting { key: "fpn", does: "CCD: fixed-pattern noise, the pixels' own differences.", about: "", choices: &[], figs: &[] },
        Setting { key: "shading", does: "Darker towards the corners (lens and target).", about: "", choices: &[], figs: &[] },
        Setting { key: "scan_nl_h", does: "The horizontal scan's non-linearity: the picture stretched on one side, squeezed on the other.", about: "", choices: &[], figs: &[] },
        Setting { key: "scan_nl_v", does: "The same vertically.", about: "", choices: &[], figs: &[] },
        Setting { key: "h_size", does: "The scan's width error (share of the width).", about: "", choices: &[], figs: &[] },
        Setting { key: "v_size", does: "The scan's height error.", about: "", choices: &[], figs: &[] },
        Setting { key: "h_pos", does: "Moves the scanned area sideways, in pixels.", about: "", choices: &[], figs: &[] },
        Setting { key: "v_pos", does: "Moves it up or down, in pixels.", about: "", choices: &[], figs: &[] },
        Setting { key: "rotation", does: "The raster turned, in degrees.", about: "", choices: &[], figs: &[] },
        Setting { key: "keystone", does: "The raster wider at the top than the bottom (or the other way).", about: "", choices: &[], figs: &[] },
        Setting { key: "mic_amp", does: "Microphonics: the tube's electrodes vibrating (a loud studio), a horizontal wobble, in pixels.", about: "", choices: &[], figs: &[] },
        Setting { key: "mic_freq", does: "The vibration's frequency, in Hz.", about: "", choices: &[], figs: &[] },
        Setting { key: "r_dx", does: "The red tube's sideways offset from the green, in pixels: red fringes on edges.", about: "", choices: &[], figs: &[] },
        Setting { key: "r_dy", does: "The red tube's vertical offset.", about: "", choices: &[], figs: &[] },
        Setting { key: "r_rot", does: "The red tube's rotation, in degrees.", about: "", choices: &[], figs: &[] },
        Setting { key: "r_size", does: "The red tube's size error.", about: "", choices: &[], figs: &[] },
        Setting { key: "b_dx", does: "The blue tube's sideways offset.", about: "", choices: &[], figs: &[] },
        Setting { key: "b_dy", does: "The blue tube's vertical offset.", about: "", choices: &[], figs: &[] },
        Setting { key: "b_rot", does: "The blue tube's rotation.", about: "", choices: &[], figs: &[] },
        Setting { key: "b_size", does: "The blue tube's size error.", about: "", choices: &[], figs: &[] },
        Setting { key: "noise", does: "The head amplifier's white noise (rms), added before gamma: strongest in the dark parts.", about: "", choices: &[], figs: &[] },
        Setting { key: "noise_hf", does: "Noise rising with frequency (from the target's capacitance): fine, sharp grain.", about: "", choices: &[], figs: &[] },
        Setting { key: "noise_lf", does: "Low-frequency noise: horizontal streaks.", about: "", choices: &[], figs: &[] },
        Setting { key: "shot", does: "Shot noise, growing with the light (√signal).", about: "", choices: &[], figs: &[] },
        Setting { key: "aperture", does: "Horizontal aperture correction: the camera's sharpening.", about: "", choices: &[], figs: &[] },
        Setting { key: "aperture_v", does: "Vertical aperture correction.", about: "", choices: &[], figs: &[] },
        Setting { key: "coring", does: "Detail below this is not sharpened (so noise is not).", about: "", choices: &[], figs: &[] },
        Setting { key: "gamma", does: "The gamma corrector's exponent (0.45: Rec.709's).", about: "", choices: &[], figs: &[] },
        Setting { key: "gamma_comp", does: "How fully the target's own gamma is compensated (1: fully).", about: "", choices: &[], figs: &[] },
        Setting { key: "white_clip", does: "The white clip level.", about: "", choices: &[], figs: &[] },
    ],
    also: &[],
    jacks: &[("in:r", "The scene, red."), ("in:g", "Green."), ("in:b", "Blue."), ("out:r", "The camera's picture, red."), ("out:g", "Green."), ("out:b", "Blue.")],
    outro: &[],
};
static CAM_RUN: Run = Run { kind: "camera", src: Some(test_pic_t), src2: None, frames: 2, with_in: false, w: 360.0 };
