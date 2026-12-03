//! (v0.8.164) The radio modules' help pages: SDR, RF field. Written from the modules
//! (`src/patch/modules/sdr.rs`, `src/rf/module.rs`) and README *SDR*, *Radio-waves module*.

use super::{Chain, Curve, Fig, Page, Pic, Pics, Plot, Section, Setting, B};
use ntsc_core::patch::modules::viz::grad_rgb;
use ntsc_core::rf::worker::ENV_NOISE;
use ntsc_core::stage::ParamSet;

static AUDIO_SRC: &[(&str, &str)] = &[
    ("None", "No sound carrier."),
    ("Audio 1", "Fed from Audio 1."),
    ("Audio 2", "From Audio 2."),
    ("Audio 3", "From Audio 3."),
    ("Audio 4", "From Audio 4."),
    ("Audio 5", "From Audio 5."),
    ("Audio 6", "From Audio 6."),
    ("Audio 7", "From Audio 7."),
    ("Audio 8", "From Audio 8."),
];
static EMPH: &[(&str, &str)] = &[("Off", "None."), ("50 µs", "50 µs (Europe's FM broadcasting)."), ("75 µs", "75 µs (the Americas', and TV sound's).")];

pub static SDR: Page = Page {
    tagline: "A software-defined radio on a simulated band: sixteen transmitters to put pictures and sound on the air, the band's noise and faults, and three receivers, with a spectrum and waterfall display.",
    intro: &[
        Section {
            id: "overview",
            head: "What it does",
            body: &[
                B::P("A **software-defined radio** samples a whole stretch of the radio spectrum at once and does the tuning and demodulating in software; programs such as SDR++ and SDRangel show the band as a **spectrum** (power against frequency) above a **waterfall** (the spectrum's history scrolling down, its strength as colour). This module is such a radio on a simulated band (29 to 71 MHz wide): every station on it is part of one signal computed each frame, so stations really overlap, beat and interfere."),
                B::P("Patch composite into Video 1 to 8 and any signal into Audio 1 to 8 to put them on the air (each input's modulation in the drop-down beside it); only patched inputs transmit, each with a marker that drags along the band. Three receivers listen: RX 1 to *Video out*, RX 2 to *Audio L / R* (RX 3 as a second carrier for stereo). Drag a receiver's passband to tune it, its edges to set the filter's width; wheel to zoom, right-drag to pan. The band's settings add the faults of a real one: noise, impulses, spurs, a DC spike, an I/Q image, multipath, fading, ADC overload. *Band in* and *Band out* carry whole bands between SDRs and the RF field module."),
                B::P("RX 1 gives *Video out*, RX 2 the sound (*Audio L / R*), RX 3 a second sound carrier; RX 2 and RX 3 run only while their outputs are patched. An audio mode on RX 1 gives its sound on Video out; a TV mode on RX 2 gives the picture's signal on the audio outputs, to hear it. No sound rides with Video out: a TV plays the SDR's sound through cables from Audio L / R into its audio inputs."),
                B::P("A row of channels at the top keeps the receivers' settings as presets (each receiver's frequency, mode, filter, squelch, de-emphasis, AGC, pitch, volume, the pairing and the Audio L / R choice); changing channel retunes them with a short glide, as a TV set does."),
                B::Fig(Fig::Chain(&SDR_CHAIN), "The band, from the transmitters to the receivers."),
                B::Fig(Fig::Plot(&SDR_PLAN), "Where the transmitters are set now, in MHz from Band start (all sixteen are drawn; only patched ones transmit): the video transmitters' channels (a vestigial sideband shape) and the sound transmitters' carriers. On NTSC the band ends at 28.6, 43 or 57 MHz (Band width)."),
            ],
        },
        Section {
            id: "terms",
            head: "Words",
            body: &[B::Terms(&[
                ("dBFS", "Decibels against the ADC's full scale: 0 dBFS is the strongest signal it can take."),
                ("Waterfall", "The spectrum's history, one row per moment, scrolling down: a steady carrier is a vertical line, a burst a dash."),
                ("WFM, NFM", "Wideband FM (broadcast radio, ±75 kHz) and narrowband FM (two-way radio, a few kHz)."),
                ("AM, DSB, SSB", "Amplitude modulation; double sideband with the carrier suppressed; single sideband (USB, LSB): only one sideband, as voice radio uses."),
                ("CW", "Continuous wave: Morse code, heard as a tone (the receiver's pitch)."),
                ("VSB", "Vestigial sideband: TV's AM with most of one sideband cut off."),
                ("I/Q", "The two halves of a sampled band (in-phase and quadrature): an imbalance between them mirrors every station across the band's centre."),
                ("Squelch", "Silence while a channel's power is below a level: no hiss between transmissions."),
            ])],
        },
    ],
    groups: &[],
    settings: &[
        Setting { key: "start", does: "Where the band begins, in MHz (54: the NTSC-M plan's VHF channels 2 to 6).", about: "", choices: &[], figs: &[] },
        Setting {
            key: "rate",
            does: "How much spectrum the band holds; wider costs proportionally more CPU.",
            about: "",
            choices: &[
                ("×2 video rate (28.6 MHz NTSC / 35.5 MHz PAL)", "28.6 MHz of band on NTSC, 35.5 MHz on PAL."),
                ("×3 (43 / 53 MHz)", "43 MHz on NTSC, 53 MHz on PAL."),
                ("×4 (57 / 71 MHz)", "57 MHz on NTSC, 71 MHz on PAL."),
            ],
            figs: &[],
        },
        Setting { key: "size", does: "The display's size on the module.", about: "", choices: &[("Small", "Small."), ("Medium", "Medium."), ("Large", "Large.")], figs: &[] },
        Setting {
            key: "fft",
            does: "The spectrum's FFT size: more points, finer frequency detail, more CPU.",
            about: "",
            choices: &[("1024", "1024 points."), ("2048", "2048 points."), ("4096", "4096 points."), ("8192", "8192 points.")],
            figs: &[],
        },
        Setting { key: "avg", does: "Spectra averaged per row: a smoother, steadier spectrum.", about: "", choices: &[], figs: &[] },
        Setting { key: "rows", does: "Waterfall rows per frame: a faster scroll.", about: "", choices: &[], figs: &[] },
        Setting { key: "db_lo", does: "The display's bottom, in dB.", about: "", choices: &[], figs: &[] },
        Setting { key: "db_hi", does: "The display's top, in dB.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "grad",
            does: "The waterfall's colours.",
            about: "",
            choices: &[
                ("Classic", "Black, blue, red, yellow, white: as SDR programs."),
                ("Viridis", "Purple, blue, teal, green, yellow: evenly rising brightness."),
                ("Inferno", "Black, purple, red, orange, pale yellow."),
                ("Grey", "Black to white."),
                ("Green phosphor", "Black to green, as a monochrome screen."),
                ("Ice", "Black, blue, cyan, white."),
            ],
            figs: &[(Fig::Pics(&GRADS), "The six colour scales, weakest on the left.")],
        },
        Setting { key: "ch_glide", does: "When the channel changes, how the receivers retune: a time constant, in ms (0: at once).", about: "", choices: &[], figs: &[] },
        Setting { key: "zoom", does: "The display's zoom (the mouse wheel).", about: "", choices: &[], figs: &[] },
        Setting { key: "view", does: "The view's centre across the band (right-drag).", about: "", choices: &[], figs: &[] },
        Setting { key: "zoom_fft", does: "Zoomed in 2× or more, the spectrum and waterfall are an FFT of the visible span alone (mixed down and decimated), so narrow signals are resolved instead of magnified.", about: "", choices: &[], figs: &[] },
        Setting { key: "noise", does: "The noise floor over the whole band, in dBFS.", about: "", choices: &[], figs: &[] },
        Setting { key: "imp_rate", does: "Impulse noise: bursts a second.", about: "", choices: &[], figs: &[] },
        Setting { key: "imp_db", does: "Their level, in dBFS.", about: "", choices: &[], figs: &[] },
        Setting { key: "spurs", does: "Spurs (birdies): steady false carriers the radio makes itself, how many.", about: "", choices: &[], figs: &[] },
        Setting { key: "spur_db", does: "Their level, in dBFS.", about: "", choices: &[], figs: &[] },
        Setting { key: "dc_db", does: "The DC spike: the tuner's oscillator leaking through at the band's centre, in dBFS (−140: none).", about: "", choices: &[], figs: &[] },
        Setting { key: "iq_db", does: "The I/Q image: every station mirrored across the band's centre, in dB (−140: none).", about: "", choices: &[], figs: &[] },
        Setting { key: "mp_us", does: "A multipath echo's delay, in µs (0: none): notches every 1/delay across the band.", about: "", choices: &[], figs: &[] },
        Setting { key: "mp_db", does: "The echo's level, in dB.", about: "", choices: &[], figs: &[] },
        Setting { key: "mp_dop", does: "The echo's Doppler, in Hz: a moving reflector sweeps its notches across the band.", about: "", choices: &[], figs: &[] },
        Setting { key: "mp_flut", does: "The echo's level fluttering, 0 to 1 (an aircraft passing).", about: "", choices: &[], figs: &[] },
        Setting { key: "mp_flut_hz", does: "The flutter's rate, in Hz.", about: "", choices: &[], figs: &[] },
        Setting { key: "fade", does: "Slow fading of each transmitter, its depth in dB.", about: "", choices: &[], figs: &[] },
        Setting { key: "fade_hz", does: "The fading's rate, in Hz.", about: "", choices: &[], figs: &[] },
        Setting { key: "rf_gain", does: "The gain before the ADC, in dB: too much and the ADC overloads: the whole band clipped, every station intermodulating.", about: "", choices: &[], figs: &[] },
        Setting { key: "adc_bits", does: "The ADC's resolution, in bits: fewer, a higher noise floor.", about: "", choices: &[], figs: &[] },
        Setting { key: "ppm", does: "The tuner's frequency error, in ppm: every station off its marker (receivers tuned to the markers lose them: colour or sound off, voices shifted).", about: "", choices: &[], figs: &[] },
        Setting { key: "drift", does: "The tuner's warm-up drift, in ppm, reached over the warm-up time.", about: "", choices: &[], figs: &[] },
        Setting { key: "drift_s", does: "The warm-up time, in seconds.", about: "", choices: &[], figs: &[] },
        Setting { key: "pn_deg", does: "The tuner oscillator's phase noise, in degrees rms: every carrier smeared, the noise raised beside strong stations.", about: "", choices: &[], figs: &[] },
        Setting { key: "pn_khz", does: "The phase noise's bandwidth, in kHz.", about: "", choices: &[], figs: &[] },
        Setting { key: "ip3", does: "The input amplifier's third-order intercept, in dBFS (40: clean): strong stations make phantom ones at 2f1 − f2 and 2f2 − f1, well before the ADC overloads.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "aa",
            does: "The anti-alias filter before the ADC.",
            about: "",
            choices: &[
                ("Ideal (nothing from outside the band)", "Nothing from outside the band: a transmitter set beyond it sits at its edge."),
                ("Real (stations beyond the band fold in)", "A transmitter beyond the band folds in from the other edge (the sampling wraps), weakened by the filter at its true frequency."),
            ],
            figs: &[],
        },
        Setting { key: "aa_edge", does: "The real filter's passband, in % of the band.", about: "", choices: &[], figs: &[] },
        Setting { key: "aa_slope", does: "Its roll-off beyond, in dB per MHz.", about: "", choices: &[], figs: &[] },
        Setting { key: "v#_f", does: "The transmitter's vision carrier, in MHz from Band start (drag its marker).", about: "", choices: &[], figs: &[] },
        Setting {
            key: "v#_mod",
            does: "The transmitter's modulation.",
            about: "",
            choices: &[
                ("AM-VSB negative (broadcast)", "Broadcast TV: the sync tip at full carrier, white at 12.5 %, the lower sideband mostly cut."),
                ("AM-VSB positive (System L)", "France's System L: white at full carrier."),
                ("FM (wideband)", "Wideband FM, as satellite and amateur TV."),
                ("AM-VSB inverted (System L', Band I)", "French Band I: the channel mirrored, the vestige above the carrier and the sound 6.5 MHz below; positive."),
                ("AM-DSB negative (no vestigial filter)", "Both sidebands whole, negative: amateur TV transmitters."),
                ("AM-DSB positive (early TV)", "Both sidebands whole, positive: early television."),
            ],
            figs: &[],
        },
        Setting { key: "v#_db", does: "Its level, in dBFS.", about: "", choices: &[], figs: &[] },
        Setting { key: "v#_dev", does: "FM: its deviation, in MHz.", about: "", choices: &[], figs: &[] },
        Setting { key: "v#_snd", does: "A sound carrier at the standard's distance from the vision carrier, fed from an Audio input.", about: "", choices: AUDIO_SRC, figs: &[] },
        Setting { key: "v#_snd_db", does: "The sound carrier's level against the vision carrier, in dB.", about: "", choices: &[], figs: &[] },
        Setting { key: "a#_f", does: "The transmitter's frequency, in MHz from Band start (drag its marker).", about: "", choices: &[], figs: &[] },
        Setting {
            key: "a#_mod",
            does: "Its modulation.",
            about: "",
            choices: &[
                ("WFM", "Wideband FM, as FM broadcasting."),
                ("NFM", "Narrowband FM, as two-way radio."),
                ("AM", "AM, as medium wave and airband."),
                ("DSB", "Both sidebands, the carrier suppressed."),
                ("USB", "The upper sideband only."),
                ("LSB", "The lower sideband only."),
            ],
            figs: &[],
        },
        Setting { key: "a#_db", does: "Its level, in dBFS.", about: "", choices: &[], figs: &[] },
        Setting { key: "a#_dev", does: "FM: its deviation, in kHz.", about: "", choices: &[], figs: &[] },
        Setting { key: "a#_depth", does: "AM: its depth, 0 to 1.", about: "", choices: &[], figs: &[] },
        Setting { key: "a#_emph", does: "FM: its pre-emphasis.", about: "", choices: EMPH, figs: &[] },
        Setting { key: "rx_pair", does: "RX 2 follows RX 1, as a TV's sound: RX 2 stays RX 2 offset away, so tuning RX 1 to a channel brings its sound along.", about: "", choices: &[], figs: &[] },
        Setting { key: "rx_pair_off", does: "RX 2's distance from RX 1, in MHz (4.5: NTSC-M's sound; 5.5 PAL B/G, 6.0 I, 6.5 L, −6.5 L′). Dragging RX 2 sets it.", about: "", choices: &[], figs: &[] },
        Setting { key: "rx3_pair", does: "RX 3 follows RX 2 (a second sound carrier).", about: "", choices: &[], figs: &[] },
        Setting { key: "rx3_pair_off", does: "RX 3's distance from RX 2, in MHz (0.242: the German A2 stereo spacing).", about: "", choices: &[], figs: &[] },
        Setting { key: "rx#_f", does: "The receiver's frequency, in MHz from Band start (drag its passband; click the band to tune the selected receiver there).", about: "", choices: &[], figs: &[] },
        Setting {
            key: "rx#_mode",
            does: "What the receiver demodulates.",
            about: "",
            choices: &[
                ("TV AM-VSB (neg.)", "Negative AM-VSB TV: the picture."),
                ("TV AM-VSB (pos.)", "Positive AM-VSB TV (System L)."),
                ("TV FM", "FM TV."),
                ("WFM", "Wideband FM: stereo when it finds the 19 kHz pilot."),
                ("NFM", "Narrowband FM."),
                ("AM", "AM."),
                ("DSB", "Double sideband (tune exactly onto the carrier: double-click its marker)."),
                ("USB", "Upper sideband."),
                ("LSB", "Lower sideband."),
                ("CW", "Morse: a tone at the CW pitch."),
                ("RAW", "The raw I and Q (I left, Q right)."),
                ("TV AM-VSB inv. (L')", "System L′'s mirrored channel."),
                ("TV AM-DSB (neg.)", "Double-sideband TV, negative."),
                ("TV AM-DSB (pos.)", "Double-sideband TV, positive."),
            ],
            figs: &[],
        },
        Setting { key: "rx#_bw", does: "Audio modes: the filter's width, in kHz (a mode change sets SDR++'s widths: WFM 150, NFM 12.5, AM 10, DSB 4.6, SSB 2.8, CW 0.2, RAW 200).", about: "", choices: &[], figs: &[] },
        Setting { key: "rx#_tv_opp", does: "TV modes: the opposite-band cutoff, in MHz (the slope around the vision carrier).", about: "", choices: &[], figs: &[] },
        Setting { key: "rx#_tv_in", does: "TV modes: the in-band cutoff, in MHz (the video's edge: 4.2 suits NTSC; PAL and SECAM colour needs it above their subcarrier, about 5.0 MHz B/G, 5.5 I, 6.0 L).", about: "", choices: &[], figs: &[] },
        Setting { key: "rx#_tv_dev", does: "TV FM: the deviation expected, in MHz.", about: "", choices: &[], figs: &[] },
        Setting { key: "rx#_sql_on", does: "The squelch (see *Words*).", about: "", choices: &[], figs: &[] },
        Setting { key: "rx#_sql", does: "The squelch level, in dBFS of the channel's power: it opens within a few ms of a signal at the level and closes 3 dB below it after a short tail.", about: "", choices: &[], figs: &[] },
        Setting { key: "rx#_emph", does: "FM: its de-emphasis.", about: "", choices: EMPH, figs: &[] },
        Setting { key: "rx#_agc_att", does: "The receiver's AGC: its attack, in ms.", about: "", choices: &[], figs: &[] },
        Setting { key: "rx#_agc_dec", does: "Its decay, in ms.", about: "", choices: &[], figs: &[] },
        Setting { key: "rx#_pitch", does: "CW: the tone's pitch, in Hz.", about: "", choices: &[], figs: &[] },
        Setting { key: "rx#_vol", does: "The receiver's volume (or gain).", about: "", choices: &[], figs: &[] },
        Setting {
            key: "rx#_tv_agc",
            does: "Positive-modulation TV: how the receiver sets its gain.",
            about: "",
            choices: &[
                ("Black level (gated back porch)", "From the porch's carrier after each sync: fast, independent of the picture."),
                ("Peak white (slow)", "From peak white: a fast attack, about 0.5 s decay (a dark scene slowly brightens)."),
            ],
            figs: &[],
        },
        Setting {
            key: "aout",
            does: "Where Audio L and R come from.",
            about: "",
            choices: &[
                ("One stream: RX 2 (split if stereo)", "RX 2 gives both (its stereo decoder splits FM stereo; RAW: I and Q)."),
                ("Two streams: L = RX 2, R = RX 3", "RX 2 left, RX 3 right: two carriers, each heard as mono."),
            ],
            figs: &[],
        },
        Setting {
            key: "st_l",
            does: "Stereo TX: two Audio inputs made one FM stereo broadcast on this input's transmitter: (L + R) / 2, a 19 kHz pilot, (L − R) / 2 on 38 kHz.",
            about: "",
            choices: &[
                ("Off", "No stereo transmitter."),
                ("Audio 1", "Audio 1 is the left."),
                ("Audio 2", "Audio 2."),
                ("Audio 3", "Audio 3."),
                ("Audio 4", "Audio 4."),
                ("Audio 5", "Audio 5."),
                ("Audio 6", "Audio 6."),
                ("Audio 7", "Audio 7."),
                ("Audio 8", "Audio 8."),
            ],
            figs: &[],
        },
        Setting {
            key: "st_r",
            does: "Stereo TX: the right input (its own transmitter then off the air).",
            about: "",
            choices: &[
                ("Audio 1", "Audio 1 is the right."),
                ("Audio 2", "Audio 2."),
                ("Audio 3", "Audio 3."),
                ("Audio 4", "Audio 4."),
                ("Audio 5", "Audio 5."),
                ("Audio 6", "Audio 6."),
                ("Audio 7", "Audio 7."),
                ("Audio 8", "Audio 8."),
            ],
            figs: &[],
        },
        Setting { key: "ant_fs_dbm", does: "Band in: the power that reads 0 dBFS at RF gain 0, in dBm (at −10, a −40 dBm carrier reads −30 dBFS).", about: "", choices: &[], figs: &[] },
        Setting { key: "ant_db", does: "An amplifier or attenuator in the antenna lead, in dB.", about: "", choices: &[], figs: &[] },
        Setting { key: "tx_fs_dbm", does: "Band out: the power a 0 dBFS transmitter leaves at, in dBm (equal to the next SDR's full scale, it receives the same dBFS).", about: "", choices: &[], figs: &[] },
        Setting {
            key: "band_out",
            does: "What Band out carries.",
            about: "",
            choices: &[
                ("The transmitters (clean exciter output)", "The SDR's transmitters as an exciter sends them: no fading, tuner error, noise or front end."),
                ("What it receives (its ADC band, re-sent)", "What its ADC sees, sent on."),
            ],
            figs: &[],
        },
    ],
    also: &[],
    jacks: &[
        ("v#", "A composite signal to put on the air: its video transmitter's programme."),
        ("a#", "Any signal to put on the air as sound on its audio transmitter: an Audio source, a VCR's sound, an oscillator."),
        ("in:band", "Band in, the antenna: a whole radio band (another SDR's Band out, an RF field module's probe), added before the tuner."),
        ("out:video", "RX 1: the picture (in an audio mode, its sound)."),
        ("out:audio_l", "RX 2's sound, left."),
        ("out:audio_r", "RX 2's sound, right (RX 3's with two streams)."),
        ("out:band", "Band out: the transmitters, or what the SDR receives."),
    ],
    outro: &[],
};

static SDR_CHAIN: Chain = Chain {
    boxes: &["Transmitters, Band in", "The band: echoes, fading, noise", "Tuner", "ADC", "Receivers RX 1–3", "Video and sound out"],
    words: &["", "", "", "", ""],
    lit: usize::MAX,
    back: &[],
};

/// A video transmitter's channel at carrier c (MHz): the vestige 1.25 MHz below, the picture to
/// 4.2 MHz above, a small sound carrier at 4.5.
fn vsb_at(x: f32, c: f32) -> f32 {
    let d = x - c;
    let body = if (-0.75..=4.2).contains(&d) {
        1.0
    } else if (-1.25..-0.75).contains(&d) {
        (d + 1.25) / 0.5
    } else {
        0.0
    };
    let snd = (-((d - 4.5) / 0.06).powi(2)).exp() * 0.35;
    body.max(snd)
}
const V_F: [&str; 8] = ["v1_f", "v2_f", "v3_f", "v4_f", "v5_f", "v6_f", "v7_f", "v8_f"];
const A_F: [&str; 8] = ["a1_f", "a2_f", "a3_f", "a4_f", "a5_f", "a6_f", "a7_f", "a8_f"];
fn sdr_video(x: f32, ps: &ParamSet) -> f32 {
    V_F.iter().map(|k| vsb_at(x, ps.get(k))).fold(0.0, f32::max)
}
fn sdr_audio(x: f32, ps: &ParamSet) -> f32 {
    A_F.iter().map(|k| 0.6 * (-((x - ps.get(k)) / 0.08).powi(2)).exp()).fold(0.0, f32::max)
}
static SDR_PLAN: Plot = Plot {
    curves: &[Curve { name: "Video TX", f: sdr_video }, Curve { name: "Audio TX", f: sdr_audio }],
    x: (0.0, 72.0),
    y: (0.0, 1.1),
    log_x: false,
    x_name: "MHz from Band start",
    y_name: "",
    x_marks: &[(0.0, "0"), (28.6, "28.6"), (43.0, "43"), (57.0, "57"), (72.0, "72")],
    y_marks: &[(0.0, "")],
    apart: false,
    stack: false,
    h: 120.0,
};

// ---------------------------------------------------------------------------
// RF field (radio waves)
// ---------------------------------------------------------------------------

static AUDIO_SRC4: &[(&str, &str)] = &[("None", "No sound carrier."), ("Audio 1", "Fed from Audio 1."), ("Audio 2", "From Audio 2."), ("Audio 3", "From Audio 3."), ("Audio 4", "From Audio 4.")];

pub static RF_FIELD: Page = Page {
    tagline: "A radio world seen from above: transmitters, buildings, walls, trees and reflectors, the waves traced through it, and probes that give the field as a band to an SDR.",
    intro: &[
        Section {
            id: "overview",
            head: "What it does",
            body: &[
                B::P("Radio waves reflect off buildings, pass through walls (losing some strength), bend round corners and are absorbed by trees; a receiver gets the sum of every path, each arriving with its own delay and strength. On a TV that is a ghost; between paths that cancel, a dead spot. This module is a two-dimensional world, seen from above, in which that happens: its scene is edited on its face (walls, buildings, solid blocks, lossy regions such as vegetation, transmitting antennas, probes, curved reflectors; a measuring tool), its waves are traced as rays on the graphics card or the CPU, and a heatmap shows the field over the whole world."),
                B::P("Transmitting antennas are fed by built-in modulators (Video 1 to 4, Audio 1 to 4: the SDR's own transmitters) or by bands (Band in 1 to 4, such as an SDR's Band out). Probes placed anywhere give what they receive at Probe 1 to 4: a whole band in absolute power, for an SDR's Band in. Levels are real: a transmitter's power in dBm, its antenna's gain on top; free space matches 3D at the calibration distance, beyond which this 2D world spreads 10 dB per decade. Environmental noise (ITU-R P.372) is added at every probe. The inspector has example scenes and the scene as text (JSON)."),
                B::Fig(Fig::Chain(&RFF_CHAIN), "From the inputs to the probes."),
            ],
        },
        Section {
            id: "terms",
            head: "Words",
            body: &[B::Terms(&[
                ("Ray tracing", "Following many rays from each transmitter as they reflect off, pass through and bend round the scene's objects, to find the paths a wave takes to each probe."),
                ("Multipath", "One signal arriving by several paths with different delays: ghosts on TV, and fading where the paths cancel."),
                ("Diffraction", "Waves bending round an edge: the field reaching into a building's shadow."),
                ("dBm", "Power in decibels above a milliwatt."),
                ("Friis", "The free-space path loss: the power falls with the square of the distance, 20 dB a decade, in our 3D world."),
                ("Heatmap", "The field's strength (or phase) over the whole world at one frequency, as colours."),
            ])],
        },
    ],
    groups: &[],
    settings: &[
        Setting { key: "start", does: "Where the probes' band begins, in MHz (set it as the SDR that takes it).", about: "", choices: &[], figs: &[] },
        Setting {
            key: "rate",
            does: "The band's width; wider costs more CPU.",
            about: "",
            choices: &[
                ("×2 video rate (28.6 MHz NTSC / 35.5 MHz PAL)", "28.6 MHz on NTSC, 35.5 MHz on PAL."),
                ("×3 (43 / 53 MHz)", "43 MHz on NTSC, 53 MHz on PAL."),
                ("×4 (57 / 71 MHz)", "57 MHz on NTSC, 71 MHz on PAL."),
            ],
            figs: &[],
        },
        Setting { key: "size", does: "The face's size (its lower right corner also drags it to any size).", about: "", choices: &[("Small", "Small."), ("Medium", "Medium."), ("Large", "Large."), ("Huge", "Huge.")], figs: &[] },
        Setting { key: "v#_f", does: "The video modulator's vision carrier, in MHz from Band start.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "v#_mod",
            does: "Its modulation (as the SDR's).",
            about: "",
            choices: &[
                ("AM-VSB negative (broadcast)", "Broadcast TV: the sync tip at full carrier, white at 12.5 %, the lower sideband mostly cut."),
                ("AM-VSB positive (System L)", "France's System L: white at full carrier."),
                ("FM (wideband)", "Wideband FM, as satellite and amateur TV."),
                ("AM-VSB inverted (System L', Band I)", "French Band I: the channel mirrored."),
                ("AM-DSB negative (no vestigial filter)", "Both sidebands whole, negative."),
                ("AM-DSB positive (early TV)", "Both sidebands whole, positive: early television."),
            ],
            figs: &[],
        },
        Setting { key: "v#_db", does: "Its level against its antenna's power, in dB (0: full power: a negative-AM TV signal's sync tip at the transmitter's power).", about: "", choices: &[], figs: &[] },
        Setting { key: "v#_dev", does: "FM: its deviation, in MHz.", about: "", choices: &[], figs: &[] },
        Setting { key: "v#_snd", does: "A sound carrier at the standard's distance, fed from an Audio input.", about: "", choices: AUDIO_SRC4, figs: &[] },
        Setting { key: "v#_snd_db", does: "The sound carrier's level against the vision carrier, in dB.", about: "", choices: &[], figs: &[] },
        Setting { key: "a#_f", does: "The sound modulator's frequency, in MHz from Band start.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "a#_mod",
            does: "Its modulation.",
            about: "",
            choices: &[("WFM", "Wideband FM."), ("NFM", "Narrowband FM."), ("AM", "AM."), ("DSB", "Both sidebands, no carrier."), ("USB", "The upper sideband."), ("LSB", "The lower sideband.")],
            figs: &[],
        },
        Setting { key: "a#_db", does: "Its level against its antenna's power, in dB.", about: "", choices: &[], figs: &[] },
        Setting { key: "a#_dev", does: "FM: its deviation, in kHz.", about: "", choices: &[], figs: &[] },
        Setting { key: "a#_depth", does: "AM: its depth, 0 to 1.", about: "", choices: &[], figs: &[] },
        Setting { key: "a#_emph", does: "FM: its pre-emphasis.", about: "", choices: EMPH, figs: &[] },
        Setting {
            key: "tracer",
            does: "What traces the rays.",
            about: "",
            choices: &[
                ("Auto", "The graphics card's ray-tracing cores if it has them (through Vulkan), else its compute version, else the CPU."),
                ("GPU ray query", "The ray-tracing cores."),
                ("GPU compute", "The graphics card's compute shaders."),
                ("CPU reference", "The CPU, within its own ray and reflection limits."),
            ],
            figs: &[],
        },
        Setting { key: "rays_log2", does: "GPU: rays sent from each transmitter, as a power of 2 (16: 65 536).", about: "", choices: &[], figs: &[] },
        Setting { key: "refl", does: "Reflections per path, at most.", about: "", choices: &[], figs: &[] },
        Setting { key: "trans", does: "Wall transmissions per path, at most: a safety cap (Path depth ends paths by their loss).", about: "", choices: &[], figs: &[] },
        Setting { key: "diff", does: "Diffraction order: 0 none, 1 once round an edge, 2 twice.", about: "", choices: &[], figs: &[] },
        Setting { key: "diff_rays_log2", does: "Rays from each diffracting edge, as a power of 2.", about: "", choices: &[], figs: &[] },
        Setting { key: "cutoff", does: "Paths weaker than this are dropped, in dB.", about: "", choices: &[], figs: &[] },
        Setting { key: "ir_us", does: "The longest delay kept (the impulse response's length), in µs: longer paths are dropped (the face says how many).", about: "", choices: &[], figs: &[] },
        Setting { key: "cpu_rays_log2", does: "The CPU tracer's rays per transmitter, as a power of 2.", about: "", choices: &[], figs: &[] },
        Setting { key: "cpu_refl", does: "The CPU tracer's reflections per path, at most.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "env_noise",
            does: "Environmental radio noise (man-made and galactic, ITU-R P.372) added at every probe, falling with frequency.",
            about: "",
            choices: &[
                ("Off", "None."),
                ("Quiet rural (P.372 curve D)", "A quiet rural site."),
                ("Rural (curve C)", "The countryside."),
                ("Residential (curve B)", "Houses round about (−76 dBm over a ×3 NTSC band at 54 MHz)."),
                ("City (curve A)", "A city."),
                ("Galactic noise only (curve E)", "Only the galaxy's noise."),
            ],
            figs: &[(Fig::Plot(&RFF_NOISE), "ITU-R P.372's noise figures over frequency: how far above thermal noise each environment's radio noise is.")],
        },
        Setting { key: "cal_m", does: "The distance at which this 2D world's free-space loss equals the real (3D) one, in m; beyond it the field spreads 10 dB per decade, not 20.", about: "", choices: &[], figs: &[(Fig::Plot(&RFF_SPREAD), "A 0 dBm transmitter at 55.25 MHz received in free space: 3D (Friis) against this 2D world, equal at the calibration distance now.")] },
        Setting { key: "hm", does: "The heatmap of the field on the face.", about: "", choices: &[], figs: &[] },
        Setting { key: "hm_f", does: "The heatmap's frequency, in MHz from Band start (1.25: V1's carrier).", about: "", choices: &[], figs: &[] },
        Setting {
            key: "hm_q",
            does: "What the heatmap shows.",
            about: "",
            choices: &[
                ("Power (dBm)", "The power an isotropic probe would receive there."),
                ("|E| (linear)", "The field's strength, on a linear scale."),
                ("Phase", "Its phase, as a wheel of hues."),
                ("Wave (animated)", "The wave fronts moving out, slowed for the eye."),
            ],
            figs: &[],
        },
        Setting {
            key: "hm_src",
            does: "Which transmitters the heatmap shows.",
            about: "",
            choices: &[
                ("All TX (coherent per feed)", "All: antennas on one feed add as waves (an array's beam, fringes), different feeds in power."),
                ("All TX, power sum", "All, added in power."),
                ("TX 1", "TX 1 alone."),
                ("TX 2", "TX 2."),
                ("TX 3", "TX 3."),
                ("TX 4", "TX 4."),
                ("TX 5", "TX 5."),
                ("TX 6", "TX 6."),
                ("TX 7", "TX 7."),
                ("TX 8", "TX 8."),
            ],
            figs: &[],
        },
        Setting { key: "hm_db_lo", does: "The heatmap's bottom level, in dBm (Fixed levels).", about: "", choices: &[], figs: &[] },
        Setting { key: "hm_db_hi", does: "Its top level, in dBm.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "hm_grad",
            does: "The heatmap's colours.",
            about: "",
            choices: &[
                ("Classic (black, blue, red, yellow, white)", "As the SDR's classic scale."),
                ("Viridis", "Purple, blue, teal, green, yellow: evenly rising brightness."),
                ("Inferno", "Black, purple, red, orange, pale yellow."),
                ("Grey", "Black to white."),
                ("Green phosphor", "Black to green, as a monochrome screen."),
                ("Ice", "Black, blue, cyan, white."),
            ],
            figs: &[(Fig::Pics(&GRADS), "The six colour scales, weakest on the left.")],
        },
        Setting { key: "hm_res", does: "GPU: the heatmap's cells across.", about: "", choices: &[], figs: &[] },
        Setting { key: "hm_rate", does: "The most heatmap updates a second after the scene changes (the sound and picture never wait for it).", about: "", choices: &[], figs: &[] },
        Setting { key: "hm_alpha", does: "The heatmap's opacity over the scene.", about: "", choices: &[], figs: &[] },
        Setting { key: "hm_wave_s", does: "Wave view: the time a front takes to cross the world, in seconds.", about: "", choices: &[], figs: &[] },
        Setting { key: "hm_cpu_res", does: "CPU: the heatmap's cells across, at most.", about: "", choices: &[], figs: &[] },
        Setting { key: "hm_cpu_s", does: "CPU: the time a heatmap may take, in seconds (fewer cells in a busy scene).", about: "", choices: &[], figs: &[] },
        Setting { key: "po_rays_log2", does: "Curved reflectors: rays from each lit facet, as a power of 2.", about: "", choices: &[], figs: &[] },
        Setting { key: "drag_q", does: "While the scene is being dragged: the rays × this, at most 3 reflections, the heatmap at half resolution; full quality 0.3 s after letting go.", about: "", choices: &[], figs: &[] },
        Setting { key: "face_w", does: "The face's width as dragged (0: the Display size's).", about: "", choices: &[], figs: &[] },
        Setting { key: "face_h", does: "The face's height as dragged (0: the Display size's).", about: "", choices: &[], figs: &[] },
        Setting { key: "dbg_paths", does: "Draws the paths to the selected probe: lines from the transmitters, the strongest paths' delays and levels.", about: "", choices: &[], figs: &[] },
        Setting { key: "cpu_cap", does: "The share of the machine all RF modules may take together, in %: a governor updates the heatmap less often first, then traces at reduced quality while edits come faster than it allows.", about: "", choices: &[], figs: &[] },
        Setting { key: "depth_db", does: "A path ends once its reflections, wall transmissions and lossy regions have cost this much, in dB (not after a count of walls: a thin wall costs little at VHF).", about: "", choices: &[], figs: &[] },
        Setting { key: "pre_taps", does: "Taps of the impulse response kept before each path, room for the band-limited channel (160: levels within 0.13 dB near the band's edges). Every probe output is delayed by as many samples.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "hm_range",
            does: "The heatmap's colour range.",
            about: "",
            choices: &[("Fixed (bottom / top levels)", "As set."), ("Auto (follows the field)", "Its top at the strongest 0.5 % of the cells, its bottom at the weakest 1 %.")],
            figs: &[],
        },
        Setting {
            key: "conv",
            does: "Where the probes' channels are applied to the signals (the convolution).",
            about: "",
            choices: &[
                ("Auto", "The CPU, unless the convolution alone takes over half the budget and a graphics card is in use."),
                ("CPU", "The CPU."),
                ("GPU (one frame later)", "The graphics card: the probes' output a frame late."),
            ],
            figs: &[],
        },
        Setting { key: "graze", does: "Corner-to-corner diffraction along faces: the field creeping along a building's sides and round its far corners fills the area behind it (off: black there).", about: "", choices: &[], figs: &[] },
        Setting { key: "job_limit", does: "The watchdog: a trace or heatmap running longer than this is abandoned and a new worker started, in seconds.", about: "", choices: &[], figs: &[] },
    ],
    also: &[],
    jacks: &[
        ("v#", "A composite signal for its video modulator, which feeds the antennas set to it."),
        ("a#", "A signal for its sound modulator."),
        ("b#", "A whole band (an SDR's Band out) feeding the antennas set to this input."),
        ("p#", "The field at the probes set to this output: a band in absolute power, for an SDR's Band in."),
    ],
    outro: &[],
};

static RFF_CHAIN: Chain = Chain {
    boxes: &["Video, Audio, Band in", "Modulators", "TX antennas", "The scene: reflection, diffraction, loss", "Probes", "Probe out: to an SDR"],
    words: &["", "", "", "", ""],
    lit: usize::MAX,
    back: &[],
};

/// Free space at distance d (m) for 0 dBm at 55.25 MHz: 3D Friis (λ / 4πd)².
fn friis_dbm(d: f32) -> f32 {
    let lam = (299.792_458f64 / 55.25) as f32;
    20.0 * (lam / (4.0 * std::f32::consts::PI * d.max(1e-3))).log10()
}
fn rff_3d(d: f32, _: &ParamSet) -> f32 {
    friis_dbm(d)
}
/// The module's 2D world: Friis at the calibration distance, 10 dB a decade from it.
fn rff_2d(d: f32, ps: &ParamSet) -> f32 {
    let cal = ps.get("cal_m").max(1.0);
    friis_dbm(cal) - 10.0 * (d.max(1e-3) / cal).log10()
}
static RFF_SPREAD: Plot = Plot {
    curves: &[Curve { name: "3D free space (Friis)", f: rff_3d }, Curve { name: "This 2D world", f: rff_2d }],
    x: (1.0, 10000.0),
    y: (-120.0, 0.0),
    log_x: true,
    x_name: "distance (m)",
    y_name: "dBm",
    x_marks: &[(1.0, "1"), (10.0, "10"), (100.0, "100"), (1000.0, "1000"), (10000.0, "10 000")],
    y_marks: &[(-100.0, "−100"), (-50.0, "−50"), (0.0, "0")],
    apart: false,
    stack: false,
    h: 140.0,
};

/// ITU-R P.372's noise figure Fa = c − d·log10(f / MHz) of environment `k` (`rf::worker::ENV_NOISE`).
fn p372(f: f32, k: usize) -> f32 {
    let (_, c, d) = ENV_NOISE[k];
    (c - d * (f.max(0.01) as f64).log10()) as f32
}
fn p372_city(f: f32, _: &ParamSet) -> f32 {
    p372(f, 3)
}
fn p372_res(f: f32, _: &ParamSet) -> f32 {
    p372(f, 2)
}
fn p372_rural(f: f32, _: &ParamSet) -> f32 {
    p372(f, 1)
}
fn p372_quiet(f: f32, _: &ParamSet) -> f32 {
    p372(f, 0)
}
fn p372_gal(f: f32, _: &ParamSet) -> f32 {
    p372(f, 4)
}
static RFF_NOISE: Plot = Plot {
    curves: &[
        Curve { name: "City", f: p372_city },
        Curve { name: "Residential", f: p372_res },
        Curve { name: "Rural", f: p372_rural },
        Curve { name: "Quiet rural", f: p372_quiet },
        Curve { name: "Galactic", f: p372_gal },
    ],
    x: (10.0, 300.0),
    // (v0.8.164) down to −20: the quiet rural curve ends at −17 dB at 300 MHz
    y: (-20.0, 50.0),
    log_x: true,
    x_name: "MHz",
    y_name: "dB above thermal",
    x_marks: &[(10.0, "10"), (54.0, "54"), (100.0, "100"), (300.0, "300")],
    y_marks: &[(-20.0, "−20"), (0.0, "0"), (20.0, "20"), (40.0, "40")],
    apart: false,
    stack: false,
    h: 140.0,
};

/// The waterfall's and the heatmap's colour scales (`viz::grad_rgb`), weakest on the left.
fn grad_px(g: u8, u: f32) -> [f32; 3] {
    let c = grad_rgb(g, (u.clamp(0.0, 1.0) * 255.0) as u8);
    [c[0] as f32 / 255.0, c[1] as f32 / 255.0, c[2] as f32 / 255.0]
}
macro_rules! grads {
    ($($f:ident $k:literal $n:literal),*) => {
        $(fn $f(u: f32, _v: f32, _: &ParamSet) -> [f32; 3] { grad_px($k, u) })*
        static GRADS: Pics = Pics { pics: &[$(Pic { name: $n, f: $f, mark: None }),*], w: 150.0, aspect: 6.0 };
    };
}
grads!(gr0 0 "Classic", gr1 1 "Viridis", gr2 2 "Inferno", gr3 3 "Grey", gr4 4 "Green phosphor", gr5 5 "Ice");
