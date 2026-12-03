//! (v0.8.163) The Processors' help pages: Envelope follower / beat, Spectrum bands, Pitch
//! follower, Shaper, Math, Filter, Sample & hold, Graphical EQ, Sampler, Slew limiter,
//! Differentiator / integrator, Divider / logic, Frequency shifter, Phaser. Written from the
//! modules' code (`envf.rs`, `spectrum.rs`, `process.rs`, `eq.rs`, `sampler.rs`, `newproc.rs`,
//! `newfreq.rs`, `fx.rs`) and README *Audio reactivity*.

use super::{Chain, Curve, Fig, Page, Pic, Pics, Plot, Section, Setting, B};
use ntsc_core::stage::ParamSet;

fn grey(v: f32) -> [f32; 3] {
    [v, v, v]
}

/// Shared: what the audio analysers listen to.
static LISTEN: &[Setting] = &[
    Setting {
        key: "listen",
        does: "What is analysed.",
        about: "",
        choices: &[
            ("Sound carried by the cable", "The sound that rides along with the signal patched into In (the programme audio): patch an Audio source's output, or a video Source's R, and it hears that file's or the desktop's sound."),
            ("Cable voltage", "The cable's own voltage, taken as sound: an LFO, an audio wire, a VCR's Audio out (In R for a second channel)."),
        ],
        figs: &[],
    },
    Setting {
        key: "channel",
        does: "Which part of a stereo sound is analysed.",
        about: "",
        choices: &[("Mono (L+R)", "Both sides together."), ("Left", "The left side only."), ("Right", "The right side only."), ("Side (L−R)", "The difference of the two sides: what is panned or wide, without what is in the middle (often the voice).")],
        figs: &[],
    },
    Setting { key: "gain", does: "Amplifies (or attenuates) the sound before it is analysed, in dB: +12 dB makes a quiet source four times larger.", about: "", choices: &[], figs: &[] },
];

// ---------------------------------------------------------------------------
// Envelope follower / beat
// ---------------------------------------------------------------------------

pub static ENVF: Page = Page {
    tagline: "Listens to sound and turns it into control signals: its level, its bass, mids and highs, a gate, a pulse on every hit, a beat clock locked to the tempo, an envelope and a ramp driven by the music.",
    intro: &[
        Section {
            id: "overview",
            head: "What it does",
            body: &[
                B::P("This is how music moves pictures. An **envelope follower** measures how loud a sound is from moment to moment: a smooth voltage that jumps up on every drum hit and falls back between them. Patch it into a setting's jack and the setting pulses with the music. The module also finds the hits themselves (**onsets**), the tempo (**BPM**) and a clock that ticks on the beat, so things can change exactly in time."),
                B::Fig(Fig::Chain(&ENVF_CHAIN), "The level path: the sound, its band, the detector with attack and release, then the scaling to the output range."),
                B::P("Everything is computed from the sound at 48 kHz and brought to the video rate. The face shows the level meters, the gate, onset, beat and bar lights, the tempo and the TAP button."),
            ],
        },
        Section {
            id: "about",
            head: "Envelopes, onsets and beats",
            body: &[B::Terms(&[
                ("Envelope", "The outline of a sound's level over time. A follower rides on the peaks (Peak detector) or on the average power (RMS), rising at its attack speed and falling at its release speed."),
                ("Onset", "The start of a sound: a drum hit, a plucked note. Found where the level jumps up quickly compared with its recent average."),
                ("Tempo, BPM", "How many beats per minute. Detected from the regular spacing of the onsets over the last 8 seconds."),
                ("Beat clock", "A pulse on every beat (or at a multiple or fraction of it) that keeps running steadily even where the music is quiet, pulled onto the music's own beats."),
            ])],
        },
    ],
    groups: &[],
    settings: &[
        Setting {
            key: "band",
            does: "Which part of the sound the main Env output follows (Low, Mid and High are always there on their own outputs).",
            about: "",
            choices: &[
                ("Full", "The whole sound."),
                ("Bass", "Below the bass / mids split (200 Hz by default): kick drum and bass."),
                ("Mids", "Between the two splits: voices, guitars, snare."),
                ("Highs", "Above the mids / highs split (2.5 kHz): hi-hats, cymbals, sibilance."),
                ("Custom band", "A band-pass around Custom centre, Custom Q wide."),
            ],
            figs: &[],
        },
        Setting { key: "x_lo", does: "Where the bass ends and the mids start, in Hz.", about: "", choices: &[], figs: &[] },
        Setting { key: "x_hi", does: "Where the mids end and the highs start, in Hz.", about: "", choices: &[], figs: &[] },
        Setting { key: "bp_f", does: "The custom band's centre frequency, in Hz.", about: "", choices: &[], figs: &[] },
        Setting { key: "bp_q", does: "The custom band's narrowness (Q): 1 is about two octaves wide, 10 a narrow slice.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "detector",
            does: "How the level is measured.",
            about: "",
            choices: &[("Peak", "The height of the waveform: quick, follows every transient."), ("RMS", "The average power over the RMS window: smoother, closer to how loud it sounds.")],
            figs: &[],
        },
        Setting { key: "rms_win", does: "With RMS: the time the power is averaged over, in ms (longer: smoother, slower).", about: "", choices: &[], figs: &[] },
        Setting { key: "attack", does: "How fast the envelope rises when the sound gets louder, in ms: short for punchy hits, long for slow swells.", about: "", choices: &[], figs: &[] },
        Setting { key: "hold", does: "How long the envelope stays at a peak before it starts to fall, in ms.", about: "", choices: &[], figs: &[] },
        Setting { key: "release", does: "How fast the envelope falls back when the sound gets quieter, in ms: short follows every gap, long keeps it up between hits.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "scale",
            does: "How the level maps onto the output.",
            about: "",
            choices: &[("Linear", "Proportional to the amplitude: quiet sounds give small values."), ("Decibels", "On a log scale over the dB range, as the ear hears loudness: quiet passages still move the output.")],
            figs: &[],
        },
        Setting { key: "range_db", does: "With Decibels: how many dB below full scale count as zero (48 dB: anything quieter than about 1/250 of full is 0).", about: "", choices: &[], figs: &[] },
        Setting {
            key: "auto",
            does: "Divides the level by a slowly falling peak, so a quiet song and a loud one both use the whole output range.",
            about: "This is **automatic gain control**: it keeps adjusting the gain so the loudest recent parts reach the top. It cannot tell a quiet song from a quiet passage inside a loud one, which is why its memory and its maximum lift are settable.",
            choices: &[],
            figs: &[],
        },
        Setting { key: "auto_t", does: "How long the auto-gain remembers a loud peak, in seconds (shorter adapts faster, also to quiet passages).", about: "", choices: &[], figs: &[] },
        Setting { key: "auto_max", does: "The most the auto-gain may lift a quiet sound, in dB, so silence and noise are not pulled up to full scale.", about: "", choices: &[], figs: &[] },
        Setting { key: "floor", does: "Subtracted from the level (then rescaled): levels below it give 0, so background noise does not move anything.", about: "", choices: &[], figs: &[] },
        Setting { key: "curve", does: "Bends the response (an exponent): above 1 the output stays low until the sound is loud, then shoots up; below 1 small sounds already move it a lot.", about: "", choices: &[], figs: &[] },
        Setting { key: "invert", does: "Turns the outputs upside down: loud gives Output min, silence Output max.", about: "", choices: &[], figs: &[] },
        Setting { key: "out_min", does: "The output for silence, in volts.", about: "", choices: &[], figs: &[] },
        Setting { key: "out_max", does: "The output for full level, in volts.", about: "", choices: &[], figs: &[] },
        Setting { key: "thresh", does: "The Gate opens when Env (0 to 1 before the output range) rises above this; the face draws it on the Env meter. It always closes on silence.", about: "", choices: &[], figs: &[] },
        Setting { key: "hyst", does: "How far Env must fall below the threshold before the Gate closes again (hysteresis), so a level hovering at the threshold does not flicker the gate.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "onset_band",
            does: "Which part of the sound onsets are looked for in.",
            about: "",
            choices: &[
                ("Full", "The whole sound: any hit loud enough to stand out."),
                ("Bass", "Below the bass / mids split: kick drums, bass notes."),
                ("Mids", "Between the two splits: snares, voices, chords."),
                ("Highs", "Above the mids / highs split: hi-hats, cymbals."),
                ("All bands (sum)", "The three bands' rises added: a hit in any of them counts, and a hit in several counts more."),
            ],
            figs: &[],
        },
        Setting { key: "sens", does: "Onset sensitivity: higher finds softer hits (and more false ones).", about: "", choices: &[], figs: &[] },
        Setting { key: "retrig", does: "The shortest time between two onsets, in ms: a drum roll faster than this gives one onset.", about: "", choices: &[], figs: &[] },
        Setting { key: "pulse", does: "How long each Onset, Beat and Bar pulse stays high, in ms.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "pulse_t",
            does: "How the pulses line up with the pictures.",
            about: "",
            choices: &[
                ("Whole frames (every module sees each pulse)", "Each pulse is high for whole frames, from the start of the frame its event falls in (the pulse width rounded to frames, at least one). Every module sees every pulse, including those that read a setting once per frame. A new event while a pulse is high gives one low frame, then its own pulse."),
                ("Exact (audio time, part of a frame)", "The pulse starts at the event's exact time and lasts the pulse width: a band of lines inside a frame. A module that reads once per frame can miss it."),
            ],
            figs: &[],
        },
        Setting {
            key: "tempo",
            does: "Where the beat clock gets its tempo.",
            about: "",
            choices: &[
                ("Detect", "Found in the music (the onsets' rhythm over the last 8 s, between Detect from and Detect up to). Beat, Ramp, Bar and BPM stay at 0 until a tempo is found."),
                ("Tap", "From your taps: the Tap input or the face's TAP button; the average of the last taps."),
                ("Manual", "The Manual BPM."),
            ],
            figs: &[],
        },
        Setting { key: "bpm", does: "The tempo in Manual mode, in beats per minute.", about: "", choices: &[], figs: &[] },
        Setting { key: "bpm_min", does: "The slowest tempo Detect considers.", about: "", choices: &[], figs: &[] },
        Setting { key: "bpm_max", does: "The fastest tempo Detect considers. Narrowing the range around the music's real tempo avoids it locking on double or half speed.", about: "", choices: &[], figs: &[] },
        Setting { key: "hold_bpm", does: "Freezes the detected tempo where it is (for a break or a fade where detection would wander).", about: "", choices: &[], figs: &[] },
        Setting { key: "align", does: "How strongly the beat clock is pulled onto the music's own beats: 0 runs free at the tempo, 1 snaps hard to each detected beat.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "ratio",
            does: "How many Beat pulses (and Ramp cycles) per beat of the music.",
            about: "",
            choices: &[
                ("1/8", "One every eight beats (two bars of four)."),
                ("1/4", "One every four beats (one bar of four)."),
                ("1/2", "One every two beats."),
                ("1", "One per beat (quarter notes in 4/4)."),
                ("2", "Two per beat (eighth notes)."),
                ("3", "Three per beat (triplets)."),
                ("4", "Four per beat (sixteenth notes)."),
                ("8", "Eight per beat (thirty-second notes)."),
            ],
            figs: &[],
        },
        Setting { key: "bar", does: "How many beats make a bar (the Bar output pulses on the first).", about: "", choices: &[], figs: &[] },
        Setting { key: "nudge", does: "Shifts the beat clock earlier or later, up to half a beat either way: to put the pulses exactly on the kick.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "a_src",
            does: "What starts the built-in ADSR envelope. Changing it lets a held gate go.",
            about: "",
            choices: &[
                ("Onset", "Each detected hit: the gate is held for the Gate time (pulse triggers)."),
                ("Beat", "Each beat-clock pulse, held for the Gate time (pulse triggers)."),
                ("Bar", "Each bar's first beat, held for the Gate time (pulse triggers)."),
                ("Gate", "The module's own Gate: the envelope sustains while the sound is above the threshold, and releases when it falls."),
                ("Trig input", "The Trig input: held while it is high, released when it goes low."),
            ],
            figs: &[],
        },
        Setting { key: "a_a", does: "The ADSR's attack time (ms): the rise to the peak.", about: "", choices: &[], figs: &[] },
        Setting { key: "a_d", does: "The ADSR's decay time (ms): the fall to the sustain level.", about: "", choices: &[], figs: &[] },
        Setting { key: "a_s", does: "The ADSR's sustain level (0 to 1), held while the gate lasts.", about: "", choices: &[], figs: &[] },
        Setting { key: "a_r", does: "The ADSR's release time (ms): the fall to zero after the gate.", about: "", choices: &[], figs: &[] },
        Setting { key: "a_gate", does: "For pulse triggers (onset, beat, bar): how long the gate is held, in ms.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "a_curve",
            does: "The ADSR's segments' shape (see the ADSR envelope module).",
            about: "",
            choices: &[("Linear", "Straight lines: even rises and falls."), ("Exponential", "Curves like an analog envelope's (a capacitor charging and discharging): quick at first, then easing.")],
            figs: &[],
        },
        Setting { key: "a_vel", does: "On: the ADSR's peak is the level of the sound at the trigger (loud hits give big envelopes). Off: always full.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "a_retrig",
            does: "What a new trigger does while the envelope is still up.",
            about: "",
            choices: &[("From current level", "The attack starts from where the envelope is: smooth, no jump."), ("From zero", "The envelope drops to zero and attacks again: every trigger gives a full, sharp rise.")],
            figs: &[],
        },
        Setting { key: "drive", does: "How fast the Drive ramp runs at full level, in ramps per second (negative: downward): the louder the music, the faster it moves. Patch it into a phase, a position or a hue and the music pushes the motion along.", about: "", choices: &[], figs: &[] },
    ],
    also: &[LISTEN],
    jacks: &[
        ("in", "The sound to follow: a signal whose programme audio is heard (or, with Cable voltage, the signal itself)."),
        ("in_r", "With Cable voltage: a second channel (right)."),
        ("tap", "Tap tempo (Tap mode); in Detect and Manual a pulse puts the beat (and the bar's first beat) there."),
        ("trig", "A gate for the ADSR (ADSR trigger: Trig input)."),
        ("env", "The level of the chosen band, shaped (scale, auto-gain, floor, curve, invert, output range)."),
        ("low", "The bass level, shaped the same way."),
        ("mid", "The mids level."),
        ("high", "The highs level."),
        ("gate", "High while Env is above the gate threshold."),
        ("onset", "A pulse on every detected hit."),
        ("beat", "The beat clock's pulse (Clock × per beat)."),
        ("ramp", "0 to 1 over each beat-clock period: a ramp locked to the music."),
        ("bar", "A pulse on the first beat of each bar."),
        ("bpm", "The tempo ÷ 100, in volts: 1.28 V is 128 BPM."),
        ("adsr", "The built-in ADSR envelope."),
        ("drive", "A 0 to 1 ramp whose speed is Drive speed × the level."),
    ],
    outro: &[],
};

static ENVF_CHAIN: Chain = Chain { boxes: &["Sound", "Band", "Detector", "Attack, hold, release", "Scale, auto-gain", "Env"], words: &["", "", "", "", ""], lit: usize::MAX, back: &[] };

// ---------------------------------------------------------------------------
// Spectrum bands
// ---------------------------------------------------------------------------

pub static SPECTRUM: Page = Page {
    tagline: "Splits sound into eight frequency bands, from the deepest bass to the highest treble, and gives the level of each as a voltage, like the bars of a graphic spectrum display.",
    intro: &[Section {
        id: "overview",
        head: "What it does",
        body: &[
            B::P("A sound is a mix of frequencies: a bass note at 60 Hz, a voice around 300 Hz to 3 kHz, cymbals above 5 kHz. This module filters the sound into eight bands that share the range from Lowest band from to Highest band to evenly on a musical (logarithmic) scale, and follows each band's level like the Envelope follower does. Eight voltages that dance with the music: patch them into eight things, or into a mixer to move one thing by several bands."),
            B::Fig(Fig::Plot(&BANDS_PLOT), "The eight band filters with the range, slope, width and outer bands set now."),
            B::P("It also gives the **loudest band**, the sound's **centroid** (its brightness: where the weight of the spectrum lies) and its **flux** (how much the spectrum changes: high on hits and new notes)."),
        ],
    }],
    groups: &[],
    settings: &[
        Setting { key: "f_lo", does: "Where the lowest band starts, in Hz. The eight bands share the range from here to Highest band to, each the same number of octaves wide.", about: "", choices: &[], figs: &[] },
        Setting { key: "f_hi", does: "Where the highest band ends, in Hz.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "slope",
            does: "How sharply each band filter cuts outside its band.",
            about: "",
            choices: &[("2-pole (12 dB/oct)", "12 dB per octave: the bands overlap softly, a sound moves several neighbouring bands."), ("4-pole (24 dB/oct)", "24 dB per octave: more separate bands, each answering mostly to its own frequencies.")],
            figs: &[],
        },
        Setting { key: "width", does: "Each band's width relative to the spacing: below 1 narrower (gaps between bands), above 1 wider (more overlap).", about: "", choices: &[], figs: &[] },
        Setting { key: "open", does: "On: the first band takes everything below it (a low-pass) and the last everything above it (a high-pass), so no part of the sound is left out.", about: "", choices: &[], figs: &[] },
        Setting { key: "tilt", does: "Boosts the higher bands and cuts the lower ones by this many dB per octave around 1 kHz. Music has much more energy in the bass than in the treble; +3 dB per octave evens the bands out.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "detector",
            does: "How each band's level is measured.",
            about: "",
            choices: &[("Peak", "The height of the band's waveform: quick, follows every transient."), ("RMS", "The band's average power: smoother, closer to how loud it sounds.")],
            figs: &[],
        },
        Setting { key: "attack", does: "How fast each band's level rises, in ms.", about: "", choices: &[], figs: &[] },
        Setting { key: "release", does: "How fast each band's level falls back, in ms.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "scale",
            does: "How each band's level maps onto its output.",
            about: "",
            choices: &[("Linear", "Proportional to the amplitude: quiet bands give small values."), ("Decibels", "On a log scale over the dB range, as the ear hears loudness: quiet bands still move.")],
            figs: &[],
        },
        Setting { key: "range_db", does: "With Decibels: how many dB below full scale count as zero.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "auto",
            does: "Automatic gain: divides by a slowly falling peak so the bands use the whole range.",
            about: "",
            choices: &[("Off", "No automatic gain."), ("Per band", "Each band on its own: every band reaches the top, whatever its share of the sound (the bars look busy, their balance is lost)."), ("All bands together", "One gain for all: the loudest band reaches the top, the balance between bands is kept.")],
            figs: &[],
        },
        Setting { key: "auto_t", does: "How long the auto-gain remembers a peak, in seconds.", about: "", choices: &[], figs: &[] },
        Setting { key: "auto_max", does: "The most the auto-gain may lift, in dB.", about: "", choices: &[], figs: &[] },
        Setting { key: "floor", does: "Subtracted from each band (then rescaled): background noise gives 0.", about: "", choices: &[], figs: &[] },
        Setting { key: "curve", does: "Bends each band's response (an exponent): above 1 only loud bands rise.", about: "", choices: &[], figs: &[] },
        Setting { key: "smooth", does: "Blurs the levels across neighbouring bands: 0 keeps them separate, 1 smooths them into a gentle curve.", about: "", choices: &[], figs: &[] },
        Setting { key: "flux_k", does: "Scales the Flux output (at 1: all bands rising together by one full scale per 10 ms gives 1 V).", about: "", choices: &[], figs: &[] },
        Setting { key: "out_min", does: "Each band output's value for silence, in volts.", about: "", choices: &[], figs: &[] },
        Setting { key: "out_max", does: "Each band output's value for full level, in volts.", about: "", choices: &[], figs: &[] },
    ],
    also: &[LISTEN],
    jacks: &[
        ("in", "The sound (or, with Cable voltage, the signal itself)."),
        ("in_r", "With Cable voltage: a second channel."),
        ("b1", "The lowest band's level."),
        ("b8", "The highest band's level."),
        ("b#", "A band's level (numbered upwards: Band 2 is the one above Band 1)."),
        ("peak", "Which band is loudest: 0 for band 1 up to 1 for band 8."),
        ("centroid", "The sound's brightness: the spectrum's centre of weight, in band steps on the same 0 to 1 scale."),
        ("flux", "How fast the bands are rising together: high on hits and new notes."),
    ],
    outro: &[],
};

/// Band `k` of 8 at f, in dB (`spectrum.rs` `design`: edges log-spaced from f_lo to f_hi, a
/// band-pass at each pair's geometric mean, Q from the band's width in octaves × Width; 4-pole:
/// two sections, each widened by 1.55; Outer bands open: the first a low-pass at its upper
/// edge, the last a high-pass at its lower edge, Q 0.707).
fn band_mag(k: usize, f: f32, ps: &ParamSet) -> f32 {
    let lo = ps.get("f_lo").max(1.0) as f64;
    let hi = (ps.get("f_hi") as f64).max(lo * 1.5);
    let e = |i: usize| lo * (hi / lo).powf(i as f64 / 8.0);
    let four = ps.idx("slope") == 1;
    let open = ps.on("open");
    let bw = (e(1) / e(0)).log2() * ps.get("width") as f64;
    let mut q = 1.0 / (2.0 * (std::f64::consts::LN_2 / 2.0 * bw).sinh());
    if four {
        q /= 1.55;
    }
    let f = f as f64;
    let p2 = if open && k == 0 {
        let x = f / e(1);
        1.0 / ((1.0 - x * x).powi(2) + (x / std::f64::consts::FRAC_1_SQRT_2).powi(2))
    } else if open && k == 7 {
        let x = f / e(7);
        x.powi(4) / ((1.0 - x * x).powi(2) + (x / std::f64::consts::FRAC_1_SQRT_2).powi(2))
    } else {
        let x = f / (e(k) * e(k + 1)).sqrt();
        1.0 / (1.0 + q * q * (x - 1.0 / x).powi(2))
    };
    let p = if four { p2 * p2 } else { p2 };
    (10.0 * p.max(1e-9).log10()) as f32
}
fn bnd0(f: f32, ps: &ParamSet) -> f32 {
    band_mag(0, f, ps)
}
fn bnd1(f: f32, ps: &ParamSet) -> f32 {
    band_mag(1, f, ps)
}
fn bnd2(f: f32, ps: &ParamSet) -> f32 {
    band_mag(2, f, ps)
}
fn bnd3(f: f32, ps: &ParamSet) -> f32 {
    band_mag(3, f, ps)
}
fn bnd4(f: f32, ps: &ParamSet) -> f32 {
    band_mag(4, f, ps)
}
fn bnd5(f: f32, ps: &ParamSet) -> f32 {
    band_mag(5, f, ps)
}
fn bnd6(f: f32, ps: &ParamSet) -> f32 {
    band_mag(6, f, ps)
}
fn bnd7(f: f32, ps: &ParamSet) -> f32 {
    band_mag(7, f, ps)
}

static BANDS_PLOT: Plot = Plot {
    curves: &[
        Curve { name: "1", f: bnd0 },
        Curve { name: "2", f: bnd1 },
        Curve { name: "3", f: bnd2 },
        Curve { name: "4", f: bnd3 },
        Curve { name: "5", f: bnd4 },
        Curve { name: "6", f: bnd5 },
        Curve { name: "7", f: bnd6 },
        Curve { name: "8", f: bnd7 },
    ],
    x: (20.0, 20000.0),
    y: (-36.0, 3.0),
    log_x: true,
    x_name: "Hz",
    y_name: "dB",
    x_marks: &[(50.0, "50"), (200.0, "200"), (1000.0, "1k"), (5000.0, "5k"), (20000.0, "20k")],
    y_marks: &[(0.0, "0"), (-12.0, "−12"), (-24.0, "−24")],
    apart: false,
    stack: false,
    h: 130.0,
};

// ---------------------------------------------------------------------------
// Pitch follower
// ---------------------------------------------------------------------------

pub static PITCH: Page = Page {
    tagline: "Hears which note is being sung or played and gives it as voltages: the pitch, the nearest note of a scale, the note name as a colour, and a pulse on every new note.",
    intro: &[Section {
        id: "overview",
        head: "What it does",
        body: &[
            B::P("A melody is a sequence of pitches: how many times a second the sound's waveform repeats (its **fundamental frequency**: A above middle C is 440 Hz). This module finds that frequency in the sound (with the YIN method, on the sound brought down to 12 kHz) and turns it into control voltages, so a melody can move things: the pitch to a position, the note to a colour, each new note to a cut."),
            B::P("It works on one note at a time (a voice, a lead line, a whistle). Chords and drums have no single pitch; the Confidence output and the Gate say how sure it is."),
        ],
    }],
    groups: &[],
    settings: &[
        Setting { key: "f_min", does: "The lowest pitch it looks for, in Hz (60 Hz is about the B below the bass clef). Narrowing the range to the instrument avoids octave mistakes.", about: "", choices: &[], figs: &[] },
        Setting { key: "f_max", does: "The highest pitch it looks for, in Hz.", about: "", choices: &[], figs: &[] },
        Setting { key: "thresh", does: "How periodic the sound must be to count as a note (lower: stricter, only clean tones; higher: accepts rougher sounds and makes more mistakes).", about: "", choices: &[], figs: &[] },
        Setting { key: "min_db", does: "Sounds quieter than this (dB below full scale) count as silence: no pitch, Gate low.", about: "", choices: &[], figs: &[] },
        Setting { key: "glide", does: "Smooths the Pitch output, in ms: it slides between notes instead of jumping (the Note output still jumps).", about: "", choices: &[], figs: &[] },
        Setting { key: "hold", does: "On: when the sound stops being a note (silence, a drum, a breath) the outputs keep the last pitch. Off: they drop.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "scale",
            does: "The scale the Note output snaps to: the pitch is moved to the nearest note of this scale.",
            about: "A **scale** is the set of notes a piece of music uses. Chromatic has all twelve notes of the octave; major and minor have seven; the pentatonic scales five (they never sound wrong); the blues scale six.",
            choices: &[
                ("Chromatic", "All twelve notes: the pitch goes to the nearest semitone."),
                ("Major", "Seven notes, steps 0 2 4 5 7 9 11 semitones above the root: bright, the do-re-mi scale."),
                ("Natural minor", "Seven notes, 0 2 3 5 7 8 10: darker, sadder."),
                ("Major pentatonic", "Five notes, 0 2 4 7 9: the major scale without its two half steps."),
                ("Minor pentatonic", "Five notes, 0 3 5 7 10: the rock and blues guitar scale."),
                ("Blues", "Six notes, 0 3 5 6 7 10: the minor pentatonic with the blue note (6) added."),
            ],
            figs: &[],
        },
        Setting {
            key: "root",
            does: "The scale's first note (its key): C major and G major use different notes. With Chromatic it changes nothing.",
            about: "",
            choices: &[
                ("C", "C."),
                ("C#", "C sharp (the same key as D flat)."),
                ("D", "D."),
                ("D#", "D sharp (E flat)."),
                ("E", "E."),
                ("F", "F."),
                ("F#", "F sharp (G flat)."),
                ("G", "G."),
                ("G#", "G sharp (A flat)."),
                ("A", "A."),
                ("A#", "A sharp (B flat)."),
                ("B", "B."),
            ],
            figs: &[],
        },
        Setting { key: "tuning", does: "The pitch of A4 the notes are measured from, in Hz (440 is the standard; some orchestras tune to 442, Baroque music to 415).", about: "", choices: &[], figs: &[] },
        Setting { key: "note_min", does: "A note must last this long (ms) to give a Note on pulse: shorter wobbles are ignored.", about: "", choices: &[], figs: &[] },
        Setting { key: "pulse", does: "How long each Note on pulse stays high, in ms.", about: "", choices: &[], figs: &[] },
        Setting { key: "out_min", does: "The output for the lowest pitch (Pitch, Note), in volts.", about: "", choices: &[], figs: &[] },
        Setting { key: "out_max", does: "The output for the highest pitch, in volts. In between the scale is logarithmic: every octave is the same step.", about: "", choices: &[], figs: &[] },
    ],
    also: &[LISTEN],
    jacks: &[
        ("in", "The sound (or, with Cable voltage, the signal itself)."),
        ("in_r", "With Cable voltage: a second channel."),
        ("pitch", "The pitch from Lowest to Highest, on a log scale onto Output min…max (Glide smooths it)."),
        ("note", "The same, snapped to the nearest note of the scale."),
        ("class", "The note's name, whatever the octave: C = 0, C# = 1/12 … B = 11/12. Patch it into a hue and each note has its colour."),
        ("hz", "The frequency ÷ 1000, in volts (0.44 V is 440 Hz)."),
        ("conf", "How sure it is, 0 to 1."),
        ("gate", "High while a note is heard (periodic enough and above the silence level)."),
        ("note_on", "A pulse at each new note."),
        ("level", "The sound's level."),
    ],
    outro: &[],
};

// ---------------------------------------------------------------------------
// Shaper
// ---------------------------------------------------------------------------

pub static SHAPER: Page = Page {
    tagline: "Bends a signal through a function: inverts it, folds it, posterises it into steps, cuts it at a threshold, curves it with a gamma.",
    intro: &[Section {
        id: "overview",
        head: "What it does",
        body: &[
            B::P("A **transfer function** maps every input level to an output level. Here the input is first scaled and shifted (x = In × Input gain + Input offset), then sent through the chosen function, then scaled and shifted again (out = Output gain × f(x) + Output offset). On a ramp, the function's shape appears directly on the screen; on a picture it changes its tones (posterise, solarise-like folds, contrast curves)."),
            B::Fig(Fig::Plot(&SHAPER_ALL), "The ten functions for x from −0.5 to 1.5, at the Amount set now."),
            B::Fig(Fig::Plot(&SHAPER_NOW), "The module now, input to output, with all its settings."),
        ],
    }],
    groups: &[],
    settings: &[
        Setting {
            key: "func",
            does: "The function. Amount sets the one parameter some of them have.",
            about: "",
            choices: &[
                ("Linear", "f(x) = x: nothing but the gains and offsets."),
                ("Invert (1 − x)", "A negative: black becomes white."),
                ("Rectify |x|", "Negative values turned positive: a signal centred on 0 V becomes all positive, twice the frequency."),
                ("Wavefolder", "The signal folded back down each time it reaches 1 and back up at 0: a ramp becomes a triangle wave, more folds with more Amount (1 to 8 times)."),
                ("Quantise (posterise)", "Steps instead of a smooth range: 2 levels at Amount 0, up to 32 at 1. A gradient becomes bands; a picture, a poster."),
                ("Threshold", "1 above Amount, 0 below: a hard black-and-white cut."),
                ("Clip 0…1", "Values kept between 0 and 1; anything beyond is flattened."),
                ("Sine shaper", "Through a cosine curve: a ramp becomes smooth waves, more of them with more Amount."),
                ("Gamma", "A power curve: Amount below 0.5 lifts the dark parts (x^0.25 at 0), above 0.5 darkens them (x^4 at 1); 0.5 changes nothing."),
                ("Wrap (fract)", "Only the part after the decimal point: values climb from 0 to 1, then start again from 0 (a ramp repeated)."),
            ],
            figs: &[],
        },
        Setting { key: "gain", does: "Multiplies the input before the function (negative inverts it). With Wavefolder or Wrap, more gain means more folds or repeats.", about: "", choices: &[], figs: &[] },
        Setting { key: "off", does: "Added to the input before the function: moves where the function's features fall.", about: "", choices: &[], figs: &[] },
        Setting { key: "amount", does: "The function's own setting: fold depth (Wavefolder), number of steps (Quantise), the cut level (Threshold), the number of waves (Sine), the curve (Gamma). Ignored by the others.", about: "", choices: &[], figs: &[] },
        Setting { key: "post", does: "Multiplies the result.", about: "", choices: &[], figs: &[] },
        Setting { key: "ooff", does: "Added to the result.", about: "", choices: &[], figs: &[] },
    ],
    also: &[],
    jacks: &[("in", "The signal to shape."), ("out", "Output gain × f(Input gain × In + Input offset) + Output offset.")],
    outro: &[],
};

/// `process.rs` `shape_fn`.
fn shape_fn(f: usize, x: f32, amt: f32) -> f32 {
    match f {
        1 => 1.0 - x,
        2 => x.abs(),
        3 => {
            let z = x * (1.0 + amt * 7.0) * 0.5;
            1.0 - ((z - z.floor()) * 2.0 - 1.0).abs()
        }
        4 => {
            let steps = 2.0 + (amt * 30.0).round();
            (x * steps).floor() / (steps - 1.0)
        }
        5 => (x > amt) as u8 as f32,
        6 => x.clamp(0.0, 1.0),
        7 => 0.5 - 0.5 * (std::f32::consts::PI * x * (1.0 + amt * 7.0)).cos(),
        8 => x.max(0.0).powf(2f32.powf((amt - 0.5) * 4.0)),
        9 => x - x.floor(),
        _ => x,
    }
}
macro_rules! shfn {
    ($name:ident, $k:expr) => {
        fn $name(x: f32, ps: &ParamSet) -> f32 {
            shape_fn($k, x, ps.get("amount"))
        }
    };
}
shfn!(sf0, 0);
shfn!(sf1, 1);
shfn!(sf2, 2);
shfn!(sf3, 3);
shfn!(sf4, 4);
shfn!(sf5, 5);
shfn!(sf6, 6);
shfn!(sf7, 7);
shfn!(sf8, 8);
shfn!(sf9, 9);
fn sf_now(x: f32, ps: &ParamSet) -> f32 {
    ps.get("post") * shape_fn(ps.idx("func"), x * ps.get("gain") + ps.get("off"), ps.get("amount")) + ps.get("ooff")
}

static SHAPER_ALL: Plot = Plot {
    curves: &[
        Curve { name: "Linear", f: sf0 },
        Curve { name: "Invert", f: sf1 },
        Curve { name: "Rectify", f: sf2 },
        Curve { name: "Wavefolder", f: sf3 },
        Curve { name: "Quantise", f: sf4 },
        Curve { name: "Threshold", f: sf5 },
        Curve { name: "Clip", f: sf6 },
        Curve { name: "Sine shaper", f: sf7 },
        Curve { name: "Gamma", f: sf8 },
        Curve { name: "Wrap", f: sf9 },
    ],
    x: (-0.5, 1.5),
    y: (-0.6, 1.6),
    log_x: false,
    x_name: "",
    y_name: "",
    x_marks: &[],
    y_marks: &[(0.0, ""), (1.0, "")],
    apart: true,
    stack: false,
    h: 64.0,
};

static SHAPER_NOW: Plot = Plot {
    curves: &[Curve { name: "Out", f: sf_now }],
    x: (-0.5, 1.5),
    y: (-0.6, 1.6),
    log_x: false,
    x_name: "In (V)",
    y_name: "Out (V)",
    x_marks: &[(0.0, "0"), (0.5, "0.5"), (1.0, "1")],
    y_marks: &[(0.0, "0"), (1.0, "1")],
    apart: false,
    stack: false,
    h: 120.0,
};

// ---------------------------------------------------------------------------
// Math
// ---------------------------------------------------------------------------

pub static MATH: Page = Page {
    tagline: "Combines two signals with a calculation: add, subtract, multiply, divide, compare, take the larger, the distance, the angle, a logic gate.",
    intro: &[Section {
        id: "overview",
        head: "What it does",
        body: &[
            B::P("Takes A (× Gain A) and B (× Gain B, or the B value knob when nothing is patched into B), applies the Operation, then scales and shifts the result: out = Output gain × (A op B) + Output offset. The second output is always the comparison A > B as a gate, whatever the operation."),
            B::P("Comparisons and logic give 0 or 1. Division or modulo by 0 gives 0. With the H and V ramps of the Sync / ramp generator as A and B, Hypot draws circles and Angle draws a sweep around the centre."),
        ],
    }],
    groups: &[],
    settings: &[
        Setting {
            key: "op",
            does: "The calculation.",
            about: "",
            choices: &[
                ("A + B", "The sum."),
                ("A − B", "The difference."),
                ("A × B", "The product: one signal sets the other's level (as a VCA)."),
                ("A ÷ B", "The quotient (0 where B is 0)."),
                ("Min", "The smaller of the two."),
                ("Max", "The larger of the two."),
                ("|A − B|", "How far apart they are, always positive."),
                ("Average", "(A + B) ÷ 2."),
                ("A mod B", "The remainder of A ÷ B: A wrapped into 0…B (repeats a ramp)."),
                ("A ^ B (power)", "A to the power B: curves a ramp."),
                ("A > B (gate)", "1 where A is above B, 0 elsewhere (with Hysteresis: a Schmitt trigger)."),
                ("A < B (gate)", "1 where A is below B."),
                ("Hypot √(A² + B²)", "The length of the vector (A, B): with two centred ramps, the distance from the centre (circles)."),
                ("Angle atan2(A, B) (turns)", "The angle of the vector (A, B) in turns: with two centred ramps, a sweep around the centre (a radar)."),
                ("A AND B (both > ½)", "1 where both are above 0.5."),
                ("A OR B", "1 where either is above 0.5."),
                ("A XOR B", "1 where exactly one is above 0.5: with two square-wave patterns, a checkerboard."),
            ],
            figs: &[],
        },
        Setting { key: "ga", does: "Multiplies A before the operation (negative inverts it).", about: "", choices: &[], figs: &[] },
        Setting { key: "gb", does: "Multiplies the B input before the operation.", about: "", choices: &[], figs: &[] },
        Setting { key: "b", does: "B's value when nothing is patched into B: a constant to add, compare against, divide by…", about: "", choices: &[], figs: &[] },
        Setting { key: "post", does: "Multiplies the result.", about: "", choices: &[], figs: &[] },
        Setting { key: "off", does: "Added to the result, in volts.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "hyst",
            does: "For the comparisons (and the A > B output): the gate goes high only when A rises above B + half this, and low only when it falls below B − half this. 0: a plain comparator.",
            about: "A comparator fed a noisy or slowly changing signal can chatter on and off many times as the signal hovers at the switching point. **Hysteresis** (a Schmitt trigger) gives it two switching points a little apart, so it switches once, cleanly.",
            choices: &[],
            figs: &[],
        },
    ],
    also: &[],
    jacks: &[("a", "The first operand."), ("b", "The second operand (unpatched: the B value)."), ("out", "The result."), ("gt", "A > B as a gate (0 or 1), with the hysteresis.")],
    outro: &[],
};

// ---------------------------------------------------------------------------
// Filter
// ---------------------------------------------------------------------------

pub static FILTER: Page = Page {
    tagline: "A resonant filter that runs along the scan line: low-pass softens and smears the picture sideways, high-pass and band-pass keep only its edges and outlines.",
    intro: &[Section {
        id: "overview",
        head: "What it does",
        body: &[
            B::P("A **filter** keeps some frequencies and removes others. On a video signal, frequency is detail across the line: slow changes are broad areas, fast changes are sharp edges and fine texture. So the **low-pass** output (keeps the slow) is a horizontally blurred picture; the **high-pass** output (keeps the fast) is only the edges, embossed; the **band-pass** output keeps a middle range: outlines of a certain thickness. **Resonance** boosts the frequencies near the cut-off, which on the screen rings: ghost copies of each edge trailing to the right."),
            B::Fig(Fig::Plot(&FILTER_PLOT), "The three outputs' response with the cut-off and resonance set now."),
            B::P("It is a state-variable filter (12 dB per octave), the classic synthesizer filter that gives all three outputs at once. It only works along the line (left to right): vertical detail is untouched."),
        ],
    }],
    groups: &[],
    settings: &[
        Setting { key: "fc", does: "The cut-off frequency, in Hz: below it the low-pass passes, above it the high-pass. On 525 lines 1 MHz is detail of about 53 cycles across the visible picture; 100 kHz is a heavy blur, 5 MHz almost nothing removed.", about: "", choices: &[], figs: &[] },
        Setting { key: "res", does: "Resonance: 0 is smooth; towards 0.99 the filter rings at the cut-off (ghosted edges), and the band-pass output grows strong and narrow.", about: "", choices: &[], figs: &[] },
        Setting { key: "edge", does: "The gain of the Edge output: the difference between each sample and the one before, × this. A crude edge detector (bright where the picture changes left to right).", about: "", choices: &[], figs: &[] },
    ],
    also: &[],
    jacks: &[
        ("in", "The signal."),
        ("lp", "Low-pass: the slow part (soft picture)."),
        ("bp", "Band-pass: frequencies around the cut-off (outlines); its peak grows with the resonance."),
        ("hp", "High-pass: the fast part (edges)."),
        ("edge", "Each sample minus the one before, × Edge gain."),
    ],
    outro: &[],
};

/// The state-variable filter's response (analog prototype, k = 2 − 2·res) in dB.
fn svf(f: f32, ps: &ParamSet, which: usize) -> f32 {
    let w = f / ps.get("fc").max(1.0);
    let k = 2.0 - 2.0 * ps.get("res").clamp(0.0, 0.995);
    let den = ((1.0 - w * w).powi(2) + (k * w).powi(2)).sqrt();
    let num = match which {
        0 => 1.0,
        1 => w,
        _ => w * w,
    };
    20.0 * (num / den).max(1e-6).log10()
}
fn svf_lp(f: f32, ps: &ParamSet) -> f32 {
    svf(f, ps, 0)
}
fn svf_bp(f: f32, ps: &ParamSet) -> f32 {
    svf(f, ps, 1)
}
fn svf_hp(f: f32, ps: &ParamSet) -> f32 {
    svf(f, ps, 2)
}

static FILTER_PLOT: Plot = Plot {
    curves: &[Curve { name: "Low-pass", f: svf_lp }, Curve { name: "Band-pass", f: svf_bp }, Curve { name: "High-pass", f: svf_hp }],
    x: (10_000.0, 7_000_000.0),
    y: (-40.0, 20.0),
    log_x: true,
    x_name: "Hz",
    y_name: "dB",
    x_marks: &[(100_000.0, "100k"), (1_000_000.0, "1M"), (3_580_000.0, "3.58M")],
    y_marks: &[(0.0, "0"), (-20.0, "−20"), (10.0, "10")],
    apart: false,
    stack: false,
    h: 130.0,
};

// ---------------------------------------------------------------------------
// Sample & hold
// ---------------------------------------------------------------------------

pub static SH: Page = Page {
    tagline: "Takes a sample of the signal and holds it: across the line for a block of samples (or until a clock), down the picture for a block of lines. Pixelation, mosaics, stepped modulation.",
    intro: &[Section {
        id: "overview",
        head: "What it does",
        body: &[
            B::P("A **sample and hold** grabs the input's value at a moment and keeps putting it out until the next grab. Across the line, grabbing every Width samples turns a smooth picture into blocks as wide as that; repeating each line for Height lines makes them tall too: a pixelated mosaic. With the clock input instead, each rising edge grabs a new value, so another signal (an oscillator, a beat) decides when."),
            B::Fig(Fig::Pics(&SH_PICS), "A soft circle (left) through the Sample & hold with the Width and Height set now (right), on the Grid."),
        ],
    }],
    groups: &[],
    settings: &[
        Setting { key: "hx", does: "With the Grid: a new sample every this many samples along the line (the active picture is about 750 samples wide on 525 lines, 920 on 625).", about: "", choices: &[], figs: &[] },
        Setting { key: "hy", does: "How many lines of each field repeat the first one's held values (1: no vertical hold). On the frame, with both fields woven, a block is twice this many rows.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "mode",
            does: "When a new sample is taken along the line.",
            about: "",
            choices: &[("Grid", "Every Width samples, counted from the start of the visible picture: regular blocks."), ("Clock input", "On each rising edge through +0.5 V at the Clock input.")],
            figs: &[],
        },
    ],
    also: &[],
    jacks: &[("in", "The signal to sample."), ("clock", "With Horizontal on Clock input: each rising edge takes a new sample."), ("out", "The held values.")],
    outro: &[],
};

fn sh_in(u: f32, v: f32) -> f32 {
    let (x, y) = ((u - 0.5) * 4.0 / 3.0, v - 0.5);
    (1.0 - ((x * x + y * y).sqrt() / 0.42)).clamp(0.0, 1.0)
}
fn sh_src(u: f32, v: f32, _: &ParamSet) -> [f32; 3] {
    grey(sh_in(u, v))
}
fn sh_out(u: f32, v: f32, ps: &ParamSet) -> [f32; 3] {
    let bx = ps.get("hx").max(1.0) / 750.0;
    let by = ps.get("hy").max(1.0) * 2.0 / 480.0;
    let (u0, v0) = ((u / bx).floor() * bx, (v / by).floor() * by);
    grey(sh_in(u0, v0))
}

static SH_PICS: Pics = Pics { pics: &[Pic { name: "In", f: sh_src, mark: None }, Pic { name: "Out", f: sh_out, mark: None }], w: 200.0, aspect: 4.0 / 3.0 };

// ---------------------------------------------------------------------------
// Graphical EQ
// ---------------------------------------------------------------------------

pub static EQ: Page = Page {
    tagline: "Five bands of audio-style equalisation on the video signal, drawn as a curve you can drag on the module's face, and applied where you choose: all of it, some lines, the picture or only the blanking.",
    intro: &[
        Section {
            id: "overview",
            head: "What it does",
            body: &[
                B::P("An **equaliser** turns some frequencies up and others down, as the tone controls of a stereo do. Here it works on the video signal, where frequency means detail across the line: boosting around 2 to 3 MHz sharpens the picture (as a TV's sharpness control does), cutting the highs softens it, a narrow notch at 3.58 MHz (4.43 on PAL) removes the colour subcarrier (black and white, with the dots gone), a bell near the subcarrier changes the colours' saturation, and the filters' phase turns their hue."),
                B::Fig(Fig::Plot(&EQ_TYPES), "The band types' responses (gain ±12 dB where they have one), against the frequency relative to the band's."),
                B::P("Like an analog equaliser it is **minimum phase**: whatever it boosts or cuts it also delays a little differently, so it shifts the hue near the subcarrier and tilts the sync and blanking levels when it cuts low frequencies. **Lines** and **Part of each line** choose where its output replaces the input (the filters themselves always run on the whole signal)."),
                B::P("The face shows the response curve, drawn from the same filter design the module runs; drag a band's point to set its frequency and gain."),
            ],
        },
        Section {
            id: "about",
            head: "Frequencies in a video signal",
            body: &[B::Terms(&[
                ("15.7 kHz (15.6 kHz on 625)", "The line rate: anything slower changes from line to line or from field to field (vertical shapes, overall brightness)."),
                ("Up to about 1 MHz", "Broad shapes across the line."),
                ("1 to 4 MHz", "Detail and sharpness: edges, text, texture."),
                ("3.58 MHz (4.43 MHz on PAL)", "The colour subcarrier: the colour information sits around it."),
            ])],
        },
    ],
    groups: &[("Band #", &[B::P("Each band: on or off, its type, its frequency, its gain (for bells and shelves), its width and, for the cuts, how steep they are.")])],
    settings: &[
        Setting {
            key: "apply",
            does: "Which lines the EQ acts on (elsewhere the signal passes unchanged).",
            about: "",
            choices: &[
                ("Everything", "Every line, the vertical interval included."),
                ("Picture lines (skip the vertical interval)", "Only the lines that carry picture; the vertical interval (sync, test and data lines) passes untouched."),
                ("Line range", "From First line to Last line."),
                ("Single line", "Only the First line."),
            ],
            figs: &[],
        },
        Setting {
            key: "part",
            does: "Which part of each chosen line.",
            about: "",
            choices: &[
                ("Whole line (sync, burst…)", "All of it."),
                ("Active picture only", "Only the visible picture: sync and burst are kept clean."),
                ("Blanking only (sync, burst)", "Only the blanking: equalise the sync pulses and the burst and leave the picture."),
            ],
            figs: &[],
        },
        Setting { key: "line_a", does: "With Line range: the first line; with Single line: the line.", about: "", choices: &[], figs: &[] },
        Setting { key: "line_b", does: "With Line range: the last line.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "count",
            does: "How the line numbers count.",
            about: "",
            choices: &[("Frame (1–525 / 625)", "The frame's lines, both fields one after the other (the second field starts at line 264 on 525, 314 on 625)."), ("Per field (both fields)", "Lines counted within each field: the range applies to the same picture lines in both fields.")],
            figs: &[],
        },
        Setting { key: "edge", does: "How gradually the EQ's output takes over at the borders of the area it acts on, in ns: a hard switch makes a visible edge; a softer one blends.", about: "", choices: &[], figs: &[] },
        Setting { key: "mix", does: "How much of the equalised signal is used: 0 % the input unchanged, 100 % the full EQ.", about: "", choices: &[], figs: &[] },
        Setting { key: "out", does: "A gain on the result inside the area it acts on, in dB.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "size",
            does: "The size of the curve display on the module's face.",
            about: "",
            choices: &[("Small", "300 × 150 points."), ("Medium", "420 × 220 points."), ("Large", "640 × 340 points."), ("Huge", "900 × 480 points: for fine dragging.")],
            figs: &[],
        },
        Setting {
            key: "range",
            does: "The display's vertical range, from its centre line (0 dB) to its top and bottom. It changes only the drawing.",
            about: "",
            choices: &[("±6 dB", "For gentle corrections."), ("±12 dB", "The usual range of an audio EQ."), ("±24 dB", "Strong boosts and cuts."), ("±48 dB", "To see deep cuts and notches.")],
            figs: &[],
        },
        Setting { key: "view_lo", does: "The lowest frequency the display shows (it runs up to 9 MHz).", about: "", choices: &[], figs: &[] },
        Setting {
            key: "analyzer",
            does: "A spectrum drawn behind the curve on the face: where the signal has its energy, to see what to boost or cut.",
            about: "",
            choices: &[("Off", "No spectrum (saves the work)."), ("Input", "The signal going in."), ("Output", "The signal after the EQ."), ("Input + output", "Both, to compare before and after.")],
            figs: &[],
        },
        Setting { key: "b#_on", does: "Turns this band on or off.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "b#_type",
            does: "What the band does.",
            about: "",
            choices: &[
                ("Bell (peak)", "Boosts or cuts a range around the frequency (Gain, Width)."),
                ("Low shelf", "Boosts or cuts everything below the frequency."),
                ("High shelf", "Boosts or cuts everything above the frequency."),
                ("Low cut (high-pass)", "Removes everything below the frequency (Slope)."),
                ("High cut (low-pass)", "Removes everything above the frequency (Slope)."),
                ("Notch", "Removes a narrow range at the frequency."),
                ("Band pass", "Keeps only a range around the frequency."),
                ("All-pass (phase)", "Changes no levels, only the delay of frequencies near the band's: a phase shift (on a video signal, a hue shift near the subcarrier and smeared edges)."),
            ],
            figs: &[],
        },
        Setting { key: "b#_f", does: "The band's frequency, from 10 Hz to 9 MHz.", about: "", choices: &[], figs: &[] },
        Setting { key: "b#_g", does: "For bells and shelves: how much it boosts (positive) or cuts (negative), in dB. +6 dB doubles the level.", about: "", choices: &[], figs: &[] },
        Setting { key: "b#_q", does: "How narrow the band is (Q): 0.7 is broad, 10 a narrow peak or notch. For the cuts, a higher Q gives a resonant bump at the frequency.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "b#_slope",
            does: "For the low and high cuts: how steeply they cut beyond the frequency.",
            about: "",
            choices: &[
                ("6 dB/oct", "One pole: gentle; each octave further, half the amplitude. Width (Q) does nothing."),
                ("12 dB/oct", "Two poles: a quarter of the amplitude per octave. Width (Q) above 0.707 adds a resonant bump at the corner."),
                ("24 dB/oct", "Four poles: a sixteenth per octave."),
                ("48 dB/oct", "Eight poles: almost a wall."),
            ],
            figs: &[],
        },
    ],
    also: &[],
    jacks: &[("in", "The signal (composite, a picture, anything)."), ("out", "The equalised signal.")],
    outro: &[],
};

/// |H(jw)| in dB of the RBJ-type analog prototypes at relative frequency w (gain g dB, Q q).
fn eq_mag(kind: usize, w: f32, g: f32, q: f32) -> f32 {
    let a = 10f32.powf(g / 40.0);
    let (wr, wi) = (0.0f32, w); // s = jw
    let s2 = (-(wi * wi), 0.0f32);
    let mul = |a: (f32, f32), b: (f32, f32)| (a.0 * b.0 - a.1 * b.1, a.0 * b.1 + a.1 * b.0);
    let add = |a: (f32, f32), b: (f32, f32)| (a.0 + b.0, a.1 + b.1);
    let sc = |k: f32, a: (f32, f32)| (k * a.0, k * a.1);
    let s = (wr, wi);
    let one = (1.0f32, 0.0f32);
    let (num, den) = match kind {
        0 => (add(add(s2, sc(a / q, s)), one), add(add(s2, sc(1.0 / (a * q), s)), one)),
        1 => (sc(a, add(add(s2, sc(a.sqrt() / q, s)), (a, 0.0))), add(add(sc(a, s2), sc(a.sqrt() / q, s)), one)),
        2 => (sc(a, add(add(sc(a, s2), sc(a.sqrt() / q, s)), one)), add(add(s2, sc(a.sqrt() / q, s)), (a, 0.0))),
        3 => (s2, add(add(s2, sc(1.0 / q, s)), one)),
        4 => (one, add(add(s2, sc(1.0 / q, s)), one)),
        5 => (add(s2, one), add(add(s2, sc(1.0 / q, s)), one)),
        6 => (sc(1.0 / q, s), add(add(s2, sc(1.0 / q, s)), one)),
        _ => (one, one),
    };
    let _ = mul;
    let m = (num.0 * num.0 + num.1 * num.1).sqrt() / (den.0 * den.0 + den.1 * den.1).sqrt().max(1e-9);
    20.0 * m.max(1e-6).log10()
}
macro_rules! eqf {
    ($name:ident, $k:expr, $g:expr, $q:expr) => {
        fn $name(w: f32, _: &ParamSet) -> f32 {
            eq_mag($k, w, $g, $q)
        }
    };
}
eqf!(eq_bell, 0, 12.0, 1.0);
eqf!(eq_bell_cut, 0, -12.0, 1.0);
eqf!(eq_ls, 1, 12.0, 0.707);
eqf!(eq_hs, 2, 12.0, 0.707);
eqf!(eq_lc, 3, 0.0, 0.707);
eqf!(eq_hc, 4, 0.0, 0.707);
eqf!(eq_notch, 5, 0.0, 2.0);
eqf!(eq_bp, 6, 0.0, 1.0);
eqf!(eq_ap, 7, 0.0, 1.0);

static EQ_TYPES: Plot = Plot {
    curves: &[
        Curve { name: "Bell +12", f: eq_bell },
        Curve { name: "Bell −12", f: eq_bell_cut },
        Curve { name: "Low shelf", f: eq_ls },
        Curve { name: "High shelf", f: eq_hs },
        Curve { name: "Low cut", f: eq_lc },
        Curve { name: "High cut", f: eq_hc },
        Curve { name: "Notch", f: eq_notch },
        Curve { name: "Band pass", f: eq_bp },
        Curve { name: "All-pass", f: eq_ap },
    ],
    x: (0.05, 20.0),
    y: (-30.0, 15.0),
    log_x: true,
    x_name: "",
    y_name: "",
    x_marks: &[],
    y_marks: &[(0.0, "")],
    apart: true,
    stack: false,
    h: 60.0,
};

// ---------------------------------------------------------------------------
// Sampler
// ---------------------------------------------------------------------------

pub static SAMPLER: Page = Page {
    tagline: "Cuts a piece out of the signal (a stretch of microseconds on a range of lines) and pastes it somewhere else in the frame, once or in repeated copies.",
    intro: &[Section {
        id: "overview",
        head: "What it does",
        body: &[
            B::P("Every frame, the Sampler copies a rectangle of the signal: **Source lines** lines starting at **Source first line**, and on each of them **Length** µs starting **Source start** µs after the line's sync edge (0H). It pastes that rectangle at **Destination first line** / **Destination start**, as many times down and across as asked. Because it works on the signal itself, it can move anything: a piece of the picture, part of a sync pulse, the colour burst, a data line."),
            B::P("A line lasts 63.6 µs (64 on 625 lines), of which the visible picture is roughly from 9.4 to 62 µs (10.4 to 62.3 on 625). Lines are numbered as in the frame (the second field of 525 lines starts at line 264, of 625 at 314)."),
        ],
    }],
    groups: &[],
    settings: &[
        Setting { key: "l0", does: "The first line the piece is cut from.", about: "", choices: &[], figs: &[] },
        Setting { key: "nl", does: "How many lines the piece spans.", about: "", choices: &[], figs: &[] },
        Setting { key: "t0", does: "Where on each line the piece starts, in µs after the line's sync edge (0H).", about: "", choices: &[], figs: &[] },
        Setting { key: "len", does: "How long the piece is on each line, in µs. A piece running past the line's end carries on into the next line.", about: "", choices: &[], figs: &[] },
        Setting { key: "dl", does: "The first line the piece is pasted onto.", about: "", choices: &[], figs: &[] },
        Setting { key: "dt", does: "Where on each line it is pasted, in µs after 0H.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "mode",
            does: "How the piece goes in.",
            about: "",
            choices: &[
                ("Replace", "It takes the place of what was there."),
                ("Mix", "Blended with what was there by Amount."),
                ("Add", "Added to what was there."),
                ("Swap", "The two places exchange: the piece goes to the destination and the destination's content to the source."),
            ],
            figs: &[],
        },
        Setting { key: "amt", does: "With Mix: how much of the piece (1 all of it, 0.5 half and half).", about: "", choices: &[], figs: &[] },
        Setting { key: "rv", does: "How many copies are pasted down, one under the other.", about: "", choices: &[], figs: &[] },
        Setting { key: "rh", does: "How many copies are pasted across, side by side.", about: "", choices: &[], figs: &[] },
        Setting { key: "edge", does: "Fades each pasted stretch in and out over this many µs, so its ends do not make hard jumps.", about: "", choices: &[], figs: &[] },
        Setting { key: "hold", does: "On: the piece captured last is kept and pasted every frame (a frozen piece); a rising edge at Trigger captures a new one. Off: a fresh piece every frame.", about: "", choices: &[], figs: &[] },
    ],
    also: &[],
    jacks: &[
        ("in", "The signal to cut from and paste into (composite or any signal)."),
        ("trig", "With Hold: a rising edge captures a new piece."),
        ("out", "The signal with the pieces pasted."),
        ("sample", "The pasted pieces alone (0 V elsewhere)."),
    ],
    outro: &[],
};

// ---------------------------------------------------------------------------
// Slew limiter
// ---------------------------------------------------------------------------

pub static SLEW: Page = Page {
    tagline: "Slows a signal's changes down: it can only rise and fall so fast. Sharp edges become ramps, with separate speeds up and down.",
    intro: &[Section {
        id: "overview",
        head: "What it does",
        body: &[
            B::P("The output follows the input, but no faster than Rise and Fall allow. On a picture, a white object on black gets a ramp on its left edge as long as Rise and a ramp on its right edge as long as Fall: set them apart and it streaks one way and falls off sharply the other. On a control signal, it turns steps into glides (portamento)."),
            B::Fig(Fig::Plot(&SLEW_PLOT), "A pulse (grey) through the slew limiter with a quick rise and a slow fall: linear (straight ramps) and exponential (curves)."),
        ],
    }],
    groups: &[],
    settings: &[
        Setting { key: "rise", does: "How long the output takes to rise by 1 V (Linear) or its time constant (Exponential), from 0.1 µs to 10 s. On a line, 1 µs is about 1/50 of the picture's width.", about: "", choices: &[], figs: &[] },
        Setting { key: "fall", does: "The same for falling.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "shape",
            does: "How it moves towards the input.",
            about: "",
            choices: &[("Linear (s / V)", "At a constant speed (a capacitor charged by a constant current): straight ramps."), ("Exponential (RC)", "Fast at first, slowing as it gets close (a capacitor charged through a resistor): soft curves.")],
            figs: &[],
        },
    ],
    also: &[],
    jacks: &[
        ("in", "The signal."),
        ("out", "The slowed signal (it stops at ±4 V)."),
        ("rising", "1 while the output is moving up (the input more than 1 mV above it)."),
        ("falling", "1 while the output is moving down."),
    ],
    outro: &[],
};

fn slew_in(t: f32, _: &ParamSet) -> f32 {
    ((0.1..0.45).contains(&t)) as u8 as f32
}
fn slew_lin(t: f32, _: &ParamSet) -> f32 {
    let (r, f) = (0.05, 0.3);
    if t < 0.1 {
        0.0
    } else if t < 0.45 {
        ((t - 0.1) / r).min(1.0)
    } else {
        let top = ((0.45 - 0.1) / r).min(1.0);
        (top - (t - 0.45) / f).max(0.0)
    }
}
fn slew_exp(t: f32, _: &ParamSet) -> f32 {
    let (r, f) = (0.05 / 3.0, 0.3 / 3.0);
    if t < 0.1 {
        0.0
    } else if t < 0.45 {
        1.0 - (-(t - 0.1) / r).exp()
    } else {
        let top = 1.0 - (-(0.45 - 0.1) / r).exp();
        top * (-(t - 0.45) / f).exp()
    }
}

static SLEW_PLOT: Plot = Plot {
    curves: &[Curve { name: "In", f: slew_in }, Curve { name: "Linear", f: slew_lin }, Curve { name: "Exponential", f: slew_exp }],
    x: (0.0, 1.0),
    y: (-0.1, 1.15),
    log_x: false,
    x_name: "time",
    y_name: "",
    x_marks: &[],
    y_marks: &[(0.0, "0"), (1.0, "1")],
    apart: false,
    stack: false,
    h: 100.0,
};

// ---------------------------------------------------------------------------
// Differentiator / integrator
// ---------------------------------------------------------------------------

pub static DIFFINT: Page = Page {
    tagline: "Two op-amp circuits: the differentiator turns edges into outline pulses, the integrator adds a signal up over time into ramps and glows.",
    intro: &[Section {
        id: "overview",
        head: "What it does",
        body: &[
            B::P("The **differentiator** (d/dt) gives how fast the input is changing: nothing on flat areas, a spike at every edge, positive on a rise and negative on a fall. On a picture it draws outlines, as the differentiator of Dan Sandin's Image Processor did. The **integrator** (∫) adds the input up over time: a constant becomes a ramp, brightness accumulates across the line, a pulse becomes a step."),
            B::Fig(Fig::Plot(&DIFFINT_PLOT), "A bar (grey) through the differentiator (spikes at its edges) and the integrator (a ramp while it is high)."),
            B::P("Both behave like real circuits: the outputs stop at the ±4 V rails, a steep edge saturates the differentiator into a flat-topped pulse while its capacitor catches up, and an integrator stuck at a rail stays there until the charge it took on runs out."),
        ],
    }],
    groups: &[],
    settings: &[
        Setting { key: "dtime", does: "The differentiator's time constant: its output is the rate of change × this. Larger values give stronger outlines (and saturate sooner).", about: "", choices: &[], figs: &[] },
        Setting { key: "dbw", does: "The frequency above which the differentiator's gain stops rising (the series resistor a real one needs): lower values give softer, wider outlines and less noise.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "rect",
            does: "Folds the differentiator's output.",
            about: "",
            choices: &[("Off", "Positive spikes on rising edges, negative on falling ones."), ("Full wave", "Both made positive: every edge bright."), ("Positive", "Only the rising edges."), ("Negative", "Only the falling edges (made positive).")],
            figs: &[],
        },
        Setting { key: "itime", does: "The integrator's time constant: 1 V held for this long adds 1 V to the output. Short values make steep ramps.", about: "", choices: &[], figs: &[] },
        Setting { key: "leak", does: "How slowly the integrator loses its charge: a long leak keeps what it has added up; a short one lets it sag back towards 0 (a low-pass filter).", about: "", choices: &[], figs: &[] },
        Setting {
            key: "ireset",
            does: "When the integrator is held at 0.",
            about: "",
            choices: &[
                ("Off", "Never: it keeps adding up (until a rail or the leak stops it)."),
                ("Each line (blanking)", "In every line's blanking: each line starts from 0 at the picture's left edge, so a constant makes a ramp across every line."),
                ("Each field (vertical blanking)", "In the vertical blanking: it adds up down the whole field."),
                ("Reset input", "While the Reset input is above 0.5 V."),
            ],
            figs: &[],
        },
        Setting { key: "bias", does: "A voltage added to the integrator's input: with nothing patched, a bias alone makes clean ramps.", about: "", choices: &[], figs: &[] },
    ],
    also: &[],
    jacks: &[("in", "The signal."), ("reset", "With ∫ reset on Reset input: holds the integrator at 0 while above 0.5 V."), ("diff", "The differentiator's output."), ("int", "The integrator's output.")],
    outro: &[],
};

fn di_in(t: f32, _: &ParamSet) -> f32 {
    ((0.2..0.55).contains(&t)) as u8 as f32
}
fn di_d(t: f32, _: &ParamSet) -> f32 {
    let k = 0.015;
    0.9 * ((-(t - 0.2) / k).exp() * (t >= 0.2) as u8 as f32 - (-(t - 0.55) / k).exp() * (t >= 0.55) as u8 as f32)
}
fn di_i(t: f32, _: &ParamSet) -> f32 {
    ((t.clamp(0.2, 0.55) - 0.2) * 2.6).min(1.1)
}

static DIFFINT_PLOT: Plot = Plot {
    curves: &[Curve { name: "In", f: di_in }, Curve { name: "d/dt", f: di_d }, Curve { name: "∫", f: di_i }],
    x: (0.0, 1.0),
    y: (-1.0, 1.2),
    log_x: false,
    x_name: "time",
    y_name: "",
    x_marks: &[],
    y_marks: &[(0.0, "0")],
    apart: false,
    stack: false,
    h: 110.0,
};

// ---------------------------------------------------------------------------
// Divider / logic
// ---------------------------------------------------------------------------

pub static LOGIC: Page = Page {
    tagline: "Two clock dividers and a logic gate, as digital counter and gate chips: slows clocks down by N and combines them into bars, stripes and checkerboards.",
    intro: &[Section {
        id: "overview",
        head: "What it does",
        body: &[
            B::P("A **divider** counts clock pulses and gives one output cycle for every N of them: from an oscillator's square it makes a slower square; from H sync, a signal that changes every N lines. The **gate** combines the two divided signals with a logic operation (AND, OR, XOR…): an oscillator divided along the line and H sync divided down the picture, XORed, make a checkerboard that stands still."),
            B::Fig(Fig::Plot(&LOGIC_PLOT), "A clock, divided by 4 as a square (high for the last half of every 4 clocks) and as a pulse (one clock in every 4)."),
        ],
    }],
    groups: &[],
    settings: &[
        Setting { key: "na", does: "Divider A's N: one output cycle per N clocks at Clock A (1: the clock itself).", about: "", choices: &[], figs: &[] },
        Setting { key: "nb", does: "Divider B's N.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "mode",
            does: "The dividers' output shape.",
            about: "",
            choices: &[("Square (÷ N)", "High for the last half of every N clocks, as a binary counter's output (an even square for N = 2, 4, 8…)."), ("Pulse (1 of N)", "High for one whole clock period in every N, as a decade counter's decoded output.")],
            figs: &[],
        },
        Setting {
            key: "op",
            does: "How the gate combines A and B.",
            about: "",
            choices: &[
                ("AND", "High where both are high."),
                ("OR", "High where either is high."),
                ("XOR", "High where exactly one is high: a checkerboard from bars and stripes."),
                ("NAND", "The opposite of AND."),
                ("NOR", "The opposite of OR."),
                ("XNOR", "The opposite of XOR: high where they agree."),
            ],
            figs: &[],
        },
        Setting { key: "thr", does: "The level the clocks and resets must cross (Schmitt inputs, ± 0.05 V). 0.5 V suits gates; for sync pulses below black, about −0.15 V.", about: "", choices: &[], figs: &[] },
    ],
    also: &[],
    jacks: &[
        ("clka", "Clock A: each rising edge counts."),
        ("clkb", "Clock B (unpatched: Clock A)."),
        ("reseta", "Holds counter A at 0 while high (H sync here makes A's bars start at the same place every line)."),
        ("resetb", "Holds counter B at 0 while high (unpatched: Reset A)."),
        ("a", "Clock A divided by A ÷ (0 or 1 V)."),
        ("b", "Clock B divided by B ÷."),
        ("gate", "A and B through the gate."),
    ],
    outro: &[],
};

fn lg_clk(t: f32, _: &ParamSet) -> f32 {
    ((t * 16.0).fract() < 0.5) as u8 as f32
}
fn lg_sq(t: f32, _: &ParamSet) -> f32 {
    let c = (t * 16.0).floor() as i32 % 4;
    (c >= 2) as u8 as f32
}
fn lg_pulse(t: f32, _: &ParamSet) -> f32 {
    let c = (t * 16.0).floor() as i32 % 4;
    (c == 0) as u8 as f32
}

static LOGIC_PLOT: Plot = Plot {
    curves: &[Curve { name: "Clock", f: lg_clk }, Curve { name: "÷ 4, Square", f: lg_sq }, Curve { name: "÷ 4, Pulse", f: lg_pulse }],
    x: (0.0, 1.0),
    y: (-0.2, 1.2),
    log_x: false,
    x_name: "",
    y_name: "",
    x_marks: &[],
    y_marks: &[(0.0, "0"), (1.0, "1")],
    apart: true,
    stack: true,
    h: 36.0,
};

// ---------------------------------------------------------------------------
// Frequency shifter
// ---------------------------------------------------------------------------

pub static FSHIFT: Page = Page {
    tagline: "Moves every frequency in a signal up or down by the same number of hertz, as the Bode frequency shifter: not a pitch shift, so harmonics stop being harmonic.",
    intro: &[Section {
        id: "overview",
        head: "What it does",
        body: &[
            B::P("A pitch shifter multiplies every frequency (an octave up doubles them all). A **frequency shifter** adds the same amount to every frequency: shift a sound by 100 Hz and its 200, 400 and 600 Hz partials become 300, 500 and 700 Hz, which no longer belong to one note: bells, clangs, barber-pole effects. It does this by splitting the signal into two copies 90° apart and multiplying them by a pair of oscillators (single-sideband modulation)."),
            B::P("On video, a few Hz turn the whole signal slowly through its quadrature (upright, then inverted a quarter turn later). A TV's colour loop follows the burst a few hundred Hz away; beyond that its colour killer takes the colour off. Shifts of MHz move the colour into the brightness and the brightness into colour. The 90° network delays each frequency differently, so the waveform (sync pulses included) comes out smeared at any shift: restore sync downstream."),
        ],
    }],
    groups: &[],
    settings: &[
        Setting { key: "shift", does: "How far every frequency is moved, in Hz (logarithmic knob, 0.1 Hz to 8 MHz). It stops at 0.45 of the sample rate (6.4 MHz on 525 lines, 8 MHz on 625).", about: "", choices: &[], figs: &[] },
        Setting { key: "fine", does: "Added to the shift, in Hz (±5 kHz, linear): takes the total through zero (a negative total swaps the Up and Down outputs), as the Bode's linear mode.", about: "", choices: &[], figs: &[] },
    ],
    also: &[],
    jacks: &[
        ("in", "The signal (AC-coupled at 5 Hz: its steady level is removed)."),
        ("up", "Every frequency moved up by the shift (what would pass half the sample rate is filtered first)."),
        ("down", "Every frequency moved down (frequencies below the shift reflect back up through 0 Hz)."),
    ],
    outro: &[],
};

// ---------------------------------------------------------------------------
// Phaser
// ---------------------------------------------------------------------------

/// Shared: the audio effects' time base (`fx.rs`).
pub static FX_TIME: &[Setting] = &[
    Setting {
        key: "timebase",
        does: "How the effect's times relate to a wire's samples.",
        about: "A video wire carries about 14.3 million samples a second (17.75 million on 625 lines); sound runs at 44 100 or 48 000. Treating the wire's samples **as audio** applies the effect as an audio editor would to raw picture data (a databend): every time in the effect becomes about 325 times shorter in real time (400 on 625), so a sweep that takes seconds on sound sweeps across a few lines. **Real time** keeps the times as they are on the wire: a 5 ms delay is 5 ms of picture, 78 lines.",
        choices: &[
            ("As audio (databend)", "The wires' samples taken as audio samples at the Audio rate. Right for pictures and composite (the classic databent look); wrong for an audio wire (an Audio source's L / R), where everything would run hundreds of times too fast: choose Real time for those."),
            ("Real time", "The wires processed at their own rate, with the effect's real times."),
        ],
        figs: &[],
    },
    Setting { key: "arate", does: "With As audio: the sample rate the wires' samples are taken as (44 100 Hz by default). Lower rates stretch the effect's times over more of the picture.", about: "", choices: &[], figs: &[] },
    Setting { key: "sound", does: "On: the programme sound riding with In 1 (the file's or the desktop's sound) goes through the effect too, always in real time. Off: the sound passes untouched.", about: "", choices: &[], figs: &[] },
];

pub static PHASER: Page = Page {
    tagline: "The MXR Phase 90 guitar pedal, for video and sound: a swirling, sweeping notch effect made by all-pass filters.",
    intro: &[Section {
        id: "overview",
        head: "What it does",
        body: &[
            B::P("A **phaser** delays a copy of the signal through a chain of all-pass filters (they change no levels, only how much each frequency is delayed) and mixes it 50 / 50 with the original. Where the copy comes out of step with the original by half a cycle, the two cancel: notches in the spectrum. A slow triangle wave sweeps the filters, so the notches move up and down: the swooshing of 1970s guitar records. With 4 stages (the Phase 90) there are two notches."),
            B::Fig(Fig::Plot(&PHASER_PLOT), "The response at the two ends of the sweep (Sweep from, Sweep to) with the stages set now (no feedback)."),
            B::P("It works on up to three signals at once (a composite, S-Video's Y and C, R / G / B…), each through its own copy with the same knobs and the same sweep, and on the programme sound."),
        ],
    }],
    groups: &[],
    settings: &[
        Setting { key: "speed", does: "How fast the sweep goes up and down, in cycles per second.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "stages",
            does: "How many all-pass stages: every two stages make one notch.",
            about: "",
            choices: &[
                ("4 (Phase 90)", "Two notches: the MXR Phase 90's sound."),
                ("2 (Phase 45)", "One notch: the subtler Phase 45."),
                ("6", "Three notches."),
                ("8", "Four notches: a deeper swirl."),
                ("12", "Six notches: dense and watery."),
            ],
            figs: &[],
        },
        Setting { key: "feedback", does: "The last stage's output fed back to the first stage's input (the later \"Block logo\" Phase 90's resistor R28): the notches sharpen and the peaks between them ring. 0 is the original \"Script logo\" pedal.", about: "", choices: &[], figs: &[] },
        Setting { key: "sweep_lo", does: "The stages' corner frequency at the bottom of the sweep, in Hz (141 Hz: the pedal's 24 kΩ alone).", about: "", choices: &[], figs: &[] },
        Setting { key: "sweep_hi", does: "The corner frequency at the top of the sweep, in Hz.", about: "", choices: &[], figs: &[] },
        Setting { key: "mix", does: "The share of the phased copy in the output: 0.5 is the pedal's 50 / 50 (deepest notches); 0 the dry signal only.", about: "", choices: &[], figs: &[] },
    ],
    also: &[FX_TIME],
    jacks: &[
        ("in:ch1", "A signal to phase; the programme sound riding with it is phased too (On sound)."),
        ("in:ch#", "Another signal to phase, through its own copy with the same settings and the same sweep."),
        ("out:ch#", "That input phased."),
    ],
    outro: &[],
};

/// The phaser's magnitude (dB) at f: N first-order all-passes at corner fc, mixed 50 / 50.
fn phaser_mag(f: f32, fc: f32, n: usize) -> f32 {
    let x = f / fc.max(1.0);
    // each stage: phase −2·atan(x)
    let ph = -2.0 * x.atan() * n as f32;
    let (re, im) = (1.0 + ph.cos(), ph.sin());
    20.0 * (0.5 * (re * re + im * im).sqrt()).max(1e-4).log10()
}
fn stages_of(ps: &ParamSet) -> usize {
    [4, 2, 6, 8, 12][ps.idx("stages").min(4)]
}
fn ph_lo(f: f32, ps: &ParamSet) -> f32 {
    phaser_mag(f, ps.get("sweep_lo"), stages_of(ps))
}
fn ph_hi(f: f32, ps: &ParamSet) -> f32 {
    phaser_mag(f, ps.get("sweep_hi"), stages_of(ps))
}

static PHASER_PLOT: Plot = Plot {
    curves: &[Curve { name: "Sweep from", f: ph_lo }, Curve { name: "Sweep to", f: ph_hi }],
    x: (20.0, 20000.0),
    y: (-30.0, 3.0),
    log_x: true,
    x_name: "Hz (as audio)",
    y_name: "dB",
    x_marks: &[(100.0, "100"), (1000.0, "1k"), (10000.0, "10k")],
    y_marks: &[(0.0, "0"), (-12.0, "−12"), (-24.0, "−24")],
    apart: false,
    stack: false,
    h: 110.0,
};
