//! (v0.8.163) The studio devices' help pages: Time-base corrector, Vision mixer / keyer. Written
//! from their stages (`ntsc_stages`: `tbc.rs`, `switcher.rs`) and README *Time-base corrector*,
//! *Vision mixer*.

use super::figs::fingerprint;
use super::{Chain, Curve, Fig, Page, Pic, Pics, Plot, Section, Setting, B};
use ntsc_core::stage::ParamSet;
use ntsc_core::stages::switcher::WipeFig;
use std::cell::RefCell;

// ---------------------------------------------------------------------------
// Pictures shared by the figures
// ---------------------------------------------------------------------------

/// 75 % colour bars (white, yellow, cyan, green, magenta, red, blue).
fn bars75(u: f32) -> [f32; 3] {
    const C: [[f32; 3]; 7] = [[0.75, 0.75, 0.75], [0.75, 0.75, 0.0], [0.0, 0.75, 0.75], [0.0, 0.75, 0.0], [0.75, 0.0, 0.75], [0.75, 0.0, 0.0], [0.0, 0.0, 0.75]];
    C[((u * 7.0) as usize).min(6)]
}

/// R, G, B (0…1) from luma and the colour differences U, V (as the coder's: U = 0.492 (B − Y),
/// V = 0.877 (R − Y)).
fn yuv_rgb(y: f32, u: f32, v: f32) -> [f32; 3] {
    let r = y + v / 0.877;
    let b = y + u / 0.492;
    let g = (y - 0.299 * r - 0.114 * b) / 0.587;
    [r, g, b]
}

fn luma(c: [f32; 3]) -> f32 {
    0.299 * c[0] + 0.587 * c[1] + 0.114 * c[2]
}

fn lerp3(a: [f32; 3], b: [f32; 3], t: f32) -> [f32; 3] {
    [a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]), a[2] + t * (b[2] - a[2])]
}

// ---------------------------------------------------------------------------
// Time-base corrector
// ---------------------------------------------------------------------------

pub static TBC: Page = Page {
    tagline: "A digital time-base corrector and frame synchroniser of the 1990s studio: takes an unstable signal (a VCR's, an unlocked camera's), stores it, and reads it out steady, on the studio's timing, with clean sync and burst.",
    intro: &[
        Section {
            id: "overview",
            head: "What it does",
            body: &[
                B::P("A tape's picture comes off the heads with its timing wobbling (**time-base error**: the tape stretches, the motors waver, the picture jumps where one head hands over to the other), and a camera or a feed that is not locked to the studio runs on timing of its own. Neither can be mixed with other sources or broadcast as it is. A **time-base corrector** digitises each line against its own sync, writes it into a memory, and reads it out on a steady clock: the wobble is gone. A **frame synchroniser** does the same with whole frames, so a source with any timing comes out locked to the studio's **reference** (black burst), a frame repeated or dropped now and then."),
                B::P("This module is both, after the DPS-290: a five-frame store, its output timed to a reference, with sync, blanking and burst made anew, the colour decoded against the input's burst and put back on the output's subcarrier. On the way it can correct levels (a proc amp), reduce noise, patch dropouts and freeze the picture."),
                B::Fig(Fig::Chain(&TBC_CHAIN), "Inside the TBC."),
                B::Fig(Fig::Pics(&TBE_PICS), "Time-base error, drawn: vertical bars as a worn tape plays them (every line a little early or late, the top bent, a jump at the head switch near the bottom), and the same out of the TBC."),
                B::P("Its figures (the reference it locked to, the delay through the store, frames repeated or dropped, dropouts patched, the converter) are shown under *Figures now* at the top of this page."),
            ],
        },
        Section {
            id: "terms",
            head: "Words",
            body: &[B::Terms(&[
                ("Reference / genlock", "The studio's master timing, usually black burst from the sync generator: every source is timed to it so that pictures can be cut and mixed. Locking a device to it is genlock."),
                ("Time-base error", "Timing that wanders from line to line: a tape's stretch, its motors' wow and flutter, the jump at the head switch."),
                ("Dropout", "A moment of signal lost from a tape (a speck of dust, worn oxide): a white or black streak, patched by repeating the line or frame before."),
                ("Velocity compensation", "The colour's phase error measured at the burst of each line and ramped across the line to the next burst, so a phase that drifts along the line is corrected too."),
                ("Advanced sync", "A sync signal sent ahead of the house timing to a VCR, so the deck plays early by exactly as much as the TBC delays: the pair comes out on time with 32 lines of delay instead of a frame."),
            ])],
        },
    ],
    groups: &[],
    settings: &[
        Setting {
            key: "input",
            does: "Which input jacks are taken.",
            about: "",
            choices: &[
                ("Auto", "The jacks carrying sync: S-Video, then component, else composite."),
                ("Composite", "The composite jack."),
                ("S-Video", "The S-Video Y and C jacks: stored as luma and colour apart (nothing to separate)."),
                ("Component", "The component Y, Pb, Pr jacks: also stored as luma and colour apart."),
            ],
            figs: &[],
        },
        Setting {
            key: "genlock",
            does: "What the output is timed to.",
            about: "",
            choices: &[
                ("Auto", "The Ref in jack if a signal is on it, else its own timing."),
                ("Ref in", "The Ref in jack (black burst or any video); lost, the output runs on from its last timing."),
                ("Internal", "Its own timing."),
            ],
            figs: &[],
        },
        Setting { key: "h_timing", does: "Moves the whole output against the reference, in µs: the system timing a studio sets so that every source arrives at the mixer together.", about: "", choices: &[], figs: &[] },
        Setting { key: "sc_phase", does: "Turns the output's subcarrier against the reference's, in degrees: matched, the sources mix without their colours jumping.", about: "", choices: &[], figs: &[] },
        Setting { key: "h_pos", does: "Moves the picture against the sync made anew, in µs.", about: "", choices: &[], figs: &[] },
        Setting { key: "window", does: "How far a line's sync may jump, in µs, before the line is taken as lost and patched. A narrow window rejects more of a damaged tape; a wide one follows wild timing.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "adc_clk",
            does: "The converter's sampling clock: how often it measures the signal.",
            about: "",
            choices: &[
                ("4× subcarrier", "Four samples per subcarrier cycle (14.3 MHz on NTSC, 17.7 MHz on PAL): the store's own grid."),
                ("3× subcarrier", "Three samples per cycle (10.7 MHz on NTSC, 13.3 MHz on PAL), at fixed phases of the burst; resampled into the store."),
                ("13.5 MHz (4:2:2)", "The digital studio's clock (Rec. 601), locked to the lines: the signal split into luma and colour differences at the converter, resampled into the store."),
            ],
            figs: &[],
        },
        Setting {
            key: "adc_bits",
            does: "The converter's word length: how finely it measures.",
            about: "",
            choices: &[("8 bit", "256 codes: one code about 0.7 IRE (5 mV)."), ("10 bit", "1024 codes: four times finer.")],
            figs: &[],
        },
        Setting { key: "v_level", does: "Proc amp: the picture's level, in dB (sync and blanking stay the reference's).", about: "", choices: &[], figs: &[] },
        Setting { key: "black", does: "Proc amp: the black level, in IRE.", about: "", choices: &[], figs: &[] },
        Setting { key: "c_level", does: "Proc amp: the colour's level, in dB.", about: "", choices: &[], figs: &[] },
        Setting { key: "hue", does: "Proc amp: turns every hue, in degrees.", about: "", choices: &[], figs: &[] },
        Setting { key: "bal_r", does: "Proc amp: the R − Y gain, in %: the colours stretched or shrunk along the red-cyan axis only.", about: "", choices: &[], figs: &[] },
        Setting { key: "bal_b", does: "Proc amp: the B − Y gain, in %: along the blue-yellow axis.", about: "", choices: &[], figs: &[] },
        Setting { key: "acc", does: "Sets the colour's level from the burst (followed over 12 lines): a tape's weak colour comes back to strength.", about: "", choices: &[], figs: &[] },
        Setting { key: "chroma", does: "On: the colour is decoded against each line's burst (with velocity compensation, see *Words*) through a 3-line adaptive comb, and put on the output's subcarrier with a new burst: the phase error a tape leaves on every line is taken out. Off: the colour passes as it came, with its own burst (always so on SECAM, which has no burst to lock to).", about: "", choices: &[], figs: &[] },
        Setting {
            key: "yc_v",
            does: "Moves the colour up or down against the luma, by lines of the field (a colour-under deck's chroma delay put right, or made).",
            about: "",
            choices: &[("+1 line", "The colour one line late: lower."), ("0", "As it came."), ("−1 line", "One line early: higher."), ("−2 lines", "Two lines early.")],
            figs: &[],
        },
        Setting { key: "yc_h", does: "Moves the colour sideways against the luma, in ns (positive: to the right).", about: "", choices: &[], figs: &[] },
        Setting { key: "nr_y", does: "Recursive noise reduction on the luma: where nothing moves, part of the last frame is kept (at 100 %, 15/16 of it: random noise about 15 dB lower).", about: "", choices: &[], figs: &[(Fig::Plot(&NR_PLOT), "How much of the last frame is kept against how much a place changed from it: at 100 % and with the settings now, the motion threshold as set.")] },
        Setting { key: "nr_c", does: "The same on the colour.", about: "", choices: &[], figs: &[] },
        Setting { key: "nr_thr", does: "The motion detector's threshold, in IRE: a change from the last frame below half of it is taken as noise (full recursion), from it up as motion (none), between, partly; moving parts keep their sharpness.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "doc",
            does: "How dropouts are patched.",
            about: "",
            choices: &[("Off", "Not patched."), ("Previous line", "With the line before."), ("Previous frame", "With the same line of the frame before (on a held picture: the line before).")],
            figs: &[],
        },
        Setting {
            key: "do_src",
            does: "How dropouts are found.",
            about: "",
            choices: &[
                ("Detector", "By level: below blanking by Dropout detector threshold × the sync's depth, or far above white."),
                ("RF dropout in", "By a VCR's dropout pulse on the RF dropout in jack (the tape's FM signal failing)."),
                ("Both", "Either."),
            ],
            figs: &[],
        },
        Setting { key: "do_level", does: "Detector: how far below blanking a dropout reaches, × the sync's depth.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "do_delay",
            does: "When the VCR's dropout pulse arrives.",
            about: "",
            choices: &[("0 H", "With the dropout."), ("1 H (late pulse)", "A line late, as some decks send it.")],
            figs: &[],
        },
        Setting { key: "vbi", does: "Passes the vertical interval's data lines (teletext, test lines, captions) as they came; off, they are blank.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "freeze",
            does: "Holds the picture.",
            about: "",
            choices: &[
                ("Off", "Live."),
                ("Frame", "The newest whole frame, held (something moving shows twice, once per field)."),
                ("Field 1", "Field 1 held, the other field made from it (no double image)."),
                ("Field 2", "Field 2, the same way."),
                ("Strobe", "A new picture every Strobe frames: jerky, stroboscopic motion."),
                ("Film (3:2)", "The film look: pictures held 3 then 2 fields on 525 lines (2 and 2 on 625)."),
            ],
            figs: &[],
        },
        Setting { key: "strobe", does: "Strobe: how many frames each picture is held.", about: "", choices: &[], figs: &[] },
        Setting { key: "delay", does: "Delays the output by whole frames more.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "adv",
            does: "The advanced sync output's timing (see *Words*).",
            about: "",
            choices: &[("32 lines early", "32 lines ahead of the output: for a VCR's Ext sync in."), ("0 lines (house)", "On the house timing.")],
            figs: &[],
        },
    ],
    also: &[],
    jacks: &[
        ("in:video", "Composite in."),
        ("in:y", "S-Video Y in."),
        ("in:c", "S-Video C in."),
        ("in:y_comp", "Component Y in."),
        ("in:pb", "Component Pb in."),
        ("in:pr", "Component Pr in."),
        ("ref", "The reference to lock to (black burst or any video)."),
        ("dropout", "A VCR's RF dropout pulse (its RF dropout out)."),
        ("out:video", "Composite out."),
        ("out:y", "S-Video Y out."),
        ("out:c", "S-Video C out."),
        ("out:y_comp", "Component Y out."),
        ("out:pb", "Component Pb out."),
        ("out:pr", "Component Pr out."),
        ("adv_sync", "Advanced sync: a 4 V composite sync for a VCR's Ext sync in."),
    ],
    outro: &[],
};

static TBC_CHAIN: Chain = Chain { boxes: &["Input", "Sync found", "Converter", "Five-frame store", "Read on the reference", "Sync, burst made", "Output"], words: &["", "", "", "", "", ""], lit: usize::MAX, back: &[] };

/// Vertical bars at x (0…1): grey levels.
fn tbe_bars(x: f32) -> [f32; 3] {
    let k = ((x * 8.0).floor() as i32).rem_euclid(2);
    let g = if k == 0 { 0.8 } else { 0.2 };
    [g, g * 0.97, g * 0.92]
}
/// The bars as a worn tape plays them: each line moved by flutter, a jitter of its own, the
/// top's flagging and the head switch's skew near the bottom.
fn tbe_tape(u: f32, v: f32, _: &ParamSet) -> [f32; 3] {
    let line = (v * 120.0).floor();
    let jit = ((line * 12.9898).sin() * 43758.545).fract() - 0.5;
    let mut dx = 0.018 * (v * 9.0).sin() + 0.006 * jit;
    if v < 0.12 {
        dx += 0.05 * (1.0 - v / 0.12).powi(2);
    }
    if v > 0.93 {
        dx -= 0.04;
    }
    tbe_bars(u + dx)
}
fn tbe_out(u: f32, _v: f32, _: &ParamSet) -> [f32; 3] {
    tbe_bars(u)
}
static TBE_PICS: Pics = Pics { pics: &[Pic { name: "From the tape", f: tbe_tape, mark: None }, Pic { name: "Out of the TBC", f: tbe_out, mark: None }], w: 160.0, aspect: 4.0 / 3.0 };

/// The recursion's share of the last frame against the frame difference m (IRE): the stage's
/// `rec` (15/16 at 100 %, full under half the threshold, none from it up).
fn nr_rec(m: f32, ps: &ParamSet, key: &str) -> f32 {
    let thr = ps.get("nr_thr").max(1e-3);
    15.0 / 16.0 * ps.get(key) / 100.0 * (2.0 - 2.0 * m / thr).clamp(0.0, 1.0)
}
fn nr_full(m: f32, ps: &ParamSet) -> f32 {
    let thr = ps.get("nr_thr").max(1e-3);
    15.0 / 16.0 * (2.0 - 2.0 * m / thr).clamp(0.0, 1.0)
}
fn nr_luma(m: f32, ps: &ParamSet) -> f32 {
    nr_rec(m, ps, "nr_y")
}
fn nr_chroma(m: f32, ps: &ParamSet) -> f32 {
    nr_rec(m, ps, "nr_c")
}
static NR_PLOT: Plot = Plot {
    curves: &[Curve { name: "At 100 %", f: nr_full }, Curve { name: "Luma now", f: nr_luma }, Curve { name: "Chroma now", f: nr_chroma }],
    x: (0.0, 22.0),
    y: (0.0, 1.0),
    log_x: false,
    x_name: "change from the last frame (IRE)",
    y_name: "last frame kept",
    x_marks: &[(0.0, "0"), (5.0, "5"), (10.0, "10"), (15.0, "15"), (20.0, "20")],
    y_marks: &[(0.0, "0"), (0.5, "½"), (0.9375, "15/16")],
    apart: false,
    stack: false,
    h: 150.0,
};

// ---------------------------------------------------------------------------
// Vision mixer / keyer
// ---------------------------------------------------------------------------

pub static SWITCHER: Page = Page {
    tagline: "An analog studio vision mixer: cuts, dissolves, wipes and keys between two pictures, on the composite waveform, timed to a studio reference.",
    intro: &[
        Section {
            id: "overview",
            head: "What it does",
            body: &[
                B::P("A **vision mixer** (a switcher, in America) is the desk a TV director cuts a programme on: it picks which source goes on air, and changes between them with a **cut**, a **mix** (dissolve), a **wipe** (one picture replacing the other through a moving shape) or a **key** (part of one picture laid over the other: titles by their brightness, a weather presenter over a map by a green or blue screen). This module is one mix/effects bank of an analog composite mixer: source A (the programme) and source B (the preset), the **T-bar** that moves between them, the wipe pattern generator and the keyers."),
                B::P("In the studio mode the output's sync, blanking and burst are the mixer's own (the station's reference), and both pictures are put into it: the sources must be timed to the mixer, as in a real studio. A source off in timing or colour phase shows it: its picture moved against the blanking, its colours turned. Its figures (what is on air, the take, the key's coverage, each input's timing and burst) are shown under *Figures now* at the top of this page."),
                B::Fig(Fig::Pics(&SW_STEPS), "The wipe with the settings now (pattern, direction, position, aspect, rotation, repeats, modulation, softness, border) at three places of the T-bar: A colour bars, B a plain picture. Drawn by the mixer's own wipe generator."),
            ],
        },
        Section {
            id: "terms",
            head: "Words",
            body: &[B::Terms(&[
                ("T-bar", "The lever that moves a transition from A (0) to B (1). Auto take runs it by itself in the set time."),
                ("Luma key", "Lays B over A where B is bright enough: white titles on black, cut into the picture."),
                ("Chroma key", "Lays B over A where B is not of one hue (the green or blue screen behind a presenter): the presenter in front of the weather map."),
                ("Key signal", "The picture that says where B goes: white where B shows, black where A does, grey where they blend. The keys' figures below show it."),
                ("Colour framing", "Composite colour repeats over 2 frames (NTSC) or 4 (PAL): two sources mixed must be in the same colour frame and subcarrier phase, or the colour jumps at a cut."),
                ("Vertical-interval switch", "Cutting during the vertical interval, so the change does not tear through the picture (at SMPTE RP 168's switching line)."),
            ])],
        },
    ],
    groups: &[],
    settings: &[
        Setting {
            key: "mode",
            does: "The transition or effect.",
            about: "",
            choices: &[
                ("A (bypass)", "A passed through untouched, its own sync and all (not put into the reference)."),
                ("B", "B on air."),
                ("Cut (T ≥ ½ -> B)", "A hard cut: B once the T-bar passes half way; a take cuts at once."),
                ("Mix / dissolve", "A crossfade: A × (1 − T) + B × T."),
                ("Additive mix", "Each source fades only over its own half of the travel: in the middle both are at full, added (clipped at about 110 %): a brighter dissolve."),
                ("Non-additive mix (NAM)", "At each point the brighter of A and B: one picture's bright parts show over the other's."),
                ("Wipe", "B replaces A through the wipe pattern; T its size."),
                ("Luma key (B over A)", "B laid over A where B is bright (see *Words*); T fades the key in."),
                ("Chroma key (B over A)", "B laid over A where B is not the key hue (see *Words*); T fades the key in. Not on SECAM (A passes)."),
            ],
            figs: &[(Fig::Pics(&SW_MIXES), "The three mixes half way (T = ½), by the mixer's sums, on two pictures.")],
        },
        Setting { key: "auto", does: "Auto take: each switch of this toggle is a press of the take button. It runs the transition by itself over Auto transition duration, from the end T is at to the other (from part way, on the way it was going); a press while it runs holds it, the next goes on. After a take the T-bar takes over again once it is moved to where T is.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "pattern",
            does: "The wipe's shape.",
            about: "",
            choices: &[
                ("Horizontal", "A vertical edge crossing the picture: B from the left."),
                ("Vertical", "A horizontal edge: B from the top."),
                ("Box", "A rectangle growing from the centre."),
                ("Circle", "A circle growing from the centre (its radius as √T: the analog generator's law)."),
                ("Diagonal", "A diagonal edge: B from the top-left corner."),
                ("Diamond", "A diamond growing from the centre."),
                ("Barn door (vertical edges)", "Two vertical edges opening from the middle."),
                ("Barn door (horizontal edges)", "Two horizontal edges opening from the middle."),
                ("Cross", "B along a cross through the centre, its arms widening."),
                ("Corner (from top left)", "A rectangle growing from the top-left corner."),
                ("Clock (from 12 o'clock)", "A hand sweeping round clockwise."),
            ],
            figs: &[(Fig::Pics(&SW_PATTERNS), "Every pattern half way (T = ½) with the other settings now: B light, A dark, the border in its colour. Drawn by the mixer's own wipe generator.")],
        },
        Setting {
            key: "reverse",
            does: "Which way the wipe runs.",
            about: "",
            choices: &[
                ("Normal (one way)", "B comes in from the pattern's start as T goes to B; going back, A comes in the same way."),
                ("Reverse (one way)", "The same from the other side."),
                ("Flip-flop", "The pattern runs back as T returns: B leaves the way it came."),
                ("Flip-flop, reversed", "The same, from the other side."),
            ],
            figs: &[],
        },
        Setting { key: "key_invert", does: "Inverts the key: a luma key keys where B is dark instead of bright; a chroma key shows B only where it is the key hue.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "mask",
            does: "A box (the mask edges below) that stops or forces the key: on both keys.",
            about: "",
            choices: &[
                ("Off", "No mask."),
                ("Inhibit inside the box", "No key inside the box: A there (a garbage matte, hiding a light stand or the edge of the green screen)."),
                ("Inhibit outside the box", "No key outside it."),
                ("Force inside the box", "B forced on inside the box (filling a hole where the presenter wears the key colour)."),
                ("Force outside the box", "B forced on outside it."),
            ],
            figs: &[],
        },
        Setting {
            key: "cut_type",
            does: "When a cut or a change of effect happens.",
            about: "",
            choices: &[
                ("Vertical-interval switch (clean)", "At the switching line of the vertical interval (see *Words*); a moving T is taken field by field."),
                ("Hot cut (immediate)", "At once, wherever the picture is being sent: the change tears through one frame, and with unsynchronised sources the receiver's sync is disturbed."),
            ],
            figs: &[],
        },
        Setting {
            key: "sync_mode",
            does: "Where the output's sync, blanking and burst come from.",
            about: "",
            choices: &[
                ("Reference sync + burst (studio mixer)", "The mixer's own reference: the pictures are put into it."),
                ("Composite pass-through (routing / fader)", "The whole waveforms are switched and mixed, sync and burst included, as a router or a simple fader does: two unsynchronised syncs mixed make a broken sync."),
            ],
            figs: &[],
        },
        Setting {
            key: "vbi_mode",
            does: "Studio mode: what the vertical interval's data lines carry.",
            about: "",
            choices: &[
                ("Programme source (follows the programme bus)", "The data of the source on air (its captions, teletext): B's once B is on air, A's under a key."),
                ("Blanked (the reference's)", "None: the reference's blank lines, as most vision mixers did."),
            ],
            figs: &[],
        },
        Setting {
            key: "b_timing",
            does: "How source B is timed against the reference (A is taken as timed right).",
            about: "",
            choices: &[
                ("Genlocked (synchronous)", "Locked: only its H timing error and SC phase error apply."),
                ("Unlocked (free-running)", "B on a clock of its own: its picture slips through the frame at the field-slip rate (rolling), its subcarrier off by as much (its colours beat)."),
                ("Line-locked only (V offset)", "Locked to the lines but not the fields: its picture held V offset lines off."),
            ],
            figs: &[],
        },
        Setting {
            key: "cframe",
            does: "How the inputs' colour framing is handled (see *Words*).",
            about: "",
            choices: &[
                ("Off (as they come)", "The inputs' colour as it comes: a source off in phase shows its hue turned."),
                ("Auto SC match", "Each input's colour turned exactly onto the reference: always true colours (it hides the sources' phase errors, which no real mixer can)."),
                ("Colour frame (genlock)", "The colour-frame sequence put right, a residual SC phase error left on the picture (trimmed at the source, as a real studio does)."),
            ],
            figs: &[],
        },
        Setting { key: "tbar", does: "The T-bar: 0 A, 1 B; for a key, 0 off, 1 the key full. Patch an LFO or a ramp into its jack to move it.", about: "", choices: &[], figs: &[] },
        Setting { key: "dur", does: "Auto take's duration, in seconds.", about: "", choices: &[], figs: &[] },
        Setting { key: "h_phase", does: "Source B's horizontal timing error, in µs: its picture moved sideways against the reference (early or late).", about: "", choices: &[], figs: &[] },
        Setting { key: "v_phase", does: "Source B's vertical offset, in lines (unlocked and line-locked).", about: "", choices: &[], figs: &[] },
        Setting { key: "drift", does: "Unlocked: how fast B's fields slip against the reference, in Hz (its picture rolls through; 0.003 Hz is a consumer source about 50 parts per million off).", about: "", choices: &[], figs: &[] },
        Setting { key: "sc_err", does: "Source B's subcarrier phase error, in degrees: its colours turned (unless Auto SC match).", about: "", choices: &[], figs: &[] },
        Setting { key: "soft", does: "The wipe's edge softness (in the wipe's own measure, its whole travel 1): 0 a hard edge.", about: "", choices: &[], figs: &[] },
        Setting { key: "border", does: "A coloured border along the wipe's edge: its width, in the same measure (0: none).", about: "", choices: &[], figs: &[] },
        Setting { key: "border_luma", does: "The border's brightness.", about: "", choices: &[], figs: &[] },
        Setting { key: "border_hue", does: "The border's hue, as a vectorscope angle in degrees (yellow 167, red 104, magenta 61, blue 347, cyan 284, green 241).", about: "", choices: &[], figs: &[] },
        Setting { key: "border_sat", does: "The border's saturation (its colour's amplitude).", about: "", choices: &[], figs: &[] },
        Setting { key: "rotation", does: "Turns the wipe pattern, in degrees.", about: "", choices: &[], figs: &[] },
        Setting { key: "pos_x", does: "Moves the pattern's centre sideways, in % of the picture (of one repeat, with repeats).", about: "", choices: &[], figs: &[] },
        Setting { key: "pos_y", does: "Moves it up or down, in %.", about: "", choices: &[], figs: &[] },
        Setting { key: "aspect", does: "Stretches the pattern: width over height (a straight edge or a barn door has nothing to stretch).", about: "", choices: &[], figs: &[] },
        Setting { key: "mult_h", does: "Repeats the pattern across the picture (1 to 8 copies).", about: "", choices: &[], figs: &[] },
        Setting { key: "mult_v", does: "Repeats it down the picture.", about: "", choices: &[], figs: &[] },
        Setting { key: "mod_amp", does: "Makes the wipe's edges wavy, in % of the picture's height (0: straight).", about: "", choices: &[], figs: &[] },
        Setting { key: "mod_freq", does: "How many waves along a picture height.", about: "", choices: &[], figs: &[] },
        Setting { key: "mask_l", does: "The key mask's left edge, in % of the picture's width.", about: "", choices: &[], figs: &[] },
        Setting { key: "mask_r", does: "Its right edge.", about: "", choices: &[], figs: &[] },
        Setting { key: "mask_t", does: "Its top edge, in % of the height.", about: "", choices: &[], figs: &[] },
        Setting { key: "mask_b", does: "Its bottom edge.", about: "", choices: &[], figs: &[] },
        Setting { key: "mask_soft", does: "The mask's edge softness, in %.", about: "", choices: &[], figs: &[] },
        Setting { key: "key_clip", does: "Luma key: B's brightness (0 black, 1 white) where the key starts.", about: "", choices: &[], figs: &[(Fig::Pics(&SW_LUMA), "The luma key with the settings now (the mask too), T at 1: B, its key signal, and B over A.")] },
        Setting { key: "key_gain", does: "Luma key: how quickly it goes from none to full above the clip (full at clip + 1/gain): high, a hard key; low, soft, see-through edges.", about: "", choices: &[], figs: &[] },
        Setting { key: "ck_hue", does: "Chroma key: the hue keyed out, as a vectorscope angle (241: green, 347: blue).", about: "", choices: &[], figs: &[(Fig::Pics(&SW_CHROMA), "The chroma key with the settings now (the mask too), T at 1: B (a figure before a green screen, a blue panel), its key signal, and B over A.")] },
        Setting { key: "ck_accept", does: "Chroma key: how wide a range of hues around it is keyed, in degrees.", about: "", choices: &[], figs: &[] },
        Setting { key: "ck_clip", does: "Chroma key: how strong the key colour must be before it keys (1: about as strong as the colour bars' green).", about: "", choices: &[], figs: &[] },
        Setting { key: "ck_gain", does: "Chroma key: how quickly it goes from none to full above the clip: high, a hard key; low, soft edges.", about: "", choices: &[], figs: &[] },
    ],
    also: &[],
    jacks: &[("in:video", "Source A (the programme)."), ("b_video", "Source B (the preset)."), ("out:video", "The programme out.")],
    outro: &[],
};

// ----- the figures' pictures -----

thread_local! {
    /// The mixer's wipe generator for the settings of the picture being made (a pattern
    /// forced or not), kept while its pixels are drawn.
    static WIPES: RefCell<Vec<(u64, WipeFig)>> = const { RefCell::new(Vec::new()) };
}

/// `f` with the mixer's wipe for these settings (`pattern`: forced, else as set).
fn with_wipe<R>(ps: &ParamSet, pattern: Option<usize>, f: impl FnOnce(&WipeFig) -> R) -> R {
    let key = fingerprint(ps) ^ (pattern.map_or(99, |k| k as u64)).wrapping_mul(0x9e37_79b9_7f4a_7c15);
    WIPES.with(|c| {
        let mut c = c.borrow_mut();
        if let Some(i) = c.iter().position(|(k, _)| *k == key) {
            return f(&c[i].1);
        }
        let wf = match pattern {
            Some(k) => {
                let mut q = ps.clone();
                q.set("pattern", k as f32);
                WipeFig::new(&q)
            }
            None => WipeFig::new(ps),
        };
        if c.len() >= 16 {
            c.clear();
        }
        c.push((key, wf));
        f(&c[c.len() - 1].1)
    })
}

/// The border's colour from its settings.
fn border_rgb(ps: &ParamSet) -> [f32; 3] {
    let h = ps.get("border_hue").to_radians();
    let s = ps.get("border_sat");
    yuv_rgb(ps.get("border_luma"), s * h.cos(), s * h.sin())
}

/// The wipe's B picture: a warm gradient with a soft disc.
fn wipe_b(u: f32, v: f32) -> [f32; 3] {
    let (x, y) = ((u - 0.62) * 4.0 / 3.0, v - 0.45);
    let d = (x * x + y * y).sqrt();
    let g = 0.35 + 0.4 * (1.0 - v);
    if d < 0.16 {
        [0.95, 0.88, 0.55]
    } else {
        [g, g * 0.55, g * 0.3]
    }
}

/// The wipe at T over A (bars) and B (`wipe_b`), the border in its colour.
fn wipe_at(u: f32, v: f32, ps: &ParamSet, t: f32) -> [f32; 3] {
    let (b, bo) = with_wipe(ps, None, |w| w.wipe(u, v, t));
    let (ca, cb, cr) = (bars75(u), wipe_b(u, v), border_rgb(ps));
    let a = (1.0 - b - bo).max(0.0);
    [a * ca[0] + b * cb[0] + bo * cr[0], a * ca[1] + b * cb[1] + bo * cr[1], a * ca[2] + b * cb[2] + bo * cr[2]]
}
fn wipe_q1(u: f32, v: f32, ps: &ParamSet) -> [f32; 3] {
    wipe_at(u, v, ps, 0.25)
}
fn wipe_q2(u: f32, v: f32, ps: &ParamSet) -> [f32; 3] {
    wipe_at(u, v, ps, 0.5)
}
fn wipe_q3(u: f32, v: f32, ps: &ParamSet) -> [f32; 3] {
    wipe_at(u, v, ps, 0.75)
}
static SW_STEPS: Pics = Pics {
    pics: &[Pic { name: "T = 0.25", f: wipe_q1, mark: None }, Pic { name: "T = 0.5", f: wipe_q2, mark: None }, Pic { name: "T = 0.75", f: wipe_q3, mark: None }],
    w: 150.0,
    aspect: 4.0 / 3.0,
};

/// Pattern `k` half way: B light, A dark, the border in its colour.
fn pat_at(k: usize, u: f32, v: f32, ps: &ParamSet) -> [f32; 3] {
    let (b, bo) = with_wipe(ps, Some(k), |w| w.wipe(u, v, 0.5));
    let cr = border_rgb(ps);
    let a = (1.0 - b - bo).max(0.0);
    let (ga, gb) = (0.16, 0.86);
    [a * ga + b * gb + bo * cr[0], a * ga + b * gb * 0.97 + bo * cr[1], a * ga * 1.1 + b * gb * 0.92 + bo * cr[2]]
}
macro_rules! sw_pats {
    ($($f:ident $k:literal $n:literal),*) => {
        $(fn $f(u: f32, v: f32, ps: &ParamSet) -> [f32; 3] { pat_at($k, u, v, ps) })*
        static SW_PATTERNS: Pics = Pics { pics: &[$(Pic { name: $n, f: $f, mark: None }),*], w: 96.0, aspect: 4.0 / 3.0 };
    };
}
sw_pats!(sp0 0 "Horizontal", sp1 1 "Vertical", sp2 2 "Box", sp3 3 "Circle", sp4 4 "Diagonal", sp5 5 "Diamond", sp6 6 "Barn door |", sp7 7 "Barn door —", sp8 8 "Cross", sp9 9 "Corner", sp10 10 "Clock");

// The mixes: A colour bars; B a caption (a white bar and disc on dark grey).
fn mix_b(u: f32, v: f32) -> [f32; 3] {
    let (x, y) = ((u - 0.3) * 4.0 / 3.0, v - 0.38);
    if x * x + y * y < 0.03 || ((0.12..0.88).contains(&u) && (0.72..0.84).contains(&v)) {
        [0.95, 0.95, 0.95]
    } else {
        [0.1, 0.1, 0.12]
    }
}
fn mix_pa(u: f32, _v: f32, _: &ParamSet) -> [f32; 3] {
    bars75(u)
}
fn mix_pb(u: f32, v: f32, _: &ParamSet) -> [f32; 3] {
    mix_b(u, v)
}
fn mix_mix(u: f32, v: f32, _: &ParamSet) -> [f32; 3] {
    lerp3(bars75(u), mix_b(u, v), 0.5)
}
/// The additive mix half way: both at full (gA = min(1, 2(1 − T)), gB = min(1, 2T)), the white
/// clipper at 110 % (shown up to white).
fn mix_add(u: f32, v: f32, _: &ParamSet) -> [f32; 3] {
    let (a, b) = (bars75(u), mix_b(u, v));
    [(a[0] + b[0]).min(1.1), (a[1] + b[1]).min(1.1), (a[2] + b[2]).min(1.1)]
}
/// NAM: the source with the higher luminance at each point.
fn mix_nam(u: f32, v: f32, _: &ParamSet) -> [f32; 3] {
    let (a, b) = (bars75(u), mix_b(u, v));
    if luma(b) > luma(a) {
        b
    } else {
        a
    }
}
static SW_MIXES: Pics = Pics {
    pics: &[
        Pic { name: "A", f: mix_pa, mark: None },
        Pic { name: "B", f: mix_pb, mark: None },
        Pic { name: "Mix / dissolve", f: mix_mix, mark: None },
        Pic { name: "Additive mix", f: mix_add, mark: None },
        Pic { name: "NAM", f: mix_nam, mark: None },
    ],
    w: 110.0,
    aspect: 4.0 / 3.0,
};

// The luma key: B a caption with a grey ramp under it (where the clip falls shows on the ramp).
fn lk_b(u: f32, v: f32) -> [f32; 3] {
    if (0.78..0.92).contains(&v) && (0.06..0.94).contains(&u) {
        let g = (u - 0.06) / 0.88;
        return [g, g, g];
    }
    let (x, y) = ((u - 0.28) * 4.0 / 3.0, v - 0.36);
    if x * x + y * y < 0.025 {
        return [0.95, 0.95, 0.95];
    }
    if (0.52..0.9).contains(&u) && (0.25..0.5).contains(&v) {
        return [0.5, 0.5, 0.5];
    }
    [0.04, 0.04, 0.05]
}
/// The luma key's key signal at (u, v): `clip((Y' − clip)·gain)` on B's luma (Y' = 1 − Y
/// inverted), through the mask.
fn lk_key(u: f32, v: f32, ps: &ParamSet) -> f32 {
    let y = luma(lk_b(u, v));
    let lum = if ps.get("key_invert") > 0.5 { 1.0 - y } else { y };
    let k = ((lum - ps.get("key_clip")) * ps.get("key_gain")).clamp(0.0, 1.0);
    with_wipe(ps, None, |w| w.masked(u, v, k))
}
fn lk_pb(u: f32, v: f32, _: &ParamSet) -> [f32; 3] {
    lk_b(u, v)
}
fn lk_pk(u: f32, v: f32, ps: &ParamSet) -> [f32; 3] {
    let k = lk_key(u, v, ps);
    [k, k, k]
}
fn lk_out(u: f32, v: f32, ps: &ParamSet) -> [f32; 3] {
    lerp3(bars75(u), lk_b(u, v), lk_key(u, v, ps))
}
static SW_LUMA: Pics = Pics {
    pics: &[Pic { name: "B", f: lk_pb, mark: None }, Pic { name: "Key signal", f: lk_pk, mark: None }, Pic { name: "B over A", f: lk_out, mark: None }],
    w: 120.0,
    aspect: 4.0 / 3.0,
};

// The chroma key: B a figure (a skin-toned disc and a dark body) before a green screen, a blue
// panel at the right.
fn ck_b(u: f32, v: f32) -> [f32; 3] {
    let (x, y) = ((u - 0.4) * 4.0 / 3.0, v - 0.32);
    if x * x + y * y < 0.012 {
        return [0.85, 0.62, 0.48];
    }
    let (bx, by) = ((u - 0.4) * 4.0 / 3.0 / 0.22, (v - 0.78) / 0.34);
    if bx * bx + by * by < 1.0 {
        return [0.25, 0.2, 0.35];
    }
    if u > 0.76 && (0.15..0.85).contains(&v) {
        return [0.05, 0.12, 0.75];
    }
    [0.08, 0.72, 0.16]
}
/// The chroma key's key signal at (u, v): B's colour on the key hue's axis less the off-axis
/// part over the acceptance angle (`K = X − |Y|·cot(α/2)`, 1 for the 75 % bars' green), clip and
/// gain; B where it is not the key colour (inverted: where it is), through the mask.
fn ck_key(u: f32, v: f32, ps: &ParamSet) -> f32 {
    let c = ck_b(u, v);
    let y = luma(c);
    let (cu, cv) = (0.492 * (c[2] - y), 0.877 * (c[0] - y));
    let h = ps.get("ck_hue").to_radians();
    let (sh, ch) = h.sin_cos();
    let x = cu * ch + cv * sh;
    let yy = cv * ch - cu * sh;
    let cot = 1.0 / (0.5 * ps.get("ck_accept").clamp(10.0, 180.0).to_radians()).tan().max(1e-3);
    let kraw = (x - yy.abs() * cot) / 0.443;
    let matte = ((kraw - ps.get("ck_clip")) * ps.get("ck_gain")).clamp(0.0, 1.0);
    let k = if ps.get("key_invert") > 0.5 { matte } else { 1.0 - matte };
    with_wipe(ps, None, |w| w.masked(u, v, k))
}
fn ck_pb(u: f32, v: f32, _: &ParamSet) -> [f32; 3] {
    ck_b(u, v)
}
fn ck_pk(u: f32, v: f32, ps: &ParamSet) -> [f32; 3] {
    let k = ck_key(u, v, ps);
    [k, k, k]
}
fn ck_out(u: f32, v: f32, ps: &ParamSet) -> [f32; 3] {
    lerp3(bars75(u), ck_b(u, v), ck_key(u, v, ps))
}
static SW_CHROMA: Pics = Pics {
    pics: &[Pic { name: "B", f: ck_pb, mark: None }, Pic { name: "Key signal", f: ck_pk, mark: None }, Pic { name: "B over A", f: ck_out, mark: None }],
    w: 120.0,
    aspect: 4.0 / 3.0,
};
