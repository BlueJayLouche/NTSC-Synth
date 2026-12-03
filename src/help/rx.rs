//! (v0.8.164) The receivers' help pages: the TV and the Decoder, which share the receiver's
//! settings (`RECEIVER`, through `Page::also`). Written from the receiver (`ntsc_signal`:
//! `decoder.rs`) and README *Receiver*.

use super::{Chain, Curve, Fig, Page, Pic, Pics, Plot, Section, Setting, B};
use ntsc_core::stage::ParamSet;

/// The receiver's parts, as a TV set has them (both pages).
static RX_INTRO: &[B] = &[
    B::P(RX_INTRO_FIRST),
    B::P("Every part can be set as a real set had it: a cheap set's or a studio monitor's sync separator, a notch or a comb, the 1954 I/Q demodulator or a 1970s wide-angle one, a colour killer, ACC, flesh-tone correction, VIR, a beam-current limiter. The defaults are an analog set with a notch filter and ideal U/V demodulation, its colour killer and ACC on."),
    B::Fig(Fig::Chain(&RX_CHAIN), "The picture's path through the set."),
    B::Fig(Fig::Chain(&RX_SYNC), "The sync's path (Sync: Analog): the oscillators run free and the sync pulls them into step."),
];

static RX_TERMS: &[(&str, &str)] = &[
    ("AFC", "Automatic frequency control: the loop that keeps the line oscillator in step with the sync, averaging over several lines (a flywheel), so noise does not shake the picture."),
    ("Hold", "A free-running oscillator's own rate: set close to the signal's, the sync can pull it in; too far, the picture tears sideways (H) or rolls (V)."),
    ("Clamp", "Holding each line's black level (the back porch) at a fixed voltage, so the picture's brightness does not drift with its content."),
    ("Y/C separation", "Separating brightness (Y) from colour (C) on a composite signal: a notch (a trap at the colour subcarrier: less detail), or a comb (lines added and subtracted: full detail, but dots where colours change from line to line)."),
    ("Burst PLL", "The crystal oscillator locked to the colour burst at the start of every line: the reference the colour is decoded against."),
    ("Colour killer", "Turns the colour off when there is no usable burst, so a black-and-white or weak signal shows no coloured noise."),
    ("ACC", "Automatic colour control: the colour's strength set from the burst's, so a weak signal's colour is not faint."),
    ("Dot crawl, cross-colour", "Composite's leftovers: colour left in the brightness shows as crawling dots, fine brightness detail read as colour shows as rainbows."),
    ("Vectorscope angle", "A hue as an angle on the colour-difference plane (B − Y to the right, R − Y up): red 104°, yellow 167°, green 241°, blue 347°."),
];

pub static RECEIVER: &[Setting] = &[
    Setting {
        key: "input",
        does: "Which input the set takes.",
        about: "",
        choices: &[
            ("Composite", "The composite jack: brightness and colour separated by the set."),
            ("S-Video (Y/C)", "The S-Video jacks: brightness and colour on separate wires (no dot crawl)."),
            ("Component (YPbPr)", "The component jacks: brightness and the two colour differences."),
            ("RGB (sync on green)", "The RGB jacks, the sync on G (as a SCART set's RGB)."),
        ],
        figs: &[],
    },
    Setting {
        key: "sync_mode",
        does: "How the set follows the sync.",
        about: "",
        choices: &[
            ("Digital (ideal)", "An ideal line-locked time base: each line starts on its own sync edge (the AFC settings do not act; H hold only sets the rate it runs at without sync)."),
            ("Analog (CRT)", "A real set: free-running line and field oscillators pulled into step by the sync: hold controls, tearing, rolling, a VCR's skew hooking the picture's top."),
        ],
        figs: &[],
    },
    Setting { key: "h_lock", does: "Analog: the line AFC's speed, as the correction per line: 0.14 settles in about 14 lines, a broadcast set's flywheel; 1, no flywheel.", about: "", choices: &[], figs: &[] },
    Setting { key: "h_hold", does: "The line oscillator's free-running rate, in % (+: slower). Within the hold-in range the AFC pulls it in; beyond, the picture tears.", about: "", choices: &[], figs: &[] },
    Setting { key: "h_range", does: "Analog: how far off the line rate the AFC can still hold, ±%.", about: "", choices: &[], figs: &[] },
    Setting { key: "afc_sens", does: "Analog: the AFC's static gain at Normal speed, in kHz per µs: how little an off-tune hold shifts the locked picture.", about: "", choices: &[], figs: &[] },
    Setting { key: "v_hold", does: "The field oscillator's free-running rate (analog; +: slower). The picture locks from 3 % faster to 12 % slower; beyond, it rolls.", about: "", choices: &[], figs: &[] },
    Setting { key: "v_range", does: "Analog: how far above its free-running rate the field sync can still trigger the oscillator early, in % of the field rate.", about: "", choices: &[], figs: &[] },
    Setting { key: "v_free", does: "Analog: the field oscillator's free-running rate at hold 0, in % of the field rate (97: a picture without field sync rolls slowly).", about: "", choices: &[], figs: &[] },
    Setting { key: "sync_q", does: "The sync separator's quality: 0 a cheap old set (noise spikes pass as sync, slow to recover its levels), 0.5 typical, 1 studio (also rejects short spikes).", about: "", choices: &[], figs: &[] },
    Setting { key: "sync_tau", does: "How fast the separator follows the signal's levels, in lines (0: by its quality: 10, 3 or 2).", about: "", choices: &[], figs: &[] },
    Setting {
        key: "sync_nf",
        does: "The separator's noise filter.",
        about: "",
        choices: &[
            ("Adaptive (widens in noise)", "Widens when the sync gets scarce in noise: a snowy but locked picture down to about 6 dB of C/N."),
            ("Fixed", "Its own filter only: the sync lost around 15 dB."),
        ],
        figs: &[],
    },
    Setting { key: "sync_nf_max", does: "The adaptive filter at its longest, in µs.", about: "", choices: &[], figs: &[] },
    Setting { key: "sync_nf_thr", does: "The noise (as a share of the sync's height) from which the adaptive filter widens.", about: "", choices: &[], figs: &[] },
    Setting { key: "sync_min", does: "The weakest sync the separator takes, in mV below the porch.", about: "", choices: &[], figs: &[] },
    Setting {
        key: "afc_speed",
        does: "Analog: the line AFC's speed switch.",
        about: "",
        choices: &[
            ("Normal", "H AFC gain as set."),
            ("Slow (TV)", "× Slow AFC gain, its detector keyed to a window while in lock: steady in noise, but a VCR's skew bends much of the field."),
            ("Fast (VCR)", "× Fast AFC gain: follows a VCR's head switch at once, more jitter in noise."),
        ],
        figs: &[],
    },
    Setting { key: "afc_slow_x", does: "Slow: its factor on the AFC gain.", about: "", choices: &[], figs: &[] },
    Setting { key: "afc_fast_x", does: "Fast: its factor.", about: "", choices: &[], figs: &[] },
    Setting { key: "afc_auto", does: "Analog: a coincidence detector switches the AFC to fast while it is out of lock, to catch the line rate quickly (as the TDA2579 and TDA2595 do).", about: "", choices: &[], figs: &[] },
    Setting { key: "afc_vbl", does: "Analog: the AFC fast during the vertical blanking (TDA2579), so a VCR's head-switch jump just before the field sync is caught before the picture starts.", about: "", choices: &[], figs: &[] },
    Setting { key: "afc_sens_slow", does: "The static gain at Slow, in kHz per µs.", about: "", choices: &[], figs: &[] },
    Setting { key: "afc_sens_fast", does: "The static gain at Fast.", about: "", choices: &[], figs: &[] },
    Setting { key: "afc2", does: "The line flyback's correction (the second loop, φ2), in %: below 100, the flyback's delay follows the beam current and bright parts of the picture shift or bend sideways.", about: "", choices: &[], figs: &[] },
    Setting { key: "afc2_shift", does: "That shift at full white without correction, in µs (+: right).", about: "", choices: &[], figs: &[] },
    Setting { key: "afc2_tau", does: "How fast the beam current is followed, in µs.", about: "", choices: &[], figs: &[] },
    Setting { key: "il_pair", does: "Analog field: an interlace error, in % of a line pitch: one field's lines move toward the other's; at 100 % they land on them (paired lines: the line structure shows, with dark gaps).", about: "", choices: &[], figs: &[] },
    Setting { key: "il_noise", does: "Noise on the field sync's integrator, in %: the interlace trembles.", about: "", choices: &[], figs: &[] },
    Setting { key: "il_hum", does: "Mains hum on the field sync's integrator, in %: the interlace comes and goes with the beat between the mains and the field rate (on 625 lines the picture also bounces slowly).", about: "", choices: &[], figs: &[] },
    Setting {
        key: "il_mains",
        does: "The mains frequency for that hum.",
        about: "",
        choices: &[("Auto (60 Hz for 525 lines, 50 Hz for 625)", "The standard's own."), ("Manual", "Mains frequency (manual).")],
        figs: &[],
    },
    Setting { key: "il_hum_hz", does: "The mains frequency (manual), in Hz.", about: "", choices: &[], figs: &[] },
    Setting { key: "il_mains_dev", does: "How much the mains frequency wanders, in Hz rms.", about: "", choices: &[], figs: &[] },
    Setting { key: "sub_line", does: "Analog field: a line falling between two rows of the screen lights both, by its distance to each, so an interlace error shows gradually.", about: "", choices: &[], figs: &[] },
    Setting {
        key: "clamp",
        does: "How the input's black level is restored.",
        about: "",
        choices: &[
            ("Back-porch clamp", "Each line's back porch pulled to black, a little at a time (Input clamp time constant)."),
            ("Sync-tip clamp", "The sync tips clamped (a peak clamp: it holds without line lock; in noise it sits a little low)."),
            ("None (AC coupled)", "No clamp, a series capacitor: the black level floats with the picture (a black field greyish, a white one darker)."),
        ],
        figs: &[],
    },
    Setting { key: "clamp_tau", does: "The clamp's time constant, in lines: 0.3 a hard clamp, line by line (streaks in snow); 3 takes mains hum down about 23 dB.", about: "", choices: &[], figs: &[] },
    Setting {
        key: "clamp_nf",
        does: "The clamp in noise.",
        about: "",
        choices: &[("Fixed time constant", "The same in noise."), ("Slower in noise (US4516042)", "A noise detector on the porch slows the clamp as the noise rises: no brightness streaks in snow.")],
        figs: &[],
    },
    Setting { key: "clamp_tau_max", does: "The clamp's time constant in heavy noise, in lines.", about: "", choices: &[], figs: &[] },
    Setting { key: "ac_tau", does: "With no clamp: the coupling capacitor's time constant, in ms.", about: "", choices: &[], figs: &[] },
    Setting { key: "dc_ratio", does: "How much of the picture's DC reaches the tube, in %: below 100 the black floats with the average picture (dark scenes greyish, bright ones crushing the blacks).", about: "", choices: &[], figs: &[] },
    Setting { key: "dc_tau", does: "The tube coupling's time constant, in ms.", about: "", choices: &[], figs: &[] },
    Setting { key: "dc_ref", does: "The average picture level at which neither coupling moves the black, in %.", about: "", choices: &[], figs: &[] },
    Setting { key: "abl", does: "The beam-current limiter: above a threshold of beam current, contrast and brightness are pulled down (it acts within the field: a bright lower half darkens on the way down).", about: "", choices: &[], figs: &[] },
    Setting { key: "abl_thr", does: "Where it starts, in % of full white.", about: "", choices: &[], figs: &[] },
    Setting { key: "abl_strength", does: "How hard it pulls.", about: "", choices: &[], figs: &[] },
    Setting { key: "abl_attack", does: "How fast it acts, in ms.", about: "", choices: &[], figs: &[] },
    Setting { key: "abl_release", does: "How fast it lets go, in ms.", about: "", choices: &[], figs: &[] },
    Setting { key: "abl_bright", does: "How much of its pull is on brightness (the rest on contrast).", about: "", choices: &[], figs: &[] },
    Setting {
        key: "yc",
        does: "How brightness and colour are separated on a composite signal.",
        about: "",
        choices: &[
            ("Notch", "A trap at the subcarrier (±1 MHz): detail to about 2.6 MHz on NTSC, 3.4 on PAL; it rings after an edge."),
            ("Comb 2-line (NTSC 1H · PAL 2H delay)", "Lines added and subtracted (the subcarrier inverts from one to the next): full detail, but hanging dots on horizontal colour edges."),
            ("No trap (cheap set)", "None: the colour stays in the brightness as dots, softened by Luma roll-off."),
            ("Ceramic trap", "A resonator of limited depth and width (and detuning): dots left, ringing."),
            ("Comb 3-line (NTSC ±1H · PAL ±2H)", "The lines above and below."),
            ("Adaptive comb (3-line)", "The line above or below, whichever matches: no hanging dots."),
        ],
        figs: &[],
    },
    Setting { key: "notch_bw", does: "The notch's width, ± at −3 dB, in MHz.", about: "", choices: &[], figs: &[] },
    Setting { key: "secam_trap_bw", does: "SECAM's notch (at 4.286 MHz) width, ± at −3 dB, in MHz.", about: "", choices: &[], figs: &[] },
    Setting { key: "comb_err", does: "The comb's delay line off its length, in ns: dots, and a hue and saturation error.", about: "", choices: &[], figs: &[] },
    Setting { key: "trap_depth", does: "The ceramic trap's depth, in dB.", about: "", choices: &[], figs: &[] },
    Setting { key: "trap_bw", does: "Its width, ±MHz.", about: "", choices: &[], figs: &[] },
    Setting { key: "trap_detune", does: "Its detuning, in kHz.", about: "", choices: &[], figs: &[] },
    Setting { key: "y_roll", does: "The brightness amplifier's bandwidth on the no-trap and ceramic-trap sets, in MHz (0: flat): it softens the dots.", about: "", choices: &[], figs: &[] },
    Setting { key: "y_delay", does: "The brightness's delay against the colour, in ns (+: late, the picture right of its colour).", about: "", choices: &[], figs: &[] },
    Setting { key: "chroma_bw", does: "The colour channel's bandwidth (−3 dB), in MHz: wider, sharper colour but more cross-colour.", about: "", choices: &[], figs: &[] },
    Setting { key: "peaking", does: "Sharpness: a boost of the fine detail, 1 + this at the peaking centre (1: +6 dB), flat again at twice it, with a little pre- and overshoot at edges.", about: "", choices: &[], figs: &[(Fig::Plot(&RX_PEAK), "The sharpness's response (its formula), at 1 and with the settings now, the centre as set: flat at the low frequencies, the boost at the centre.")] },
    Setting { key: "peak_freq", does: "The sharpness's centre frequency, in MHz.", about: "", choices: &[], figs: &[] },
    Setting { key: "chroma_avg", does: "PAL only: the delay line averaging each line's colour with the line before's (PAL-D): a phase error becomes a little less saturation instead of Hanover bars. Off: simple PAL.", about: "", choices: &[], figs: &[] },
    Setting {
        key: "demod",
        does: "The colour demodulator: which axes its two detectors use.",
        about: "",
        choices: &[
            ("Ideal U/V", "On the U and V axes, at Chroma bandwidth."),
            ("I/Q (wide I, narrow Q)", "The 1954 NTSC receiver: the orange-cyan I axis wide, the Q axis narrow."),
            ("R-Y/B-Y equiband (narrow)", "Both axes narrow: most consumer sets."),
            ("Wide-angle (flesh-biased)", "The detectors turned toward the flesh axis with unequal gains (the B − Y and R − Y detector settings), uncorrected: steady warm flesh tones, greens bluish, yellows orange."),
            ("Custom axes", "Every detector setting below."),
        ],
        figs: &[(Fig::Pics(&RX_SCOPE), "The colour plane as a vectorscope draws it, with the detectors' axes for the demodulator now (white) and the flesh axis and window when flesh-tone correction is on (orange).")],
    },
    Setting { key: "dm_i_bw", does: "I/Q: the I channel's bandwidth, in MHz.", about: "", choices: &[], figs: &[] },
    Setting { key: "dm_q_bw", does: "I/Q: the Q channel's bandwidth.", about: "", choices: &[], figs: &[] },
    Setting { key: "dm_eq_bw", does: "Equiband and wide-angle: both channels' bandwidth.", about: "", choices: &[], figs: &[] },
    Setting { key: "dm_by_ang", does: "Wide-angle and custom: the B − Y detector's angle, in degrees (0: the U axis).", about: "", choices: &[], figs: &[] },
    Setting { key: "dm_ry_ang", does: "The R − Y detector's angle (90: the V axis).", about: "", choices: &[], figs: &[] },
    Setting { key: "dm_by_gain", does: "The B − Y detector's gain.", about: "", choices: &[], figs: &[] },
    Setting { key: "dm_ry_gain", does: "The R − Y detector's gain.", about: "", choices: &[], figs: &[] },
    Setting { key: "dm_by_bw", does: "Custom: the B − Y channel's bandwidth, in MHz.", about: "", choices: &[], figs: &[] },
    Setting { key: "dm_ry_bw", does: "Custom: the R − Y channel's bandwidth.", about: "", choices: &[], figs: &[] },
    Setting { key: "dm_matrix", does: "Custom: the matrix after the detectors turns their axes back to U and V (off: their outputs used as B − Y and R − Y as they are).", about: "", choices: &[], figs: &[] },
    Setting {
        key: "ft_mode",
        does: "Flesh-tone correction.",
        about: "",
        choices: &[
            ("Off", "None."),
            ("Flesh window (pull to axis)", "Hues within ±Flesh window of the flesh axis pulled toward it."),
            ("Whole circle (auto tint)", "The colour across the flesh axis shrunk, as the 1970s auto-tint circuits did: oranges and magentas toward flesh, greens toward cyan, purples and yellow-greens paler."),
        ],
        figs: &[],
    },
    Setting { key: "ft_strength", does: "How strongly.", about: "", choices: &[], figs: &[] },
    Setting { key: "ft_axis", does: "The flesh axis, a vectorscope angle (123°: the I axis).", about: "", choices: &[], figs: &[] },
    Setting { key: "ft_range", does: "The flesh window, ± degrees.", about: "", choices: &[], figs: &[] },
    Setting { key: "ft_sat", does: "The corrected colours' saturation, in %.", about: "", choices: &[], figs: &[] },
    Setting { key: "vir", does: "VIR (NTSC): with the vertical interval reference on line 19, the set measures it and steers hue and colour until it decodes right, taking out its own drift, crystal error and the tint knob (as the 1977 GE sets). It needs the field locked.", about: "", choices: &[], figs: &[] },
    Setting { key: "vir_tau", does: "The VIR loop's time constant, in seconds.", about: "", choices: &[], figs: &[] },
    Setting { key: "vir_pref", does: "The VIR loop keeps the hue and colour knobs as a preference (else it takes them out).", about: "", choices: &[], figs: &[] },
    Setting { key: "vir_range", does: "How far VIR may correct the colour, ±dB.", about: "", choices: &[], figs: &[] },
    Setting { key: "vir_hue_range", does: "How far it may correct the hue, ± degrees.", about: "", choices: &[], figs: &[] },
    Setting { key: "burst_lock", does: "The burst PLL's speed, as the phase correction per line (0.1: about 180 Hz, a ±800 Hz offset caught within a field).", about: "", choices: &[], figs: &[] },
    Setting { key: "apc_damp", does: "The burst PLL's damping.", about: "", choices: &[], figs: &[] },
    Setting { key: "apc_dc", does: "The burst PLL's static gain, in Hz per degree: a subcarrier off frequency leaves about 1° of hue per 80 Hz at the default.", about: "", choices: &[], figs: &[] },
    Setting { key: "apc_hold", does: "The colour oscillator's pulling range, ±Hz: a subcarrier further off is not held (the hue turns and the killer cuts the colour).", about: "", choices: &[], figs: &[] },
    Setting { key: "color_killer", does: "The colour killer (see *Words*).", about: "", choices: &[], figs: &[] },
    Setting {
        key: "burst_key",
        does: "How the burst gate is keyed.",
        about: "",
        choices: &[
            ("Line oscillator (flyback)", "On every line, by the line oscillator: without sync it slides over the line and reads whatever colour passes."),
            ("Line oscillator, only with sync in coincidence", "Only on lines whose sync is where expected: no sync, no colour."),
        ],
        figs: &[],
    },
    Setting {
        key: "killer_mode",
        does: "The killer's speed.",
        about: "",
        choices: &[("Per field", "Decided each field."), ("Fast (per line, colour bands)", "Per line: near the threshold the colour comes and goes in bands.")],
        figs: &[],
    },
    Setting { key: "killer_thr", does: "The burst level below which the colour is killed, in % of nominal (10 %: about −20 dB).", about: "", choices: &[], figs: &[] },
    Setting { key: "killer_hyst", does: "Its hysteresis, in dB.", about: "", choices: &[], figs: &[] },
    Setting { key: "killer_delay", does: "How many fields it waits before acting.", about: "", choices: &[], figs: &[] },
    Setting { key: "killer_tau", does: "The fast killer's time constant, in ms.", about: "", choices: &[], figs: &[] },
    Setting { key: "secam_id_tau", does: "SECAM's line identification: its time constant, in ms.", about: "", choices: &[], figs: &[] },
    Setting { key: "pal_id_tau", does: "PAL's identification (which line has V inverted): its time constant, in ms.", about: "", choices: &[], figs: &[] },
    Setting {
        key: "acc_det",
        does: "How the ACC measures the burst.",
        about: "",
        choices: &[
            ("Synchronous (burst axis)", "On the burst's own axis: noise averages out."),
            ("Average detector", "The envelope's average: noise reads as burst (the colour turned down in noise)."),
            ("Peak detector", "Peaks: noise spikes pull the colour down, and it recovers slowly (pumping)."),
        ],
        figs: &[],
    },
    Setting { key: "acc_range", does: "The ACC's range: the most it amplifies.", about: "", choices: &[], figs: &[] },
    Setting { key: "acc_tau", does: "The ACC's time constant, in ms.", about: "", choices: &[], figs: &[] },
    Setting { key: "acc_attack", does: "The peak detector's attack, in ms.", about: "", choices: &[], figs: &[] },
    Setting { key: "acc_strength", does: "How fully the ACC regulates (0: none, 1 full).", about: "", choices: &[], figs: &[] },
    Setting { key: "xtal_ppm", does: "The subcarrier crystal's error, in ppm.", about: "", choices: &[], figs: &[] },
    Setting { key: "hue_drift", does: "An ageing set's hue drift, in degrees.", about: "", choices: &[], figs: &[] },
    Setting { key: "hue_drift_tau", does: "How slowly it drifts, in seconds.", about: "", choices: &[], figs: &[] },
    Setting { key: "hue", does: "Hue (tint): turns every colour, in degrees.", about: "", choices: &[], figs: &[] },
    Setting { key: "saturation", does: "Colour: 0 black and white, 1 nominal.", about: "", choices: &[], figs: &[] },
    Setting {
        key: "rgb_sat",
        does: "Whether the colour control acts on the RGB input.",
        about: "",
        choices: &[("No (RGB inserted after the colour control)", "No: the RGB picture is put in after it (as SCART sets)."), ("Yes (RGB matrixed to YUV)", "Yes: the RGB input turned into colour differences first.")],
        figs: &[],
    },
    Setting { key: "contrast", does: "Contrast: the picture's gain.", about: "", choices: &[], figs: &[] },
    Setting { key: "brightness", does: "Brightness: the black level (0 lifts black by 1 % of white).", about: "", choices: &[], figs: &[] },
    Setting {
        key: "black_ref",
        does: "Where the set expects black.",
        about: "",
        choices: &[("Standard", "The standard's: 7.5 IRE on the 525-line systems but NTSC-J, at blanking on the others."), ("0 IRE", "At blanking."), ("7.5 IRE", "At 7.5 IRE (setup).")],
        figs: &[],
    },
    Setting {
        key: "video_agc",
        does: "The video gain.",
        about: "",
        choices: &[("Fixed (no AGC)", "A fixed gain (most sets' AV inputs)."), ("Sync-referenced AGC", "Set from each line's sync height (back porch to tip): copy protection's pulses fool it a little.")],
        figs: &[],
    },
    Setting { key: "agc_tau", does: "The AGC's time constant, in ms.", about: "", choices: &[], figs: &[] },
    Setting { key: "persist_ms", does: "How long the screen glows after the beam has passed, in ms (1: a colour tube's; long values: a long-persistence monochrome or radar tube): rows not drawn again fade by it.", about: "", choices: &[], figs: &[] },
    Setting { key: "crt_bw", does: "The tube's drive amplifier's bandwidth (−3 dB), in MHz (0: ideal): on the screen only, not on the outputs.", about: "", choices: &[], figs: &[] },
    Setting { key: "cc_loss", does: "Closed captions: erased this long after the line-21 waveform is lost, in seconds.", about: "", choices: &[], figs: &[] },
    Setting { key: "cc_erase", does: "Closed captions: erased after this long without caption data, in seconds (0: never).", about: "", choices: &[], figs: &[] },
];

static RX_GROUPS: &[(&str, &[B])] = &[
    ("Sync / deflection", &[B::P("How the set finds the sync and drives the beam. Most of it acts on the analog sync only.")]),
    ("DC restore / ABL", &[B::P("Keeping the black level in place on the way to the tube, and the limit on the tube's beam current.")]),
    ("Colour demodulator", &[B::P("Two synchronous detectors take the colour off the subcarrier along two axes; a matrix turns their outputs into colour differences.")]),
    ("Flesh tone / VIR", &[B::P("The 1970s and 80s American sets' automatic colour helpers.")]),
    ("Killer / ACC", &[B::P("The colour killer and the automatic colour control (see *Words*).")]),
];

pub static TV: Page = Page {
    tagline: "A colour TV set: the receiver that finds the sync, separates and decodes the colour, and the screen that shows it.",
    intro: &[
        Section { id: "overview", head: "What it does", body: RX_INTRO },
        Section {
            id: "screens",
            head: "Screens and outputs",
            body: &[
                B::P("The first TV in the patch is the main screen: its settings are also in the Receiver tab. Every other TV is a receiver of its own in its own window (its settings under its picture; the window's button hides them); closing the window hides it, the inspector's Show window opens it again."),
                B::P("Composite out gives the picture as this receiver decodes it (its sync, its colour decoding and killer, its ABL) encoded into composite again, one frame late: TVs in a chain each add their own interpretation, and a frame. With Show picture off the screen is not decoded and the TV is kept for that output. Whatever is patched into Audio L and R is what the speakers play: an Audio source's outputs, or even composite video, to hear it (line whine, field buzz)."),
            ],
        },
        Section { id: "terms", head: "Words", body: &[B::Terms(RX_TERMS)] },
    ],
    groups: RX_GROUPS,
    settings: &[
        Setting { key: "show", does: "Show picture: off, the screen is not decoded, the TV kept for its Composite out.", about: "", choices: &[], figs: &[] },
        Setting { key: "out_vbi", does: "Composite out carries the vertical interval's data (test lines, captions, teletext).", about: "", choices: &[], figs: &[] },
        Setting { key: "out_color", does: "Composite out in colour (off: black and white).", about: "", choices: &[], figs: &[] },
    ],
    also: &[RECEIVER],
    jacks: &[
        ("in:video", "Composite."),
        ("in:y", "S-Video Y."),
        ("in:c", "S-Video C."),
        ("in:y_comp", "Component Y."),
        ("in:pb", "Component Pb."),
        ("in:pr", "Component Pr."),
        ("in:r", "RGB: R."),
        ("in:g", "RGB: G, with the sync."),
        ("in:b", "RGB: B."),
        ("in:audio_l", "Sound, left: what the speakers (and a recording) play (one alone plays on both sides)."),
        ("in:audio_r", "Sound, right."),
        ("out:video", "The picture as decoded, encoded into composite again, one frame late."),
    ],
    outro: &[],
};

pub static DECODER: Page = Page {
    tagline: "A whole TV receiver whose picture comes out as R, G, B signals again: to work on a decoded picture with the synth's modules.",
    intro: &[
        Section {
            id: "overview",
            head: "What it does",
            body: &[
                B::P("The Decoder is the TV's receiver without its screen: the same settings, the same decoding, and the picture coming out as R, G and B (0 to 1), one frame late (a frame store holding both fields of a frame), to be processed by the synth's modules: a decoded picture made into a new pattern, its colour taken apart, fed to an encoder again."),
                B::P(RX_INTRO_FIRST),
                B::Fig(Fig::Chain(&RX_CHAIN_DEC), "The picture's path through the receiver."),
            ],
        },
        Section { id: "terms", head: "Words", body: &[B::Terms(RX_TERMS)] },
    ],
    groups: RX_GROUPS,
    settings: &[],
    also: &[RECEIVER],
    jacks: &[
        ("in:video", "Composite."),
        ("in:y", "S-Video Y."),
        ("in:c", "S-Video C."),
        ("in:y_comp", "Component Y."),
        ("in:pb", "Component Pb."),
        ("in:pr", "Component Pr."),
        ("in:r", "RGB: R."),
        ("in:g", "RGB: G, with the sync."),
        ("in:b", "RGB: B."),
        ("in:audio_l", "Sound, left (as the TV's)."),
        ("in:audio_r", "Sound, right."),
        ("out:r", "The decoded picture, red (0 to 1)."),
        ("out:g", "Green."),
        ("out:b", "Blue."),
    ],
    outro: &[],
};

/// The receiver in a paragraph (both pages).
const RX_INTRO_FIRST: &str = "A TV set does several jobs on the signal. Its **sync separator** takes the sync pulses off, and they hold two oscillators in step: the line oscillator, which sweeps the beam across, and the field oscillator, which sweeps it down. The picture part is **clamped** (its black level held), the brightness and the colour are **separated** (on composite they share one wire), the colour is **decoded** against the burst by a crystal oscillator locked to it, a **matrix** turns brightness and colour differences into red, green and blue, and the picture controls (contrast, brightness, colour, hue) act on the result.";

static RX_CHAIN: Chain = Chain {
    boxes: &["Input", "Clamp, gain", "Y/C separation", "Colour decoder", "Matrix", "Picture controls", "Screen"],
    words: &["", "", "", "", "", ""],
    lit: usize::MAX,
    back: &[],
};
static RX_CHAIN_DEC: Chain = Chain {
    boxes: &["Input", "Clamp, gain", "Y/C separation", "Colour decoder", "Matrix", "Picture controls", "R, G, B out"],
    words: &["", "", "", "", "", ""],
    lit: usize::MAX,
    back: &[],
};
static RX_SYNC: Chain = Chain {
    boxes: &["Sync separator", "Line oscillator (AFC)", "Field oscillator", "Deflection"],
    words: &["", "", ""],
    lit: usize::MAX,
    back: &[],
};

/// The sharpness's response (dB) at f MHz with strength k: 1 + k·(1 − cos(π f / f0)) / 2, the
/// detail signal low-passed near 2.2 f0 (`peaking_detail`).
fn peak_db(f: f32, k: f32, ps: &ParamSet) -> f32 {
    let f0 = ps.get("peak_freq").clamp(1.0, 4.0);
    let fc = 2.2 * f0;
    let lp = (1.0 - ((f - 0.85 * fc) / (0.3 * fc)).clamp(0.0, 1.0)).max(0.0);
    let d = 0.5 * (1.0 - (std::f32::consts::PI * f / f0).cos()) * lp;
    20.0 * (1.0 + k * d).log10()
}
fn rx_peak_1(f: f32, ps: &ParamSet) -> f32 {
    peak_db(f, 1.0, ps)
}
fn rx_peak(f: f32, ps: &ParamSet) -> f32 {
    peak_db(f, ps.get("peaking"), ps)
}
static RX_PEAK: Plot = Plot {
    curves: &[Curve { name: "At 1", f: rx_peak_1 }, Curve { name: "Now", f: rx_peak }],
    x: (0.0, 6.0),
    y: (-1.0, 10.0),
    log_x: false,
    x_name: "MHz",
    y_name: "dB",
    x_marks: &[(0.0, "0"), (1.0, "1"), (2.0, "2"), (3.0, "3"), (4.0, "4"), (5.0, "5"), (6.0, "6")],
    y_marks: &[(0.0, "0"), (6.0, "+6")],
    apart: false,
    stack: false,
    h: 120.0,
};

/// The detectors' axes for the demodulator setting (degrees on the U/V plane):
/// `decoder.rs`'s angles (I/Q 123° / 33°, equiband and ideal 0° / 90°, else the settings').
fn rx_axes(ps: &ParamSet) -> [f32; 2] {
    match ps.get("demod").round() as i32 {
        0 | 2 => [0.0, 90.0],
        1 => [123.0, 33.0],
        _ => [ps.get("dm_by_ang"), ps.get("dm_ry_ang")],
    }
}
/// A vectorscope's colour plane: the hues by angle, the saturation by radius; the detectors'
/// axes (white), the flesh axis and its window (orange) when correction is on.
fn rx_scope(u: f32, v: f32, ps: &ParamSet) -> [f32; 3] {
    let (x, y) = (2.0 * u - 1.0, 1.0 - 2.0 * v);
    let r = (x * x + y * y).sqrt();
    if r > 0.96 {
        return [0.07, 0.07, 0.08];
    }
    let ang = y.atan2(x).to_degrees();
    let on_ray = |a: f32, width: f32| -> bool {
        let d = (ang - a + 540.0).rem_euclid(360.0) - 180.0;
        d.abs() * r.max(0.05) * std::f32::consts::PI / 180.0 < width
    };
    for a in rx_axes(ps) {
        if on_ray(a, 0.012) || on_ray(a + 180.0, 0.006) {
            return [0.97, 0.97, 0.97];
        }
    }
    if ps.get("ft_mode") > 0.5 {
        let fa = ps.get("ft_axis");
        if on_ray(fa, 0.012) {
            return [1.0, 0.6, 0.2];
        }
        if ps.get("ft_mode") < 1.5 {
            let w = ps.get("ft_range");
            if (on_ray(fa - w, 0.006) || on_ray(fa + w, 0.006)) && r > 0.2 {
                return [1.0, 0.6, 0.2];
            }
        }
    }
    // the colour at that place: U, V up to 0.6 at the rim, at half brightness
    let s = 0.6 * r;
    let (y0, (sa, ca)) = (0.5, ang.to_radians().sin_cos());
    let (rr, bb) = (y0 + s * sa / 0.877, y0 + s * ca / 0.492);
    let gg = (y0 - 0.299 * rr - 0.114 * bb) / 0.587;
    [rr.clamp(0.0, 1.0), gg.clamp(0.0, 1.0), bb.clamp(0.0, 1.0)]
}
static RX_SCOPE: Pics = Pics { pics: &[Pic { name: "The colour plane", f: rx_scope, mark: None }], w: 200.0, aspect: 1.0 };

