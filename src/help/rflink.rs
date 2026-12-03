//! (v0.8.164) The RF link's help page. Written from its stage (`ntsc_stages`: `rf.rs`,
//! `rf/chan.rs`, `rf/stereo.rs`, `rf/nicam.rs`) and README *RF link*.

use super::devices3::AUDIO_JACKS_NOTE;
use super::{Chain, Curve, Fig, Page, Plot, Section, Setting, B};
use ntsc_core::stage::ParamSet;
use ntsc_core::stages::rf;
use ntsc_core::standard::{Standard, System};
use std::sync::OnceLock;

pub static RF: Page = Page {
    tagline: "A TV broadcast over the air: the transmitter, the path to the house (echoes, aircraft, fading, interference, noise) and the TV's tuner, IF, detector and sound decoder.",
    intro: &[
        Section {
            id: "overview",
            head: "What it does",
            body: &[
                B::P("Before cable and satellite, television came through the air. A **transmitter** put the picture on a radio carrier by amplitude modulation, most of one sideband filtered off to save room (vestigial sideband), with the sound on a second carrier just above it. The TV's **tuner** picked one channel out of the aerial's signal and shifted it to an intermediate frequency (**IF**), where it was filtered and amplified; a **detector** recovered the picture, and the sound was taken from its own carrier."),
                B::P("Everything on the way left its mark: ghosts from signals bouncing off hills and buildings, aircraft flutter, snow from a weak signal, interference from other stations and carriers, and the receiver's own faults (mistuning, misaligned coils, worn parts). The module simulates the whole link on the radio signal itself, so those effects come out of it rather than being painted on: the snow, the ghosts, NTSC's 920 kHz beat, the sound's buzz, the AGC's pumping. Its figures (what goes on the air, the C/N from the aerial level, each echo, the aircraft's Doppler, the interference, the tuning, the detector's lock, the AGC, the sound decoder's mode) are under *Figures now* at the top of this page."),
                B::Fig(Fig::Chain(&RF_CHAIN), "The link."),
                B::Fig(Fig::Plot(&RF_CURVES), "An NTSC-M channel (drawn by the module's own filter curves, the IF coils as set now): the transmitter's vestigial sideband filter, and the receiver's IF with its Nyquist slope through the vision carrier, the colour subcarrier (3.58 MHz) on its roll-off and the sound carrier (4.5 MHz) on a shelf 20 dB down."),
                B::P(AUDIO_JACKS_NOTE),
            ],
        },
        Section {
            id: "terms",
            head: "Words",
            body: &[B::Terms(&[
                ("Vestigial sideband", "Amplitude modulation with most of the lower sideband filtered off. The receiver's IF passes the carrier at half strength on a slope (the Nyquist slope), so that the two halves add up flat again."),
                ("Negative modulation", "The carrier strongest at the sync tips and weakest at white, as on every system but France's L (positive): noise shows as dark specks."),
                ("Echo, ghost", "The signal arriving again a little later by a longer path (a reflection): a fainter copy of the picture to the right."),
                ("Co-channel", "A distant station on the same channel: its picture faintly through ours, and bars from the difference of the carriers' frequencies."),
                ("Intercarrier sound", "The sound taken as the beat between the vision and sound carriers (4.5 MHz on M, 5.5 on B/G): it stays in tune with the picture, but the vision carrier's phase errors buzz in it."),
                ("dBµV", "Decibels above 1 microvolt: the aerial signal's level."),
                ("AFT", "Automatic fine tuning: a loop that keeps the tuner on the carrier."),
            ])],
        },
    ],
    groups: &[
        ("Receiver: IF alignment", &[B::P("The IF's four stagger-tuned coils (each a resonant circuit tuned to its own part of the channel) and the reference coil. In an old set they drift off: the IF curve bends, and the picture smears, rings, or loses its colour.")]),
        ("Receiver: video amplifier", &[B::P("The amplifier after the detector, with its coupling capacitors drying out over the years.")]),
    ],
    settings: &[
        Setting {
            key: "sound_system",
            does: "The sound system on the air.",
            about: "",
            choices: &[
                ("Auto (standard's own)", "The standard's own: BTSC on NTSC-M and PAL-M, EIAJ on NTSC-J, A2 on B/G, NICAM on I, L and D/K."),
                ("Mono", "One FM sound (AM on L)."),
                ("BTSC / MTS stereo (+SAP)", "The US system: a pilot at the line rate, L − R on twice it with dbx-TV noise reduction, a second programme (SAP) at five times."),
                ("A2 / Zweiton stereo", "The German system: a second FM sound carrier, with a 54.69 kHz pilot and its ident."),
                ("NICAM-728 stereo", "Digital stereo (728 kbit/s) on a carrier of its own."),
                ("EIAJ (Japan) stereo", "Japan's system: the sub channel FM on twice the line rate, a control tone at 3.5 times."),
            ],
            figs: &[],
        },
        Setting {
            key: "snd_prog",
            does: "What A2, NICAM and EIAJ carry.",
            about: "",
            choices: &[("Stereo", "Left and right."), ("Dual (two programmes: A = left, B = right)", "Two programmes (two languages): A from the left input, B from the right; the receiver's SAP / 2nd channel plays B.")],
            figs: &[],
        },
        Setting {
            key: "sap",
            does: "BTSC's second audio programme subcarrier (at five times the line rate).",
            about: "",
            choices: &[("Off", "None."), ("On: carries the left channel", "On the air, carrying the left input."), ("On: carrier only (silent)", "On the air, silent.")],
            figs: &[],
        },
        Setting { key: "snd_rel_db", does: "The sound carrier's level against the standard's (B/G 13 dB, the others 10 dB below the vision peak), in dB.", about: "", choices: &[], figs: &[] },
        Setting { key: "sub_rel_db", does: "The A2 second carrier's or NICAM's level against the standard's (20 dB below the vision peak; NICAM on D/K and L 27 dB), in dB.", about: "", choices: &[], figs: &[] },
        Setting { key: "am_pct", does: "SECAM-L's AM sound: its modulation depth at full-scale sound, in %.", about: "", choices: &[], figs: &[] },
        Setting { key: "icpm_deg", does: "Incidental carrier phase modulation: the vision carrier's phase at white against blanking, in degrees. An intercarrier receiver hears it: a buzz at the line and field rates.", about: "", choices: &[], figs: &[] },
        Setting { key: "tx_dg", does: "The transmitter's differential gain: the colour's strength at white against blanking (the power amplifier's curve), in %.", about: "", choices: &[], figs: &[] },
        Setting { key: "white_clip", does: "The white clipper: the picture clipped above this % of reference white (140: off), so the carrier never cuts off.", about: "", choices: &[], figs: &[] },
        Setting { key: "tx_clamp", does: "The input clamp: every line's back porch held at blanking, taking hum, tilt and DC off the input.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "precorr",
            does: "The transmitter's group-delay pre-correction.",
            about: "",
            choices: &[
                ("Standard (the system's)", "The standard receiver's IF delay pre-corrected (the FCC's on M, BT.470's on B/G): the colour arrives in step with the brightness."),
                ("Off", "Not pre-corrected: the receiver's delay shows, the colour shifted against the brightness."),
            ],
            figs: &[],
        },
        Setting { key: "echo1_us", does: "The first echo (ghost): its delay, in µs.", about: "", choices: &[], figs: &[] },
        Setting { key: "echo1_db", does: "Its level against the direct signal, in dB (−40: off; above 0, stronger than the direct signal: a leading ghost).", about: "", choices: &[], figs: &[] },
        Setting { key: "echo1_deg", does: "Its carrier phase, in degrees: in phase a positive ghost, opposite a negative one, between a smeared one.", about: "", choices: &[], figs: &[] },
        Setting { key: "echo2_us", does: "The second echo: its delay.", about: "", choices: &[], figs: &[] },
        Setting { key: "echo2_db", does: "Its level (−40: off).", about: "", choices: &[], figs: &[] },
        Setting { key: "echo2_deg", does: "Its carrier phase.", about: "", choices: &[], figs: &[] },
        Setting { key: "echo3_us", does: "The third echo: its delay.", about: "", choices: &[], figs: &[] },
        Setting { key: "echo3_db", does: "Its level (−40: off).", about: "", choices: &[], figs: &[] },
        Setting { key: "echo3_deg", does: "Its carrier phase.", about: "", choices: &[], figs: &[] },
        Setting { key: "flutter_db", does: "An aircraft passing: its echo's level as it crosses, in dB (−40: none). The echo's delay and phase sweep as it flies: the picture flutters.", about: "", choices: &[], figs: &[] },
        Setting { key: "flutter_us", does: "The aircraft's echo delay at its crossing, in µs.", about: "", choices: &[], figs: &[] },
        Setting { key: "flutter_speed", does: "The aircraft's speed, in m/s: faster, faster flutter.", about: "", choices: &[], figs: &[] },
        Setting { key: "flutter_every", does: "How often an aircraft passes, in seconds.", about: "", choices: &[], figs: &[] },
        Setting { key: "rf_mhz", does: "The channel's vision carrier frequency, in MHz: it sets the echoes' carrier phases and the aircraft's Doppler.", about: "", choices: &[], figs: &[] },
        Setting { key: "level_dbuv", does: "The aerial signal's level, in dBµV (the vision carrier at its sync peak, across 75 Ω). With the tuner's noise figure it sets the C/N: weaker, more snow.", about: "", choices: &[], figs: &[(Fig::Plot(&RF_CNR), "The C/N the front end makes against the aerial level, with the noise figure and the RF AGC's take-over now (NTSC-M): above the take-over it stays.")] },
        Setting { key: "nf_db", does: "The tuner's noise figure, in dB: the noise it adds.", about: "", choices: &[], figs: &[] },
        Setting { key: "rf_agc_dbuv", does: "The aerial level above which the tuner's RF AGC turns its first stage down (against overload): the C/N stays at its value there.", about: "", choices: &[], figs: &[] },
        Setting { key: "fade_db", does: "Slow fading, in dB rms: the signal coming and going.", about: "", choices: &[], figs: &[] },
        Setting { key: "fade_s", does: "How slowly it fades, in seconds.", about: "", choices: &[], figs: &[] },
        Setting { key: "impulse_rate", does: "Impulse noise (car ignition): clusters a second (with One engine, its firings a second): specks across the picture, black with negative modulation, white on L.", about: "", choices: &[], figs: &[] },
        Setting { key: "impulse_amp", does: "Their strength, times the sync-tip carrier at the IF's output.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "impulse_src",
            does: "Where the impulses come from.",
            about: "",
            choices: &[("Random (traffic)", "Clusters at random, as passing traffic makes."), ("One engine (regular firing)", "One engine near the aerial, firing regularly.")],
            figs: &[],
        },
        Setting { key: "cochannel_db", does: "A distant station on the same channel, its level against ours, in dB (−80: off).", about: "", choices: &[], figs: &[] },
        Setting { key: "cochannel_offset_hz", does: "Its carrier's offset from ours, in Hz: it sets the bars' spacing and movement.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "co_precision",
            does: "How the two stations' carriers are held.",
            about: "",
            choices: &[("Precision offset (locked)", "Both locked to the offset exactly: the bars stand still."), ("Non-precision (±500 Hz, wandering)", "Off by up to ±500 Hz and wandering: the bars move.")],
            figs: &[],
        },
        Setting { key: "co_sync_ppm", does: "The co-channel station's timing against ours, in parts per million: its picture drifts through ours.", about: "", choices: &[], figs: &[] },
        Setting { key: "adj_upper_db", does: "The upper neighbouring channel's vision carrier, its level against ours, in dB (−80: off).", about: "", choices: &[], figs: &[] },
        Setting { key: "adj_lower_db", does: "The lower neighbouring channel's sound carrier, its level against our vision carrier, in dB (−80: off).", about: "", choices: &[], figs: &[] },
        Setting {
            key: "raster",
            does: "The 7 MHz systems' channel spacing (where the neighbours sit).",
            about: "",
            choices: &[("VHF (7 MHz channels)", "The neighbours 7 MHz away."), ("UHF (8 MHz channels)", "8 MHz away (these systems' UHF channels).")],
            figs: &[],
        },
        Setting { key: "cw_db", does: "An interfering carrier, its level against ours, in dB (−80: off): a crosshatch over the picture.", about: "", choices: &[], figs: &[] },
        Setting { key: "cw_mhz", does: "Its offset from the vision carrier, in MHz.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "cw_mod",
            does: "The interfering carrier's modulation.",
            about: "",
            choices: &[
                ("Unmodulated (CW)", "A steady carrier: a still crosshatch."),
                ("AM (the programme sound)", "AM with the programme's sound."),
                ("FM (the programme sound, ±75 kHz)", "FM with it: the crosshatch moves with the sound."),
            ],
            figs: &[],
        },
        Setting { key: "xmod_dbuv", does: "The tuner's overload: the unwanted signal's level at the aerial that makes 1 % cross-modulation (130: never). Beyond it, the strongest unwanted station's modulation is printed onto ours.", about: "", choices: &[], figs: &[] },
        Setting { key: "fine_tune_khz", does: "Fine tuning, in kHz (+: the signal moves up the IF curve): off tune the picture smears or its colour fades.", about: "", choices: &[], figs: &[] },
        Setting { key: "aft", does: "Automatic fine tuning: pulls the tuning onto the carrier (95 % of the error, in about 0.3 s), toward the reference coil's zero.", about: "", choices: &[], figs: &[] },
        Setting { key: "lo_drift_khz", does: "The tuner's oscillator drifting as the set warms up, reached over about five minutes, in kHz.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "detector",
            does: "The vision detector.",
            about: "",
            choices: &[
                ("Envelope (diode)", "A diode: its distortion (quadrature) grows when mistuned."),
                ("Synchronous (PLL)", "A phase-locked loop (TDA9800 class, 60 kHz wide): it catches the carrier from −0.3 to +1 MHz of tuning error, and again after an outage."),
                ("Quasi-synchronous (tuned reference)", "One tuned circuit gives the reference: its phase error grows off tune."),
            ],
            figs: &[],
        },
        Setting { key: "noise_inv", does: "The noise inverter: impulses that go past the sync tip (beyond 143 % of it) are replaced by blanking (on L, white spots by grey): ignition specks less visible.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "agc_mode",
            does: "How the receiver sets its gain.",
            about: "",
            choices: &[("Peak (sync tip / peak white)", "From the sync tips (on L, peak white)."), ("Keyed (gated)", "From a window on each line, with a time constant of its own.")],
            figs: &[],
        },
        Setting { key: "agc_attack_ms", does: "Peak AGC: how fast it turns the gain down, in ms.", about: "", choices: &[], figs: &[] },
        Setting { key: "agc_rel50_ms", does: "Peak AGC: the time it takes to turn the gain back up 50 dB, in ms (slow: the picture dims after a burst of interference).", about: "", choices: &[], figs: &[] },
        Setting { key: "agc_keyed_ms", does: "Keyed AGC: its time constant, in ms.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "sound_if",
            does: "How the receiver takes the sound.",
            about: "",
            choices: &[("Intercarrier", "As the beat between the carriers: the picture's buzz in it."), ("Quasi-split (QSS)", "Against a carrier of its own (a narrow loop): no line-rate whine (L always).")],
            figs: &[],
        },
        Setting { key: "sound_trap", does: "A notch at the sound carrier in the picture's path. Off, the sound carrier beats with the colour as fine patterns (NTSC's 920 kHz beat).", about: "", choices: &[], figs: &[] },
        Setting {
            key: "sound_rx",
            does: "The receiver's sound decoder.",
            about: "",
            choices: &[
                ("Auto (stereo when identified)", "Stereo or dual when the pilot or ident is found, else mono."),
                ("Force mono", "Mono."),
                ("SAP / 2nd channel", "The second programme (BTSC's SAP, A2's or NICAM's B)."),
            ],
            figs: &[],
        },
        Setting { key: "rx_dg", does: "The detector's differential gain: the colour's strength at white against blanking, in %.", about: "", choices: &[], figs: &[] },
        Setting { key: "rx_dp", does: "The IF's differential phase: the colour's hue at white against blanking, in degrees.", about: "", choices: &[], figs: &[] },
        Setting { key: "if_c1", does: "IF coil 1 (the vision carrier's side) off its frequency, in MHz.", about: "", choices: &[], figs: &[] },
        Setting { key: "if_c2", does: "IF coil 2 (the low video frequencies) off, in MHz.", about: "", choices: &[], figs: &[] },
        Setting { key: "if_c3", does: "IF coil 3 (the high video frequencies and the colour) off, in MHz.", about: "", choices: &[], figs: &[] },
        Setting { key: "if_c4", does: "IF coil 4 (the sound side) off, in MHz.", about: "", choices: &[], figs: &[] },
        Setting { key: "ref_coil_khz", does: "The reference coil (the AFT's zero; the quasi-synchronous detector's tuned circuit) off, in kHz.", about: "", choices: &[], figs: &[] },
        Setting { key: "va_loss", does: "Low-frequency loss: a large bright area sags darker along the line, and a dark trail follows it (streaking).", about: "", choices: &[], figs: &[] },
        Setting { key: "va_tau_us", does: "The coupling time constant, in µs: how long the trails are.", about: "", choices: &[], figs: &[] },
        Setting { key: "va_drift", does: "Ageing: the parts wander as the set warms up.", about: "", choices: &[], figs: &[] },
        Setting { key: "ps_ripple", does: "The power supply's ripple, 0 to 1: hum bars, the oscillator and the IF gain wobbling with it.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "mains",
            does: "The mains frequency.",
            about: "",
            choices: &[("Auto (the standard's)", "60 Hz on 525 lines, 50 Hz on 625."), ("60 Hz", "60 Hz."), ("50 Hz", "50 Hz.")],
            figs: &[],
        },
        Setting {
            key: "ps_rect",
            does: "The supply's rectifier.",
            about: "",
            choices: &[("Full-wave (ripple at 2× mains)", "The ripple at twice the mains frequency."), ("Half-wave (ripple at mains)", "At the mains frequency.")],
            figs: &[],
        },
    ],
    also: &[],
    jacks: &[
        ("in:video", "The programme sent."),
        ("b_video", "The co-channel station's own programme: its picture moves through ours (unpatched: ours, delayed and drifting)."),
        ("in:audio_l", "Sound sent, left."),
        ("in:audio_r", "Right."),
        ("out:video", "The receiver's composite out."),
        ("out:audio_l", "The receiver's sound, left."),
        ("out:audio_r", "Right."),
    ],
    outro: &[],
};

static RF_CHAIN: Chain = Chain {
    boxes: &["Composite + sound", "Transmitter", "The air", "Tuner", "IF filter", "Detector, AGC", "Video amplifier", "Composite out"],
    words: &["", "", "", "", "", "", ""],
    lit: usize::MAX,
    back: &[],
};

fn ntsc_m() -> &'static Standard {
    static S: OnceLock<Standard> = OnceLock::new();
    S.get_or_init(|| Standard::new(System::NtscM))
}
fn rf_vsb(x: f32, ps: &ParamSet) -> f32 {
    rf::link_curves(ps, ntsc_m(), x as f64 * 1e6).0 as f32
}
fn rf_if(x: f32, ps: &ParamSet) -> f32 {
    rf::link_curves(ps, ntsc_m(), x as f64 * 1e6).1 as f32
}
static RF_CURVES: Plot = Plot {
    curves: &[Curve { name: "Transmitter (VSB)", f: rf_vsb }, Curve { name: "Receiver's IF", f: rf_if }],
    x: (-2.0, 6.0),
    y: (0.0, 1.15),
    log_x: false,
    x_name: "MHz from the vision carrier",
    y_name: "",
    x_marks: &[(-1.25, "−1.25"), (0.0, "0"), (3.58, "3.58"), (4.5, "4.5")],
    y_marks: &[(0.0, "0"), (0.5, "½"), (1.0, "1")],
    apart: false,
    stack: false,
    h: 150.0,
};

/// The front end's C/N at aerial level x: `rf::front_end_cnr` with the level x.
fn rf_cnr(x: f32, ps: &ParamSet) -> f32 {
    (x.min(ps.get("rf_agc_dbuv")) as f64 - rf::ktb_dbuv(ntsc_m()) - ps.get("nf_db") as f64) as f32
}
static RF_CNR: Plot = Plot {
    curves: &[Curve { name: "C/N", f: rf_cnr }],
    x: (0.0, 110.0),
    y: (-10.0, 90.0),
    log_x: false,
    x_name: "aerial level (dBµV)",
    y_name: "dB",
    x_marks: &[(0.0, "0"), (30.0, "30"), (50.0, "50"), (70.0, "70"), (90.0, "90"), (110.0, "110")],
    y_marks: &[(0.0, "0"), (40.0, "40"), (80.0, "80")],
    apart: false,
    stack: false,
    h: 130.0,
};
