//! (v0.8.164) The VCR's help page. Written from its stage (`ntsc_stages`: `vcr/` — `deck.rs`,
//! `format.rs`, `decks.rs`, `mech.rs`, `audio.rs`, `print.rs`, `speed.rs`) and README *VCR*.

use super::{Chain, Curve, Fig, Page, Pic, Pics, Plot, Section, Setting, B};
use ntsc_core::stage::ParamSet;

/// The record and playback decks' choices (`vcr::decks::DECKS`).
static DECK_CHOICES: &[(&str, &str)] = &[
    ("Standard deck", "The reference machine: two heads, Hi-Fi sound, record AGC, HQ."),
    ("Budget 2-head mono deck", "Two heads, mono linear sound only, a looser mechanism (twice the jitter, more wow), auto tracking that hunts, slower to lock, a little misaligned."),
    ("4-head Hi-Fi stereo deck", "Four heads (clean stills and search), Hi-Fi stereo, a steadier mechanism, auto tracking."),
    ("Pro editing deck (built-in TBC)", "A professional deck: four heads, a time-base corrector removing nearly all the timing error, less noise, quick to lock, its sound heard in search (cue)."),
    ("Multi-standard deck", "Four heads, plays and records the other colour systems' tapes (SECAM ÷4 too)."),
    ("Portable / camcorder", "A portable recorder: no Hi-Fi, three times the jitter, much more wow, misaligned."),
    ("Worn rental-store deck", "A tired machine: worn heads, a wobbly time base, more noise, auto tracking that hunts, slow to lock."),
    ("SECAM ÷4 deck (France)", "A French SECAM deck: the colour recorded with its frequency divided by 4."),
];
static AUTO_TRACK: &[(&str, &str)] = &[
    ("Deck default", "As the playback deck has it (the budget, 4-head, pro, multi-standard and rental decks do)."),
    ("Off", "Manual tracking only (Tracking error)."),
    ("On", "Auto tracking, whatever the deck."),
];
static REC_AGC: &[(&str, &str)] = &[
    ("Deck default", "As the record deck has it (every deck here does)."),
    ("Off", "The input recorded at its own level."),
    ("On", "The input levelled from its sync."),
];

pub static VCR: Page = Page {
    tagline: "A home video recorder as it works: the picture written on tape as an FM brightness carrier and colour shifted down under it, read back by spinning heads, with the tape's wear and history, tracking, time-base wobble, dubbing, the transport's modes and the sound tracks.",
    intro: &[
        Section {
            id: "overview",
            head: "What it does",
            body: &[
                B::P("A **VCR** writes the picture on magnetic tape with two (or four) heads spinning on a tilted drum; each head lays one field as a long slanted **track** across the tape. Tape cannot hold the composite signal as it is, so the brightness is frequency-modulated onto a carrier of a few MHz and the colour is shifted down below it (**colour-under**: about 629 kHz on NTSC VHS), losing colour detail on the way. On playback the deck reads the tracks back, demodulates the FM and shifts the colour up again; what comes out bears the marks of a mechanical medium: noise, smeared and streaky colour, a wobbling time base, a torn line at the bottom of the picture where the heads hand over, dropouts, tracking bars."),
                B::P("The module records its input live and plays it back through a modelled deck: the formats (VHS, S-VHS, Betamax, U-matic, Video8) and their speeds, the record and playback decks (and how they differ), the tape's condition and history, the heads, the servos and the time base, the playback's picture controls and the sound tracks. Generations copy it deck to deck. Its face shows a status strip (what the transport and the heads do, what sound is heard), the signal coming off the heads down the field (drag it sideways: the tracking control) and the recorded spectrum."),
                B::Fig(Fig::Chain(&VCR_CHAIN), "Record, tape, playback; with Generations above 1, each copy is recorded again from the playback before it."),
                B::Fig(Fig::Plot(&VCR_SPECTRUM), "What a VHS deck records on an NTSC tape (drawn): the colour shifted under, the Hi-Fi sound's FM carriers (1.3 and 1.7 MHz), and the brightness's FM carrier swinging from 3.4 MHz at the sync tip to 4.4 MHz at white, with its sidebands."),
                B::P("Sound patched into Audio L / R in replaces the programme sound riding with the video (one alone feeds both sides; Audio mono in feeds the sides left unpatched); the sound comes out of Audio L / R out and Audio mono out ((L + R) / 2) after the tape, at the video rate."),
            ],
        },
        Section {
            id: "terms",
            head: "Words",
            body: &[B::Terms(&[
                ("Helical scan", "Recording with heads on a spinning, tilted drum: each head writes a slanted track across the tape, a field per track."),
                ("Colour-under", "The colour signal shifted down below the FM brightness carrier for the tape, and back up on playback: little colour detail, streaky colour noise."),
                ("Azimuth", "The two heads' gaps tilted opposite ways, so each reads its own tracks and little of the neighbours'."),
                ("Tracking", "How well the heads follow the tracks written. Off track, they read the neighbouring track, of the wrong azimuth: noise bars across the picture."),
                ("Head switch", "Where one head hands over to the other, a few lines before vertical sync: the bottom lines torn sideways."),
                ("Control track", "Pulses recorded along one edge of the tape, one a frame: the playback's capstan servo locks to them."),
                ("Dropout", "A moment the heads lose the signal (oxide shed, dust): a white streak; the deck repeats the line above."),
                ("Hi-Fi sound", "Stereo sound recorded as FM carriers by the drum's heads, under the picture: near CD quality, but it gives up before the picture does when the tracking is off."),
                ("Generation", "A copy of a copy: each dub plays the tape and records it again, adding its own noise, smear and time-base error."),
            ])],
        },
    ],
    groups: &[
        ("Decks", &[B::P("The deck that recorded the tape and the one that plays it. On the same machine the heads retrace their own tracks; on another, the two mechanisms' differences show (interchange): tracking that changes down the field, a skew step at the head switch, an azimuth error.")]),
        ("Tape history", &[B::P("What happened to the tape before: an old recording under the new one, the sound printing through from the next layer on the reel.")]),
        ("Time base", &[B::P("The timing errors a mechanical transport leaves on every line. A TV follows some of them; a time-base corrector removes them.")]),
    ],
    settings: &[
        Setting {
            key: "format",
            does: "The tape format.",
            about: "",
            choices: &[
                ("VHS", "JVC's home format (1976): about 3 MHz of brightness detail (240 lines), colour-under."),
                ("S-VHS", "Super VHS (1987): a higher FM carrier, about 5 MHz of brightness detail (400 lines); the same colour-under."),
                ("Betamax", "Sony's home format (1975): a little sharper than VHS (3.2 MHz)."),
                ("U-matic (low band)", "Sony's ¾-inch tape (1971), for news and industry: wider tape, a faster tape speed; 3.2 MHz of detail."),
                ("Video8", "The 8 mm camcorder format (1985): the sound as FM on the video tracks, no linear sound track."),
            ],
            figs: &[],
        },
        Setting {
            key: "rec_spd",
            does: "The speed the tape is recorded at (each format's own names in brackets).",
            about: "",
            choices: &[
                ("SP (Beta I)", "Standard play: the fastest, the best picture and sound."),
                ("LP (Beta II)", "Long play: slower, narrower tracks: more noise, less detail."),
                ("EP / SLP (Beta III)", "The slowest: the narrowest tracks, the noisiest picture; the linear sound loses its treble (to about 5 kHz)."),
            ],
            figs: &[],
        },
        Setting { key: "generations", does: "How many times the recording is copied deck to deck (1: the original). Each copy is a whole record and playback with its own deck's noise, losses, time base and heads.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "mode",
            does: "The transport.",
            about: "",
            choices: &[
                ("Play", "Plays."),
                ("Pause (still)", "A still frame: the heads scan one track over and over (a 2-head deck shows a noise bar where Still: noise-bar position puts it; a 4-head deck none)."),
                ("Search (FF)", "Fast forward with picture: the heads cross several tracks a field: noise bars (one at ×3, two at ×5)."),
                ("Reverse search", "The same, backwards."),
                ("Slow motion", "Slow playback at Slow-motion speed."),
                ("Frame advance", "A still that steps a frame every Frame-advance interval."),
                ("Shuttle (variable)", "Any speed from 10 times backwards to 10 times forwards: Shuttle speed."),
            ],
            figs: &[],
        },
        Setting { key: "search_speed", does: "Search: times normal speed.", about: "", choices: &[], figs: &[] },
        Setting { key: "pause_bar", does: "Still on a 2-head deck: where the noise bar sits (0 the top, 1 the bottom).", about: "", choices: &[], figs: &[] },
        Setting { key: "slow", does: "Slow motion: the speed, times normal.", about: "", choices: &[], figs: &[] },
        Setting { key: "shuttle", does: "Shuttle: the speed, times normal (negative: backwards).", about: "", choices: &[], figs: &[] },
        Setting { key: "advance", does: "Frame advance: seconds between steps.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "play_spd",
            does: "The speed the tape is played at.",
            about: "",
            choices: &[
                ("As recorded", "The deck follows the control track: the speed it was recorded at."),
                ("SP (Beta I)", "At SP whatever it was recorded at: a slower recording runs fast, with noise bars and high-pitched sound."),
                ("LP (Beta II)", "At LP."),
                ("EP / SLP (Beta III)", "At EP: a faster recording runs slow, its sound low."),
            ],
            figs: &[],
        },
        Setting {
            key: "heads",
            does: "The playback deck's video heads.",
            about: "",
            choices: &[("Deck's own", "As the playback deck has."), ("4 heads (double azimuth)", "A second pair for the slow speeds and trick play: clean stills."), ("2 heads", "Two: noise bars in still and search.")],
            figs: &[],
        },
        Setting {
            key: "rec_input",
            does: "Which input jacks are recorded.",
            about: "",
            choices: &[
                ("Auto (the jacks patched)", "The jacks carrying sync: S-Video by its Y, component by its Y, RGB by its G, else composite."),
                ("Composite", "The composite jack."),
                ("S-Video (Y/C)", "The S-Video jacks: recorded without separating luma and colour."),
                ("Component (Y Pb Pr)", "The component jacks, through the deck's transcoder."),
                ("RGB (sync on G)", "The RGB jacks, sync on G, through the deck's transcoder."),
            ],
            figs: &[],
        },
        Setting { key: "rec_deck", does: "The deck that records.", about: "", choices: DECK_CHOICES, figs: &[] },
        Setting { key: "play_deck", does: "The deck that plays.", about: "", choices: DECK_CHOICES, figs: &[] },
        Setting { key: "interchange", does: "How much the two decks' mechanical differences show, times their own (0: none). The same deck type for both is the same machine: no difference.", about: "", choices: &[], figs: &[] },
        Setting { key: "auto_track", does: "Auto tracking: the deck finds the tracking by itself (it sweeps at play start; a cheap deck keeps hunting).", about: "", choices: AUTO_TRACK, figs: &[] },
        Setting { key: "rec_agc", does: "The record deck's AGC: levels the input from its sync (copy protection's pulses fool it: the recording darkens).", about: "", choices: REC_AGC, figs: &[] },
        Setting {
            key: "tape_colour",
            does: "How the colour is put under the brightness on the tape.",
            about: "",
            choices: &[
                ("Same as output standard", "The record deck's own way for the standard (on SECAM: ÷4 with a SECAM ÷4 or multi-standard deck, else MESECAM)."),
                ("NTSC (±90°/line)", "NTSC's: the colour's phase turned ±90° a line on the two heads, so a one-line comb cancels the neighbouring track's colour."),
                ("PAL (90°/line)", "PAL's: turned 90° a line on one head, a two-line comb."),
                ("MESECAM (no rotation)", "Shifted down without turning (no comb): SECAM on decks outside France."),
                ("SECAM (÷4)", "French SECAM: the colour's frequency divided by 4 (about 1.1 MHz) for the tape, multiplied back on playback."),
            ],
            figs: &[],
        },
        Setting {
            key: "rec_sys",
            does: "The TV system the record deck is built for. On another field rate than the signal's, its drum cannot lock: the head switch runs through the picture and no colour is recorded; on another colour system, no colour.",
            about: "",
            choices: &[
                ("Same as the signal", "Built for the signal's system."),
                ("NTSC (525 lines, 60 fields)", "An NTSC deck."),
                ("PAL (625 lines, 50 fields)", "A PAL deck."),
                ("SECAM (625 lines, 50 fields)", "A SECAM deck."),
                ("PAL-M (525 lines, 60 fields)", "A PAL-M deck (Brazil)."),
                ("PAL-N (625 lines, 50 fields)", "A PAL-N deck (Argentina, Uruguay, Paraguay)."),
            ],
            figs: &[],
        },
        Setting {
            key: "play_sys",
            does: "The TV system the playback deck is built for. On another field rate than the tape's, it plays the tape 1.2 or 0.83 times as fast (no TV holds the picture; the sound's pitch shifts); on another colour system, black and white.",
            about: "",
            choices: &[
                ("Same as the record deck", "Built for the tape's system."),
                ("NTSC (525 lines, 60 fields)", "An NTSC deck."),
                ("PAL (625 lines, 50 fields)", "A PAL deck."),
                ("SECAM (625 lines, 50 fields)", "A SECAM deck."),
                ("PAL-M (525 lines, 60 fields)", "A PAL-M deck."),
                ("PAL-N (625 lines, 50 fields)", "A PAL-N deck."),
            ],
            figs: &[],
        },
        Setting { key: "lockup", does: "At play start the tape comes up to speed (0.3 s) and the servos lock: the bars roll through and settle.", about: "", choices: &[], figs: &[] },
        Setting { key: "lock_scale", does: "The lock-up time, times the deck's own.", about: "", choices: &[], figs: &[] },
        Setting { key: "ctl_damage", does: "Control-track dropouts a minute: each kicks the servos (the tracking jumps, the picture hiccups).", about: "", choices: &[], figs: &[] },
        Setting { key: "snag_rate", does: "Tape snags a minute: the tape catches and slows, then the capstan catches up: noise bars sweep through, the picture bends, the linear sound's pitch dips and rises; Hi-Fi crackles.", about: "", choices: &[], figs: &[] },
        Setting { key: "snag_depth", does: "How bad each snag is.", about: "", choices: &[], figs: &[] },
        Setting { key: "wear", does: "Oxide shedding, 0 to 1: dropouts and a weaker signal.", about: "", choices: &[], figs: &[] },
        Setting { key: "crease", does: "A creased tape edge, 0 to 1.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "crease_pos",
            does: "Which edge is creased.",
            about: "",
            choices: &[
                ("Bottom edge (control track: top of picture)", "The control track's edge: the start of the field damaged (the lines before vertical sync, the vertical interval), the servo kicked."),
                ("Top edge (sound track: bottom of picture)", "The sound track's edge: the bottom of the picture and the linear sound."),
            ],
            figs: &[],
        },
        Setting { key: "crinkle", does: "Stretched or crinkled tape, 0 to 1: stretches of tape where the tracks bend (a wavy time base) and the tracking shifts, for a second or two.", about: "", choices: &[], figs: &[] },
        Setting { key: "mould", does: "Mould, 0 to 1: specks and short dropouts.", about: "", choices: &[], figs: &[] },
        Setting { key: "age", does: "The tape's age, 0 to 1: a weaker signal, more noise.", about: "", choices: &[], figs: &[] },
        Setting { key: "cond_var", does: "The tape's condition changes along it (worse in places, on a 15-second scale) instead of being even.", about: "", choices: &[], figs: &[] },
        Setting { key: "erase", does: "How much of an old recording the worn erase head left, 0 to 1 (the old programme on Old recording in). The new FM overwrites most of the old, but the old colour-under survives: beat moiré, the old picture's colour under the new.", about: "", choices: &[], figs: &[] },
        Setting { key: "print", does: "Print-through: the layer wound against this one prints a faint, muffled echo of the sound one reel turn later, in dB (−80: off). Linear track only.", about: "", choices: &[], figs: &[] },
        Setting { key: "reel_pos", does: "Where the tape plays, from its start to its end: it sets how long one reel turn lasts, the echo's distance (VHS SP: about 2.5 s near the hub, 7.5 s on a full reel).", about: "", choices: &[], figs: &[] },
        Setting { key: "print_pre", does: "The pre-echo: the layer on the other side prints the sound one turn ahead, heard before the sound. For it the VCR's picture and sound come out one reel turn late.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "print_store",
            does: "How the tape was stored.",
            about: "",
            choices: &[("Rewound (pre-echo louder)", "Rewound: the pre-echo is the louder."), ("Tails out (post-echo louder)", "Tails out: the echo after the sound is.")],
            figs: &[],
        },
        Setting { key: "print_asym", does: "How much louder the louder echo is, in dB.", about: "", choices: &[], figs: &[] },
        Setting { key: "print_video", does: "The picture's print-through: a faint beat-pattern ghost of the picture one turn away, in dB (−80: off).", about: "", choices: &[], figs: &[] },
        Setting { key: "print_frags", does: "In how many track fragments per field the picture ghost shows (the next layer's tracks do not line up with these).", about: "", choices: &[], figs: &[] },
        Setting { key: "head_wear", does: "Video head wear, 0 to 1: less signal (more noise), more clogs.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "clog",
            does: "A clogged video head.",
            about: "",
            choices: &[("None", "Clean heads."), ("Head A", "Head A clogged: every other field turns to snow."), ("Head B", "Head B clogged."), ("Both heads", "Both: the whole picture snow.")],
            figs: &[],
        },
        Setting { key: "clog_rate", does: "Random head clogs a minute (oxide building up on a head, for 0.15 to 3 seconds).", about: "", choices: &[], figs: &[] },
        Setting {
            key: "edits",
            does: "How the recording was made in pieces: an edit point every Edit every seconds.",
            about: "",
            choices: &[
                ("None", "One continuous recording."),
                ("Pause-record (assemble)", "Paused and resumed: a short servo hiccup, a moment of rainbow interference where the old recording overlaps."),
                ("Crash record", "Recording started anew: the servos lock up again (the picture rolls), and seconds of the old recording show under the new (rainbow moiré)."),
                ("Insert edit", "An editing deck's insert (flying erase head, control track kept): a one-field glitch."),
            ],
            figs: &[],
        },
        Setting { key: "edit_every", does: "How often an edit point comes, in seconds.", about: "", choices: &[], figs: &[] },
        Setting { key: "blank_prob", does: "The chance of a stretch of blank (never recorded) tape before an edit: snow, no sync, the servos running free, then locking again.", about: "", choices: &[], figs: &[] },
        Setting { key: "leader", does: "Blank tape at the start of the tape, in seconds.", about: "", choices: &[], figs: &[] },
        Setting { key: "noise", does: "Tape and head noise against the format's nominal, in dB.", about: "", choices: &[], figs: &[] },
        Setting { key: "dropouts", does: "Dropouts a second.", about: "", choices: &[], figs: &[] },
        Setting { key: "doc", does: "The dropout compensator: a dropout (the signal off the heads 26 dB down) replaced with the line above, for at most 3 lines.", about: "", choices: &[], figs: &[] },
        Setting { key: "tracking", does: "The tracking error, in track pitches: off track, noise bars.", about: "", choices: &[], figs: &[(Fig::Pics(&VCR_TRACKS), "The tape seen from the coated side (the tracks' slant and width exaggerated): the tracks of heads A and B, the linear sound track along the top edge, the control track along the bottom; the white lines: the playing head's path with the tracking, linearity and head-path settings now.")] },
        Setting { key: "track_skew", does: "Track linearity error from the top of the field to the bottom, in track pitches: tracking that changes down the picture (a noise band the tracking control can only move).", about: "", choices: &[], figs: &[] },
        Setting { key: "path_res", does: "How far the heads' path differs from the tracks even on the deck that recorded them (tape tension), in track pitches: a bow down the field; with a tracking error, a noise band at a height the tracking moves.", about: "", choices: &[], figs: &[] },
        Setting { key: "jitter", does: "Line-to-line timing jitter (a random walk), in ns: vertical edges ragged.", about: "", choices: &[], figs: &[] },
        Setting { key: "tb_flutter", does: "Time-base flutter (40 Hz to 1 kHz), in ns: vertical edges wavering.", about: "", choices: &[], figs: &[] },
        Setting { key: "wow", does: "The drum and capstan's slow speed changes (wow), in ns: the picture swaying.", about: "", choices: &[], figs: &[] },
        Setting { key: "skew", does: "The timing step between heads A and B, in µs: at every head switch the picture jumps sideways.", about: "", choices: &[], figs: &[] },
        Setting { key: "switch", does: "The disturbance at the head switch, in µs: the last lines before vertical sync torn sideways.", about: "", choices: &[], figs: &[] },
        Setting { key: "flag", does: "Top-of-field flagging, in µs: the top of the picture bent sideways.", about: "", choices: &[], figs: &[] },
        Setting { key: "apc_bw", does: "The playback colour's lock loop (AFC/APC) bandwidth, in kHz: wide, it follows the time base's errors (a steadier hue) but lets more noise into the hue; narrow, the reverse.", about: "", choices: &[], figs: &[] },
        Setting { key: "comb", does: "The colour-under's crosstalk canceller (a one-line comb on NTSC, two-line on PAL; every deck has one, with no switch): off, the neighbouring track's colour shows as line stripes.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "fm_os",
            does: "How finely the FM path is simulated.",
            about: "",
            choices: &[("Auto", "Twice when the format's FM band reaches near the top of the sample rate (S-VHS), else once."), ("1x", "Once."), ("2x", "Twice: cleaner FM, slower.")],
            figs: &[],
        },
        Setting { key: "sharp", does: "The playback's picture sharpness: −1 soft, 0 the deck's own edge enhancement (each dub adds its own), +1 sharp (halos and ringing after edges).", about: "", choices: &[], figs: &[] },
        Setting { key: "yc_delay", does: "The colour's delay against the brightness, in ns: the colour a little right of its objects, more with every dub.", about: "", choices: &[], figs: &[] },
        Setting { key: "nc", does: "The noise canceller: the brightness's fine detail passed through a limiter at the format's noise level and taken off: fine noise goes, edges stay.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "nr_mode",
            does: "The line noise reduction: each line pulled toward the line above, in its fine detail and only below the limiter.",
            about: "",
            choices: &[("Deck's own (HQ on VHS / S-VHS)", "The deck's own: on for VHS and S-VHS decks (HQ), none on the other formats."), ("Off (Edit switch)", "Off, as a deck's Edit switch does."), ("Manual", "On, by Line NR amount.")],
            figs: &[],
        },
        Setting { key: "nr", does: "Line NR (manual): how strongly each line is pulled toward the one above.", about: "", choices: &[], figs: &[] },
        Setting { key: "nr_thr", does: "The line NR's limiter, in volts: differences above it are detail and kept.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "audio",
            does: "Which sound track plays.",
            about: "",
            choices: &[
                ("Normal (linear track)", "The linear track along the tape's edge: hiss, wow and flutter, the treble lost at slow speeds."),
                ("Auto (Hi-Fi when there)", "Hi-Fi while its carrier is there, else the linear track (as decks fall back)."),
                ("Hi-Fi only", "Hi-Fi, muted when its carrier has gone."),
                ("Mix (Hi-Fi + normal)", "Both together."),
            ],
            figs: &[],
        },
        Setting { key: "audio_level", does: "The sound's record level, in dB.", about: "", choices: &[], figs: &[] },
        Setting { key: "audio_alc", does: "Record ALC: the deck's automatic sound level (it pumps).", about: "", choices: &[], figs: &[] },
        Setting { key: "audio_wf", does: "The linear track's wow and flutter at SP, in % (DIN weighted), times the decks'.", about: "", choices: &[], figs: &[] },
        Setting { key: "audio_noise", does: "Hiss (linear track) and Hi-Fi noise against the format's nominal, in dB.", about: "", choices: &[], figs: &[] },
        Setting { key: "hifi_sw", does: "The Hi-Fi head-switch point's error between the record and the playback deck, in µs: a buzz.", about: "", choices: &[], figs: &[] },
        Setting { key: "audio_az", does: "The linear sound head's azimuth error, in degrees: treble loss, with nulls.", about: "", choices: &[], figs: &[] },
        Setting { key: "audio_clog", does: "The linear sound head clogged, 0 to 1: muffled, quieter.", about: "", choices: &[], figs: &[] },
        Setting { key: "audio_drops", does: "Linear sound dropouts a second.", about: "", choices: &[], figs: &[] },
    ],
    also: &[],
    jacks: &[
        ("in:video", "Composite to record."),
        ("old_video", "The programme already on the tape, under the new recording (Old recording left)."),
        ("in:y", "S-Video Y to record."),
        ("in:c", "S-Video C to record."),
        ("in:y_comp", "Component Y to record."),
        ("in:pb", "Component Pb."),
        ("in:pr", "Component Pr."),
        ("in:r", "RGB: R."),
        ("in:g", "RGB: G, with the sync."),
        ("in:b", "RGB: B."),
        ("ext_sync", "External sync: the deck plays locked to it (a time-base corrector's advanced sync)."),
        ("in:audio_l", "Sound to record, left."),
        ("in:audio_r", "Right."),
        ("in:audio_m", "Mono: the sides left unpatched."),
        ("out:video", "The playback's composite."),
        ("out:y", "S-Video Y out (the playback's luma)."),
        ("out:c", "S-Video C out (its colour)."),
        ("out:y_comp", "Component Y out, through the deck's decoder."),
        ("out:pb", "Component Pb out."),
        ("out:pr", "Component Pr out."),
        ("out:r", "RGB: R out."),
        ("out:g", "RGB: G out, with the sync."),
        ("out:b", "RGB: B out."),
        ("dropout", "The RF dropout pulse: high while the heads' signal is lost (for a time-base corrector's dropout compensator)."),
        ("out:audio_l", "The playback's sound, left."),
        ("out:audio_r", "Right."),
        ("out:audio_m", "Mono: (L + R) / 2."),
    ],
    outro: &[],
};

static VCR_CHAIN: Chain = Chain {
    boxes: &["Composite", "Record: FM, colour-under", "Tape", "Playback", "Composite out"],
    words: &["", "", "", ""],
    lit: usize::MAX,
    back: &[(3, 1, "each further generation")],
};

/// A bump of height `h` at `c` MHz, half-width `w`.
fn bump(x: f32, c: f32, w: f32, h: f32) -> f32 {
    h * (-((x - c) / w).powi(2)).exp()
}
fn vcr_cu(x: f32, _: &ParamSet) -> f32 {
    bump(x, 0.629, 0.22, 0.55)
}
fn vcr_hifi(x: f32, _: &ParamSet) -> f32 {
    bump(x, 1.3, 0.06, 0.35) + bump(x, 1.7, 0.06, 0.35)
}
fn vcr_fm(x: f32, _: &ParamSet) -> f32 {
    if (3.4..=4.4).contains(&x) {
        1.0
    } else if x < 3.4 {
        (-((3.4 - x) / 1.2).powi(2)).exp()
    } else {
        (-((x - 4.4) / 1.2).powi(2)).exp()
    }
}
static VCR_SPECTRUM: Plot = Plot {
    curves: &[Curve { name: "Colour-under", f: vcr_cu }, Curve { name: "Hi-Fi sound", f: vcr_hifi }, Curve { name: "Brightness (FM)", f: vcr_fm }],
    x: (0.0, 7.0),
    y: (0.0, 1.1),
    log_x: false,
    x_name: "MHz",
    y_name: "",
    x_marks: &[(0.0, "0"), (0.629, "0.63"), (1.3, "1.3"), (1.7, "1.7"), (3.4, "3.4"), (4.4, "4.4"), (7.0, "7")],
    y_marks: &[(0.0, "")],
    apart: false,
    stack: false,
    h: 130.0,
};

/// The tape seen from the coated side: slanted tracks of heads A and B, the linear sound track
/// (top), the control track (bottom), the playing head's path from the tracking settings.
fn vcr_tape(u: f32, v: f32, ps: &ParamSet) -> [f32; 3] {
    let oxide = [0.3, 0.21, 0.15];
    if !(0.03..=0.97).contains(&v) {
        return [0.08, 0.08, 0.09];
    }
    // the linear sound track along the top edge
    if v < 0.13 {
        return if v > 0.05 && v < 0.11 { [0.4, 0.3, 0.22] } else { oxide };
    }
    // the control track along the bottom edge: a pulse a frame (every two tracks)
    let p = 0.07;
    let lean = 0.45;
    if v > 0.87 {
        if v > 0.89 && v < 0.95 {
            let w = u - (0.89 - 0.5) * lean;
            let k = (w / (2.0 * p)).rem_euclid(1.0);
            return if k < 0.08 { [0.85, 0.8, 0.7] } else { [0.4, 0.3, 0.22] };
        }
        return oxide;
    }
    // the tracks: slanted bands, A and B alternating
    let w = u - (v - 0.5) * lean;
    let n = (w / p).floor() as i32;
    let mut c = if n.rem_euclid(2) == 0 { [0.62, 0.44, 0.3] } else { [0.45, 0.33, 0.24] };
    // the playing head's path: its centre on track 6 (an A track) + the tracking error, the
    // linearity error down the field, the path's bow
    let y = (v - 0.13) / 0.74;
    let off = ps.get("tracking") + ps.get("track_skew") * (y - 0.5) + ps.get("path_res") * (1.0 - 4.0 * (y - 0.5).powi(2)) * 0.5;
    let wc = (6.5 + off) * p;
    let d = (w - wc).abs();
    if (d - 0.5 * p).abs() < 0.0035 {
        return [0.95, 0.95, 0.95];
    }
    if d < 0.5 * p {
        c = [c[0] * 0.8 + 0.18, c[1] * 0.8 + 0.18, c[2] * 0.8 + 0.18];
    }
    c
}
static VCR_TRACKS: Pics = Pics { pics: &[Pic { name: "Tracks and the head's path", f: vcr_tape, mark: None }], w: 320.0, aspect: 2.2 };
