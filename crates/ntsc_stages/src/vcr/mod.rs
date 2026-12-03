//! VCR stage: physical model of a helical-scan colour-under video recorder
//! recording the composite signal and playing it back (VHS, S-VHS, Betamax,
//! U-matic low band, Video8), optionally over several generations.
//!
//! See `deck.rs` for the signal path (record → tape/heads → playback),
//! `format.rs` for the format parameters, `decks.rs` for deck types and tape
//! colour systems, `mech.rs` for tape condition / editing history / servos /
//! head clogs, and `audio.rs` for the audio track.
//!
//! Transport modes: Play, Pause (still), Search (FF, legacy constant-lag
//! model), Reverse search, Slow motion, Frame advance, Shuttle (variable
//! speed −10…+10 ×) and wrong-speed playback (tape recorded at another
//! speed). The deck records the incoming signal live; the moving modes read
//! through the last ~40 fields of stored tape and cut back when they run out
//! (a real tape would hold the whole programme).

mod audio;
mod deck;
mod decks;
mod format;
mod mech;
mod print;
mod speed;
pub(crate) mod ycconv;

use ntsc_base::dsp::{salted, Rng};
use rayon::prelude::*;
use ntsc_base::stage::{wire, Block, Ctx, Param, ParamSet, Stage};
use ntsc_base::standard::{ColorSystem, Standard, System};
use std::f64::consts::PI;
use deck::{Cfg, Deck, Mode, NOISE_BITS};
use decks::{TapeColour, DECKS};
use std::sync::Arc;

pub struct Vcr {
    p: ParamSet,
    std: Standard,
    decks: Vec<Deck>,
    audio: Vec<audio::AudioDeck>,
    key: (usize, usize, usize, usize, usize, &'static str, TapeColour, TapeColour, (usize, usize)),
    noise: Arc<Vec<f32>>,
    /// Noise salt (`Stage::set_salt`).
    salt: u64,
    /// Print-through pre-echo (output one reel turn late) and picture ghost.
    pt: print::PrintThrough,
    /// (v0.8.120) The face's live values after the last block (`live`).
    live: Option<Vec<f32>>,
    /// (v0.8.121) Which interface outputs something takes: S-Video, component, RGB; the
    /// histories of their pad to whole lines; the input recorded (for the face).
    out_used: [bool; 3],
    /// (v0.8.131) The RF dropout pulse output taken; its line-grid pad and print-through delay.
    do_used: bool,
    do_pad: Vec<f32>,
    /// (the pulse's runs, absolute samples, waiting their reel turn: the pulse is sparse)
    do_pt: std::collections::VecDeque<(u64, u64)>,
    /// (v0.8.131) The external sync's lock point (lines of phase lag), while one is patched; a
    /// new value waiting (frames seen alike), frames the reference has not matched it.
    ext_lines: Option<i64>,
    ext_cand: Option<(i64, u32)>,
    ext_off: u32,
    yc_pad: (Vec<f32>, Vec<f32>),
    live_input: f32,
    /// (v0.8.122) The input's jacks (see `live::IN_STATE`); the output decoder's loops.
    live_in_state: f32,
    dec_st: ycconv::DecState,
    /// (v0.8.124) The decks' TV systems (for the choices `sys_key`), the tape played at
    /// another speed (picture, sound) when the playback deck's field rate is not the record
    /// deck's (`speed`).
    sys: Systems,
    sys_key: (usize, usize, &'static str),
    ts: Option<speed::TimeScale>,
    ats: Option<speed::AudioScale>,
}

/// (v0.8.124) The record and playback decks' TV systems (`rec_sys`, `play_sys`; DECISIONS 338).
/// A VCR is built for one: its drum and capstan servos for that field rate, its chroma circuits
/// for that colour system and line rate, its FM and Hi-Fi carriers for that line count.
#[derive(Clone)]
pub struct Systems {
    pub rec: Standard,
    pub play: Standard,
    /// The record deck's drum locks to the input's vertical sync (the same field rate); it
    /// records the colour (also the same colour system: its chroma circuits lock to the burst);
    /// the playback deck decodes the tape's colour (the record deck's system, the same field
    /// rate).
    pub rec_lock: bool,
    pub rec_colour: bool,
    pub play_colour: bool,
    /// The tape comes off r× as fast as it was recorded: the playback deck's field rate / the
    /// record deck's.
    pub r: f64,
    /// When the record deck's drum cannot lock: its tracks (half-lines of the input, its own
    /// field's worth) and its drum's revolutions a second.
    pub track_lines: Option<i64>,
    pub rec_frame_rate: f64,
}

/// (v0.8.124) The deck TV systems' choices (after "Same as …"), in the UI's order.
const DECK_SYSTEMS: [System; 5] = [System::NtscM, System::PalBG, System::SecamBG, System::PalM, System::PalN];
pub const REC_SYSTEMS: &[&str] =
    &["Same as the signal", "NTSC (525 lines, 60 fields)", "PAL (625 lines, 50 fields)", "SECAM (625 lines, 50 fields)", "PAL-M (525 lines, 60 fields)", "PAL-N (625 lines, 50 fields)"];
pub const PLAY_SYSTEMS: &[&str] =
    &["Same as the record deck", "NTSC (525 lines, 60 fields)", "PAL (625 lines, 50 fields)", "SECAM (625 lines, 50 fields)", "PAL-M (525 lines, 60 fields)", "PAL-N (625 lines, 50 fields)"];

impl Systems {
    /// The decks of the choices for a signal of standard `sig` (0: the signal's / the record
    /// deck's own).
    pub fn new(rec_sys: usize, play_sys: usize, sig: &Standard) -> Self {
        let pick = |k: usize, or: &Standard| match k {
            0 => or.clone(),
            k => Standard::new(DECK_SYSTEMS[(k - 1).min(DECK_SYSTEMS.len() - 1)]),
        };
        let rec = pick(rec_sys, sig);
        let play = pick(play_sys, &rec);
        // the field rate (the drum, the servos), the colour (system, subcarrier: the chroma
        // circuits' crystal; SECAM's FM chroma has none to lock)
        let timing = |a: &Standard, b: &Standard| a.scan == b.scan;
        let colour = |a: &Standard, b: &Standard| a.color == b.color && (a.color == ColorSystem::Secam || (a.fsc - b.fsc).abs() < 1000.0);
        let rec_lock = timing(sig, &rec);
        let rec_colour = rec_lock && colour(sig, &rec);
        let play_colour = timing(&rec, &play) && colour(&rec, &play);
        let r = if timing(&rec, &play) { 1.0 } else { play.field_rate / rec.field_rate };
        // its field at its own rate, in half-lines of the input (to the half-line)
        let track_lines = (!rec_lock).then(|| (2.0 * sig.fh / rec.field_rate).round() as i64);
        let rec_frame_rate = rec.frame_rate;
        Systems { rec, play, rec_lock, rec_colour, play_colour, r, track_lines, rec_frame_rate }
    }
}

/// (v0.8.120) The face's live values (`Stage::readout`), in this order.
pub mod live {
    /// The playing deck's servos locked: 1 / 0.
    pub const LOCKED: usize = 0;
    /// What is heard: −1 no sound made (nothing takes Audio out), 0 nothing (muted, no
    /// carrier), 1 the linear track, 2 Hi-Fi / AFM, 3 both mixed.
    pub const HEARD: usize = 1;
    /// The old-recording input patched: 1 / 0.
    pub const OLD_IN: usize = 2;
    /// The playback RF channel's upper-edge factor (worn heads / aged tape: 0.4 … 1).
    pub const RF_FAC: usize = 3;
    /// The moving transport's place in its loop (0 … 1); −1 when not moving.
    pub const LOOP: usize = 4;
    /// (v0.8.121) What it records from: 0 composite, 1 S-Video, 2 component, 3 RGB.
    pub const INPUT: usize = 5;
    /// (v0.8.122) That input's jacks: 0 all patched, 1 none (it records black), 2 part
    /// (S-Video Y without C: black and white; component / RGB without their colour pins),
    /// 3 no sync (component Y / RGB G without the sync the deck needs).
    pub const IN_STATE: usize = 6;
    pub const N: usize = 7;
}

/// Lines per processing strip (see `process`).
const STRIP_LINES: usize = 160;

/// The strips a frame of `n` samples (`spl` a line) goes through a chain of `g` decks in:
/// `STRIP_LINES` lines up to 4 decks, then as many strips as decks (at least `STRIP_MIN_LINES`
/// lines); never a tiny last strip (filters need a few lines of input).
fn strips(n: usize, spl: usize, g: usize) -> Vec<(usize, usize)> {
    let lines = if g > 4 { (n / spl).div_ceil(g).max(STRIP_MIN_LINES) } else { STRIP_LINES };
    let strip = lines * spl;
    let mut bounds = Vec::new();
    let mut a = 0;
    while a < n {
        let mut e = (a + strip).min(n);
        if n - e < strip / 4 {
            e = n;
        }
        bounds.push((a, e));
        a = e;
    }
    bounds
}
/// (v0.8.126) The shortest strip of a long dubbing chain (lines).
const STRIP_MIN_LINES: usize = 48;
/// (v0.8.126, owner: "Make generation knob go up to 8") The longest dubbing chain: the
/// recording copied this many times, deck to deck (1: the tape played as recorded).
pub const MAX_GENERATIONS: usize = 8;

const MODES: &[&str] =
    &["Play", "Pause (still)", "Search (FF)", "Reverse search", "Slow motion", "Frame advance", "Shuttle (variable)"];
/// (v0.8.120) The playback speed: as the control track says (a real deck), or forced.
const PLAY_SPEEDS: &[&str] = &["As recorded", "SP (Beta I)", "LP (Beta II)", "EP / SLP (Beta III)"];
/// (v0.8.121) The record input (`ycconv`, DECISIONS 329).
/// (v0.8.122) The line NR's settings (`nr_mode`).
pub const NR_MODES: &[&str] = &["Deck's own (HQ on VHS / S-VHS)", "Off (Edit switch)", "Manual"];
pub const REC_INPUTS: &[&str] = &["Auto (the jacks patched)", "Composite", "S-Video (Y/C)", "Component (Y Pb Pr)", "RGB (sync on G)"];
/// (v0.8.120) The video heads: the playback deck's own, or forced.
const HEADS: &[&str] = &["Deck's own", "4 heads (double azimuth)", "2 heads"];
const DECK_AUTO: &[&str] = &["Deck default", "Off", "On"];
/// (v0.8.119) The sound output select (`audio::Out`, in this order).
pub const AUDIO_OUT: &[&str] = &["Normal (linear track)", "Auto (Hi-Fi when there)", "Hi-Fi only", "Mix (Hi-Fi + normal)"];

impl Vcr {
    pub fn new(std: &Standard) -> Self {
        Vcr {
            p: ParamSet::new(vec![
                Param::choice("format", "Format", format::FORMATS, 0),
                // (v0.8.120) the speed the tape was recorded at (was `speed`, the playback
                // speed; patches are converted on load, `preset::migrate_vcr`)
                Param::choice("rec_spd", "Recording speed", format::SPEEDS, 0),
                Param::int("generations", "Generations (dubs)", 1, MAX_GENERATIONS as i32, 1),
                Param::choice("mode", "Transport", MODES, 0),
                Param::int("search_speed", "Search speed (xN)", 2, 7, 3),
                Param::float("pause_bar", "Still: noise-bar position", 0.0, 1.0, 0.9, ""),
                Param::log("slow", "Slow-motion speed", 0.03, 0.5, 0.2, "×"),
                Param::float("shuttle", "Shuttle speed", -10.0, 10.0, 1.5, "×"),
                Param::log("advance", "Frame-advance interval", 0.1, 3.0, 0.5, "s"),
                // (v0.8.120) the playback speed: as recorded, or forced (was `rec_speed`, the
                // recorded speed)
                Param::choice("play_spd", "Playback speed", PLAY_SPEEDS, 0),
                Param::choice("heads", "Video heads", HEADS, 0),
                // (v0.8.121) what the deck records from: the patched jacks (S-Video, else
                // component, else RGB, else composite), or one of them
                Param::choice("rec_input", "Record input", REC_INPUTS, 0).in_group("Decks"),
                // ---- deck types (record / playback machine), tape colour system
                Param::choice("rec_deck", "Record deck", &decks::DECK_NAMES, 0).in_group("Decks"),
                Param::choice("play_deck", "Playback deck", &decks::DECK_NAMES, 0).in_group("Decks"),
                Param::float("interchange", "Interchange error scale", 0.0, 3.0, 1.0, "×").in_group("Decks"),
                Param::choice("auto_track", "Auto tracking", DECK_AUTO, 0).in_group("Decks"),
                Param::choice("rec_agc", "Record AGC", DECK_AUTO, 0).in_group("Decks"),
                Param::choice("tape_colour", "Tape colour system", decks::TAPE_COLOURS, 0).in_group("Decks"),
                // (v0.8.124) the TV system each deck is built for (DECISIONS 338): another than
                // the signal's / the tape's — no colour, a drum that cannot lock (the head switch
                // in the picture, tracking that wanders), a tape played at the other speed
                Param::choice("rec_sys", "Record deck's TV system", REC_SYSTEMS, 0).in_group("Decks"),
                Param::choice("play_sys", "Playback deck's TV system", PLAY_SYSTEMS, 0).in_group("Decks"),
                // ---- servos
                Param::toggle("lockup", "Servo lock-up at play start", true).in_group("Servo"),
                Param::log("lock_scale", "Lock-up time (× deck)", 0.25, 4.0, 1.0, "×").in_group("Servo"),
                Param::float("ctl_damage", "Control-track drop-outs", 0.0, 20.0, 0.0, "/min").in_group("Servo"),
                Param::float("snag_rate", "Tape snags (capstan slips)", 0.0, 20.0, 0.0, "/min").in_group("Servo"),
                Param::float("snag_depth", "Snag severity", 0.0, 1.0, 0.5, "").in_group("Servo"),
                // ---- tape condition
                Param::float("wear", "Tape wear (oxide shedding)", 0.0, 1.0, 0.0, "").in_group("Tape condition"),
                Param::float("crease", "Edge crease", 0.0, 1.0, 0.0, "").in_group("Tape condition"),
                Param::choice("crease_pos", "Crease position", &["Bottom edge (control track: top of picture)", "Top edge (sound track: bottom of picture)"], 0)
                    .in_group("Tape condition"),
                Param::float("crinkle", "Stretched / crinkled tape", 0.0, 1.0, 0.0, "").in_group("Tape condition"),
                Param::float("mould", "Mould", 0.0, 1.0, 0.0, "").in_group("Tape condition"),
                Param::float("age", "Tape age (signal loss)", 0.0, 1.0, 0.0, "").in_group("Tape condition"),
                Param::toggle("cond_var", "Condition varies along tape", true).in_group("Tape condition"),
                // ---- the tape's history: the programme recorded over, storage
                Param::float("erase", "Old recording left (worn erase head)", 0.0, 1.0, 0.0, "").in_group("Tape history"),
                Param::float("print", "Print-through (sound echo)", -80.0, -20.0, -80.0, "dB").in_group("Tape history"),
                Param::float("reel_pos", "Position on the reel (start → end)", 0.0, 1.0, 0.5, "").in_group("Tape history"),
                // the echo from the other side of the layer: heard a reel turn
                // *before* the sound — needs the sound that early, so the
                // VCR's picture and sound then leave one turn late (memory:
                // ~29 MB (525) / 35 MB (625) per second of turn; a turn is
                // ≈ 2.4–7.5 s (525) / 3.5–10.7 s (625) at VHS SP, longer at
                // slower speeds)
                Param::toggle("print_pre", "Print-through pre-echo (output one reel turn late)", false).in_group("Tape history"),
                Param::choice("print_store", "Tape stored", &["Rewound (pre-echo louder)", "Tails out (post-echo louder)"], 0).in_group("Tape history"),
                Param::float("print_asym", "Louder echo by", 0.0, 12.0, 3.0, "dB").in_group("Tape history"),
                // the FM picture prints too, very weakly: a faint beat-pattern
                // ghost of the picture a turn away, in track fragments
                Param::float("print_video", "Print-through picture ghost", -80.0, -15.0, -80.0, "dB").in_group("Tape history"),
                Param::int("print_frags", "Ghost track fragments per field", 1, 8, 3).in_group("Tape history"),
                // ---- heads
                Param::float("head_wear", "Head wear", 0.0, 1.0, 0.0, "").in_group("Heads"),
                Param::choice("clog", "Clogged head", &["None", "Head A", "Head B", "Both heads"], 0).in_group("Heads"),
                Param::float("clog_rate", "Random head clogs", 0.0, 20.0, 0.0, "/min").in_group("Heads"),
                // ---- editing history of the recording
                Param::choice("edits", "Edit points", &["None", "Pause-record (assemble)", "Crash record", "Insert edit"], 0)
                    .in_group("Editing"),
                Param::log("edit_every", "Edit every", 2.0, 120.0, 15.0, "s").in_group("Editing"),
                Param::float("blank_prob", "Blank tape before edits", 0.0, 1.0, 0.0, "").in_group("Editing"),
                Param::float("leader", "Blank leader at tape start", 0.0, 10.0, 0.0, "s").in_group("Editing"),
                Param::float("noise", "Tape/head noise (vs format nominal)", -10.0, 30.0, 0.0, "dB").in_group("Tape / heads"),
                // (v0.8.117: a few by default — every tape has some)
                Param::float("dropouts", "Dropout rate", 0.0, 200.0, 0.3, "/s").in_group("Tape / heads"),
                Param::toggle("doc", "Dropout compensator (1H)", true).in_group("Tape / heads"),
                Param::float("tracking", "Tracking error", -1.0, 1.0, 0.0, "track").in_group("Tape / heads"),
                Param::float("track_skew", "Track linearity error (top->bottom)", -1.0, 1.0, 0.0, "track")
                    .in_group("Tape / heads"),
                // (v0.8.117) the heads never retrace the tracks exactly, even on the deck that
                // recorded them (tape tension and stretch differ between recording and playing):
                // a bow down the field, so a tracking error makes a noise band at a height that
                // the tracking control moves, not uniform snow
                Param::float("path_res", "Head path vs tracks (tape tension)", 0.0, 0.8, 0.25, "track").in_group("Tape / heads"),
                // (defaults: v0.8.116 jitter 10 ns, skew 0.25 µs, flagging 0.15 µs, no flutter;
                // v0.8.117 15 ns, 0.5 µs, 0.5 µs, 30 ns flutter — too unstable for a first
                // generation on good decks; v0.8.118 12 ns, 0.35 µs, 0.3 µs, 10 ns: ~20 ns line
                // to line on a vertical edge, a consumer deck without a TBC, not a studio one)
                Param::float("jitter", "Jitter (line-rate random walk)", 0.0, 300.0, 12.0, "ns").in_group("Time base"),
                Param::float("tb_flutter", "Time-base flutter (40 Hz – 1 kHz)", 0.0, 1000.0, 10.0, "ns").in_group("Time base"),
                Param::float("wow", "Drum/capstan wow", 0.0, 3000.0, 100.0, "ns").in_group("Time base"),
                Param::float("skew", "Head A/B skew", -3.0, 3.0, 0.35, "µs").in_group("Time base"),
                Param::float("switch", "Head-switch disturbance", 0.0, 3.0, 0.3, "µs").in_group("Time base"),
                Param::float("flag", "Top-of-field flagging", -3.0, 3.0, 0.3, "µs").in_group("Time base"),
                Param::log("apc_bw", "Chroma AFC/APC loop bandwidth", 0.2, 20.0, 3.0, "kHz").in_group("Time base"),
                // (v0.8.126, owner: "All noise suppression off by default, let the user choose":
                // the noise canceller and the line NR start off. The chroma comb stays on: it is
                // the colour-under system's crosstalk canceller — the record deck's phase
                // rotation is made for it, every VHS deck has one, none a switch for it — not a
                // noise reduction; off, the neighbouring track's colour comes through as line
                // stripes: measured on a 75 % red field, NTSC SP 5.8 % of the saturation line to
                // line, EP 25 % (2.5 / 3.7 % combed). DECISIONS 341c)
                Param::toggle("comb", "Chroma comb (crosstalk cancel)", true).in_group("Playback"),
                Param::choice("fm_os", "FM path oversampling", &["Auto", "1x", "2x"], 0).in_group("Playback"),
                // (v0.8.117) 0 = the deck's own setting (its edge enhancement, `sharp0`)
                Param::float("sharp", "Picture sharpness (soft … deck … sharp)", -1.0, 1.0, 0.0, "").in_group("Playback"),
                // (v0.8.117) the chroma path's delay not quite matched to the luma's: colour
                // a little right of its objects, more with every dub
                Param::float("yc_delay", "Chroma delay error (vs luma)", 0.0, 400.0, 100.0, "ns").in_group("Playback"),
                // (v0.8.121, DECISIONS 330: as analog decks did it — the noise canceller every
                // deck has, HQ's line-correlation NR through the 1 H delay line)
                Param::toggle("nc", "Noise canceller (playback)", false).in_group("Playback"),
                // (v0.8.122) HQ's line NR: the deck's own (on in VHS / S-VHS decks' play, as
                // HQ decks had it), off (their Edit switch), or the amount set here. (v0.8.126:
                // off by default, as the noise canceller)
                Param::choice("nr_mode", "Line NR", NR_MODES, 1).in_group("Playback"),
                Param::float("nr", "Line NR amount (manual)", 0.0, 1.0, 1.0, "").in_group("Playback"),
                // ((v0.8.122) up to 70 mV: real limiters held tens of millivolts; beyond, the NR is
                // a plain vertical filter)
                Param::float("nr_thr", "Line NR limiter", 0.0, 0.07, 0.04, "V").in_group("Playback"),
                // (v0.8.119) the deck's audio output select; was "Audio track: Linear / Hi-Fi"
                // (a stored 1 keeps its meaning: Hi-Fi when the decks and the tape have it)
                Param::choice("audio", "Sound output", AUDIO_OUT, 1).in_group("Audio"),
                Param::float("audio_level", "Record level", -20.0, 12.0, 0.0, "dB").in_group("Audio"),
                Param::toggle("audio_alc", "Record ALC (automatic level)", true).in_group("Audio"),
                Param::float("audio_wf", "Wow & flutter (DIN-weighted, at SP)", 0.0, 1.0, 0.15, "%").in_group("Audio"),
                Param::float("audio_noise", "Hiss / Hi-Fi noise (vs format nominal)", -20.0, 30.0, 0.0, "dB").in_group("Audio"),
                // the record and playback decks' Hi-Fi head-switch points apart (on top of the
                // two decks' own difference): no carrier for that long at every switch — buzz
                Param::float("hifi_sw", "Hi-Fi head-switch point error", 0.0, 100.0, 0.0, "µs").in_group("Audio"),
                Param::float("audio_az", "Linear audio: head azimuth error", 0.0, 1.0, 0.0, "°").in_group("Audio"),
                Param::float("audio_clog", "Linear audio: head clog", 0.0, 1.0, 0.0, "").in_group("Audio"),
                Param::float("audio_drops", "Linear audio: track drop-outs", 0.0, 10.0, 0.0, "/s").in_group("Audio"),
            ]),
            std: std.clone(),
            decks: Vec::new(),
            audio: Vec::new(),
            key: (usize::MAX, 0, 0, 0, 0, "", TapeColour::Plain, TapeColour::Plain, (0, 0)),
            noise: Arc::new(Vec::new()),
            salt: 0,
            pt: print::PrintThrough::new(),
            live: None,
            out_used: [false; 3],
            do_used: false,
            do_pad: Vec::new(),
            do_pt: std::collections::VecDeque::new(),
            ext_lines: None,
            ext_cand: None,
            ext_off: 0,
            yc_pad: (Vec::new(), Vec::new()),
            live_input: 0.0,
            live_in_state: 0.0,
            dec_st: ycconv::DecState::default(),
            sys: Systems::new(0, 0, std),
            sys_key: (0, 0, std.name),
            ts: None,
            ats: None,
        }
    }

    fn os_for(&self, spec: &format::FormatSpec) -> usize {
        match self.p.idx("fm_os") {
            1 => 1,
            2 => 2,
            _ => {
                if spec.f_white + 0.4 * spec.luma_bw > 0.45 * self.std.fs {
                    2
                } else {
                    1
                }
            }
        }
    }

    /// Recorded / playback tape-speed indices.
    fn speeds(&self) -> (usize, usize) {
        let rs = self.p.idx("rec_spd");
        let sp = match self.p.idx("play_spd") {
            0 => rs,
            k => k - 1,
        };
        (rs, sp)
    }

    /// Transport speed in Moving mode (None = not a moving mode).
    fn moving_speed(&self) -> Option<f64> {
        let p = &self.p;
        match p.idx("mode") {
            3 => Some(-(p.idx("search_speed").clamp(2, 7) as f64)),
            4 => Some(p.get("slow") as f64),
            6 => Some(p.get("shuttle") as f64),
            0 => {
                // wrong-speed playback: tracks passed per field = playback
                // tape speed / recorded tape speed (SP 1, LP 1/2, EP 1/3)
                let (f, (rs, ps)) = (p.idx("format"), self.speeds());
                let max = match f {
                    3 => 0,
                    4 => 1,
                    _ => 2,
                };
                let (rs, ps) = (rs.min(max), ps.min(max));
                (rs != ps).then(|| (rs + 1) as f64 / (ps + 1) as f64)
            }
            _ => None,
        }
    }

    /// (v0.8.124) The tape played r× fast by a playback deck of the other field rate
    /// (`speed`): the picture, the S-Video pair when made, the sound (lip sync: the same lag,
    /// the same jumps). Started afresh when the speed, the signals or the stream change.
    #[allow(clippy::too_many_arguments)]
    fn time_scale(&mut self, ctx: &Ctx, video: &mut [f32], y: &mut [f32], c: &mut [f32], al: &mut [f32], ar: &mut [f32], sound: bool) {
        let r = self.sys.r;
        if r == 1.0 || video.is_empty() {
            self.ts = None;
            self.ats = None;
            return;
        }
        let n = video.len();
        let has_yc = y.len() == n && c.len() == n;
        let chans = if has_yc { 3 } else { 1 };
        let frame = self.std.spl * self.std.lines;
        let fl = self.std.samples_per_field();
        // (the stream's next block: anything else — a seek, a gap — starts it afresh)
        let fresh = match &self.ts {
            Some(t) => t.r() != r || t.chans() != chans || t.next_abs() != ctx.abs_start,
            None => true,
        };
        if fresh {
            self.ts = Some(speed::TimeScale::new(r, self.std.fs, frame, n.max(frame), chans).at(ctx.abs_start));
            self.ats = None;
        }
        // the output's sample k carries the input's sample k − latency: its fields start
        // where that is a multiple of the field
        let lat = self.latency() as f64;
        let phase = (ctx.abs_start as f64 - lat).rem_euclid(fl);
        let ts = self.ts.as_mut().unwrap();
        let jump = if has_yc { ts.process(&mut [video, y, c], phase) } else { ts.process(&mut [video], phase) };
        let lag = ts.lag_s();
        if sound && !al.is_empty() {
            let a = self.ats.get_or_insert_with(|| speed::AudioScale::new(r, ntsc_base::stage::AUDIO_RATE));
            a.process(al, ar, lag, jump);
        } else {
            // (no sound taken: started afresh, at the picture's lag, when it is again)
            self.ats = None;
        }
    }

    /// (v0.8.124) The decks' TV systems for the choices and the signal (`Systems`).
    fn ensure_sys(&mut self) {
        let k = (self.p.idx("rec_sys"), self.p.idx("play_sys"), self.std.name);
        if k != self.sys_key {
            self.sys_key = k;
            self.sys = Systems::new(k.0, k.1, &self.std);
        }
    }

    /// The figures the decks of generation g (of `gens`) record and play with: the record
    /// deck's system records every generation, the playback deck's plays the last (earlier
    /// generations are dubbed on decks of the record deck's system); the last's playback
    /// figures restated for the tape's speed (`format::time_scaled`). And the FM path's
    /// oversampling, for the higher of the two.
    fn specs(&self, g: usize, gens: usize) -> (format::FormatSpec, format::FormatSpec, usize) {
        let f = self.p.idx("format");
        let (rs, sp) = self.speeds();
        let rspec = format::spec(f, rs, &self.sys.rec);
        let spec = if g + 1 == gens {
            format::time_scaled(format::spec(f, sp, &self.sys.play), self.sys.r, &rspec)
        } else {
            // ((v0.8.126 critic) a dub's tape plays at the speed it was recorded at: a forced
            // playback speed is the watched tape's — an EP chain played at SP read every copy
            // with a head three tracks wide)
            format::spec(f, rs, &self.sys.rec)
        };
        let os = self.os_for(&spec).max(self.os_for(&rspec));
        (rspec, spec, os)
    }

    /// (v0.8.124) A new deck for generation g: the record deck's tracks when its drum cannot
    /// lock to the input, the tape's carriers for the head losses when it is played at another
    /// speed.
    fn new_deck(&self, g: usize, gens: usize, tc: TapeColour, pc: TapeColour, ring_bits: u32, seed: u64) -> Deck {
        let (rspec, spec, os) = self.specs(g, gens);
        let mut d = Deck::new(&self.std, rspec, spec, tc, pc, os, ring_bits, self.noise.clone(), seed);
        if let Some(l) = self.sys.track_lines {
            d.set_tracks(l, self.sys.rec_frame_rate);
        }
        if g + 1 == gens && self.sys.r != 1.0 {
            d.set_time_scaled();
        }
        d
    }

    fn ensure(&mut self) {
        self.ensure_sys();
        let f = self.p.idx("format");
        let (rs, sp) = self.speeds();
        let gens = self.p.idx("generations").clamp(1, MAX_GENERATIONS);
        let spec = format::spec(f, sp, &self.std);
        let os = self.os_for(&spec);
        // tape colour system / playback deck's decoding (deck type has priority)
        let rd = &DECKS[self.p.idx("rec_deck").min(DECKS.len() - 1)];
        let tc = TapeColour::from_choice(self.p.idx("tape_colour"), &self.std, rd.secam_div4);
        let pd = &DECKS[self.p.idx("play_deck").min(DECKS.len() - 1)];
        let pc = if pd.multi_std { tc } else { TapeColour::native(&self.std, pd.secam_div4) };
        let long = self.moving_speed().is_some();
        let fl = self.std.samples_per_field();
        let bits = |fields: f64| (fields * fl).log2().ceil() as u32;
        // The moving modes need a longer tape on the last deck: it is grown
        // in place (keeping the recording), not part of the rebuild key, so
        // switching Play <-> slow / reverse / shuttle does not restart every
        // deck (blank-tape transient, audio click, re-allocation).
        let key = (f, sp, rs, os, gens, self.std.name, tc, pc, (self.sys_key.0, self.sys_key.1));
        if key == self.key && self.decks.len() == gens {
            if long {
                if let Some(d) = self.decks.last_mut() {
                    d.ensure_ring(bits(40.0));
                }
            }
            return;
        }
        self.key = key;
        if self.noise.is_empty() {
            // Gaussian noise table shared by all decks (read at random offsets)
            let mut rng = Rng(salted(0xC0FF_EE12_3456_789B, self.salt));
            self.noise = Arc::new((0..1usize << NOISE_BITS).map(|_| rng.gauss()).collect());
        }
        self.decks.clear();
        self.audio.clear();
        let mut off = 0i64;
        for g in 0..gens {
            // last deck: tape for search (N <= 7) + servo phase (2 fields) +
            // the old-recording residue at edits; 40 fields for the moving
            // transport modes. Earlier generations: 4 fields.
            let rb = if g + 1 == gens { bits(if long { 40.0 } else { 16.0 }) } else { bits(4.0) };
            let mut d = self.new_deck(g, gens, tc, pc, rb, salted(0x1234_5678 + 7919 * g as u64, self.salt));
            d.snag_seed = salted(mech::SNAG_SEED, self.salt);
            d.in_offset = off;
            off += d.latency as i64;
            self.decks.push(d);
            let mut a = audio::AudioDeck::new(salted(0xA0D1 + g as u64, self.salt));
            a.snag_seed = salted(mech::SNAG_SEED, self.salt);
            // ((v0.8.126 critic) each dub's Hi-Fi drop-outs its own: the same seed put them at
            // the same instants in every copy; the watched tape's (the last) as before)
            a.drop_seed = salted(if g + 1 == gens { 0xD20B_0A7D } else { 0xD20B_0A7D ^ (0x9E37_79B9 * (g as u64 + 1)) }, self.salt);
            self.audio.push(a);
        }
    }

    /// The pre-echo's output delay (samples: whole lines), 0 when off.
    fn pt_delay(&self) -> usize {
        // (only with an echo or the picture's ghost to make: `PrintThrough::active`)
        let echo = self.p.get("print") > -80.0 || self.p.get("print_video") > -80.0;
        if !self.p.on("print_pre") || !echo {
            return 0;
        }
        let pspec = format::spec(self.p.idx("format"), self.speeds().1, &self.std);
        let v_tape = self.tape_speed(&pspec);
        let pos = self.p.get("reel_pos").clamp(0.0, 1.0) as f64;
        let dia = (0.026f64.powi(2) + (0.080f64.powi(2) - 0.026f64.powi(2)) * (1.0 - pos)).sqrt();
        let turn_s = std::f64::consts::PI * dia / v_tape.max(1e-4);
        let spl = self.std.spl;
        ((turn_s * self.std.fs / spl as f64).round() as usize).max(1) * spl
    }

    fn cfg(&self) -> Cfg {
        let p = &self.p;
        let rec = DECKS[p.idx("rec_deck").min(DECKS.len() - 1)];
        let play = DECKS[p.idx("play_deck").min(DECKS.len() - 1)];
        let ic = p.get("interchange") as f64;
        let pick = |key: &str, deck_default: bool| match p.idx(key) {
            1 => false,
            2 => true,
            _ => deck_default,
        };
        let v = self.moving_speed();
        Cfg {
            mode: match p.idx("mode") {
                1 => Mode::Pause,
                2 => Mode::Search,
                5 => Mode::Advance,
                _ if v.is_some() => Mode::Moving,
                _ => Mode::Play,
            },
            // wrong-speed playback reads the tape as Moving but is Play
            transport_play: p.idx("mode") == 0,
            search_n: p.idx("search_speed").clamp(2, 7) as i64,
            pause_bar: p.get("pause_bar") as f64,
            heads4: heads4_of(p, &play),
            tracking: p.get("tracking") as f64,
            // track linearity: the user's error + the two decks' difference
            track_skew: p.get("track_skew") as f64 + (play.curve - rec.curve) * ic,
            path_res: p.get("path_res") as f64,
            noise_db: p.get("noise") as f64,
            dropout_rate: p.get("dropouts") as f64,
            doc: p.on("doc"),
            comb: p.on("comb"),
            jitter_ns: p.get("jitter") as f64 * play.jitter_mul,
            flutter_ns: p.get("tb_flutter") as f64 * play.jitter_mul,
            wow_ns: p.get("wow") as f64 * play.wow_mul,
            skew_us: p.get("skew") as f64 + (play.skew_us - rec.skew_us) * ic,
            switch_us: p.get("switch") as f64,
            flag_us: p.get("flag") as f64,
            apc_khz: p.get("apc_bw") as f64,
            v: v.unwrap_or(1.0),
            adv_frames: (p.get("advance") as f64 * self.std.frame_rate).round().max(1.0) as u64,
            rec,
            play,
            interchange: ic,
            auto_track: pick("auto_track", play.auto_track),
            rec_agc: pick("rec_agc", rec.rec_agc),
            lockup: p.on("lockup"),
            lock_scale: p.get("lock_scale") as f64,
            ctl_rate: p.get("ctl_damage") as f64 / 60.0,
            head_wear: (p.get("head_wear") as f64 + play.head_wear).min(1.0),
            clog_force: match p.idx("clog") {
                1 => 1,
                2 => 2,
                3 => 3,
                _ => 0,
            },
            clog_rate: p.get("clog_rate") as f64 / 60.0,
            tape: mech::TapeCfg {
                wear: p.get("wear") as f64,
                crease: p.get("crease") as f64,
                crease_top: p.idx("crease_pos") == 1,
                crinkle: p.get("crinkle") as f64,
                mould: p.get("mould") as f64,
                age: p.get("age") as f64,
                cond_var: p.on("cond_var"),
                edits: p.idx("edits") as u8,
                edit_every_s: p.get("edit_every") as f64,
                blank_prob: p.get("blank_prob") as f64,
                leader_s: p.get("leader") as f64,
            },
            events: true,
            erase_left: p.get("erase") as f64,
            snag_rate: p.get("snag_rate") as f64,
            snag_depth: p.get("snag_depth") as f64,
            sharp: p.get("sharp") as f64,
            yc_delay_ns: p.get("yc_delay") as f64,
            // (v0.8.122) the deck's own: HQ (VHS / S-VHS) at full, nothing on the other formats
            nr: match p.idx("nr_mode") {
                0 => {
                    if play.hq && p.idx("format") <= 1 {
                        1.0
                    } else {
                        0.0
                    }
                }
                1 => 0.0,
                _ => p.get("nr") as f64,
            },
            nc: p.on("nc"),
            nr_thr: p.get("nr_thr") as f64,
            // (v0.8.124) the decks' TV systems: the tape being watched (earlier generations
            // are played by decks of the record deck's system: `play` in `process`)
            rec_colour: self.sys.rec_colour,
            play_colour: self.sys.play_colour,
            ctl_lock: self.sys.rec_lock,
            ext_ref: None,
        }
    }

    /// Linear tape speed (m/s) of the playback format: the track pitch per
    /// field over the sine of the track angle (~5.5° for these formats).
    fn tape_speed(&self, spec: &format::FormatSpec) -> f64 {
        tape_speed(spec, &self.std)
    }

    /// The old recording's deck (incomplete erase) on the last generation:
    /// created when needed (same geometry and tape ring), dropped when off.
    fn ensure_old(&mut self, want: bool) {
        let Some(last) = self.decks.last_mut() else { return };
        if !want {
            last.old = None;
            return;
        }
        if last.old.is_some() {
            return;
        }
        let bits = last.ring_bits();
        let rd = &DECKS[self.p.idx("rec_deck").min(DECKS.len() - 1)];
        let tc = TapeColour::from_choice(self.p.idx("tape_colour"), &self.std, rd.secam_div4);
        let pd = &DECKS[self.p.idx("play_deck").min(DECKS.len() - 1)];
        let pc = if pd.multi_std { tc } else { TapeColour::native(&self.std, pd.secam_div4) };
        let gens = self.decks.len();
        let mut od = self.new_deck(gens - 1, gens, tc, pc, bits, salted(0x0DD0_1D5E, self.salt));
        od.snag_seed = salted(mech::SNAG_SEED, self.salt);
        if let Some(last) = self.decks.last_mut() {
            last.old = Some(Box::new(od));
        }
    }
}

impl Stage for Vcr {
    /// Record + playback filter delays of every generation in the dub chain.
    fn latency(&self) -> usize {
        // (+ the pre-echo's one reel turn)
        self.decks.iter().map(|d| d.latency).sum::<usize>() + self.pt_delay()
    }
    /// The programme in, and the one already on the tape (recorded over:
    /// shows through with a worn erase head).
    fn inputs(&self) -> &'static [&'static str] {
        // (v0.8.121: S-Video, component, RGB after the old recording)
        // ((v0.8.131) and the external sync the playback servo locks to)
        &[wire::VIDEO, wire::OLD_VIDEO, wire::Y, wire::C, wire::Y_COMP, wire::PB, wire::PR, wire::R, wire::G, wire::B, wire::EXT_SYNC]
    }
    fn outputs(&self) -> &'static [&'static str] {
        // ((v0.8.131) and the RF dropout pulse, for a TBC's dropout compensator)
        &[wire::VIDEO, wire::Y, wire::C, wire::Y_COMP, wire::PB, wire::PR, wire::R, wire::G, wire::B, wire::DROPOUT]
    }
    fn set_outputs_used(&mut self, used: &[bool]) {
        let any = |a: usize, e: usize| used.get(a..e.min(used.len())).is_some_and(|u| u.iter().any(|&x| x));
        self.out_used = [any(1, 3), any(3, 6), any(6, 9)];
        self.do_used = any(9, 10);
    }
    fn params(&self) -> &ParamSet {
        &self.p
    }
    fn params_mut(&mut self) -> &mut ParamSet {
        &mut self.p
    }
    fn reset(&mut self, std: &Standard) {
        self.std = std.clone();
        self.key = (usize::MAX, 0, 0, 0, 0, "", TapeColour::Plain, TapeColour::Plain, (0, 0));
        self.decks.clear();
        self.audio.clear();
        // (the interface outputs' line-grid pad and the output decoder's loops: another raster)
        self.yc_pad = (Vec::new(), Vec::new());
        self.do_pad = Vec::new();
        self.do_pt.clear();
        self.dec_st = ycconv::DecState::default();
        // ((v0.8.124) the tape played at another speed: another raster's samples)
        self.ts = None;
        self.ats = None;
    }
    fn set_salt(&mut self, salt: u64) {
        self.salt = salt;
        self.pt.set_salt(salt);
        // new noise table, decks rebuilt
        self.noise = Arc::new(Vec::new());
        self.key = (usize::MAX, 0, 0, 0, 0, "", TapeColour::Plain, TapeColour::Plain, (0, 0));
        self.decks.clear();
        self.audio.clear();
    }
    fn process(&mut self, ctx: &Ctx, b: &mut Block) {
        if ctx.std.name != self.std.name {
            self.reset(ctx.std);
        }
        self.ensure();
        let mut cfg = self.cfg();
        // (v0.8.131) Ext sync: the playback drum locks so that the deck's vertical sync comes
        // where the external sync's does — the phase lag (whole lines) from the recording's
        // (the input's vertical sync, the deck's latency padded to whole lines) to it; held
        // while the jack is patched and its sync found
        // (the recording's own vertical sync: on the input recorded — composite, S-Video's Y,
        // component's Y, RGB's G; a new lock point taken once three frames agree, so a noisy
        // input or reference does not move the drum every frame; a reference that keeps not
        // agreeing — another field rate — is no reference)
        let n_all0 = b.video.len();
        if let Some(es) = b.wire(wire::EXT_SYNC).filter(|v| v.len() == n_all0) {
            let spl = self.std.spl;
            let lines = self.std.lines as i64;
            let jack = |w: &str| b.wire(w).filter(|v| v.len() == n_all0);
            let has = |w: &str| jack(w).is_some();
            let (rec, tip): (&[f32], f32) = match self.p.idx("rec_input") {
                2 => (jack(wire::Y).unwrap_or(&b.video), self.std.v_sync),
                3 => (jack(wire::Y_COMP).unwrap_or(&b.video), ycconv::C_SYNC),
                4 => (jack(wire::G).unwrap_or(&b.video), ycconv::C_SYNC),
                1 => (&b.video, self.std.v_sync),
                _ if has(wire::Y) => (jack(wire::Y).unwrap(), self.std.v_sync),
                _ if has(wire::Y_COMP) => (jack(wire::Y_COMP).unwrap(), ycconv::C_SYNC),
                _ if has(wire::G) => (jack(wire::G).unwrap(), ycconv::C_SYNC),
                _ => (&b.video, self.std.v_sync),
            };
            if let (Some(r), Some(i)) = (ycconv::line_offset(&self.std, es, self.std.v_sync), ycconv::line_offset(&self.std, rec, tip)) {
                let pad_lines = self.latency().div_ceil(spl) as i64;
                let cand = (r as i64 - i as i64 - pad_lines).rem_euclid(lines);
                self.ext_cand = match self.ext_cand {
                    Some((c, n)) if c == cand => Some((c, n + 1)),
                    _ => Some((cand, 1)),
                };
                if self.ext_cand.is_some_and(|(_, n)| n >= 3) {
                    self.ext_lines = Some(cand);
                }
                self.ext_off = if self.ext_lines == Some(cand) { 0 } else { self.ext_off + 1 };
                if self.ext_off > 8 {
                    self.ext_lines = None;
                }
            }
        } else {
            self.ext_lines = None;
            self.ext_cand = None;
            self.ext_off = 0;
        }
        cfg.ext_ref = self.ext_lines.map(|l| (l as usize * self.std.spl) as f64);
        let old_video = b.wire(wire::OLD_VIDEO).filter(|o| o.len() == b.video.len()).map(|o| o.to_vec());
        // (the sound is made only when taken: an empty block otherwise)
        let sound_made = !b.audio.is_empty();
        // (v0.8.121) the record input and the S-Video side (DECISIONS 329): S-Video recorded as
        // it comes, component / RGB through the deck's transcoder; the dubs between
        // generations by S-Video then too
        let n_all = b.video.len();
        let wire_of = |b: &Block, w: &str| b.wire(w).filter(|v| v.len() == n_all).map(|v| v.to_vec());
        let has = |b: &Block, w: &str| b.wire(w).is_some_and(|v| v.len() == n_all);
        // (v0.8.122) Auto: the jack carrying the sync decides, as a deck's S jack takes over
        // from VIDEO once a plug is in (S-Video Y alone records black and white); then
        // component by its Y, RGB by its G (sync on G), else composite
        let src = match self.p.idx("rec_input") {
            1 => 0,
            2 => 1,
            3 => 2,
            4 => 3,
            _ if has(b, wire::Y) => 1,
            _ if has(b, wire::Y_COMP) => 2,
            _ if has(b, wire::G) => 3,
            _ => 0,
        };
        // the chosen input's jacks (the status warns: nothing patched records black)
        let set = |ws: [&str; 3]| -> f32 {
            let n = ws.iter().filter(|w| has(b, w)).count();
            if !has(b, ws[0]) {
                1.0
            } else if n < ws.len() {
                2.0
            } else {
                0.0
            }
        };
        let mut in_state = match src {
            1 => {
                if !has(b, wire::Y) {
                    1.0
                } else if !has(b, wire::C) {
                    2.0
                } else {
                    0.0
                }
            }
            2 => set([wire::Y_COMP, wire::PB, wire::PR]),
            3 => set([wire::G, wire::R, wire::B]),
            _ => 0.0,
        };
        let zeros = || vec![0.0f32; n_all];
        let (frame_no, abs0) = (ctx.frame, ctx.abs_start);
        let yc_in: Option<(Vec<f32>, Vec<f32>)> = match src {
            1 => Some((wire_of(b, wire::Y).unwrap_or_else(zeros), wire_of(b, wire::C).unwrap_or_else(zeros))),
            2 | 3 => {
                // (v0.8.122) the lines placed by the input's own sync (Y / G): each line's H edge
                let (ras, [yy, pb, pr]) = if src == 2 {
                    let yy = wire_of(b, wire::Y_COMP).unwrap_or_else(zeros);
                    let ras = ycconv::raster(&self.std, &yy, ycconv::C_SYNC);
                    (ras, [yy, wire_of(b, wire::PB).unwrap_or_else(zeros), wire_of(b, wire::PR).unwrap_or_else(zeros)])
                } else {
                    let (r, g, bb) = (wire_of(b, wire::R).unwrap_or_else(zeros), wire_of(b, wire::G).unwrap_or_else(zeros), wire_of(b, wire::B).unwrap_or_else(zeros));
                    let ras = ycconv::raster(&self.std, &g, ycconv::C_SYNC);
                    let c = ycconv::rgb_to_comp(&self.std, frame_no, &ras, &r, &g, &bb);
                    (ras, c)
                };
                if !ras.vsync && in_state == 0.0 {
                    in_state = 3.0;
                }
                Some(ycconv::comp_to_yc(&self.std, frame_no, abs0, &ras, &yy, &pb, &pr))
            }
            _ => None,
        };
        let link_yc = yc_in.is_some();
        // (v0.8.131) the RF dropout pulse of the deck being watched, when its jack is patched
        let want_do = self.do_used;
        let n_do = b.video.len();
        let mut dbuf = if want_do { vec![0.0f32; n_do] } else { Vec::new() };
        let out_yc = self.out_used.iter().any(|&u| u);
        b.drop_interface_wires();
        let (mut ybuf, mut cbuf) = match yc_in {
            Some(p) => p,
            None if out_yc => (zeros(), zeros()),
            None => (Vec::new(), Vec::new()),
        };
        self.ensure_old(cfg.erase_left > 0.0 && old_video.is_some());
        let g = self.decks.len();
        // earlier generations (dubbing chain): plain playback, no transport
        // tricks / tape events (those belong to the tape being watched)
        // ((v0.8.124) played by decks of the record deck's system: their own tapes' colour)
        // ((v0.8.126 critic) and the condition is the watched tape's and its deck's: the dubs'
        // tapes are not aged or worn, their heads not worn — as their sound had it; before, a
        // tape's age cost every copy its C/N and RF edge: 8 dubs of an aged tape aged 8 times)
        let play = Cfg {
            mode: Mode::Play,
            transport_play: true,
            events: false,
            v: 1.0,
            play_colour: true,
            head_wear: 0.0,
            tape: mech::TapeCfg { wear: 0.0, crease: 0.0, crinkle: 0.0, mould: 0.0, age: 0.0, ..cfg.tape.clone() },
            ..cfg.clone()
        };
        // Every filter in a deck is a stream with its own history, so the frame
        // is pushed through the whole chain in strips of STRIP_LINES lines
        // (cache blocking for the ~40 intermediate signals; each strip still
        // splits into ~35–45 parallel chunks of 4096 samples).
        // ((v0.8.126) a chain of more than 4 decks in as many strips as decks, at least
        // STRIP_MIN_LINES each: the wavefront below then keeps every deck at work at once on a
        // machine with the threads for it — 160-line strips are four a frame (NTSC 160 + 160 +
        // 160 + 45 lines): at most four of eight decks at work.
        // Up to 4 decks: 160-line strips, their output as before)
        let bounds = strips(b.video.len(), self.std.spl, g);
        // Dubbing chain as a pipeline: at step t deck k processes strip
        // t − k (the strip deck k − 1 finished at step t − 1), so the decks
        // of a multi-generation chain work concurrently. Every deck still
        // sees its strips in order with the same input: identical output.
        let ns = bounds.len();
        // ---- the sound (v0.8.119, `audio.rs`): the format's tracks, the decks, the transport
        let (fmt, (rs, ps)) = (self.p.idx("format"), self.speeds());
        let pspec = format::spec(fmt, ps, &self.std);
        // (v0.8.124) a playback deck of the other field rate: each of its Hi-Fi channels hears
        // the tape's carrier that comes off (× r) inside its band (the AFM band-pass, ±200 kHz)
        // — a 625-line tape's left (1.4 MHz × 1.2 = 1.68) in a 525-line deck's right (1.7), its
        // right (2.16) nowhere; the level: the deviation × r, through the 2:1 expander squared
        let hifi_map = (self.sys.r != 1.0).then(|| {
            let own = format::spec(fmt, ps, &self.sys.play);
            let tape = format::spec(fmt, rs, &self.sys.rec).afm[0];
            let g = if own.afm_nr { (self.sys.r * self.sys.r) as f32 } else { self.sys.r as f32 };
            let mut m = [None, None];
            for (c, mc) in m.iter_mut().enumerate() {
                if own.afm[0][c] <= 0.0 {
                    continue;
                }
                for (k, &ft) in tape.iter().enumerate() {
                    if ft > 0.0 && (ft * self.sys.r - own.afm[0][c]).abs() < 0.2e6 {
                        *mc = Some((k, g));
                    }
                }
            }
            m
        });
        // (v0.8.124) the Hi-Fi heads switch with the drum: at the record deck's rate when it
        // could not lock to the input (its tracks)
        let track_rate = self.sys.track_lines.map_or(self.std.field_rate, |l| 2.0 * self.std.fh / l as f64);
        let rspec = format::spec(fmt, rs, &self.std);
        let sp_spec = format::spec(fmt, 0, &self.std);
        let v_tape = self.tape_speed(&pspec);
        let hifi = cfg.rec.hifi && cfg.play.hifi;
        // print-through: one turn of the reel layer this part of the tape sits in (hub 26 mm,
        // full pack 80 mm; the tape stored rewound)
        let pos = self.p.get("reel_pos").clamp(0.0, 1.0) as f64;
        let dia = (0.026f64.powi(2) + (0.080f64.powi(2) - 0.026f64.powi(2)) * (1.0 - pos)).sqrt();
        let turn_s = std::f64::consts::PI * dia / v_tape.max(1e-4);
        let pre = self.p.on("print_pre");
        let tails = self.p.idx("print_store") == 1;
        let base = if self.p.get("print") > -80.0 { 10f32.powf(self.p.get("print") / 20.0) } else { 0.0 };
        let louder = 10f32.powf(self.p.get("print_asym") / 20.0);
        let out = match self.p.idx("audio") {
            0 => audio::Out::Normal,
            2 => audio::Out::HiFi,
            3 => audio::Out::Mix,
            _ => audio::Out::Auto,
        };
        let video8 = pspec.lin_tracks == 0;
        // what is heard: Hi-Fi where the output takes it and both decks have it (Video8: the
        // AFM always — its only sound)
        let hifi_heard = pspec.afm[0][0] > 0.0 && (video8 || hifi && out != audio::Out::Normal);
        let ptc = print::PtCfg {
            pre,
            post_a: if tails { base * louder } else { base },
            pre_a: if tails { base } else { base * louder },
            ghost: if self.p.get("print_video") > -80.0 { 10f32.powf(self.p.get("print_video") / 20.0) } else { 0.0 },
            frags: self.p.get("print_frags").max(1.0) as usize,
            turn_s,
            v_tape,
            linear: !hifi_heard,
        };
        // (the ghost's source: the recording's luma — (v0.8.122) the S-Video luma when the
        // deck records from Y/C, the composite input otherwise)
        let pt_in = (ptc.ghost > 0.0).then(|| if link_yc { ybuf.clone() } else { b.video.clone() });
        let tc = &cfg.tape;
        let ic = cfg.interchange;
        // linear track drop-outs: the setting, a creased top edge (the track runs along it),
        // shedding and mouldy tape; the Hi-Fi tracks share the video's tape drop-outs
        let drop_rate = self.p.get("audio_drops") as f64 + if tc.crease_top { 6.0 * tc.crease } else { 0.0 } + 2.0 * tc.wear + 3.0 * tc.mould;
        let hf_drops = cfg.dropout_rate + 10.0 * tc.wear + 20.0 * tc.mould;
        let an = self.p.get("audio_noise") as f64;
        let wf = self.p.get("audio_wf") as f64 * 0.01 * (0.5 * (cfg.rec.wf_mul.powi(2) + cfg.play.wf_mul.powi(2))).sqrt();
        let az = self.p.get("audio_az") as f64 + (cfg.play.ac_az_deg - cfg.rec.ac_az_deg).abs() * ic;
        let sw_err = self.p.get("hifi_sw") as f64 + (cfg.play.hsw_us - cfg.rec.hsw_us) * ic;
        let (w_head, w_track, w_ref) = hifi_widths(&pspec, &rspec, &sp_spec);
        let dh = (cfg.play.h_off - cfg.rec.h_off) * ic;
        let bow = (cfg.play.bow - cfg.rec.bow) * ic + cfg.path_res;
        // condition: tape age / shedding, the decks' noise, worn heads (as the video's C/N)
        let cn_off = -(12.0 * cfg.head_wear + 8.0 * tc.age + 5.0 * tc.wear) - cfg.play.noise_db - an;
        let ratio = self.moving_speed().filter(|_| cfg.transport_play).unwrap_or(1.0);
        // (v0.8.119 critic) An editing deck (and U-matic) plays its linear track in search,
        // slow motion and shuttle, pitch-shifted with the tape; consumer decks mute (and in
        // still and frame advance the tape stands)
        let mode = self.p.idx("mode");
        let cue = (cfg.play.cue_audio || fmt == 3) && matches!(mode, 2 | 3 | 4 | 6);
        let cue_ratio = match mode {
            2 => self.p.idx("search_speed").clamp(2, 7) as f64,
            _ => self.moving_speed().unwrap_or(1.0),
        };
        let t0 = ctx.abs_start as f64 / self.std.fs;
        let acfgs: Vec<audio::AudioCfg> = self
            .decks
            .iter()
            .enumerate()
            .map(|(k, d)| {
                // the tape being watched (the last generation) carries the damage and history
                let last = k + 1 == g;
                // ((v0.8.126 critic) a dub's tape plays at the speed it was recorded at: its
                // figures, its tape speed and its Hi-Fi heads' widths)
                let s = if last { &pspec } else { &rspec };
                let (w_head, w_track, w_ref) = if last { (w_head, w_track, w_ref) } else { hifi_widths(&rspec, &rspec, &sp_spec) };
                audio::AudioCfg {
                    out: if last && cue { audio::Out::Normal } else { out },
                    tr: audio::Tracks {
                        lin: s.lin_tracks,
                        lin_w: s.lin_w,
                        afm: s.afm,
                        dev: s.afm_dev,
                        nr: s.afm_nr,
                        sum_diff: s.afm_sum_diff,
                        cn_db: s.afm_cn,
                        own_heads: s.hifi_head_um > 0.0,
                    },
                    // Video8: every deck plays its AFM (the decks' Hi-Fi: stereo)
                    hifi_rec: cfg.rec.hifi || video8,
                    hifi_play: cfg.play.hifi || video8,
                    stereo: hifi,
                    level_db: self.p.get("audio_level") as f64,
                    alc: self.p.on("audio_alc"),
                    v_play: if last { v_tape } else { self.tape_speed(&rspec) },
                    ratio: if last && cue { cue_ratio } else if last { ratio } else { 1.0 },
                    v_sp: self.tape_speed(&sp_spec),
                    bw: s.audio_bw,
                    lf: s.lin_lf,
                    snr_db: s.audio_snr - an - cfg.play.noise_db - if last { 6.0 * tc.age + 3.0 * tc.wear + 3.0 * cfg.head_wear } else { 0.0 },
                    wf,
                    az_deg: az,
                    clog: if last { self.p.get("audio_clog") as f64 } else { 0.0 },
                    drop_rate: if last { drop_rate } else { 0.0 },
                    mod_db: -48.0 + if last { 12.0 * tc.age + 8.0 * tc.wear } else { 0.0 },
                    cn_off_db: if last { cn_off } else { -cfg.play.noise_db - an },
                    hf_drop_rate: if last { hf_drops } else { cfg.dropout_rate },
                    // (v0.8.123) the heads (as the picture's: worn heads, the tape's age; their
                    // clogs — the video heads' when the AFM rides them, random ones on the Hi-Fi's
                    // own heads)
                    head_gain: if last { rf_fac(tc.age, cfg.head_wear) } else { 1.0 },
                    clog_vid: if last && pspec.hifi_head_um <= 0.0 { d.clog_now } else { [0.0; 2] },
                    clog_rate: if last && pspec.hifi_head_um > 0.0 { deck::clog_rate(&cfg) } else { 0.0 },
                    // ((v0.8.126 critic) a dub's auto-tracking deck has settled: the static error
                    // gone, as the picture's)
                    x0: if !last && cfg.auto_track { 0.0 } else { cfg.tracking + dh } + d.trk_now,
                    skew: cfg.track_skew,
                    bow,
                    w_head,
                    w_track,
                    pitch: rspec.pitch_um,
                    w_ref,
                    sw_err_us: sw_err,
                    skew_us: cfg.skew_us,
                    // a deck plays the sound in Play, also at the wrong tape speed (an editing
                    // deck also in search and shuttle)
                    muted: last && !cfg.transport_play && !cue,
                    field_rate: track_rate,
                    t0,
                    snag_rate: if last && cfg.transport_play { cfg.snag_rate } else { 0.0 },
                    snag_depth: cfg.snag_depth,
                    erase_left: if last { cfg.erase_left } else { 0.0 },
                    // (with the pre-echo on, both echoes are made after the decks,
                    // `print::PrintThrough`; tails out: the post-echo is the louder one)
                    print_db: if last && !pre {
                        self.p.get("print") as f64 + if tails { self.p.get("print_asym") as f64 } else { 0.0 }
                    } else {
                        -100.0
                    },
                    print_turn_s: turn_s,
                    hifi_map: if last { hifi_map } else { None },
                }
            })
            .collect();
        // The sound (sequential through the generations, independent of the
        // video) runs concurrently with the video strip pipeline.
        let n_decks = self.decks.len();
        for (k, d) in self.decks.iter_mut().enumerate() {
            d.want_do = want_do && k + 1 == n_decks;
        }
        let (decks, audio, abs_start) = (&mut self.decks, &mut self.audio, ctx.abs_start);
        let old_audio = b.audio2.take();
        let (video, al, ar) = (&mut b.video, &mut b.audio, &mut b.audio_r);
        let old_a = old_audio.as_ref().map(|(l, r)| (&l[..], &r[..]));
        let old_v = old_video.as_deref();
        let (cfg, play) = (&cfg, &play);
        rayon::join(
            || {
                let last = acfgs.len().saturating_sub(1);
                for (k, (a, ac)) in audio.iter_mut().zip(&acfgs).enumerate() {
                    a.process(al, ar, if k == last { old_a } else { None }, ac);
                }
            },
            || {
                for t in 0..ns + g - 1 {
                    // (the strips of a buffer, each taken once)
                    fn split<'a>(buf: &'a mut [f32], bounds: &[(usize, usize)]) -> Vec<Option<&'a mut [f32]>> {
                        let mut parts = Vec::with_capacity(bounds.len());
                        let mut rest: &mut [f32] = buf;
                        let mut pos = 0;
                        for &(a, e) in bounds {
                            let (_, r) = std::mem::take(&mut rest).split_at_mut(a - pos);
                            let (p, r) = r.split_at_mut(e - a);
                            parts.push(Some(p));
                            rest = r;
                            pos = e;
                        }
                        parts
                    }
                    let mut parts = split(video, &bounds);
                    // (v0.8.121) the S-Video side: every deck when the chain is linked by
                    // S-Video, else the last alone when something takes its interface outputs
                    let has_yc = !ybuf.is_empty();
                    let mut yparts = if has_yc { split(&mut ybuf, &bounds) } else { Vec::new() };
                    let mut cparts = if has_yc { split(&mut cbuf, &bounds) } else { Vec::new() };
                    type Job<'a> = (&'a mut Deck, &'a mut [f32], Option<(&'a mut [f32], &'a mut [f32])>, Option<&'a [f32]>, u64, &'a Cfg);
                    let mut jobs: Vec<Job> = Vec::new();
                    for (k, d) in decks.iter_mut().enumerate() {
                        if t >= k && t - k < ns {
                            let s = t - k;
                            let c = if k + 1 == g { cfg } else { play };
                            // the old recording is on the tape being watched
                            let o = if k + 1 == g { old_v.map(|o| &o[bounds[s].0..bounds[s].1]) } else { None };
                            let yc = (has_yc && (link_yc || k + 1 == g)).then(|| (yparts[s].take().unwrap(), cparts[s].take().unwrap()));
                            jobs.push((d, parts[s].take().unwrap(), yc, o, abs_start + bounds[s].0 as u64, c));
                        }
                    }
                    if jobs.len() == 1 {
                        let (d, x, yc, o, abs, c) = jobs.pop().unwrap();
                        d.process(x, yc, link_yc, o, abs, c);
                    } else {
                        jobs.into_par_iter().for_each(|(d, x, yc, o, abs, c)| d.process(x, yc, link_yc, o, abs, c));
                    }
                    // (v0.8.131) the watched deck's dropout pulse of the strip it just played
                    if want_do && t + 1 >= g && t + 1 - g < ns {
                        let s = t + 1 - g;
                        if let Some(d) = decks.last() {
                            let (a, e) = bounds[s];
                            if d.do_out.len() == e - a {
                                dbuf[a..e].copy_from_slice(&d.do_out);
                            }
                        }
                    }
                }
            },
        );
        if print::PrintThrough::active(&ptc) {
            let input = pt_in.as_deref().unwrap_or(&[]);
            let std = self.std.clone();
            // ((v0.8.122) the interface outputs through the same reel turn and ghost)
            let yc = (out_yc && !ybuf.is_empty()).then_some((&mut ybuf[..], &mut cbuf[..]));
            self.pt.process(&std, input, &mut b.video, yc, &mut b.audio, &mut b.audio_r, &ptc);
        }
        // (v0.8.124) a playback deck of the other field rate plays the tape r× fast (`speed`):
        // the picture (and its S-Video pair), the sound with it
        self.time_scale(ctx, &mut b.video, &mut ybuf, &mut cbuf, &mut b.audio, &mut b.audio_r, sound_made);
        // (v0.8.121) the interface outputs, on the line grid the device module gives the video
        // (its pad to whole lines), component / RGB through the deck's decoder
        if out_yc && !ybuf.is_empty() {
            let spl = self.std.spl;
            let pad = (spl - self.latency() % spl) % spl;
            ycconv::delay_by(&mut ybuf, &mut self.yc_pad.0, pad);
            ycconv::delay_by(&mut cbuf, &mut self.yc_pad.1, pad);
            if self.out_used[1] || self.out_used[2] {
                let ras = ycconv::raster(&self.std, &ybuf, self.std.v_sync);
                let [yy, pb, pr] = ycconv::yc_to_comp(&self.std, &mut self.dec_st, frame_no, abs0, &ras, &ybuf, &cbuf);
                if self.out_used[2] {
                    let [r, gg, bb] = ycconv::comp_to_rgb(&self.std, frame_no, &ras, &yy, &pb, &pr);
                    b.set_wire(wire::R, r);
                    b.set_wire(wire::G, gg);
                    b.set_wire(wire::B, bb);
                }
                if self.out_used[1] {
                    b.set_wire(wire::Y_COMP, yy);
                    b.set_wire(wire::PB, pb);
                    b.set_wire(wire::PR, pr);
                }
            }
            if self.out_used[0] {
                b.set_wire(wire::Y, ybuf);
                b.set_wire(wire::C, cbuf);
            }
        }
        // (v0.8.131) the dropout pulse on the video's timing: the reel turn of the pre-echo, the
        // pad to whole lines (a deck of the other field rate re-times its picture: no pulse)
        if want_do {
            if self.sys.r != 1.0 {
                dbuf.fill(0.0);
            }
            let ptd = self.pt_delay() as u64;
            if ptd > 0 {
                // (a reel turn is several blocks long: the pulse's runs kept, put out a turn on)
                let a0 = ctx.abs_start;
                let mut k = 0usize;
                while k < dbuf.len() {
                    if dbuf[k] > 0.5 {
                        let s = k;
                        while k < dbuf.len() && dbuf[k] > 0.5 {
                            k += 1;
                        }
                        self.do_pt.push_back((a0 + s as u64, a0 + k as u64));
                    }
                    k += 1;
                }
                dbuf.fill(0.0);
                let n = dbuf.len() as u64;
                while self.do_pt.front().is_some_and(|r| r.1 + ptd <= a0) {
                    self.do_pt.pop_front();
                }
                for &(s, e) in &self.do_pt {
                    let (s, e) = ((s + ptd).max(a0), (e + ptd).min(a0 + n));
                    if e > s {
                        dbuf[(s - a0) as usize..(e - a0) as usize].fill(1.0);
                    }
                }
            }
            let spl = self.std.spl;
            let pad = (spl - self.latency() % spl) % spl;
            ycconv::delay_by(&mut dbuf, &mut self.do_pad, pad);
            b.set_wire(wire::DROPOUT, dbuf);
        }
        self.live_input = src as f32;
        self.live_in_state = in_state;
        // (v0.8.120) the face's status: the playing (last) deck
        let mut v = vec![0.0f32; live::N];
        if let (Some(d), Some(a)) = (self.decks.last(), self.audio.last()) {
            v[live::LOCKED] = if d.servo_locked() { 1.0 } else { 0.0 };
            v[live::HEARD] = if sound_made { a.heard as f32 } else { -1.0 };
            v[live::RF_FAC] = d.rf_factor();
            v[live::LOOP] = d.loop_pos().unwrap_or(-1.0);
        }
        v[live::OLD_IN] = if old_video.is_some() { 1.0 } else { 0.0 };
        v[live::INPUT] = self.live_input;
        v[live::IN_STATE] = self.live_in_state;
        self.live = Some(v);
    }
    fn readout(&mut self) -> Option<Vec<f32>> {
        self.live.take()
    }
}

/// (v0.8.119) The Hi-Fi heads (VHS: their own, 26 µm; Betamax / Video8: the video heads) over
/// the recorded tracks: head width, recorded track width, the overlap a full carrier stands
/// for (SP), µm.
fn hifi_widths(pspec: &format::FormatSpec, rspec: &format::FormatSpec, sp: &format::FormatSpec) -> (f64, f64, f64) {
    if pspec.hifi_head_um > 0.0 {
        (pspec.hifi_head_um, pspec.hifi_head_um.min(rspec.pitch_um), pspec.hifi_head_um)
    } else {
        (pspec.head_frac * pspec.pitch_um, rspec.track_frac * rspec.pitch_um, sp.track_frac * sp.pitch_um)
    }
}

/// Tape speed (m/s) of a format at a speed: the tape advances pitch / sin(track angle) a field.
fn tape_speed(spec: &format::FormatSpec, std: &Standard) -> f64 {
    spec.pitch_um * 1e-6 / spec.track_deg.to_radians().sin() * std.field_rate
}

/// (v0.8.116) What the panel shows of the settings: the format at the speeds chosen (the speed
/// a format does not have falls back to its slowest), the decks, worked out by the stage's own
/// functions.
pub struct Figures {
    pub format: usize,
    /// Playback speed index (SP 0, LP 1, EP 2) as used, the recording's.
    pub speed: usize,
    pub rec_speed: usize,
    /// FM carrier at sync tip / peak white, colour-under, (Hz).
    pub f_tip: f64,
    pub f_white: f64,
    pub f_cu: f64,
    pub luma_bw: f64,
    /// Playback RF channel edges (Hz).
    pub rf_lo: f64,
    pub rf_hi: f64,
    /// Writing speed (m/s), tape speed (m/s), track pitch / recorded track width / head width
    /// (µm), azimuth between the heads (deg), track angle (deg).
    pub v_write: f64,
    pub v_tape: f64,
    pub pitch_um: f64,
    pub track_um: f64,
    pub head_um: f64,
    pub azimuth_deg: f64,
    pub track_deg: f64,
    /// Linear audio bandwidth (Hz), S/N (dB); the sound heard is Hi-Fi (AFM) — the output
    /// select, both decks and the format (Video8: always its AFM).
    pub audio_bw: f64,
    pub audio_snr: f64,
    pub hifi: bool,
    /// (v0.8.119) The format's sound tracks (`FormatSpec`): linear tracks, AFM carriers (Hz,
    /// [head A, head B] × [channel 0, 1]), deviation (Hz), compander; the tape has Hi-Fi (the
    /// record deck), stereo (both decks).
    pub lin_tracks: u8,
    pub afm: [[f64; 2]; 2],
    pub afm_dev: f64,
    pub afm_nr: bool,
    pub hifi_rec: bool,
    pub stereo: bool,
    pub guard_band: bool,
    /// Record / playback deck names; auto tracking in use.
    pub rec_deck: &'static str,
    pub play_deck: &'static str,
    pub auto_track: bool,
    /// (v0.8.120) The heads that play (4: double azimuth), the playback deck's built-in TBC,
    /// a SECAM ÷4 tape, the format's highest speed index (U-matic 0, Video8 1, else 2).
    pub heads4: bool,
    pub play_tbc: bool,
    pub secam4: bool,
    pub max_speed: usize,
    /// (v0.8.122) The tape's colour has a playback comb (NTSC / PAL rotation; MESECAM,
    /// NTSC-4.43, U-matic and SECAM ÷4 do not); the line NR in effect (0 … 1).
    pub comb: bool,
    pub nr: f64,
}

pub fn figures(p: &ParamSet, std: &Standard) -> Figures {
    let f = p.idx("format");
    let rs = p.idx("rec_spd");
    let sp = match p.idx("play_spd") {
        0 => rs,
        k => k - 1,
    };
    let max = match f {
        3 => 0,
        4 => 1,
        _ => 2,
    };
    let spec = format::spec(f, sp, std);
    let rspec = format::spec(f, rs, std);
    let rd = &DECKS[p.idx("rec_deck").min(DECKS.len() - 1)];
    let pd = &DECKS[p.idx("play_deck").min(DECKS.len() - 1)];
    let tc = TapeColour::from_choice(p.idx("tape_colour"), std, rd.secam_div4);
    let k8 = tc.cu_k8(std, spec.cu_k8_525, spec.cu_k8_625);
    let fh = std.fs / std.spl as f64;
    let auto = match p.idx("auto_track") {
        1 => false,
        2 => true,
        _ => pd.auto_track,
    };
    Figures {
        format: f,
        speed: sp.min(max),
        rec_speed: rs.min(max),
        f_tip: spec.f_tip,
        f_white: spec.f_white,
        f_cu: k8 as f64 / 8.0 * fh,
        luma_bw: spec.luma_bw,
        rf_lo: spec.rf_lo,
        rf_hi: spec.rf_hi,
        v_write: spec.v_write,
        v_tape: tape_speed(&spec, std),
        pitch_um: rspec.pitch_um,
        track_um: rspec.pitch_um * rspec.track_frac,
        head_um: spec.head_frac * spec.pitch_um,
        azimuth_deg: spec.azimuth_deg,
        track_deg: spec.track_deg,
        audio_bw: spec.audio_bw,
        audio_snr: spec.audio_snr,
        hifi: spec.afm[0][0] > 0.0 && (spec.lin_tracks == 0 || p.idx("audio") != 0 && rd.hifi && pd.hifi),
        lin_tracks: spec.lin_tracks,
        afm: spec.afm,
        afm_dev: spec.afm_dev,
        afm_nr: spec.afm_nr,
        hifi_rec: spec.afm[0][0] > 0.0 && (rd.hifi || spec.lin_tracks == 0),
        stereo: rd.hifi && pd.hifi,
        guard_band: spec.guard_band,
        rec_deck: rd.name,
        play_deck: pd.name,
        auto_track: auto,
        heads4: heads4_of(p, pd),
        play_tbc: pd.tbc > 0.5,
        secam4: tc == TapeColour::Secam4,
        max_speed: max,
        comb: matches!(tc, TapeColour::Ntsc | TapeColour::Pal),
        nr: match p.idx("nr_mode") {
            0 => {
                if pd.hq && p.idx("format") <= 1 {
                    1.0
                } else {
                    0.0
                }
            }
            1 => 0.0,
            _ => p.get("nr") as f64,
        },
    }
}

/// (v0.8.120) The playback RF channel's upper edge, as a factor of the format's: worn heads
/// and aged tape lose the short wavelengths (`Deck::update_playback_eq`; the face draws it).
pub fn rf_fac(age: f64, head_wear: f64) -> f64 {
    (1.0 - 0.25 * age - 0.3 * head_wear).clamp(0.4, 1.0)
}

/// (v0.8.120) `rf_fac` from the settings (the playback deck's own head wear included).
pub fn rf_factor(p: &ParamSet) -> f64 {
    let pd = &DECKS[p.idx("play_deck").min(DECKS.len() - 1)];
    rf_fac(p.get("age") as f64, (p.get("head_wear") as f64 + pd.head_wear).min(1.0))
}

/// (v0.8.120) The video heads that play: the playback deck's own, or forced 4 / 2.
fn heads4_of(p: &ParamSet, play: &decks::DeckType) -> bool {
    match p.idx("heads") {
        1 => true,
        2 => false,
        _ => play.heads4,
    }
}

/// (v0.8.116) The playback heads' RF envelope down a field, from the settings — what the panel
/// draws — by the geometry of `Deck::geom_tape` in Play with the servo settled: the head's
/// place across the tracks (tracking error and the decks' head-height difference, which auto
/// tracking takes out; track skew and the decks' linearity and bow differences down the field),
/// its overlap with its own track (head and track widths at the speeds), the playback azimuth
/// error, worn heads and aged tape (the RF band's upper edge at the FM band's middle), a
/// clogged head. Per head (A: the first field, B: the second), `n` points from the field's
/// first line to its last, the level re a head on its track (1: whole overlap, no loss).
pub fn rf_envelope(p: &ParamSet, std: &Standard, n: usize) -> [Vec<f32>; 2] {
    let fg = figures(p, std);
    let spec = format::spec(fg.format, fg.speed, std);
    let rspec = format::spec(fg.format, fg.rec_speed, std);
    let rd = &DECKS[p.idx("rec_deck").min(DECKS.len() - 1)];
    let pd = &DECKS[p.idx("play_deck").min(DECKS.len() - 1)];
    let ic = p.get("interchange") as f64;
    let dh = (pd.h_off - rd.h_off) * ic;
    let skew = p.get("track_skew") as f64 + (pd.curve - rd.curve) * ic;
    let bow = (pd.bow - rd.bow) * ic + p.get("path_res") as f64;
    let x0 = if fg.auto_track { 0.0 } else { p.get("tracking") as f64 + dh };
    let w = spec.head_frac * spec.pitch_um / rspec.pitch_um;
    let wt = rspec.track_frac;
    // the playback azimuth error (interchange) at the FM band's middle
    let fmid = 0.5 * (spec.f_tip + spec.f_white);
    let err = (pd.az_err_deg - rd.az_err_deg).abs() * ic;
    let az = if err > 1e-4 {
        let xx = PI * rspec.pitch_um * rspec.track_frac * 1e-6 * err.to_radians().tan() * fmid / spec.v_write;
        if xx < 1e-6 { 1.0 } else { (xx.sin() / xx).abs().max(0.05) }
    } else {
        1.0
    };
    // worn heads / aged tape: the RF band's upper edge down (as `update_playback_eq`)
    let wear = (p.get("head_wear") as f64 + pd.head_wear).min(1.0);
    let fac = (1.0 - 0.25 * p.get("age") as f64 - 0.3 * wear).clamp(0.4, 1.0);
    let edge = |hi: f64| 1.0 / (1.0 + (fmid / hi).powi(8)).sqrt();
    let rf = edge(spec.rf_hi * fac) / edge(spec.rf_hi);
    let clog = p.idx("clog");
    let mut out = [Vec::with_capacity(n), Vec::with_capacity(n)];
    for (head, o) in out.iter_mut().enumerate() {
        let clogged = clog == 3 || clog == head + 1;
        for k in 0..n {
            let frac = (k as f64 + 0.5) / n as f64;
            let x = x0 + skew * (frac - 0.5) + bow * (4.0 * frac * (1.0 - frac) - 2.0 / 3.0);
            let ov = ((x + 0.5 * w).min(0.5 * wt) - (x - 0.5 * w).max(-0.5 * wt)).max(0.0);
            let g = if clogged { 0.0 } else { ov / wt * az * rf };
            o.push(g as f32);
        }
    }
    out
}

/// (v0.8.119) The Hi-Fi (AFM) carrier off the heads down a field, per head, as `rf_envelope`
/// (the servo settled), by the geometry the sound uses (`audio::carrier_level`); `None` when
/// the tape has no AFM. With it the level under which the deck gives up on Hi-Fi.
pub fn hifi_envelope(p: &ParamSet, std: &Standard, n: usize) -> Option<([Vec<f32>; 2], f64)> {
    let fg = figures(p, std);
    if fg.afm[0][0] <= 0.0 || !fg.hifi_rec {
        return None;
    }
    let spec = format::spec(fg.format, fg.speed, std);
    let rspec = format::spec(fg.format, fg.rec_speed, std);
    let sp = format::spec(fg.format, 0, std);
    let rd = &DECKS[p.idx("rec_deck").min(DECKS.len() - 1)];
    let pd = &DECKS[p.idx("play_deck").min(DECKS.len() - 1)];
    let ic = p.get("interchange") as f64;
    let dh = (pd.h_off - rd.h_off) * ic;
    let skew = p.get("track_skew") as f64 + (pd.curve - rd.curve) * ic;
    let bow = (pd.bow - rd.bow) * ic + p.get("path_res") as f64;
    let x0 = if fg.auto_track { 0.0 } else { p.get("tracking") as f64 + dh };
    let (wh, wt, wr) = hifi_widths(&spec, &rspec, &sp);
    let mut out = [Vec::with_capacity(n), Vec::with_capacity(n)];
    for o in out.iter_mut() {
        for k in 0..n {
            let frac = (k as f64 + 0.5) / n as f64;
            let x = x0 + skew * (frac - 0.5) + bow * (4.0 * frac * (1.0 - frac) - 2.0 / 3.0);
            o.push(audio::carrier_level(x, rspec.pitch_um, wh, wt, wr) as f32);
        }
    }
    Some((out, audio::HIFI_LOST))
}

#[cfg(test)]
mod tests {
    use super::*;
    use ntsc_base::standard::System;

    /// Synthetic frame: H sync on every line, a horizontal ramp picture
    /// (plus a frame-dependent vertical bar, `k`).
    fn frame(std: &Standard, k: usize) -> Vec<f32> {
        let mut v = vec![0.0f32; std.samples_per_frame()];
        let sw = (std.hsync_w * std.fs) as usize;
        let (a, e) = ((std.active_start * std.fs) as usize, (std.active_end * std.fs) as usize);
        for line in v.chunks_exact_mut(std.spl) {
            line[std.lead..std.lead + sw].fill(std.v_sync);
            for (i, x) in line[std.lead + a..std.lead + e].iter_mut().enumerate() {
                let bar = (i / 40 + k) % 7 == 0;
                *x = std.v_black + (std.v_white - std.v_black) * if bar { 0.9 } else { i as f32 / (e - a) as f32 * 0.6 };
            }
        }
        v
    }

    /// Run `frames` frames through a VCR set by `set`; `old`: the old
    /// recording's frames (incomplete erase). Returns the output frames.
    fn run(set: &[(&str, f32)], frames: usize, old: bool) -> Vec<Vec<f32>> {
        run_k(set, frames, old, true)
    }

    fn run_k(set: &[(&str, f32)], frames: usize, old: bool, moving: bool) -> Vec<Vec<f32>> {
        run_frames(System::NtscM, set, frames, old, moving)
    }

    fn run_frames(sys: System, set: &[(&str, f32)], frames: usize, old: bool, moving: bool) -> Vec<Vec<f32>> {
        let std = Standard::new(sys);
        let mut v = Vcr::new(&std);
        v.p.set("lockup", 0.0);
        for &(k, x) in set {
            v.p.set(k, x);
        }
        let n = std.samples_per_frame() as u64;
        (0..frames)
            .map(|f| {
                let ctx = Ctx { std: &std, frame: f as u64, abs_start: f as u64 * n };
                let mut b = Block { video: frame(&std, if moving { f } else { 0 }), ..Block::new() };
                if old {
                    // the old programme: a different picture (inverted ramp)
                    let o: Vec<f32> = frame(&std, f + 3).iter().map(|&x| if x > std.v_black { std.v_black + std.v_white - x } else { x }).collect();
                    b.set_wire(wire::OLD_VIDEO, o);
                }
                v.process(&ctx, &mut b);
                b.video
            })
            .collect()
    }

    /// "Same as output standard" records in the record deck's own SECAM
    /// system: a ÷4 deck pair (France) records and plays ÷4 (colour), a
    /// standard deck pair MESECAM; a ÷4 tape on a MESECAM-only deck stays
    /// a mismatch (no colour, as real).
    #[test]
    fn same_as_output_follows_the_record_deck() {
        let std = Standard::new(System::SecamL);
        let mut v = Vcr::new(&std);
        let mut sys = |rec: f32, play: f32| {
            v.p.set("rec_deck", rec);
            v.p.set("play_deck", play);
            v.p.set("tape_colour", 0.0);
            v.ensure();
            (v.key.6, v.key.7)
        };
        assert_eq!(sys(7.0, 7.0), (TapeColour::Secam4, TapeColour::Secam4));
        assert_eq!(sys(0.0, 0.0), (TapeColour::Plain, TapeColour::Plain));
        assert_eq!(sys(7.0, 0.0), (TapeColour::Secam4, TapeColour::Plain));
        // NTSC: the deck's SECAM mode does not matter
        let n = Standard::new(System::NtscM);
        assert_eq!(TapeColour::from_choice(0, &n, true), TapeColour::Ntsc);
    }

    /// Erase left at 0: the old recording does not touch the output; above
    /// 0 it shows through.
    #[test]
    fn incomplete_erase_shows_the_old_recording() {
        let base = run(&[], 6, false);
        let clean = run(&[], 6, true);
        assert_eq!(base, clean, "erase 0: old input ignored");
        let worn = run(&[("erase", 1.0)], 6, true);
        let d: f64 = worn[5].iter().zip(&base[5]).map(|(a, b)| (a - b).abs() as f64).sum::<f64>() / base[5].len() as f64;
        assert!(d > 0.01, "old recording shows: {d}");
    }

    /// Tape snags change the picture while one is in progress and nothing
    /// outside them (the events are stateless in stream time).
    #[test]
    fn snags_disturb_only_during_events() {
        let std = Standard::new(System::NtscM);
        let nf = 75;
        let base = run(&[], nf, false);
        let sn = run(&[("snag_rate", 20.0), ("snag_depth", 1.0)], nf, false);
        let fr = std.frame_rate;
        let (mut quiet_same, mut busy_diff) = (0, 0);
        for f in 10..nf {
            // lag over this frame (sampled)
            let lag = (0..20).map(|k| mech::snag(mech::SNAG_SEED, (f as f64 + k as f64 / 20.0) / fr, 20.0, 1.0).1).fold(0.0f64, f64::max);
            let lag_prev = (0..20).map(|k| mech::snag(mech::SNAG_SEED, (f as f64 - 1.0 + k as f64 / 20.0) / fr, 20.0, 1.0).1).fold(0.0f64, f64::max);
            let same = sn[f] == base[f];
            if lag == 0.0 && lag_prev == 0.0 {
                assert!(same, "frame {f}: no snag, yet different");
                quiet_same += 1;
            } else if lag > 0.05 && !same {
                busy_diff += 1;
            }
        }
        assert!(quiet_same > 5 && busy_diff > 3, "quiet {quiet_same}, disturbed {busy_diff}");
    }

    /// (v0.8.126, owner: "All noise suppression off by default, let the user choose") A new VCR
    /// has the noise canceller and the line NR off (the chroma comb, the format's crosstalk
    /// canceller, on); generations go to 8.
    #[test]
    fn noise_suppression_starts_off() {
        let v = Vcr::new(&Standard::new(System::NtscM));
        assert!(v.p.on("comb") && !v.p.on("nc"));
        assert_eq!(NR_MODES[v.p.idx("nr_mode")], "Off (Edit switch)");
        let g = v.p.0.iter().find(|p| p.key == "generations").unwrap();
        assert!(matches!(g.kind, ntsc_base::stage::ParamKind::Int { min: 1, max: 8 }), "{:?}", g.kind);
    }

    /// (v0.8.126) Eight generations: the chain runs in eight strips (`STRIP_MIN_LINES`), its
    /// output whole, finite and still a video signal — the sync tip and the median level where
    /// the input's are, within the losses of eight dubs, once the eight AGCs have settled (24
    /// frames) —; the same settings give the same output.
    #[test]
    fn eight_generations_play() {
        // ((v0.8.126 critic) PAL too, with the heads' A/B skew at 0: the fifth deck's input comes
        // 4 decks' latency late, its line syncs across the AGC's line chunks — a fault that showed
        // only there)
        for (sys, skew) in [(System::NtscM, 0.35f32), (System::PalBG, 0.0)] {
            let std = Standard::new(sys);
            let set = [("generations", 8.0f32), ("dropouts", 0.0), ("skew", skew)];
            let o = run_frames(sys, &set, 24, false, false);
            let last = &o[23];
            assert_eq!(last.len(), std.samples_per_frame() as usize);
            assert!(last.iter().all(|x| x.is_finite()));
            let levels = |x: &[f32]| {
                let mut v = x.to_vec();
                v.sort_by(|a, b| a.partial_cmp(b).unwrap());
                (v[v.len() / 200], v[v.len() / 2])
            };
            let ((lo, mid), (ilo, imid)) = (levels(last), levels(&frame(&std, 0)));
            let span = std.v_white - std.v_sync;
            assert!((lo - ilo).abs() < 0.1 * span && (mid - imid).abs() < 0.1 * span, "{sys:?}: out sync {lo} median {mid}, in {ilo} {imid}");
            if sys == System::NtscM {
                assert_eq!(run_frames(sys, &set, 24, false, false)[23], o[23]);
            }
        }
        // the strips: as many as decks beyond 4 (NTSC 66 lines, PAL 79), 160 lines up to 4
        for (sys, g, n) in [(System::NtscM, 8, 8), (System::PalBG, 8, 8), (System::NtscM, 5, 5), (System::PalBG, 4, 4), (System::NtscM, 1, 4)] {
            let std = Standard::new(sys);
            assert_eq!(strips(std.samples_per_frame(), std.spl, g).len(), n, "{sys:?} {g} decks");
        }
    }

    /// Sharpness and noise reduction change the picture (sharpness 0 is the deck's own
    /// enhancement, not none: the base run is the deck's own, the NR off).
    #[test]
    fn picture_controls() {
        // a still picture: the noise is all that changes (v0.8.117: the time base held still and
        // the default dropouts off, as the defaults now move the picture a little every field)
        // ((v0.8.122) the line NR off for the base, set by hand for the NR run; (v0.8.126) off by
        // default now too)
        let still = [("noise", 15.0), ("jitter", 0.0), ("tb_flutter", 0.0), ("wow", 0.0), ("dropouts", 0.0), ("nr_mode", 1.0)];
        let with = |extra: &[(&'static str, f32)]| -> Vec<(&'static str, f32)> { still.iter().chain(extra).copied().collect() };
        let base = run_k(&with(&[]), 16, false, false);
        let sharp = run_k(&with(&[("sharp", 1.0)]), 16, false, false);
        let nr = run_k(&with(&[("nr_mode", 2.0), ("nr", 1.0), ("nr_thr", 0.07)]), 16, false, false);
        let std = Standard::new(System::NtscM);
        // frame-to-frame change of a static region (noise): smaller with NR
        let l = 120 * std.spl;
        let reg = l + std.spl / 2..l + std.spl / 2 + 200;
        let fd = |o: &Vec<Vec<f32>>| -> f64 {
            o[15][reg.clone()].iter().zip(&o[14][reg.clone()]).map(|(a, b)| ((a - b) as f64).powi(2)).sum::<f64>()
        };
        assert!(sharp[7] != base[7]);
        assert!(fd(&nr) < 0.7 * fd(&base), "nr {} base {}", fd(&nr), fd(&base));
        // (v0.8.121) the noise canceller takes noise off at the default level ((v0.8.126) off
        // by default, as all the noise suppression: turned on here, the default is the off run)
        let still0 = [("noise", 0.0f32), ("jitter", 0.0), ("tb_flutter", 0.0), ("wow", 0.0), ("dropouts", 0.0)];
        let nc_on = run_k(&still0.iter().copied().chain([("nc", 1.0)]).collect::<Vec<_>>(), 16, false, false);
        let nc_off = run_k(&still0, 16, false, false);
        assert!(fd(&nc_on) < 0.5 * fd(&nc_off), "noise canceller: on {} off {}", fd(&nc_on), fd(&nc_off));
    }

    /// (v0.8.119 critic) Levels survive a pass: a flat field (75 % of white) with sync, noise
    /// and the time base quiet: sync tip, blanking and the field within 1.5 % of the input's
    /// (FM recording is level-stable; decks are aligned to 1 V p-p), one generation and three.
    #[test]
    #[ignore]
    fn levels_survive_a_pass() {
        let std = Standard::new(System::NtscM);
        let quiet = [("noise", -10.0), ("jitter", 0.0), ("tb_flutter", 0.0), ("wow", 0.0), ("dropouts", 0.0), ("sharp", 0.5)];
        let meas = |v: &[f32]| -> (f32, f32, f32) {
            let (a, e) = ((std.active_start * std.fs) as usize, (std.active_end * std.fs) as usize);
            let sw = (std.hsync_w * std.fs) as usize;
            let (mut tip, mut bl, mut pic, mut n) = (0.0, 0.0, 0.0, 0.0);
            for line in v.chunks_exact(std.spl).skip(60).take(150) {
                let t = &line[std.lead + sw / 4..std.lead + 3 * sw / 4];
                tip += t.iter().sum::<f32>() / t.len() as f32;
                bl += line[std.lead + sw + 20..std.lead + a - 10].iter().sum::<f32>() / (a - sw - 30) as f32;
                let m = (a + e) / 2;
                pic += line[std.lead + m - 100..std.lead + m + 100].iter().sum::<f32>() / 200.0;
                n += 1.0;
            }
            (tip / n, bl / n, pic / n)
        };
        // `pulses`: copy-protection AGC pulses (pseudo-sync, then a
        // super-white pulse, 8 to a line) on lines 12-21 of each field
        let field = |std: &Standard, pulses: bool| -> Vec<f32> {
            let mut v = vec![0.0f32; std.samples_per_frame()];
            let sw = (std.hsync_w * std.fs) as usize;
            let (a, e) = ((std.active_start * std.fs) as usize, (std.active_end * std.fs) as usize);
            let (ps, pw) = ((2.3e-6 * std.fs) as usize, (2.7e-6 * std.fs) as usize);
            for (i, line) in v.chunks_exact_mut(std.spl).enumerate() {
                line[std.lead..std.lead + sw].fill(std.v_sync);
                if pulses && (12..22).contains(&(i % 263)) {
                    for k in 0..8 {
                        let o = std.lead + a + k * (ps + pw + 20);
                        line[o..o + ps].fill(std.v_sync);
                        line[o + ps..o + ps + pw].fill(1.1 * std.v_white);
                    }
                } else {
                    line[std.lead + a..std.lead + e].fill(std.v_black + 0.75 * (std.v_white - std.v_black));
                }
            }
            v
        };
        let inp = meas(&field(&std, false));
        // (generations; with AGC pulses)
        for (g, pulses) in [(1.0f32, false), (3.0, false), (1.0, true)] {
            let mut v = Vcr::new(&std);
            v.p.set("lockup", 0.0);
            for &(k, x) in quiet.iter() {
                v.p.set(k, x);
            }
            v.p.set("generations", g);
            let n = std.samples_per_frame() as u64;
            let mut out = Vec::new();
            for f in 0..40u64 {
                // (40 frames: each pass's AGC settles on the one before it)
                let ctx = Ctx { std: &std, frame: f, abs_start: f * n };
                let mut b = Block { video: field(&std, pulses), ..Block::new() };
                v.process(&ctx, &mut b);
                out = b.video;
            }
            // (the stage's output lags by its latency)
            let lat = v.latency();
            let o = meas(&out[lat.min(out.len())..]);
            eprintln!("gen {g}: in (tip {:.4}, blank {:.4}, field {:.4}) out ({:.4}, {:.4}, {:.4})", inp.0, inp.1, inp.2, o.0, o.1, o.2);
            let (ps_in, ps_out) = (inp.2 - inp.1, o.2 - o.1);
            let (sy_in, sy_out) = (inp.1 - inp.0, o.1 - o.0);
            if pulses {
                // the AGC reads the pulses as a far too strong signal:
                // the recording comes out dark
                eprintln!("AGC pulses: picture ×{:.3}", ps_out / ps_in);
                assert!(ps_out / ps_in < 0.6, "AGC pulses: picture ×{:.3}", ps_out / ps_in);
                continue;
            }
            assert!((ps_out / ps_in - 1.0).abs() < 0.015 && (sy_out / sy_in - 1.0).abs() < 0.015, "gen {g}: picture ×{:.4}, sync ×{:.4}", ps_out / ps_in, sy_out / sy_in);
        }
    }

    /// (v0.8.120) Luma response of each format, record + playback (NTSC,
    /// quiet tape): a multiburst on a mid-grey line, the output's chroma
    /// cancelled by averaging line pairs. Beta I and Video8 must come out
    /// at least as sharp as VHS SP at 2.5-3 MHz, S-VHS sharper still.
    /// `--ignored --nocapture` prints the table.
    #[test]
    #[ignore]
    fn format_luma_response() {
        let std = Standard::new(System::NtscM);
        let freqs = [1.0e6, 2.0e6, 2.5e6, 3.0e6, 3.5e6];
        let (a, e) = ((std.active_start * std.fs) as usize, (std.active_end * std.fs) as usize);
        let seg = (e - a) / freqs.len();
        let sw = (std.hsync_w * std.fs) as usize;
        let grey = std.v_black + 0.5 * (std.v_white - std.v_black);
        let amp = 0.2 * (std.v_white - std.v_black);
        let frame = || -> Vec<f32> {
            let mut v = vec![0.0f32; std.samples_per_frame()];
            let (b0, nb) = ((std.burst_start * std.fs) as usize, (std.burst_cycles / std.fsc * std.fs) as usize);
            for (li, line) in v.chunks_exact_mut(std.spl).enumerate() {
                line[std.lead..std.lead + sw].fill(std.v_sync);
                // colour burst (a colour signal: the deck's chroma path runs)
                for k in b0..b0 + nb {
                    let t = (li * std.spl + std.lead + k) as f64 / std.fs;
                    line[std.lead + k] = -std.burst_amp * (2.0 * std::f64::consts::PI * std.fsc * t).sin() as f32;
                }
                for (i, &f) in freqs.iter().enumerate() {
                    for k in 0..seg {
                        let t = k as f64 / std.fs;
                        let w = if k < 20 || k + 20 >= seg { 0.0 } else { 1.0 };
                        line[std.lead + a + i * seg + k] = grey + w * amp * (2.0 * std::f64::consts::PI * f * t).sin() as f32;
                    }
                }
            }
            v
        };
        // amplitude of each burst (line pairs averaged: the chroma cancels)
        let meas = |v: &[f32]| -> Vec<f64> {
            let mut out = vec![0.0; freqs.len()];
            let mut n = 0.0;
            let lines: Vec<&[f32]> = v.chunks_exact(std.spl).skip(60).take(140).collect();
            for p in lines.chunks_exact(2) {
                for (i, &f) in freqs.iter().enumerate() {
                    let (mut re, mut im) = (0.0f64, 0.0f64);
                    let (k0, k1) = (40, seg - 40);
                    for k in k0..k1 {
                        let x = 0.5 * (p[0][std.lead + a + i * seg + k] + p[1][std.lead + a + i * seg + k]) as f64;
                        let ph = 2.0 * std::f64::consts::PI * f * k as f64 / std.fs;
                        re += x * ph.cos();
                        im += x * ph.sin();
                    }
                    out[i] += 2.0 * (re * re + im * im).sqrt() / (k1 - k0) as f64;
                }
                n += 1.0;
            }
            out.iter().map(|x| x / n).collect()
        };
        let inp = meas(&frame());
        let quiet = [("noise", -10.0), ("jitter", 0.0), ("tb_flutter", 0.0), ("wow", 0.0), ("dropouts", 0.0), ("lockup", 0.0)];
        let mut res = Vec::new();
        for (fmt, name) in [(0.0f32, "VHS SP"), (1.0, "S-VHS"), (2.0, "Beta I"), (3.0, "U-matic"), (4.0, "Video8")] {
            let mut v = Vcr::new(&std);
            for &(k, x) in quiet.iter() {
                v.p.set(k, x);
            }
            v.p.set("format", fmt);
            if let Ok(extra) = std::env::var("VCR_RESP_SET") {
                for kv in extra.split(',') {
                    let mut it = kv.split('=');
                    if let (Some(k), Some(x)) = (it.next(), it.next().and_then(|x| x.parse().ok())) {
                        v.p.set(k, x);
                    }
                }
            }
            let n = std.samples_per_frame() as u64;
            let mut out = Vec::new();
            for f in 0..12u64 {
                let ctx = Ctx { std: &std, frame: f, abs_start: f * n };
                let mut b = Block { video: frame(), ..Block::new() };
                v.process(&ctx, &mut b);
                out = b.video;
            }
            let lat = v.latency();
            let o = meas(&out[lat.min(out.len())..]);
            let db: Vec<f64> = o.iter().zip(&inp).map(|(x, r)| 20.0 * (x / r).log10()).collect();
            eprintln!("{name:8} {}", db.iter().map(|d| format!("{d:6.1}")).collect::<Vec<_>>().join(" "));
            res.push(db);
        }
        eprintln!("(dB at 1, 2, 2.5, 3, 3.5 MHz)");
        // Beta I and Video8 at least as sharp as VHS SP at 2.5 and 3 MHz
        for i in [2, 3] {
            assert!(res[2][i] >= res[0][i] - 0.5 && res[4][i] >= res[0][i] - 0.5, "{} MHz: VHS {:.1}, Beta {:.1}, Video8 {:.1}", freqs[i] / 1e6, res[0][i], res[2][i], res[4][i]);
            assert!(res[1][i] > res[0][i] + 3.0, "{} MHz: S-VHS {:.1} vs VHS {:.1}", freqs[i] / 1e6, res[1][i], res[0][i]);
        }
    }

    /// Cost of the VCR alone, per frame and per section, and a hash of its
    /// output (optimisations must leave it unchanged). Run with
    /// `--ignored --nocapture`; `VCR_BENCH` = `ntsc` (default), `pal`,
    /// `svhs` (oversampled FM path) or `heavy` (old recording under the new
    /// one, dropouts, edits, sharpness / noise reduction).
    #[test]
    #[ignore]
    fn bench_vcr() {
        let which = std::env::var("VCR_BENCH").unwrap_or_else(|_| "ntsc".into());
        let sys = if which == "pal" { System::PalBG } else { System::NtscM };
        let std = Standard::new(sys);
        let mut v = Vcr::new(&std);
        v.p.set("lockup", 0.0);
        match which.as_str() {
            "svhs" => v.p.set("format", 1.0),
            "heavy" => {
                for (k, x) in [("erase", 0.5), ("dropouts", 3.0), ("edits", 1.0), ("sharp", 0.5), ("nr_mode", 2.0), ("noise", 6.0)] {
                    v.p.set(k, x);
                }
            }
            _ => {}
        }
        // (v0.8.125) any settings: VCR_BENCH_SET="key=value,key=value"; VCR_BENCH_AUDIO=1 feeds
        // a 1 kHz / 3 kHz pair to the sound (the face's "sound" settings then run)
        for kv in std::env::var("VCR_BENCH_SET").unwrap_or_default().split(',').filter(|s| !s.is_empty()) {
            if let Some((k, x)) = kv.split_once('=') {
                v.p.set(k.trim(), x.trim().parse().unwrap());
            }
        }
        let audio = std::env::var("VCR_BENCH_AUDIO").is_ok();
        let na = (ntsc_base::stage::AUDIO_RATE / std.frame_rate) as usize;
        let (mut t_max, mut t_sum) = (0.0f64, 0.0f64);
        let n = std.samples_per_frame() as u64;
        let (warm, frames) = (6u64, 36u64);
        let mut hash = 0xcbf2_9ce4_8422_2325u64;
        let mut t = std::time::Instant::now();
        for f in 0..warm + frames {
            if f == warm {
                ntsc_base::prof::reset();
                ntsc_base::prof::ON.store(true, std::sync::atomic::Ordering::Relaxed);
                t = std::time::Instant::now();
            }
            let ctx = Ctx { std: &std, frame: f, abs_start: f * n };
            let mut b = Block { video: frame(&std, f as usize), ..Block::new() };
            if which == "heavy" {
                let o: Vec<f32> = frame(&std, f as usize + 3).iter().map(|&x| if x > std.v_black { std.v_black + std.v_white - x } else { x }).collect();
                b.set_wire(wire::OLD_VIDEO, o);
            }
            if audio {
                let t0 = f as usize * na;
                let tone = |hz: f64| (0..na).map(|i| (0.25 * (2.0 * PI * hz * (t0 + i) as f64 / ntsc_base::stage::AUDIO_RATE).sin()) as f32).collect::<Vec<f32>>();
                b.audio = tone(1000.0);
                b.audio_r = tone(3000.0);
            }
            let tf = std::time::Instant::now();
            v.process(&ctx, &mut b);
            if f >= warm {
                let ms = tf.elapsed().as_secs_f64() * 1e3;
                t_max = t_max.max(ms);
                t_sum += ms;
            }
            for x in &b.video {
                hash = (hash ^ x.to_bits() as u64).wrapping_mul(0x100_0000_01b3);
            }
        }
        let ms = t.elapsed().as_secs_f64() * 1e3 / frames as f64;
        ntsc_base::prof::ON.store(false, std::sync::atomic::Ordering::Relaxed);
        ntsc_base::prof::report(frames as usize);
        eprintln!("vcr bench {which}: {ms:.2} ms/frame (frames: mean {:.2}, worst {t_max:.2}), output hash {hash:016x}", t_sum / frames as f64);
    }

    /// (v0.8.125) What a setting change costs the frame it lands in (owner: "audio lagging …
    /// actual lag and stuttering" while setting a deck up): each setting moved and back, the
    /// slowest of the two frames after each move; and a new deck / a reset to the other system
    /// (a standard switch). `VCR_BENCH_SET` as `bench_vcr`. Run with `--ignored --nocapture`.
    #[test]
    #[ignore]
    fn bench_vcr_changes() {
        let run = |sys: System| {
            let std = Standard::new(sys);
            let t = std::time::Instant::now();
            let mut v = Vcr::new(&std);
            let made = t.elapsed().as_secs_f64() * 1e3;
            for kv in std::env::var("VCR_BENCH_SET").unwrap_or_default().split(',').filter(|s| !s.is_empty()) {
                if let Some((k, x)) = kv.split_once('=') {
                    v.p.set(k.trim(), x.trim().parse().unwrap());
                }
            }
            let na = (ntsc_base::stage::AUDIO_RATE / std.frame_rate) as usize;
            let n = std.samples_per_frame() as u64;
            let mut f = 0u64;
            let mut step = |v: &mut Vcr| -> f64 {
                let ctx = Ctx { std: &std, frame: f, abs_start: f * n };
                let t0 = f as usize * na;
                let tone = |hz: f64| (0..na).map(|i| (0.25 * (2.0 * PI * hz * (t0 + i) as f64 / ntsc_base::stage::AUDIO_RATE).sin()) as f32).collect::<Vec<f32>>();
                let mut b = Block { video: frame(&std, f as usize), audio: tone(1000.0), audio_r: tone(3000.0), ..Block::new() };
                let tf = std::time::Instant::now();
                v.process(&ctx, &mut b);
                f += 1;
                tf.elapsed().as_secs_f64() * 1e3
            };
            let first = step(&mut v);
            let mut base = 0.0f64;
            for _ in 0..6 {
                base = base.max(step(&mut v));
            }
            eprintln!("{sys:?}: new {made:.1} ms, first frame {first:.1} ms, then at most {base:.1} ms a frame");
            let mut slow: Vec<(f64, String)> = Vec::new();
            for i in 0..v.p.0.len() {
                let p = v.p.0[i].clone();
                let to = match p.kind {
                    ntsc_base::stage::ParamKind::Float { min, max, .. } => if p.value > 0.5 * (min + max) { min } else { max },
                    ntsc_base::stage::ParamKind::Int { min, max } => if p.value > 0.5 * (min + max) as f32 { min as f32 } else { max as f32 },
                    ntsc_base::stage::ParamKind::Bool => if p.value >= 0.5 { 0.0 } else { 1.0 },
                    ntsc_base::stage::ParamKind::Choice(c) => ((p.value as usize + 1) % c.len()) as f32,
                };
                v.p.set(p.key, to);
                let a = step(&mut v).max(step(&mut v));
                v.p.set(p.key, p.value);
                let b = step(&mut v).max(step(&mut v));
                slow.push((a.max(b), format!("{} {} → {to} → back: {a:.1} / {b:.1} ms", p.key, p.value)));
            }
            slow.sort_by(|a, b| b.0.partial_cmp(&a.0).unwrap());
            for (_, s) in slow.iter().take(12) {
                eprintln!("  {s}");
            }
            let other = Standard::new(if sys == System::NtscM { System::PalBG } else { System::NtscM });
            let t = std::time::Instant::now();
            v.reset(&other);
            eprintln!("  reset to {:?}: {:.1} ms", other.system, t.elapsed().as_secs_f64() * 1e3);
        };
        run(System::NtscM);
        run(System::PalBG);
    }

    // ---- (v0.8.124) the decks' TV systems (DECISIONS 338)

    /// A colour frame of `std`: `frame`'s picture with a burst and a flat chroma (a constant
    /// phase against the subcarrier, continuous across the lines: NTSC's line-to-line
    /// inversion, PAL's 2-line one), on every line.
    fn colour_frame(std: &Standard, k: usize, abs0: u64) -> Vec<f32> {
        let mut v = frame(std, k);
        let (b0, bn) = ((std.burst_start * std.fs) as usize, (std.burst_cycles / std.fsc * std.fs) as usize);
        let (a, e) = ((std.active_start * std.fs) as usize, (std.active_end * std.fs) as usize);
        let w = 2.0 * PI * std.fsc / std.fs;
        for (l, line) in v.chunks_exact_mut(std.spl).enumerate() {
            let base = abs0 + (l * std.spl) as u64;
            for i in b0..b0 + bn {
                line[std.lead + i] += std.burst_amp * (w * (base + (std.lead + i) as u64) as f64 + PI).sin() as f32;
            }
            for i in a..e {
                line[std.lead + i] += 0.2 * (w * (base + (std.lead + i) as u64) as f64 + 1.0).sin() as f32;
            }
        }
        v
    }

    /// Run a VCR on a signal of `sys` (colour frames, the sound `tone_l` / `tone_r` Hz on L / R
    /// when given) for `frames` frames; the output frames, the sound (L, R), the face's
    /// live values after the last.
    #[allow(clippy::type_complexity)]
    fn run_sys(sys: System, set: &[(&str, f32)], frames: usize, tones: Option<(f64, f64)>) -> (Vec<Vec<f32>>, (Vec<f32>, Vec<f32>), Vec<f32>) {
        let std = Standard::new(sys);
        let mut v = Vcr::new(&std);
        v.p.set("lockup", 0.0);
        for &(k, x) in set {
            v.p.set(k, x);
        }
        let n = std.samples_per_frame() as u64;
        let na = (ntsc_base::stage::AUDIO_RATE / std.frame_rate) as usize;
        let (mut al, mut ar) = (Vec::new(), Vec::new());
        let mut live = Vec::new();
        let out = (0..frames)
            .map(|f| {
                let ctx = Ctx { std: &std, frame: f as u64, abs_start: f as u64 * n };
                let mut b = Block { video: colour_frame(&std, f, f as u64 * n), ..Block::new() };
                if let Some((fl, fr)) = tones {
                    let t0 = f * na;
                    let tone = |hz: f64| (0..na).map(|i| (0.25 * (2.0 * PI * hz * (t0 + i) as f64 / ntsc_base::stage::AUDIO_RATE).sin()) as f32).collect::<Vec<f32>>();
                    b.audio = tone(fl);
                    b.audio_r = tone(fr);
                }
                v.process(&ctx, &mut b);
                al.extend_from_slice(&b.audio);
                ar.extend_from_slice(&b.audio_r);
                if let Some(l) = v.readout() {
                    live = l;
                }
                b.video
            })
            .collect();
        (out, (al, ar), live)
    }

    /// The H sync's falling edges (sample positions, interpolated) in `x` (through a boxcar
    /// one subcarrier cycle long: the burst and the chroma do not cross the slicer).
    /// The slicer sits a third of the way from the sync tips to the blanking (the 1st and 30th
    /// percentiles): a TV's clamp takes the DC off a tape played on the wrong deck.
    fn sync_edges(std: &Standard, x: &[f32]) -> Vec<f64> {
        let k = (std.fs / std.fsc).round().max(1.0) as usize;
        let x: Vec<f32> = x.windows(k).map(|w| w.iter().sum::<f32>() / k as f32).collect();
        let mut srt = x.clone();
        srt.sort_by(|a, b| a.partial_cmp(b).unwrap());
        let (tip, blank) = (srt[srt.len() / 100], srt[srt.len() * 3 / 10]);
        // (a third of the way up: the picture's dark overshoots on a mismatched deck stay out)
        let thr = tip + 0.35 * (blank - tip);
        let mut e = Vec::new();
        let mut i = 1;
        while i < x.len() {
            if x[i] < thr && x[i - 1] >= thr {
                let t = (x[i - 1] - thr) / (x[i - 1] - x[i]);
                e.push((i - 1) as f64 + t as f64);
                // (past the pulse)
                i += (std.hsync_w * std.fs * 0.8) as usize;
            }
            i += 1;
        }
        e
    }

    /// The chroma left in the picture: the mean power at the subcarrier in the active lines
    /// (a quadrature detector against fsc over each line's middle).
    fn chroma_power(std: &Standard, x: &[f32], abs0: u64) -> f64 {
        let (a, e) = ((std.active_start * std.fs) as usize + 60, (std.active_end * std.fs) as usize - 60);
        let w = 2.0 * PI * std.fsc / std.fs;
        let mut p = 0.0;
        let mut k = 0;
        for (l, line) in x.chunks_exact(std.spl).enumerate().skip(30).step_by(7) {
            let (mut re, mut im) = (0.0f64, 0.0f64);
            for i in a..e {
                let t = (abs0 + (l * std.spl + std.lead + i) as u64) as f64;
                let v = line[(std.lead + i).min(std.spl - 1)] as f64;
                re += v * (w * t).cos();
                im += v * (w * t).sin();
            }
            p += (re * re + im * im) / ((e - a) * (e - a)) as f64;
            k += 1;
        }
        p / k.max(1) as f64
    }

    /// The decks' TV systems at their defaults change nothing (the same output, bit for bit,
    /// as with both set to the signal's own system), and a deck of another colour system
    /// loses the colour: an NTSC signal recorded on a PAL-M deck (same 525/60 timing, another
    /// colour system: the deck's chroma cannot lock — a black-and-white tape), or an NTSC tape
    /// played on a PAL-M deck (its killer).
    #[test]
    fn deck_systems_default_and_colour() {
        let quiet = [("jitter", 0.0), ("tb_flutter", 0.0), ("wow", 0.0), ("dropouts", 0.0), ("noise", -10.0)];
        let with = |extra: &[(&'static str, f32)]| -> Vec<(&'static str, f32)> { quiet.iter().copied().chain(extra.iter().copied()).collect() };
        let (base, _, _) = run_sys(System::NtscM, &with(&[]), 8, None);
        let (same, _, _) = run_sys(System::NtscM, &with(&[("rec_sys", 1.0), ("play_sys", 1.0)]), 8, None);
        assert_eq!(base, same, "NTSC decks on an NTSC signal: as the defaults");
        let std = Standard::new(System::NtscM);
        let n = std.samples_per_frame() as u64;
        let c = |o: &[Vec<f32>]| chroma_power(&std, &o[7], 7 * n);
        let (rec_m, _, _) = run_sys(System::NtscM, &with(&[("rec_sys", 4.0)]), 8, None);
        let (play_m, _, _) = run_sys(System::NtscM, &with(&[("play_sys", 4.0)]), 8, None);
        let (c0, c1, c2) = (c(&base), c(&rec_m), c(&play_m));
        eprintln!("chroma power: matched {c0:.3e}, PAL-M record deck {c1:.3e}, PAL-M playback deck {c2:.3e}");
        assert!(c0 > 1e-4, "the matched decks keep the colour: {c0}");
        assert!(c1 < 0.01 * c0 && c2 < 0.01 * c0, "{c1} {c2} vs {c0}");
    }

    /// A 625-line tape on a 525-line deck plays 1.2× fast: the lines come at 18 730 Hz (the
    /// PAL signal's 1136 samples a line become 948), the colour is gone, the linear track's
    /// 1 kHz is 1.2 kHz, the Hi-Fi's left channel (1.4 MHz × 1.2 = 1.68 MHz) comes out of the
    /// deck's right (1.7 MHz), its left is muted; the other way (0.83×), NTSC's right (1.7 ×
    /// 0.83 = 1.42 MHz) in PAL's left. The picture jumps whole frames back (forward) every
    /// few seconds.
    #[test]
    fn a_tape_on_a_deck_of_the_other_field_rate() {
        let quiet = [("jitter", 0.0), ("tb_flutter", 0.0), ("wow", 0.0), ("dropouts", 0.0), ("noise", -10.0), ("audio_wf", 0.0)];
        let with = |extra: &[(&'static str, f32)]| -> Vec<(&'static str, f32)> { quiet.iter().copied().chain(extra.iter().copied()).collect() };
        // the peak of a tone's spectrum near `hz` (Hz), over the last second
        let peak = |x: &[f32], lo: f64, hi: f64| -> (f64, f64) {
            let fs = ntsc_base::stage::AUDIO_RATE;
            let m = (fs as usize).min(x.len());
            let seg = &x[x.len() - m..];
            let mut best = (0.0, 0.0);
            let mut f = lo;
            while f <= hi {
                let (mut re, mut im) = (0.0f64, 0.0f64);
                for (i, &v) in seg.iter().enumerate() {
                    let ph = 2.0 * PI * f * i as f64 / fs;
                    re += v as f64 * ph.cos();
                    im += v as f64 * ph.sin();
                }
                let a = 2.0 * (re * re + im * im).sqrt() / m as f64;
                if a > best.1 {
                    best = (f, a);
                }
                f += 2.0;
            }
            best
        };
        let rms = |x: &[f32]| -> f64 {
            let m = (ntsc_base::stage::AUDIO_RATE as usize).min(x.len());
            (x[x.len() - m..].iter().map(|&v| v as f64 * v as f64).sum::<f64>() / m as f64).sqrt()
        };
        for (sig, play, r) in [(System::PalBG, 1.0f32, (60.0 / 1.001) / 50.0), (System::NtscM, 2.0, 50.0 / (60.0 / 1.001))] {
            let std = Standard::new(sig);
            // the picture: the lines' spacing, no colour; the linear track
            let (out, (al, _), _) = run_sys(sig, &with(&[("play_sys", play), ("audio", 0.0)]), 60, Some((1000.0, 1000.0)));
            let e = sync_edges(&std, &out[59]);
            let mut d: Vec<f64> = e.windows(2).map(|w| w[1] - w[0]).filter(|&d| d > 0.5 * std.spl as f64 / r && d < 1.5 * std.spl as f64 / r).collect();
            d.sort_by(|a, b| a.partial_cmp(b).unwrap());
            let line = d[d.len() / 2];
            eprintln!("{sig:?} tape on the other deck (r {r:.4}): a line {line:.1} samples (want {:.1})", std.spl as f64 / r);
            assert!((line - std.spl as f64 / r).abs() < 1.0, "{line}");
            let (f, a) = peak(&al, 600.0, 1600.0);
            eprintln!("  linear 1 kHz → {f:.0} Hz ({a:.3})");
            assert!((f - 1000.0 * r).abs() < 12.0, "{f}");
            // the Hi-Fi: L 1 kHz, R 3 kHz in
            let (_, (hl, hr), _) = run_sys(sig, &with(&[("play_sys", play), ("audio", 2.0)]), 60, Some((1000.0, 3000.0)));
            let (silent, heard, want) = if r > 1.0 { (&hl, &hr, 1000.0 * r) } else { (&hr, &hl, 3000.0 * r) };
            let (f, a) = peak(heard, want - 300.0, want + 300.0);
            eprintln!("  Hi-Fi: heard {f:.0} Hz ({a:.3}), the other channel rms {:.2e}", rms(silent));
            assert!((f - want).abs() < 30.0 && a > 0.05, "{f} {a}");
            assert!(rms(silent) < 1e-3, "{}", rms(silent));
        }
        // the colour, against the same tape on its own deck
        let std = Standard::new(System::PalBG);
        let n = std.samples_per_frame() as u64;
        let (own, _, _) = run_sys(System::PalBG, &with(&[]), 30, None);
        let (other, _, _) = run_sys(System::PalBG, &with(&[("play_sys", 1.0)]), 30, None);
        let c0 = chroma_power(&std, &own[29], 29 * n);
        // (the chroma would come off at fsc × 1.2: none there either)
        let c1 = chroma_power(&std, &other[29], 29 * n);
        eprintln!("PAL chroma: own deck {c0:.3e}, NTSC deck {c1:.3e}");
        assert!(c0 > 1e-4 && c1 < 0.01 * c0, "{c0} {c1}");
    }

    /// An NTSC signal recorded on a PAL deck (and played on it): the drum cannot lock to the
    /// 60-field sync and writes 50 tracks a second, each 629 half-lines of the signal — the head
    /// switch (made visible with a 3 µs head A/B skew) comes every 314.5 lines, not 262.5, so it
    /// runs through the picture; the control track's marks are at the signal's frame rate, the
    /// capstan cannot lock (the face's servo light stays off); no colour.
    #[test]
    fn a_signal_on_a_record_deck_of_the_other_field_rate() {
        let set = [("jitter", 0.0), ("tb_flutter", 0.0), ("wow", 0.0), ("dropouts", 0.0), ("noise", -10.0), ("skew", 3.0), ("switch", 0.0), ("flag", 0.0)];
        let std = Standard::new(System::NtscM);
        let steps = |out: &[Vec<f32>]| -> Vec<f64> {
            // per line the sync edge's offset from the line grid; a head switch steps it by the
            // skew (3 µs ≈ 43 samples)
            let x: Vec<f32> = out[20..24].concat();
            let e = sync_edges(&std, &x);
            let spl = std.spl as f64;
            let mut at = Vec::new();
            for w in e.windows(2) {
                let d = w[1] - w[0] - spl;
                if d.abs() > 20.0 && d.abs() < 0.5 * spl {
                    at.push(w[1] / spl);
                }
            }
            at
        };
        let (own, _, live_own) = run_sys(System::NtscM, &set, 24, None);
        let (pal, _, live_pal) = run_sys(System::NtscM, &[&set[..], &[("rec_sys", 2.0)]].concat(), 24, None);
        let gaps = |a: &[f64]| -> Vec<f64> { a.windows(2).map(|w| w[1] - w[0]).collect() };
        let (g0, g1) = (gaps(&steps(&own)), gaps(&steps(&pal)));
        eprintln!("head switches every (lines): own deck {g0:?}, PAL deck {g1:?}");
        // (every gap a whole number of tracks — the half-line falls on alternate lines, so
        // ±0.55 — and most of them one: a step lost at a frame's seam)
        let tracks = |g: &[f64], t: f64| g.iter().all(|&x| ((x / t).round() - x / t).abs() * t < 1.5 && x > 0.5 * t) && g.iter().filter(|&&x| (x - t).abs() < 1.5).count() >= 3;
        assert!(tracks(&g0, 262.5), "{g0:?}");
        assert!(tracks(&g1, 314.5), "{g1:?}");
        assert_eq!(live_own[live::LOCKED], 1.0);
        assert_eq!(live_pal[live::LOCKED], 0.0, "the capstan cannot lock to the control track");
        let n = std.samples_per_frame() as u64;
        let (c0, c1) = (chroma_power(&std, &own[23], 23 * n), chroma_power(&std, &pal[23], 23 * n));
        assert!(c0 > 1e-4 && c1 < 0.01 * c0, "{c0} {c1}");
    }

    /// (v0.8.131) A frame with the line table's syncs (vertical included) and a ramp picture.
    fn vframe(std: &Standard) -> Vec<f32> {
        let mut v = vec![0.0f32; std.samples_per_frame()];
        let tab = std.line_table(0);
        let w = |p: ntsc_base::standard::Pulse| match p {
            ntsc_base::standard::Pulse::HSync => std.hsync_w,
            ntsc_base::standard::Pulse::Eq => std.eq_w,
            ntsc_base::standard::Pulse::Broad => std.broad_w,
            ntsc_base::standard::Pulse::None => 0.0,
        };
        let half = std.spl / 2;
        let (a, e) = ((std.active_start * std.fs) as usize + std.lead, (std.active_end * std.fs) as usize + std.lead);
        for (line, li) in v.chunks_exact_mut(std.spl).zip(&tab) {
            for (h, p) in [(0usize, li.first), (half, li.second)] {
                let n = (w(p) * std.fs) as usize;
                line[h + std.lead..h + std.lead + n].fill(std.v_sync);
            }
            if li.video.is_some() {
                for (i, x) in line[a..e].iter_mut().enumerate() {
                    *x = std.v_black + (std.v_white - std.v_black) * 0.6 * i as f32 / (e - a) as f32;
                }
            }
        }
        v
    }

    /// (v0.8.131) Ext sync: the playback drum locks so that the deck's vertical sync comes where
    /// the external sync's does (here 100 lines after the house raster's), after a lock-up;
    /// without it, where the recording's comes (the deck's latency, in whole lines, after it).
    #[test]
    fn ext_sync_locks_the_playback() {
        let std = Standard::new(System::NtscM);
        let n = std.samples_per_frame();
        let quiet = [("jitter", 0.0f32), ("tb_flutter", 0.0), ("wow", 0.0), ("dropouts", 0.0), ("noise", -10.0)];
        let input0 = vframe(&std);
        let mut ext = input0.clone();
        ext.rotate_right(100 * std.spl);
        // each frame's picture a level of its own: which input frame comes out, so the content's
        // delay (the deck must not hold an extra frame after locking: the sound would lead)
        let lvl = |f: u64| std.v_black + 0.1 + 0.05 * (f % 8) as f32;
        let input = |f: u64| -> Vec<f32> {
            let mut x = input0.clone();
            let (a, e) = ((std.active_start * std.fs) as usize + std.lead + 30, (std.active_end * std.fs) as usize + std.lead - 30);
            for (l, li) in std.line_table(0).iter().enumerate() {
                if li.video.is_some() {
                    x[l * std.spl + a..l * std.spl + e].fill(lvl(f));
                }
            }
            x
        };
        for with in [false, true] {
            let mut v = Vcr::new(&std);
            v.p.set("lockup", 0.0);
            for &(k, x) in &quiet {
                v.p.set(k, x);
            }
            let mut off = None;
            let mut last = Vec::new();
            for f in 0..150u64 {
                let ctx = Ctx { std: &std, frame: f, abs_start: f * n as u64 };
                let mut b = Block { video: input(f), ..Block::new() };
                if with {
                    b.set_wire(wire::EXT_SYNC, ext.clone());
                }
                v.process(&ctx, &mut b);
                // (as the device module pads it to whole lines)
                let pad = (std.spl - v.latency() % std.spl) % std.spl;
                let mut out = b.video.clone();
                out.rotate_right(pad);
                off = ycconv::line_offset(&std, &out, std.v_sync);
                last = out;
            }
            let natural = v.latency().div_ceil(std.spl) % std.lines;
            assert_eq!(off, Some(if with { 100 } else { natural }), "ext sync {with}");
            // the output line showing input line 100: its level names the input frame
            let o = off.unwrap();
            let j = (o + 100) % std.lines;
            let k0 = (std.active_start * std.fs) as usize + std.lead + 300;
            let y = last[j * std.spl + k0];
            let fi = (0..150u64).filter(|&f| (lvl(f) - y).abs() < 0.02).max_by_key(|&f| f).expect("a frame's level") as i64;
            // (raster line j of block 149 is absolute line 149·lines + j; it shows line 100 of an
            // input frame ≡ fi mod 8: the delay within 8 frames)
            let a_abs = 149 * std.lines as i64 + j as i64;
            let d = (a_abs - 100 - fi.rem_euclid(8) * std.lines as i64).rem_euclid(8 * std.lines as i64);
            assert_eq!(d, if with { 100 } else { natural as i64 }, "ext sync {with}: the content {d} lines late");
        }
    }

    /// (v0.8.131) The RF dropout pulse marks where the deck's dropouts spoil the picture (its
    /// own compensator off: they show), on the output's timing.
    #[test]
    fn dropout_pulse_marks_the_dropouts() {
        let std = Standard::new(System::NtscM);
        let n = std.samples_per_frame();
        let mut v = Vcr::new(&std);
        v.p.set("lockup", 0.0);
        for (k, x) in [("jitter", 0.0f32), ("tb_flutter", 0.0), ("wow", 0.0), ("dropouts", 40.0), ("doc", 0.0), ("noise", -10.0)] {
            v.p.set(k, x);
        }
        v.set_outputs_used(&[true, false, false, false, false, false, false, false, false, true]);
        let input = vframe(&std);
        let (mut on_bad, mut on, mut off_bad, mut off) = (0usize, 0usize, 0usize, 0usize);
        let (a, e) = ((std.active_start * std.fs) as usize + std.lead + 20, (std.active_end * std.fs) as usize + std.lead - 20);
        for f in 0..20u64 {
            let ctx = Ctx { std: &std, frame: f, abs_start: f * n as u64 };
            let mut b = Block { video: input.clone(), ..Block::new() };
            v.process(&ctx, &mut b);
            if f < 4 {
                continue;
            }
            let d = b.wire(wire::DROPOUT).expect("pulse").to_vec();
            let x = &b.video;
            for l in 40..240 {
                for k in a..e {
                    let i = l * std.spl + k;
                    // the picture is the same on every line: a dropout differs from the line above
                    let bad = (x[i] - x[i - std.spl]).abs() > 0.08;
                    if d[i] > 0.5 {
                        on += 1;
                        on_bad += bad as usize;
                    } else {
                        off += 1;
                        off_bad += bad as usize;
                    }
                }
            }
        }
        assert!(on > 200, "pulse samples {on}");
        let (p_on, p_off) = (on_bad as f64 / on as f64, off_bad as f64 / off as f64);
        assert!(p_on > 0.15 && p_on > 20.0 * p_off, "spoilt under the pulse {p_on:.2}, elsewhere {p_off:.3}");
    }
}
