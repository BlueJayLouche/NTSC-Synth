//! Vision mixer / switcher + keyer working directly on **composite** waveforms.
//!
//! ## What is modelled
//! An analog composite vision mixer (one M/E bank) with two inputs, `video` = source A and
//! `b_video` = source B, both timed to the station's reference. Everything happens on the
//! sampled voltages, like the real crosspoints, faders, wipe generator and keyers did.
//!
//! ### The mixer's reference (v0.8.133)
//! In the studio mode (`sync_mode`) the output's sync, blanking and burst are the mixer's own:
//! the station sync pulse generator's black burst at the standard's nominal timing and
//! subcarrier phase (the encoder's sync templates and burst), into which both inputs' pictures
//! are gated — the inputs are timed to the mixer, whose reference is the station's, not one of
//! its sources (GVG's system-timing practice: every source genlocked and timed to the
//! switcher's reference input). A mistimed, jittering or burstless A shows as such — its picture
//! moved against the blanking, its colour decoded against the mixer's burst — and no longer
//! takes B's programme with it. (Before v0.8.133 A was the reference: its sync, blanking and
//! burst went out, its burst the keys' and the border's colour reference, its timing the
//! picture's.) The keys and the border work on the reference's subcarrier and PAL V-switch.
//! SECAM: the mixer's sync and blanking; the back porch's rest carrier — the receiver's Db / Dr
//! line ident — comes in with the picture of the source on air at the line's start (gated from
//! just before `burst_start`, as the time-base corrector passes it). *A (bypass)* stays a true
//! bypass: A untouched, its own sync and all.
//!
//! ### Colour framing (`cframe`, v0.8.133)
//! Each input's bursts are measured against the reference (the frame's mean phase; PAL: the
//! V-switch of every line from the ±45° swing). *Colour frame (genlock)* (the default): the
//! colour-frame sequence is put right — NTSC's 180° from one frame to the next, PAL's quarter
//! turns and its V-switch —, what the source's genlock does when it locks to the reference's
//! colour frame; a residual SC phase error stays on the picture (it is trimmed at the source,
//! e.g. a TBC's *SC phase*). *Auto SC match* (the old default, "Genlock colour framing" before
//! v0.8.133): the chroma turned exactly onto the reference — it hid every source's SC phase
//! trim and let a VCR without a TBC mix with true colours, which no real mixer can. *Off*: as
//! they come. A turn under 0.1° is none (no chroma pass for a TBC's 0.004°).
//!
//! ### Source B's timing (`b_timing`)
//! * **Genlocked** — B is synchronous with the reference. `h_phase` = its static horizontal
//!   timing error (B arrives early or late by that many µs): read from this frame (an early B
//!   wraps within the frame, a late one reaches into the frame before) — no frame of delay, no
//!   black frame when it starts (v0.8.133; before, an early B came out a frame late and the
//!   first frame black).
//! * **Unlocked** — B runs on its own time base: delayed by `d(t) = h_phase + v_phase·H +
//!   drift·t` by fractional-delay (Catmull-Rom) resampling from a 3-frame ring. `drift` is the
//!   field-slip rate (Hz: B's field rate differs from the reference's by that much): B's picture
//!   rolls and slides; its whole time base is warped, so its subcarrier is off by
//!   `drift / field_rate · fsc` too and its colours beat against the reference (no colour
//!   framing). (Default 0.003 Hz: ~50 ppm, a free-running consumer-grade source, colour still
//!   held by a receiver; ±1 Hz: strong skew and rainbow chroma.)
//! * **Line-locked only** — a genlock that locks H but not V: B's lines aligned, its picture
//!   held `v_phase` lines off (fixed: its line rate locked, its field rate is the reference's;
//!   before v0.8.133 it slipped at `drift`). The SC is locked too, so the colour framing applies.
//!   An early B by more than half a line comes from the frame before (a frame of delay, its
//!   subcarrier continuous).
//! * `sc_err` — a residual SC phase error of B (degrees): B's chroma is demodulated against the
//!   reference, turned and remodulated (`B' = B − C + C·e^{jφ}` on the band-pass chroma), so mixes
//!   and wipes show the hue shift (NTSC) or the desaturation / Hanover bars after a PAL delay-line
//!   decoder that a mistimed source causes.
//!
//! ### Sync handling (`sync_mode`)
//! * **Studio mixer** (default): the reference's sync, blanking and burst (above); the
//!   transitions, keys and wipes act inside the active picture (soft-edged blanking gate). With
//!   an *unlocked* B, B's own sync pulses / burst / vertical interval land inside the active
//!   picture and pass as picture: the receiver's sync separator sees extra sync tips and broad
//!   pulses → tearing / rolling (physically expected). The *data* of the vertical-interval lines
//!   (captions, teletext, VITS, VITC, WSS — between the burst and the front porch of the
//!   H-sync-only lines) is set by `vbi_mode`: **Programme source** (default) passes the lines of
//!   the source on air, switched with the programme bus (B once a cut is taken or a mix / wipe
//!   has completed; A under a key, the background) — what a master-control or VI-pass switcher
//!   does; **Blanked** leaves the reference's blanking (black burst carries no data), the usual
//!   vision-mixer practice ("VBI information will not normally pass through a vision mixer").
//! * **Composite pass-through** (routing switcher, simple fader): the whole waveform is
//!   switched / mixed, the inputs' own sync and burst included. Mixing two non-synchronous sync
//!   trains corrupts sync (half-amplitude double syncs).
//!
//! ### Transitions (`mode`, `tbar`, `auto`, `dur`, `cut_type`)
//! * A / B: direct selection. Cut: B when the T position ≥ ½; a take cuts at once (v0.8.133;
//!   before, half the auto time later).
//! * Mix (dissolve): `A + T·(B−A)`. Additive mix: `gA·A + gB·B` above black with
//!   `gA = min(1, 2(1−T))`, `gB = min(1, 2T)`, then the white clipper (~110 %). NAM: per sample
//!   the source with the higher (gain-scaled) luminance, with a tiny soft crossover.
//! * The **bus flip** (v0.8.133): a mix, wipe or the like at its ends is the bus itself — at
//!   T = 0 A, at T = 1 B whole (whatever the pattern's modifiers left on screen); a key at T = 0
//!   is off.
//! * Wipe: the wipe generator's waveform W (see below) against the T level, with `soft` edge
//!   and a coloured `border` made as composite (luma + chroma on the reference's subcarrier);
//!   the key signal band-limited (a 5-tap filter: the analog key processor's bandwidth — a
//!   hard edge without aliased stairs). `reverse` is its direction (v0.8.133, GV 1200's
//!   Normal / Reverse and Flip Flop): one way — the incoming source enters the same way
//!   whichever way the T-bar travels (the direction taken when T leaves an end) —, reversed,
//!   or flip-flop (the pattern runs back as T returns: before v0.8.133 always).
//! * Luma key: `key = clip((Y' − clip)·gain)` on B's luminance (chroma removed), `Y'` = Y or,
//!   with *Invert key*, 1 − Y (v0.8.133: the clip is the key's threshold, the key source
//!   inverted; before, the clip was the half-way point and the key inverted after it); B over
//!   A, T fades the key on air.
//! * Chroma key: B's chroma demodulated against the reference (complex demod + LPF), projected
//!   on the key-hue axis; acceptance-angle key `K = X − |Y|·cot(α/2)`, then clip and gain.
//!   Matching hue is keyed out (A shows through). A wrong SC phase of B shifts the measured hue.
//! * The key mask (v0.8.133): a box that stops the key inside or outside it, or forces the
//!   foreground on inside or outside it (GV 1200's box and force masks).
//! * The take (`auto`, every toggle a press): starts an auto transition from the end T is at to
//!   the other over `dur` seconds, or from part way on the way it was going; a press while it
//!   runs holds it, the next goes on (v0.8.133). After a take the lever is *detached*: it takes
//!   over again once it meets the T position (GVG's lever arm; before, the first move jumped T
//!   to the lever).
//! * `cut_type` = **vertical-interval switch**: discrete changes (cuts, effects, the wipe's
//!   direction) happen at SMPTE RP 168's switching point (525: line 10, 625: line 6, 30 µs in),
//!   where synchronous sources are identical; a continuous T move is taken per field (field 1
//!   half way, field 2 the new position) (v0.8.133; before, all at the frame's first line).
//!   **Hot cut**: discrete changes happen at a random sample of the frame (the moment the button
//!   is pressed): split line, crosspoint switching transient and — with pass-through or a
//!   mistimed / unlocked B — a broken line / sync phase jump the receiver must recover from;
//!   continuous T moves along the frame (analog control voltage).
//!
//! ### The wipe generator (v0.8.133)
//! Eleven patterns on the modifiers of the period's pattern generators (GV 1200: "position,
//! aspect, rotation, and modulation", "H and V multiples"): the pattern on one tile of the
//! picture (`mult_h` × `mult_v` tiles), its centre in the tile (the positioner), turned and
//! stretched. Its size follows T alone: the centred shapes on a fixed scale (the unturned shape
//! at aspect 1 reaches the tile's corners at T = 1: moved or turned, a corner may stay A until
//! the bus flips at the end, as on the hardware), the straight edges and the corner across the
//! tile's extremes; the circle on the analog generator's parabola law (W ∝ r², the sum of the H
//! and V parabolas: its radius grows as √T, its soft edge narrows outward). The modulation
//! (wavy edges) is fixed on the screen: the H ramp moved by a sine down the picture, the V
//! ramp by one across it (`mod_amp` of the picture height, `mod_freq` waves a picture height).
//!
//! ### SECAM
//! SECAM chroma is FM: adding two FM subcarriers is not a mix (it beats). Cut, wipe and NAM
//! (all *switches*) work on the full composite (soft edges briefly sum the carriers, as real
//! hardware did). Mix and additive mix are done on **luma only** (low-passed), the chroma
//! switched from the dominant source at T = ½; the luma key fades and softens the luma alone,
//! the chroma switched where `T·key` ≥ ½ (v0.8.133). Chroma key is unavailable (passes A).
//! SC phase / colour framing do not apply.
//!
//! ## Performance
//! All per-sample loops are contiguous f32, parallel over lines (rayon). The reference is two
//! half-line templates and a burst per line. Chroma demodulation (only when a feature needs it)
//! uses per-line carrier tables (no per-sample trig). The wipe generator reads per-frame tables
//! of the tile positions and the modulation across the line; its loops are per pattern, with
//! and without modulation.

use ntsc_base::dsp::{carrier_tables, fir_sym, lowpass, rc_step, Rng};
use ntsc_base::stage::{wire, Block, Ctx, Param, ParamSet, Stage};
use ntsc_base::standard::{ColorSystem, Gate, Pulse, Scan, Standard};
use rayon::prelude::*;
use std::f64::consts::PI;

const MODES: &[&str] = &[
    "A (bypass)",
    "B",
    "Cut (T ≥ ½ -> B)",
    "Mix / dissolve",
    "Additive mix",
    "Non-additive mix (NAM)",
    "Wipe",
    "Luma key (B over A)",
    "Chroma key (B over A)",
];

/// (v0.8.133) The wipe patterns: the first five as before (the circle now on the parabola law),
/// then the shapes of the analog switchers' pattern sets (diamond, the two barn doors, cross,
/// corner, clock).
pub const PATTERNS: &[&str] = &[
    "Horizontal",
    "Vertical",
    "Box",
    "Circle",
    "Diagonal",
    "Diamond",
    "Barn door (vertical edges)",
    "Barn door (horizontal edges)",
    "Cross",
    "Corner (from top left)",
    "Clock (from 12 o'clock)",
];

/// (v0.8.133) The key mask: a box that stops the key inside it, or outside it (the key held to
/// the box), or forces the foreground on inside or outside it (GV 1200's force mask and its
/// invert: a chroma key's hole where the foreground has the key colour).
pub const MASKS: &[&str] = &["Off", "Inhibit inside the box", "Inhibit outside the box", "Force inside the box", "Force outside the box"];

/// (v0.8.133) A wipe's direction (GV 1200: Normal / Reverse, Flip Flop an option of its own;
/// WJ-MX50 "ONE-WAY"): one way — the incoming source enters the same way whichever way the
/// T-bar travels —, reversed, or flip-flop (the pattern runs back as T returns: before v0.8.133
/// always), plain or reversed.
pub const DIRECTIONS: &[&str] = &["Normal (one way)", "Reverse (one way)", "Flip-flop", "Flip-flop, reversed"];

/// (v0.8.133) How the inputs are brought onto the reference's subcarrier: as they come, the old
/// "Auto SC match" (each input's burst measured and its chroma turned onto the reference: the
/// engineer's SC phase trim made automatic), or the genlock's colour framing alone (the
/// colour-frame sequence put right — NTSC's 180° frame to frame, PAL's quarter turns and
/// V-switch —, a residual SC phase error left as it is: trimmed at the source).
pub const CFRAMES: &[&str] = &["Off (as they come)", "Auto SC match", "Colour frame (genlock)"];

/// (v0.8.133) Live values (`Stage::readout`), for the face's choice text and the Module tab.
pub mod live {
    /// On air: 0 A, 1 B, 2 both (a mix, wipe, effect or key between them).
    pub const ON_AIR: usize = 0;
    /// The T position in effect (0…1).
    pub const T: usize = 1;
    /// The take: 0 idle, 1 an auto transition running, 2 held part way.
    pub const AUTO: usize = 2;
    /// A's burst against the reference (°, the frame's mean); NaN: none found (black and white)
    /// or SECAM.
    pub const A_SC: usize = 3;
    /// B's burst against the reference where it reaches the output (°); NaN: not measured (no
    /// bursts, B free-running, SECAM).
    pub const B_SC: usize = 4;
    /// The turn the colour framing gives A's chroma (°); NaN: none.
    pub const A_TURN: usize = 5;
    /// The turn the colour framing and the SC phase error give B's chroma (°); NaN: none.
    pub const B_TURN: usize = 6;
    /// B's timing against the reference (lines, signed: late +, early −; within half a frame);
    /// NaN: B taken as it comes.
    pub const B_SHIFT: usize = 7;
    /// The share of the picture where the key puts B through (%); NaN outside the keys.
    pub const KEY: usize = 8;
    /// PAL: A's V-switch against the reference's: 1 opposite, 0 the same; NaN not measured.
    pub const A_VFLIP: usize = 9;
    /// PAL: B's V-switch against the reference's where it reaches the output.
    pub const B_VFLIP: usize = 10;
    /// 1 with a picture on B's jack, 0 without (A passes).
    pub const B_IN: usize = 11;
    /// The effect in use this frame (the `mode` index, a cable's modulation taken).
    pub const MODE: usize = 12;
    /// 1 while the lever moves T, 0 detached after a take (it takes over once it meets T).
    pub const LEVER: usize = 13;
    /// B's luma over its picture (% of black … white): 1 % and 99 % of its samples (the keys).
    pub const B_LO: usize = 14;
    pub const B_HI: usize = 15;
    /// B's strongest hue (vectorscope °, the chroma key); NaN: no chroma.
    pub const B_HUE: usize = 16;
    pub const LEN: usize = 17;
}

#[derive(Clone, Copy, PartialEq, Debug)]
enum Kind {
    Cut,
    Mix,
    Add,
    Nam,
    Wipe,
    LKey,
    CKey,
}

/// Effective mixer state for one frame (or part of it).
#[derive(Clone, Copy, PartialEq, Debug)]
struct Xs {
    kind: Kind,
    t: f32,
    /// (v0.8.133) The wipe runs reversed (1 − W): its direction on this travel.
    rev: bool,
}

impl Xs {
    fn cut(t: f32) -> Self {
        Xs { kind: Kind::Cut, t, rev: false }
    }
    fn is_a(&self) -> bool {
        self.kind == Kind::Cut && self.t < 0.5
    }
    fn is_b(&self) -> bool {
        self.kind == Kind::Cut && self.t >= 0.5
    }
    /// (v0.8.133) The bus flip: a mix, wipe or the like at its ends is the bus itself (T = 0 A,
    /// T = 1 B whole), a key at T = 0 off.
    fn flipped(self) -> Self {
        match self.kind {
            Kind::Mix | Kind::Add | Kind::Nam | Kind::Wipe if self.t <= 0.0 => Xs::cut(0.0),
            Kind::Mix | Kind::Add | Kind::Nam | Kind::Wipe if self.t >= 1.0 => Xs::cut(1.0),
            Kind::LKey | Kind::CKey if self.t <= 0.0 => Xs::cut(0.0),
            k => Xs { rev: self.rev && k == Kind::Wipe, ..self },
        }
    }
    /// The programme bus (the vertical interval's data): B after a cut or a completed mix /
    /// wipe; under a key the background (A).
    fn b_air(&self) -> bool {
        match self.kind {
            Kind::Cut => self.t >= 0.5,
            Kind::LKey | Kind::CKey => false,
            _ => self.t >= 1.0 - 1e-6,
        }
    }
}

/// (v0.8.133) The wipe generator's geometry for a frame: the pattern on one tile of the picture
/// (`mult_h` × `mult_v` tiles: each tile its own copy), its centre in the tile (the
/// positioner), rotation and aspect, the waveform's scale, the screen's modulation. Lengths in
/// picture heights (the picture 4/3 wide).
#[derive(Clone, Copy)]
struct Wg {
    pattern: usize,
    mh: f32,
    mv: f32,
    /// The centre in the tile (0…1 across, 0…1 down).
    cx: f32,
    cy: f32,
    /// A tile's width and height, and 1 / their halves.
    tw: f32,
    th: f32,
    ihx: f32,
    ihy: f32,
    /// Rotation (cos, sin) and the aspect's scales on the pattern's own axes.
    cr: f32,
    sr: f32,
    iax: f32,
    iay: f32,
    /// W = (f − f0)·finv, limited to 0…1.
    f0: f32,
    finv: f32,
    /// The modulation: amplitude (picture heights) and waves a picture height.
    ma: f32,
    mf: f32,
}

/// Round to the nearest whole number (ties to even) for |x| < 2²² (no libm call).
#[inline(always)]
fn rnd(x: f32) -> f32 {
    (x + 12582912.0) - 12582912.0
}

/// sin(2π·t), to ≈ 1e-6 (a polynomial on the quarter wave: the wipe's wavy edge).
#[inline(always)]
fn sin_turns(t: f32) -> f32 {
    let t = t - rnd(t);
    let t = if t > 0.25 {
        0.5 - t
    } else if t < -0.25 {
        -0.5 - t
    } else {
        t
    };
    let x = t * std::f32::consts::TAU;
    let x2 = x * x;
    x * (1.0 + x2 * (-1.0 / 6.0 + x2 * (1.0 / 120.0 + x2 * (-1.0 / 5040.0 + x2 * (1.0 / 362880.0)))))
}

/// atan2(y, x) to ≈ 1e-5 rad (a polynomial on the octant: the clock).
#[inline(always)]
fn atan2_fast(y: f32, x: f32) -> f32 {
    let (ax, ay) = (x.abs(), y.abs());
    let a = ax.min(ay) / ax.max(ay).max(1e-30);
    let s = a * a;
    let mut r = a * (0.999_977_26 + s * (-0.332_623_47 + s * (0.193_543_46 + s * (-0.116_432_87 + s * (0.052_653_32 + s * -0.011_721_20)))));
    if ay > ax {
        r = std::f32::consts::FRAC_PI_2 - r;
    }
    if x < 0.0 {
        r = std::f32::consts::PI - r;
    }
    if y < 0.0 {
        -r
    } else {
        r
    }
}

/// The position in a tile (0…1) of a picture position `x` (0…1) with `m` tiles.
#[inline(always)]
fn tile(x: f32, m: f32) -> f32 {
    if m == 1.0 {
        x
    } else {
        let z = x.clamp(0.0, 0.999_99) * m;
        z - z.floor()
    }
}

/// A pattern's function on its own axes (u right, v down, from the centre; `ihx`, `ihy` one
/// over a tile's half width and height): its contours are the wipe's edges.
#[inline(always)]
fn shape(p: usize, u: f32, v: f32, ihx: f32, ihy: f32) -> f32 {
    match p {
        0 => u,
        1 => v,
        2 => (u.abs() * ihx).max(v.abs() * ihy),
        // (the parabola law: the sum of the H and V parabolas)
        3 => u * u + v * v,
        4 => u * ihx + v * ihy,
        5 => u.abs() * ihx + v.abs() * ihy,
        6 => u.abs() * ihx,
        7 => v.abs() * ihy,
        8 => (u.abs() * ihx).min(v.abs() * ihy),
        9 => (u * ihx).max(v * ihy),
        // (clockwise from 12 o'clock: v points down)
        _ => {
            let a = atan2_fast(u, -v) * (0.5 / std::f32::consts::PI);
            if a < 0.0 {
                a + 1.0
            } else {
                a
            }
        }
    }
}

impl Wg {
    fn new(p: &ParamSet) -> Self {
        let pattern = p.idx("pattern").min(PATTERNS.len() - 1);
        let mh = p.get("mult_h").round().clamp(1.0, 8.0);
        let mv = p.get("mult_v").round().clamp(1.0, 8.0);
        let (px, py) = (p.get("pos_x").clamp(-50.0, 50.0), p.get("pos_y").clamp(-50.0, 50.0));
        let rot = p.get("rotation").clamp(-180.0, 180.0);
        let asp = p.get("aspect").clamp(0.25, 4.0);
        let (sr, cr) = (rot * std::f32::consts::PI / 180.0).sin_cos();
        // (the aspect stretches a shape; a straight edge or a barn door's has nothing to
        // stretch: it would only scale its travel)
        let (iax, iay) = if matches!(pattern, 0 | 1 | 6 | 7) { (1.0, 1.0) } else { (1.0 / asp.sqrt(), asp.sqrt()) };
        let (tw, th) = (4.0 / 3.0 / mh, 1.0 / mv);
        let mut g = Wg {
            pattern,
            mh,
            mv,
            cx: 0.5 + px / 100.0,
            cy: 0.5 + py / 100.0,
            tw,
            th,
            ihx: 2.0 / tw,
            ihy: 2.0 / th,
            cr,
            sr,
            iax,
            iay,
            f0: 0.0,
            finv: 1.0,
            ma: 0.01 * p.get("mod_amp").clamp(0.0, 10.0),
            mf: p.get("mod_freq").clamp(1.0, 32.0),
        };
        let (x0, x1) = (-g.cx * tw, (1.0 - g.cx) * tw);
        let (y0, y1) = (-g.cy * th, (1.0 - g.cy) * th);
        match pattern {
            // straight edges: the extremes lie at the tile's corners — the wipe crosses the tile
            0 | 1 | 4 => {
                let c = [g.raw(x0, y0), g.raw(x1, y0), g.raw(x0, y1), g.raw(x1, y1)];
                let lo = c.iter().fold(f32::MAX, |a, &b| a.min(b));
                let hi = c.iter().fold(f32::MIN, |a, &b| a.max(b));
                g.f0 = lo;
                g.finv = 1.0 / (hi - lo).max(1e-6);
            }
            // the centred shapes: a fixed scale (the unturned shape at aspect 1 reaches the
            // tile's corners at T = 1): their size follows T alone, wherever they are moved
            // or turned
            3 => g.finv = 1.0 / (0.25 * (tw * tw + th * th)),
            5 => g.finv = 0.5,
            // (the corner: its least value on the tile's edge, its greatest at a corner — the
            // edge sampled densely, 1 % to spare each way)
            9 => {
                let (mut lo, mut hi) = (f32::MAX, f32::MIN);
                for i in 0..=256 {
                    let s = i as f32 / 256.0;
                    for (x, y) in [(x0 + s * (x1 - x0), y0), (x0 + s * (x1 - x0), y1), (x0, y0 + s * (y1 - y0)), (x1, y0 + s * (y1 - y0))] {
                        let f = g.raw(x, y);
                        lo = lo.min(f);
                        hi = hi.max(f);
                    }
                }
                let span = (hi - lo).max(1e-6);
                g.f0 = lo - 0.01 * span;
                g.finv = 1.0 / (1.02 * span);
            }
            _ => {}
        }
        g
    }

    /// The pattern's function at an offset (xx, yy) from the centre (picture heights).
    #[inline(always)]
    fn raw(&self, xx: f32, yy: f32) -> f32 {
        let u = (xx * self.cr + yy * self.sr) * self.iax;
        let v = (yy * self.cr - xx * self.sr) * self.iay;
        shape(self.pattern, u, v, self.ihx, self.ihy)
    }

    /// The frame's tables across the line: each sample's offset across from its tile's centre
    /// (`xl`) and the V ramp's modulation there (`dy`).
    fn tables(&self, xs: &[f32], xl: &mut [f32], dy: &mut [f32]) {
        for ((o, d), &x) in xl.iter_mut().zip(dy.iter_mut()).zip(xs) {
            *o = (tile(x, self.mh) - self.cx) * self.tw;
            *d = if self.ma > 0.0 { self.ma * sin_turns(self.mf * x * (4.0 / 3.0)) } else { 0.0 };
        }
    }

    /// The wipe waveform W (0…1) along the line at picture height `y`, from the frame's tables
    /// for its samples (`xl`, `dy`), into `out`.
    fn line(&self, xl: &[f32], dy: &[f32], y: f32, out: &mut [f32]) {
        let yy0 = (tile(y, self.mv) - self.cy) * self.th;
        // (the H ramp's modulation: a sine down the picture)
        let dx = if self.ma > 0.0 { self.ma * sin_turns(self.mf * y) } else { 0.0 };
        macro_rules! go {
            ($($p:literal),*) => {
                match (self.pattern, self.ma > 0.0) {
                    $(($p, false) => self.fill::<$p, false>(xl, dy, dx, yy0, out),
                      ($p, true) => self.fill::<$p, true>(xl, dy, dx, yy0, out),)*
                    (_, false) => self.fill::<10, false>(xl, dy, dx, yy0, out),
                    (_, true) => self.fill::<10, true>(xl, dy, dx, yy0, out),
                }
            };
        }
        go!(0, 1, 2, 3, 4, 5, 6, 7, 8, 9)
    }

    /// One pattern's loop (each its own: the function inlined; unmodulated, u and v are linear
    /// along the line).
    #[inline(always)]
    fn fill<const P: usize, const MOD: bool>(&self, xl: &[f32], dy: &[f32], dx: f32, yy0: f32, out: &mut [f32]) {
        let (cr, sr, iax, iay, ihx, ihy, f0, fi) = (self.cr, self.sr, self.iax, self.iay, self.ihx, self.ihy, self.f0, self.finv);
        if MOD {
            for ((o, &x), &d) in out.iter_mut().zip(xl).zip(dy) {
                let (xx, yy) = (x + dx, yy0 + d);
                let u = (xx * cr + yy * sr) * iax;
                let v = (yy * cr - xx * sr) * iay;
                *o = ((shape(P, u, v, ihx, ihy) - f0) * fi).clamp(0.0, 1.0);
            }
        } else {
            let (ua, ub) = (cr * iax, yy0 * sr * iax);
            let (va, vb) = (-sr * iay, yy0 * cr * iay);
            for (o, &x) in out.iter_mut().zip(xl) {
                let (u, v) = (x * ua + ub, x * va + vb);
                *o = ((shape(P, u, v, ihx, ihy) - f0) * fi).clamp(0.0, 1.0);
            }
        }
    }
}

/// (v0.8.133) The wipe's key signals through the key processor's bandwidth: a 5-tap low-pass
/// (unity gain; −3 dB near a quarter of the sample rate), the line's ends held; `tmp` ≥ len + 4.
fn key_filter(x: &mut [f32], tmp: &mut [f32]) {
    let n = x.len();
    if n < 5 {
        return;
    }
    tmp[2..n + 2].copy_from_slice(x);
    tmp[0] = x[0];
    tmp[1] = x[0];
    tmp[n + 2] = x[n - 1];
    tmp[n + 3] = x[n - 1];
    for (j, v) in x.iter_mut().enumerate() {
        *v = 0.6 * tmp[j + 2] + 0.25 * (tmp[j + 1] + tmp[j + 3]) - 0.05 * (tmp[j] + tmp[j + 4]);
    }
}

/// (v0.8.133) The key mask for a frame: the box (picture fractions: left, right across; top,
/// bottom down) and its edges' softness (1 / width, the same on the screen both ways).
#[derive(Clone, Copy)]
struct Mask {
    mode: usize,
    l: f32,
    r: f32,
    t: f32,
    b: f32,
    isx: f32,
    isy: f32,
}

impl Mask {
    fn new(p: &ParamSet) -> Self {
        let sw = (p.get("mask_soft").clamp(0.0, 10.0) / 100.0).max(1e-4);
        Mask {
            mode: p.idx("mask").min(MASKS.len() - 1),
            l: p.get("mask_l") / 100.0,
            r: p.get("mask_r") / 100.0,
            t: p.get("mask_t") / 100.0,
            b: p.get("mask_b") / 100.0,
            isx: 1.0 / sw,
            // (a picture height is 3/4 of its width: the same softness on the screen)
            isy: 0.75 / sw,
        }
    }
    /// The box's soft window along one axis.
    #[inline(always)]
    fn win(z: f32, a: f32, b: f32, is: f32) -> f32 {
        ((z - a) * is + 0.5).clamp(0.0, 1.0) * ((b - z) * is + 0.5).clamp(0.0, 1.0)
    }
    /// The key `k` through the mask, `m` the box's value at the sample (0 outside … 1 inside).
    #[inline(always)]
    fn apply(&self, k: f32, m: f32) -> f32 {
        match self.mode {
            1 => k * (1.0 - m),
            2 => k * m,
            3 => k + (1.0 - k) * m,
            4 => k + (1.0 - k) * (1.0 - m),
            _ => k,
        }
    }
}

/// (v0.8.163) For the help page's figures: the mixer's own wipe generator, wipe and key mask at
/// one place of the picture (x across, y down, 0…1 of the active picture) for a set of
/// settings, made once (`new`) and asked place by place. The stage does not use it; what it
/// gives is what `Wg::line`, `Switcher::wipe` and `Switcher::masked` make there (the key
/// processor's band limit aside).
pub struct WipeFig {
    wg: Wg,
    mask: Mask,
    soft: f32,
    border: f32,
    /// The wipe's direction as T goes from A to B (`reverse`: one way reversed, flip-flop
    /// reversed).
    rev: bool,
}

impl WipeFig {
    pub fn new(p: &ParamSet) -> Self {
        WipeFig { wg: Wg::new(p), mask: Mask::new(p), soft: p.get("soft"), border: p.get("border"), rev: matches!(p.idx("reverse"), 1 | 3) }
    }

    /// The generator's waveform W (0…1) at (x, y): the pattern on its tile, moved, turned,
    /// stretched and modulated.
    pub fn w(&self, x: f32, y: f32) -> f32 {
        let g = &self.wg;
        let (mut xx, mut yy) = ((tile(x, g.mh) - g.cx) * g.tw, (tile(y, g.mv) - g.cy) * g.th);
        if g.ma > 0.0 {
            xx += g.ma * sin_turns(g.mf * y);
            yy += g.ma * sin_turns(g.mf * x * (4.0 / 3.0));
        }
        let u = (xx * g.cr + yy * g.sr) * g.iax;
        let v = (yy * g.cr - xx * g.sr) * g.iay;
        ((shape(g.pattern, u, v, g.ihx, g.ihy) - g.f0) * g.finv).clamp(0.0, 1.0)
    }

    /// The wipe at T = `t` (on its way from A to B) at (x, y): B's share and the border's; A has
    /// the rest.
    pub fn wipe(&self, x: f32, y: f32, t: f32) -> (f32, f32) {
        let sft = self.soft.max(1e-3);
        let bw = self.border;
        let th = t * (1.0 + sft + bw) - 0.5 * (sft + bw);
        let hb = 0.5 * bw;
        let w = self.w(x, y);
        let d = if self.rev { 1.0 - w } else { w } - th;
        let v = (0.5 - (d + hb) / sft).clamp(0.0, 1.0);
        let a = (0.5 + (d - hb) / sft).clamp(0.0, 1.0);
        (v, (1.0 - a - v).max(0.0))
    }

    /// A key `k` (0…1: B's share) through the key mask at (x, y).
    pub fn masked(&self, x: f32, y: f32, k: f32) -> f32 {
        let mk = &self.mask;
        if mk.mode == 0 {
            return k;
        }
        mk.apply(k, Mask::win(x, mk.l, mk.r, mk.isx) * Mask::win(y, mk.t, mk.b, mk.isy))
    }
}

/// Per-frame parameter snapshot used by the renderer.
#[derive(Clone, Copy)]
struct Rp {
    /// (v0.8.133) the wipe's geometry and the key mask
    wg: Wg,
    mask: Mask,
    soft: f32,
    border: f32,
    border_luma: f32,
    key_clip: f32,
    key_gain: f32,
    key_inv: bool,
    ck_cot: f32,
    ck_clip: f32,
    ck_gain: f32,
}

pub struct Switcher {
    p: ParamSet,
    std: Standard,
    // ---- tables (per standard) ----
    base_s: Vec<f32>,
    base_c: Vec<f32>,
    /// Horizontal wipe coordinate per sample (0 = start, 1 = end of active line).
    xs: Vec<f32>,
    /// Vertical wipe coordinate per line (picture height units).
    ys: Vec<f32>,
    /// Active-picture gates (Full / FirstHalf / SecondHalf) with nonzero range.
    gates: [(Vec<f32>, usize, usize); 3],
    /// (v0.8.133) The gates the inputs' pictures are blended into the reference with: the
    /// picture's, SECAM's from just before the back porch's rest carrier.
    bgates: [(Vec<f32>, usize, usize); 3],
    /// Gate index per line (-1 = no picture).
    line_gate: Vec<i8>,
    /// The picture's samples per line (the gate's range; (0, 0) none): the key's coverage.
    pic: Vec<(usize, usize)>,
    /// Vertical-interval data window per line (samples [k0, k1); k0 = k1:
    /// not a data line): H-sync-only lines without picture, and 625-line
    /// line 23 up to its picture half (WSS). As `Encoder::splice_vbi`.
    vbi_win: Vec<(usize, usize)>,
    /// Raised-cosine fade at the data window edges (samples, 0.2 µs).
    vbi_fade: usize,
    /// Burst measurement window (inner cycles), samples, and its weights (Hann, ×2 / Σ).
    burst_win: (usize, usize),
    burst_w: Vec<f32>,
    /// Burst flag per line (from the line table).
    burst_line: Vec<bool>,
    /// (v0.8.133) The reference: per frame parity, each line's half-line pulses and burst flag;
    /// the half-line pulse templates (none, H sync, equalizing, broad: the encoder's); the burst
    /// envelope and its range.
    ref_lines: [Vec<(u8, u8, bool)>; 2],
    half_tmpl: [Vec<f32>; 4],
    burst_env: Vec<f32>,
    brange: (usize, usize),
    /// Chroma demod LPF (×2 folded in), and SECAM luma LPF.
    lpf: Vec<f32>,
    luma_lpf: Vec<f32>,
    /// Real chroma band-pass at fsc (≡ demod → `lpf` → remod), for luma-only needs.
    bp: Vec<f32>,
    // ---- B timing ----
    ring: Vec<f32>,
    ring_w: u64,
    /// (v0.8.133) frames of B's history in the ring (0: re-timing starts — filled with the
    /// frame)
    ring_n: u8,
    d_drift: f64,
    // ---- buffers ----
    bbuf: Vec<f32>,
    btmp: Vec<f32>,
    /// (v0.8.133) A with its chroma brought onto the reference (the colour framing), its
    /// envelope's scratch
    abuf: Vec<f32>,
    azr: Vec<f32>,
    azi: Vec<f32>,
    zr: Vec<f32>,
    zi: Vec<f32>,
    ya: Vec<f32>,
    yb: Vec<f32>,
    out: Vec<f32>,
    /// (v0.8.133) the wipe generator's tables across the line (`Wg::tables`)
    xl_tab: Vec<f32>,
    dy_tab: Vec<f32>,
    // ---- transition state machine ----
    t_eff: f32,
    last_tbar: f32,
    last_auto: bool,
    auto_active: bool,
    auto_target: f32,
    /// (v0.8.133) a take held part way; the lever moving T (detached after a take until it
    /// meets T); the way T travels (set when it leaves an end: the auto's and the one-way
    /// wipe's direction)
    paused: bool,
    attached: bool,
    toward_b: bool,
    params_seen: bool,
    prev: Option<Xs>,
    rng: Rng,
    /// (v0.8.133) The live values (`live`), new after each block; the picture's samples (the
    /// key's coverage is a share of them).
    live: Vec<f32>,
    fresh: bool,
    pic_n: f32,
}

/// Per-thread scratch of the line renderer.
struct Scr {
    mix: Vec<f32>,
    k: Vec<f32>,
    k2: Vec<f32>,
    f: Vec<f32>,
}

impl Scr {
    fn new(spl: usize) -> Self {
        Scr { mix: vec![0.0; spl], k: vec![0.0; spl], k2: vec![0.0; spl], f: vec![0.0; spl + 4] }
    }
}

impl Switcher {
    pub fn new(std: &Standard) -> Self {
        let mut s = Switcher {
            // (v0.8.133) the settings in the face's order (`mixer_face`): the eleven lines in
            // pairs, then the knobs row by row. No groups (the settings list put a heading at
            // every change of group: eleven of them in this order)
            p: ParamSet::new(vec![
                Param::choice("mode", "Transition / effect", MODES, 0),
                Param::toggle("auto", "Auto transition (toggle = take)", false),
                Param::choice("pattern", "Wipe pattern", PATTERNS, 0),
                // (v0.8.133: was the toggle "Reverse direction" — a patch saved before loads
                // as flip-flop, plain or reversed: `preset`)
                Param::choice("reverse", "Wipe direction", DIRECTIONS, 0),
                Param::toggle("key_invert", "Invert key", false),
                // (v0.8.133) the key mask (GV 1200: a box "sized and positioned over a part of
                // the key foreground or background to prevent the key from occurring in that
                // area", and its force mask, inside or outside the box)
                Param::choice("mask", "Key mask", MASKS, 0),
                Param::choice("cut_type", "Switch timing", &["Vertical-interval switch (clean)", "Hot cut (immediate)"], 0),
                Param::choice(
                    "sync_mode",
                    "Sync / blanking",
                    &["Reference sync + burst (studio mixer)", "Composite pass-through (routing / fader)"],
                    0,
                ),
                // (appended v0.8.93) studio mixer: the vertical-interval
                // data lines from the source on air, or blanked
                Param::choice(
                    "vbi_mode",
                    "Vertical-interval data (studio mixer)",
                    &["Programme source (follows the programme bus)", "Blanked (the reference's)"],
                    0,
                ),
                Param::choice(
                    "b_timing",
                    "Source B timing",
                    &["Genlocked (synchronous)", "Unlocked (free-running)", "Line-locked only (V offset)"],
                    0,
                ),
                // (v0.8.133: was the toggle "Genlock colour framing (match B burst to ref)" —
                // 1 is that, Auto SC match, still; the default is now the genlock's colour
                // framing alone: a source's SC phase trim is the engineer's, not the mixer's)
                Param::choice("cframe", "Inputs' colour framing", CFRAMES, 2),
                Param::float("tbar", "T-bar position", 0.0, 1.0, 0.0, ""),
                Param::float("dur", "Auto transition duration", 0.0, 10.0, 1.0, "s"),
                Param::float("h_phase", "B horizontal timing error", -32.0, 32.0, 0.0, "µs"),
                Param::float("v_phase", "B vertical offset (unlocked / line-locked)", -312.0, 312.0, 0.0, "lines"),
                // (default 0.003 Hz: B's clock ~50 ppm off, a free-running
                // consumer-grade source — its subcarrier ~180 / 220 Hz off,
                // inside a receiver's colour pull-in. Before v0.8.98 0.05 Hz:
                // 830 ppm, the subcarrier 3 / 3.7 kHz off, B's colour killed
                // on every TV — no real colour source is that far off)
                Param::float("drift", "B field-slip rate (unlocked)", -1.0, 1.0, 0.003, "Hz"),
                Param::float("sc_err", "B subcarrier (SC) phase error", -180.0, 180.0, 0.0, "°"),
                Param::float("soft", "Edge softness", 0.0, 0.3, 0.01, ""),
                Param::float("border", "Border width", 0.0, 0.2, 0.0, ""),
                Param::float("border_luma", "Border luminance", 0.0, 1.0, 0.6, ""),
                Param::float("border_hue", "Border hue (vectorscope angle)", 0.0, 360.0, 167.0, "°"),
                Param::float("border_sat", "Border saturation (chroma amplitude)", 0.0, 0.6, 0.3, ""),
                // (v0.8.133) the wipe's modifiers (GV 1200: "position, aspect, rotation, and
                // modulation", "H and V multiples"; the positioner's joystick as two knobs)
                Param::float("rotation", "Wipe rotation", -180.0, 180.0, 0.0, "°"),
                Param::float("pos_x", "Wipe position (horizontal)", -50.0, 50.0, 0.0, "%"),
                Param::float("pos_y", "Wipe position (vertical)", -50.0, 50.0, 0.0, "%"),
                Param::log("aspect", "Wipe aspect (width / height)", 0.25, 4.0, 1.0, "x"),
                Param::int("mult_h", "Wipe horizontal multiples", 1, 8, 1),
                Param::int("mult_v", "Wipe vertical multiples", 1, 8, 1),
                Param::float("mod_amp", "Wipe edge modulation (wavy edge, of the picture height)", 0.0, 10.0, 0.0, "%"),
                Param::float("mod_freq", "Wipe edge modulation waves (a picture height)", 1.0, 32.0, 6.0, ""),
                Param::float("mask_l", "Key mask left edge", -10.0, 110.0, 25.0, "%"),
                Param::float("mask_r", "Key mask right edge", -10.0, 110.0, 75.0, "%"),
                Param::float("mask_t", "Key mask top edge", -10.0, 110.0, 25.0, "%"),
                Param::float("mask_b", "Key mask bottom edge", -10.0, 110.0, 75.0, "%"),
                Param::float("mask_soft", "Key mask edge softness", 0.0, 10.0, 0.5, "%"),
                // (v0.8.133) the clip is the key's threshold: it starts there and is full
                // 1 / gain above (before, the half-way point)
                Param::float("key_clip", "Luma key clip", 0.0, 1.0, 0.35, ""),
                Param::log("key_gain", "Luma key gain", 1.0, 100.0, 10.0, "x"),
                Param::float("ck_hue", "Chroma key hue (vectorscope angle)", 0.0, 360.0, 241.0, "°"),
                Param::float("ck_accept", "Chroma key acceptance angle", 10.0, 180.0, 70.0, "°"),
                Param::float("ck_clip", "Chroma key clip", 0.0, 1.0, 0.25, ""),
                Param::log("ck_gain", "Chroma key gain", 1.0, 100.0, 8.0, "x"),
            ]),
            std: std.clone(),
            base_s: Vec::new(),
            base_c: Vec::new(),
            xs: Vec::new(),
            ys: Vec::new(),
            gates: [(Vec::new(), 0, 0), (Vec::new(), 0, 0), (Vec::new(), 0, 0)],
            bgates: [(Vec::new(), 0, 0), (Vec::new(), 0, 0), (Vec::new(), 0, 0)],
            line_gate: Vec::new(),
            pic: Vec::new(),
            vbi_win: Vec::new(),
            vbi_fade: 1,
            burst_win: (0, 0),
            burst_w: Vec::new(),
            burst_line: Vec::new(),
            ref_lines: [Vec::new(), Vec::new()],
            half_tmpl: Default::default(),
            burst_env: Vec::new(),
            brange: (0, 0),
            lpf: Vec::new(),
            luma_lpf: Vec::new(),
            bp: Vec::new(),
            ring: Vec::new(),
            ring_w: 0,
            ring_n: 0,
            d_drift: 0.0,
            bbuf: Vec::new(),
            btmp: Vec::new(),
            abuf: Vec::new(),
            azr: Vec::new(),
            azi: Vec::new(),
            zr: Vec::new(),
            zi: Vec::new(),
            ya: Vec::new(),
            yb: Vec::new(),
            out: Vec::new(),
            xl_tab: Vec::new(),
            dy_tab: Vec::new(),
            t_eff: 0.0,
            last_tbar: 0.0,
            last_auto: false,
            auto_active: false,
            auto_target: 0.0,
            paused: false,
            attached: true,
            toward_b: true,
            params_seen: false,
            prev: None,
            rng: Rng(0x5157_C4E2_0BAD_F00D),
            live: vec![f32::NAN; live::LEN],
            fresh: false,
            pic_n: 1.0,
        };
        s.rebuild(std);
        s
    }

    fn rebuild(&mut self, std: &Standard) {
        self.std = std.clone();
        let spl = std.spl;
        let n = spl * std.lines;
        let secam = std.color == ColorSystem::Secam;
        let (s, c) = carrier_tables(std.sc_num, std.sc_den, spl);
        self.base_s = s;
        self.base_c = c;
        let aw = std.active_end - std.active_start;
        self.xs = (0..spl).map(|k| ((std.t_of(k as f64) - std.active_start) / aw) as f32).collect();
        self.ys = (1..=std.lines)
            .map(|l| {
                let (a, _, off) = std.active[std.field_of(l)];
                ((2.0 * (l as f64 - a as f64) + off as f64) / std.height as f64) as f32
            })
            .collect();
        let h = 1.0 / std.fh;
        let mk_gate = |t0: f64, t1: f64| {
            let g: Vec<f32> = (0..spl)
                .map(|k| {
                    let t = std.t_of(k as f64);
                    (rc_step(t - t0, std.blank_rise) - rc_step(t - t1, std.blank_rise)) as f32
                })
                .collect();
            let a = g.iter().position(|&v| v > 0.0).unwrap_or(0);
            let b = g.iter().rposition(|&v| v > 0.0).map_or(0, |i| i + 1);
            (g, a, b)
        };
        self.gates = [mk_gate(std.active_start, std.active_end), mk_gate(std.active_start, h * 0.5), mk_gate(h * 0.5 + 6.6e-6, std.active_end)];
        self.bgates = if secam {
            let early = std.burst_start - 0.05e-6;
            [mk_gate(early, std.active_end), mk_gate(early, h * 0.5), mk_gate(h * 0.5 + 6.6e-6, std.active_end)]
        } else {
            self.gates.clone()
        };
        let table = std.line_table(0);
        self.line_gate = table.iter().map(|li| li.video.map_or(-1, |(_, g)| g as i8)).collect();
        self.pic = self.line_gate.iter().map(|&g| if g >= 0 { (self.gates[g as usize].1, self.gates[g as usize].2) } else { (0, 0) }).collect();
        self.burst_line = table.iter().map(|li| li.burst).collect();
        for par in 0..2 {
            self.ref_lines[par] = std.line_table(par as u64).iter().map(|li| (li.first as u8, li.second as u8, li.burst)).collect();
        }
        {
            // (the encoder's sync: the same pulses on the half line; the second half's
            // template a sample longer when the line has an odd count)
            let hl = spl - spl / 2;
            let mk_pulse = |w: f64| -> Vec<f32> {
                (0..hl)
                    .map(|j| {
                        let t = std.t_of(j as f64);
                        (std.v_sync as f64 * (rc_step(t, std.sync_rise) - rc_step(t - w, std.sync_rise))) as f32
                    })
                    .collect()
            };
            self.half_tmpl = [vec![0.0; hl], mk_pulse(std.hsync_w), mk_pulse(std.eq_w), mk_pulse(std.broad_w)];
            let (b0, b1) = (std.burst_start, std.burst_start + std.burst_cycles / std.fsc);
            self.burst_env = (0..spl)
                .map(|k| {
                    let t = std.t_of(k as f64);
                    (rc_step(t - b0, std.burst_rise) - rc_step(t - b1, std.burst_rise)) as f32
                })
                .collect();
            let r0 = self.burst_env.iter().position(|&v| v != 0.0).unwrap_or(0);
            let r1 = self.burst_env.iter().rposition(|&v| v != 0.0).map_or(0, |p| p + 1);
            self.brange = (r0, r1.max(r0));
        }
        {
            let t0 = std.burst_start + std.burst_cycles / std.fsc + 0.5e-6;
            let k_of = |t: f64| (std.lead as f64 + t * std.fs).round().clamp(0.0, spl as f64) as usize;
            self.vbi_win = table
                .iter()
                .enumerate()
                .map(|(i, li)| {
                    if li.first != Pulse::HSync || li.second != Pulse::None {
                        return (0, 0);
                    }
                    match li.video {
                        None => (k_of(t0), k_of(h - 1.5e-6)),
                        Some((_, Gate::SecondHalf)) if std.scan == Scan::L625 && i + 1 == 23 => (k_of(t0), k_of(0.5 * h + 6.6e-6)),
                        _ => (0, 0),
                    }
                })
                .collect();
            self.vbi_fade = ((0.2e-6 * std.fs).round() as usize).max(1);
        }
        if !secam {
            let k0 = (std.lead as f64 + (std.burst_start + 1.0 / std.fsc) * std.fs).ceil() as usize;
            let k1 = (std.lead as f64 + (std.burst_start + (std.burst_cycles - 1.0) / std.fsc) * std.fs).floor() as usize;
            self.burst_win = (k0, k1.max(k0 + 1));
        } else {
            self.burst_win = (0, 0);
        }
        {
            let len = self.burst_win.1 - self.burst_win.0;
            let w: Vec<f64> = (0..len).map(|j| 0.5 - 0.5 * (2.0 * PI * (j as f64 + 0.5) / len as f64).cos()).collect();
            let sw: f64 = w.iter().sum::<f64>().max(1e-9);
            self.burst_w = w.iter().map(|v| (2.0 * v / sw) as f32).collect();
        }
        self.lpf = lowpass(1.3e6, std.fs, 31).iter().map(|v| v * 2.0).collect();
        self.luma_lpf = lowpass(3.0e6, std.fs, 31);
        let m = (self.lpf.len() / 2) as f64;
        let w = 2.0 * PI * std.fsc / std.fs;
        self.bp = self.lpf.iter().enumerate().map(|(i, &v)| v * (w * (i as f64 - m)).cos() as f32).collect();
        // (a band-pass at a quarter of the sampling rate: every other tap is 0, not 1e-17)
        let bmax = self.bp.iter().fold(0.0f32, |a, &v| a.max(v.abs()));
        for v in &mut self.bp {
            if v.abs() <= 1e-9 * bmax {
                *v = 0.0;
            }
        }
        self.ring = vec![0.0; 3 * n];
        self.ring_w = 0;
        self.ring_n = 0;
        self.d_drift = 0.0;
        for b in [&mut self.bbuf, &mut self.btmp, &mut self.abuf, &mut self.azr, &mut self.azi, &mut self.zr, &mut self.zi, &mut self.ya, &mut self.yb, &mut self.out] {
            b.clear();
            b.resize(n, 0.0);
        }
        self.xl_tab = vec![0.0; spl];
        self.dy_tab = vec![0.0; spl];
        self.pic_n = self.pic.iter().map(|&(a, b)| (b - a) as f32).sum::<f32>().max(1.0);
        self.prev = None;
        self.params_seen = false;
        self.auto_active = false;
        self.paused = false;
    }

    /// The lever and the take (once per frame): the effective state for this frame.
    fn advance_state(&mut self, frame_dt: f32) -> Xs {
        let tbar = self.p.get("tbar").clamp(0.0, 1.0);
        let auto = self.p.on("auto");
        let mode = self.p.idx("mode");
        if !self.params_seen {
            self.params_seen = true;
            self.last_tbar = tbar;
            self.last_auto = auto;
            self.t_eff = tbar;
            self.attached = true;
            // (a transition saved part way: taken to run from A to B)
            self.toward_b = tbar < 1.0;
        }
        // the lever moves T while it is attached; detached (after a take), once it meets T
        if tbar != self.last_tbar {
            let met = self.attached || (self.last_tbar - self.t_eff) * (tbar - self.t_eff) <= 0.0;
            self.last_tbar = tbar;
            if met {
                self.attached = true;
                self.t_eff = tbar;
                self.auto_active = false;
                self.paused = false;
            }
        }
        // the take (each toggle a press)
        if auto != self.last_auto {
            self.last_auto = auto;
            if mode <= 2 {
                // (A, B, Cut: the take cuts — at once, at the next switching point)
                self.t_eff = if self.t_eff < 0.5 { 1.0 } else { 0.0 };
                self.auto_active = false;
                self.paused = false;
                self.attached = (self.t_eff - tbar).abs() < 1e-6;
            } else if self.auto_active {
                // (a press while it runs holds it part way)
                self.auto_active = false;
                self.paused = true;
            } else {
                if !self.paused {
                    // from an end to the other; from part way, on the way T was going
                    self.auto_target = if self.t_eff <= 0.0 {
                        1.0
                    } else if self.t_eff >= 1.0 {
                        0.0
                    } else if self.toward_b {
                        1.0
                    } else {
                        0.0
                    };
                }
                self.paused = false;
                self.auto_active = true;
            }
        }
        if self.auto_active {
            let dur = self.p.get("dur");
            let step = if dur <= 0.0 { 1.0 } else { frame_dt / dur };
            if self.auto_target > self.t_eff {
                self.t_eff = (self.t_eff + step).min(self.auto_target);
            } else {
                self.t_eff = (self.t_eff - step).max(self.auto_target);
            }
            if self.t_eff == self.auto_target {
                self.auto_active = false;
            }
            // (the take moved T from under the lever; it meets it again where they are level)
            self.attached = (self.t_eff - tbar).abs() < 1e-6;
        }
        // the way T travels: set when it leaves an end
        if self.t_eff <= 0.0 {
            self.toward_b = true;
        } else if self.t_eff >= 1.0 {
            self.toward_b = false;
        }
        let t = self.t_eff;
        let rev = match self.p.idx("reverse") {
            0 => !self.toward_b,
            1 => self.toward_b,
            2 => false,
            _ => true,
        };
        let x = |kind: Kind| Xs { kind, t, rev };
        match mode {
            0 => Xs::cut(0.0),
            1 => Xs::cut(1.0),
            2 => Xs::cut(if t >= 0.5 { 1.0 } else { 0.0 }),
            3 => x(Kind::Mix),
            4 => x(Kind::Add),
            5 => x(Kind::Nam),
            6 => x(Kind::Wipe),
            7 => x(Kind::LKey),
            _ => x(Kind::CKey),
        }
        .flipped()
    }
}

/// Burst phasor (complex envelope, volts) of one line: Σ w·x·e^{-jθ}·2/Σw, `w` the window's
/// weights (v0.8.133: a Hann window — a burst window of no whole number of cycles leaked the
/// carrier's other half into the phase: ~2° at 30°).
#[inline]
fn burst_z(x: &[f32], win: (usize, usize), w: &[f32], bs: &[f32], bc: &[f32], s0: f32, c0: f32) -> (f32, f32) {
    let (mut r, mut i) = (0.0f32, 0.0f32);
    for (k, &wk) in (win.0..win.1).zip(w) {
        let sn = s0 * bc[k] + c0 * bs[k];
        let cs = c0 * bc[k] - s0 * bs[k];
        r += wk * x[k] * cs;
        i -= wk * x[k] * sn;
    }
    (r, i)
}

#[inline]
fn cnorm(z: (f32, f32)) -> (f32, f32) {
    let m = (z.0 * z.0 + z.1 * z.1).sqrt();
    if m > 1e-12 {
        (z.0 / m, z.1 / m)
    } else {
        (1.0, 0.0)
    }
}

#[inline]
fn cmul(a: (f32, f32), b: (f32, f32)) -> (f32, f32) {
    (a.0 * b.0 - a.1 * b.1, a.0 * b.1 + a.1 * b.0)
}

#[inline]
fn conj(a: (f32, f32)) -> (f32, f32) {
    (a.0, -a.1)
}

/// Per-line burst analysis of one source: its rotation ρ against the nominal subcarrier and
/// PAL V-switch per line, which lines had a burst, and the frame's mean rotation.
struct BurstInfo {
    alt: Vec<f32>,
    valid: Vec<bool>,
    frame_rho: (f32, f32),
    frame_ok: bool,
}

#[allow(clippy::too_many_arguments)]
fn analyse_bursts(x: &[f32], std: &Standard, win: (usize, usize), bw: &[f32], burst_line: &[bool], sc: &[(f32, f32)], bs: &[f32], bc: &[f32], frame: u64) -> BurstInfo {
    let spl = std.spl;
    let lines = std.lines;
    let pal = std.color == ColorSystem::Pal;
    let thr = 0.3 * std.burst_amp;
    let mut zs: Vec<Option<(f32, f32)>> = vec![None; lines];
    for l in 0..lines {
        if burst_line[l] {
            let (s0, c0) = sc[l];
            let z = burst_z(&x[l * spl..(l + 1) * spl], win, bw, bs, bc, s0, c0);
            if (z.0 * z.0 + z.1 * z.1).sqrt() > thr {
                zs[l] = Some(z);
            }
        }
    }
    // sum of two consecutive bursts cancels the PAL ±45° swing; ÷j
    let pair = |l: usize| -> Option<(f32, f32)> {
        let (z, pz) = (zs[l]?, zs[l.checked_sub(1)?]?);
        Some(cnorm((z.1 + pz.1, -(z.0 + pz.0))))
    };
    let mut sum = (0.0f32, 0.0f32);
    let mut cnt = 0;
    for l in 0..lines {
        if let Some(e) = pair(l) {
            sum.0 += e.0;
            sum.1 += e.1;
            cnt += 1;
        }
    }
    let mut alt = vec![1.0; lines];
    let mut valid = vec![false; lines];
    // (the rotation tracked line by line from the frame's mean: a drifting phase keeps its
    // V-switch reading)
    let mut acc = cnorm(sum);
    for l in 0..lines {
        if let Some(e) = pair(l) {
            acc.0 += 0.3 * (e.0 - acc.0);
            acc.1 += 0.3 * (e.1 - acc.1);
        }
        let r = cnorm(acc);
        if let Some(z) = zs[l] {
            valid[l] = true;
            if pal {
                // z / ρ = (alt + j)·a/√2  →  alt = sign Re(z·conj ρ)
                alt[l] = if z.0 * r.0 + z.1 * r.1 >= 0.0 { 1.0 } else { -1.0 };
            }
        } else if pal {
            alt[l] = std.pal_vswitch(frame, l);
        }
    }
    BurstInfo { alt, valid, frame_rho: cnorm(sum), frame_ok: cnt > 8 }
}

/// (v0.8.133) How an input's chroma is brought onto the reference: the map
/// `Z′ = α·Z + β·Z̄` (`[α, β]`; β where its PAL V-switch runs opposite the reference's) and the
/// figures: its burst against the reference (°), its V-switch opposite (PAL), the turn given.
struct Framing {
    map: [f32; 4],
    sc: f32,
    vflip: f32,
    turn: f32,
}

/// The colour framing of an input with bursts `ib` (measured on the input), reaching the
/// output `d` samples later, against the reference's V-switch `alt_ref`; `mode` = `cframe`,
/// `ue` the SC phase error's turn added (B's).
#[allow(clippy::too_many_arguments)]
fn framing(std: &Standard, ib: &BurstInfo, d: f64, alt_ref: &[f32], mode: usize, ue: (f32, f32), burst_win: (usize, usize)) -> Framing {
    let plain = [ue.0, ue.1, 0.0, 0.0];
    let turn_of = |m: [f32; 4]| -> f32 {
        if is_identity(&m) {
            f32::NAN
        } else if m[2] == 0.0 && m[3] == 0.0 {
            m[1].atan2(m[0]).to_degrees()
        } else {
            (-m[3]).atan2(-m[2]).to_degrees()
        }
    };
    if !ib.frame_ok {
        return Framing { map: plain, sc: f32::NAN, vflip: f32::NAN, turn: turn_of(plain) };
    }
    let spl = std.spl;
    let pal = std.color == ColorSystem::Pal;
    let lines = std.lines;
    let corr: f32 = (0..lines).filter(|&l| ib.valid[l]).map(|l| ib.alt[l] * alt_ref[l]).sum();
    // a delay of d samples: lines shifted (PAL V-switch parity) and the phase turned
    let kb = (burst_win.0 + burst_win.1) as f64 * 0.5;
    let s_lines = ((kb + d) / spl as f64).floor() as i64;
    let inv = pal && ((corr < 0.0) ^ (s_lines.rem_euclid(2) != 0));
    let phd = 2.0 * PI * (d * std.sc_num as f64 / std.sc_den as f64).rem_euclid(1.0);
    let rb = ib.frame_rho;
    // its burst where it reaches the output: ρ·e^{−jφd}
    let at_out = cmul(rb, (phd.cos() as f32, -phd.sin() as f32));
    let sc = at_out.1.atan2(at_out.0).to_degrees();
    // the turn that brings it onto the reference: α = conj(ρ)·e^{jφd}, or (V-switch opposite)
    // β = −ρ·e^{−jφd}
    let mut v0 = if inv { at_out } else { conj(at_out) };
    if mode == 2 {
        // the genlock's colour framing: whole steps of the colour-frame sequence only
        let step = if pal { 0.5 * std::f32::consts::PI } else { std::f32::consts::PI };
        let q = (v0.1.atan2(v0.0) / step).round() * step;
        v0 = (q.cos(), q.sin());
    }
    let map = if mode == 0 {
        plain
    } else {
        let v = cmul(v0, ue);
        if inv {
            [0.0, 0.0, -v.0, -v.1]
        } else {
            [v.0, v.1, 0.0, 0.0]
        }
    };
    Framing { map, sc, vflip: if pal { inv as u8 as f32 } else { f32::NAN }, turn: turn_of(map) }
}

/// A map that leaves the chroma as it is: no V-switch flip, a turn under 0.1°.
fn is_identity(m: &[f32; 4]) -> bool {
    m[2] == 0.0 && m[3] == 0.0 && m[0] > 0.0 && m[1].abs() < 1.75e-3
}

/// Chroma demodulation / correction pass over a frame (one fused pass per
/// line: mix down to baseband → complex low-pass → map → remodulate).
/// * `x` input composite; `xo` = x with its band-pass chroma C replaced by
///   the mapped chroma `Re((αZ + βZ̄)·e^{jθ})` (only on `mask` lines; other
///   lines copied).
/// * `zr`,`zi` = mapped complex chroma envelope (nominal reference frame, V).
/// * `y` = x − C (luma, chroma removed).
#[allow(clippy::too_many_arguments)]
fn chroma_pass(
    x: &[f32],
    spl: usize,
    sc: &[(f32, f32)],
    bs: &[f32],
    bc: &[f32],
    lpf: &[f32],
    mask: &[bool],
    range: (usize, usize),
    map: [f32; 4],
    xo: &mut [f32],
    zr: &mut [f32],
    zi: &mut [f32],
    y: &mut [f32],
) {
    let hl = lpf.len() / 2;
    let n = x.len();
    let lines = n / spl;
    let [ar, ai, br, bi] = map;
    xo.par_chunks_mut(spl).zip(zr.par_chunks_mut(spl)).zip(zi.par_chunks_mut(spl)).zip(y.par_chunks_mut(spl)).enumerate().for_each_init(
        || (vec![0.0f32; spl + 2 * hl], vec![0.0f32; spl + 2 * hl], vec![0.0f32; spl], vec![0.0f32; spl]),
        |(pr, pi, cs, sn), (l, (((xo, zr), zi), y))| {
            let xl = &x[l * spl..(l + 1) * spl];
            if !mask[l] {
                xo.copy_from_slice(xl);
                y.copy_from_slice(xl);
                zr.fill(0.0);
                zi.fill(0.0);
                return;
            }
            let (k0, k1) = range;
            let full = k0 == 0 && k1 == spl;
            if !full {
                xo[..k0].copy_from_slice(&xl[..k0]);
                xo[k1..].copy_from_slice(&xl[k1..]);
                y[..k0].copy_from_slice(&xl[..k0]);
                y[k1..].copy_from_slice(&xl[k1..]);
                zr[..k0].fill(0.0);
                zr[k1..].fill(0.0);
                zi[..k0].fill(0.0);
                zi[k1..].fill(0.0);
            }
            // FIR input window [k0-hl, k1+hl); parts outside this line come
            // from the neighbouring lines (the subcarrier phase continues)
            let lo = k0 as i64 - hl as i64;
            let hi = k1 + hl;
            let in_lo = lo.max(0) as usize;
            let in_hi = hi.min(spl);
            let (s0, c0) = sc[l];
            for k in in_lo..in_hi {
                sn[k] = s0 * bc[k] + c0 * bs[k];
                cs[k] = c0 * bc[k] - s0 * bs[k];
            }
            for k in in_lo..in_hi {
                pr[hl + k - k0] = xl[k] * cs[k];
                pi[hl + k - k0] = -xl[k] * sn[k];
            }
            // left margin (previous line's tail) and right margin (next line's head)
            let left = (-lo).max(0) as usize;
            let right = hi.saturating_sub(spl);
            for (side, cnt) in [(-1i64, left), (1, right)] {
                if cnt == 0 {
                    continue;
                }
                let nl = l as i64 + side;
                for j in 0..cnt {
                    // padded index and neighbour-line sample index
                    let (idx, kk) = if side < 0 { (j, spl - cnt + j) } else { (hl + in_hi - k0 + j, j) };
                    if nl < 0 || nl >= lines as i64 {
                        pr[idx] = 0.0;
                        pi[idx] = 0.0;
                        continue;
                    }
                    let (t0, u0) = sc[nl as usize];
                    let xv = x[nl as usize * spl + kk];
                    pr[idx] = xv * (u0 * bc[kk] - t0 * bs[kk]);
                    pi[idx] = -xv * (t0 * bc[kk] + u0 * bs[kk]);
                }
            }
            let m = k1 - k0;
            fir_sym(&pr[..m + 2 * hl], lpf, &mut zr[k0..k1]);
            fir_sym(&pi[..m + 2 * hl], lpf, &mut zi[k0..k1]);
            for k in k0..k1 {
                let (r, i) = (zr[k], zi[k]);
                let c_old = r * cs[k] - i * sn[k];
                let nr = ar * r - ai * i + br * r + bi * i;
                let ni = ar * i + ai * r + bi * r - br * i;
                let c_new = nr * cs[k] - ni * sn[k];
                xo[k] = xl[k] + c_new - c_old;
                y[k] = xl[k] - c_old;
                zr[k] = nr;
                zi[k] = ni;
            }
        },
    );
}

/// Frame FIR with symmetric taps `h` (SECAM luma low-pass) on the `mask` lines' samples
/// `range` (the others left as they are), the signal continuing across lines, held at the
/// frame's ends. With `sub`, y = x − (h∗x) instead (luma = composite minus band-pass chroma).
/// ((v0.8.133) read where it is: no padded copy of the frame)
fn fir_frame(x: &[f32], h: &[f32], y: &mut [f32], spl: usize, sub: bool, mask: &[bool], range: (usize, usize)) {
    let hl = h.len() / 2;
    let n = x.len();
    let (k0, k1) = range;
    y.par_chunks_mut(spl).enumerate().for_each(|(l, yl)| {
        if !mask[l] || k1 <= k0 {
            return;
        }
        let (a, b) = (l * spl + k0, l * spl + k1);
        if a >= hl && b + hl <= n {
            fir_sym(&x[a - hl..b + hl], h, &mut yl[k0..k1]);
        } else {
            let pad: Vec<f32> = (0..b - a + 2 * hl).map(|i| x[((a + i) as i64 - hl as i64).clamp(0, n as i64 - 1) as usize]).collect();
            fir_sym(&pad, h, &mut yl[k0..k1]);
        }
        if sub {
            for (v, &xv) in yl[k0..k1].iter_mut().zip(&x[a..b]) {
                *v = xv - *v;
            }
        }
    });
}

/// Cubic read from the ring at fractional position p (wraps).
#[inline]
fn ring_at(ring: &[f32], p: f64) -> f32 {
    let len = ring.len();
    let fl = p.floor();
    let t = (p - fl) as f32;
    let i = (fl as i64).rem_euclid(len as i64) as usize;
    let (y0, y1, y2, y3) = if i >= 1 && i + 2 < len {
        (ring[i - 1], ring[i], ring[i + 1], ring[i + 2])
    } else {
        let g = |o: i64| ring[(i as i64 + o).rem_euclid(len as i64) as usize];
        (g(-1), g(0), g(1), g(2))
    };
    cubic(y0, y1, y2, y3, t)
}

#[inline(always)]
fn cubic(y0: f32, y1: f32, y2: f32, y3: f32, t: f32) -> f32 {
    let c1 = 0.5 * (y2 - y0);
    let c2 = y0 - 2.5 * y1 + 2.0 * y2 - 0.5 * y3;
    let c3 = 0.5 * (y3 - y0) + 1.5 * (y1 - y2);
    ((c3 * t + c2) * t + c1) * t + y1
}

/// One output line of B read from the ring at `p0 + j·step` (ring positions, wrapping).
fn ring_line(ring: &[f32], p0: f64, step: f64, o: &mut [f32]) {
    let rl = ring.len() as f64;
    let p0 = p0.rem_euclid(rl);
    let p_end = p0 + o.len() as f64 * step;
    if p0 >= 1.0 && p_end + 3.0 < rl {
        // no wrap inside this line: direct indexed cubic
        for (j, v) in o.iter_mut().enumerate() {
            let p = p0 + j as f64 * step;
            let i = p as usize;
            let w = &ring[i - 1..i + 3];
            *v = cubic(w[0], w[1], w[2], w[3], (p - i as f64) as f32);
        }
    } else {
        for (j, v) in o.iter_mut().enumerate() {
            *v = ring_at(ring, p0 + j as f64 * step);
        }
    }
}

/// Everything the per-line renderer reads (shared across threads).
struct Rc<'a> {
    a: &'a [f32],
    b: &'a [f32],
    zr: &'a [f32],
    zi: &'a [f32],
    ya: &'a [f32],
    yb: &'a [f32],
    xs: &'a [f32],
    ys: &'a [f32],
    xl_tab: &'a [f32],
    dy_tab: &'a [f32],
    bgates: &'a [(Vec<f32>, usize, usize); 3],
    line_gate: &'a [i8],
    pic: &'a [(usize, usize)],
    vbi_win: &'a [(usize, usize)],
    vbi_fade: usize,
    vbi_blank: bool,
    sc: &'a [(f32, f32)],
    bs: &'a [f32],
    bc: &'a [f32],
    /// (v0.8.133) the reference: each line's pulses and burst, the templates, the burst's
    /// envelope and range, the reference's V-switch per line
    ref_lines: &'a [(u8, u8, bool)],
    half_tmpl: &'a [Vec<f32>; 4],
    burst_env: &'a [f32],
    brange: (usize, usize),
    alt: &'a [f32],
    burst_amp: f32,
    pal: bool,
    /// Per line: chroma-key projection coefficients (X = x1·Zr + x2·Zi, Y = y1·Zr + y2·Zi).
    keyc: &'a [[f32; 4]],
    /// Per line: border chroma envelope (nominal frame, volts).
    bordz: &'a [(f32, f32)],
    spl: usize,
    vb: f32,
    span: f32,
    pass: bool,
    secam: bool,
    rp: Rp,
}

impl Rc<'_> {
    /// (v0.8.133) The reference's line `l` into `out`: its half-line pulses and its burst (the
    /// nominal subcarrier, the reference's V-switch).
    fn reference(&self, l: usize, out: &mut [f32]) {
        let (f, s, burst) = self.ref_lines[l];
        let half = self.spl / 2;
        out[..half].copy_from_slice(&self.half_tmpl[f as usize][..half]);
        out[half..].copy_from_slice(&self.half_tmpl[s as usize][..self.spl - half]);
        if burst && !self.secam {
            let (s0, c0) = self.sc[l];
            let (a, alt) = (self.burst_amp, self.alt[l]);
            for k in self.brange.0..self.brange.1 {
                let sn = s0 * self.bc[k] + c0 * self.bs[k];
                let cs = c0 * self.bc[k] - s0 * self.bs[k];
                let v = if self.pal { a * std::f32::consts::FRAC_1_SQRT_2 * (-sn + alt * cs) } else { -a * sn };
                out[k] += self.burst_env[k] * v;
            }
        }
    }

    /// Render line `l` (0-based) for mixer state `st` into `out`: studio — the reference, the
    /// pictures blended into it over the gate, the vertical interval's data (see `vbi_mode`);
    /// pass-through — the whole line switched. Returns the key's sum over the line's picture
    /// (B's share of each sample; 0 outside the keys).
    fn line(&self, st: Xs, l: usize, out: &mut [f32], s: &mut Scr) -> f32 {
        let spl = self.spl;
        if self.pass {
            return self.mix_into(st, l, 0, spl, out, s);
        }
        self.reference(l, out);
        let mut cov = 0.0;
        let gi = self.line_gate[l];
        if gi >= 0 && (st.is_a() || st.is_b()) {
            // (a bus on air: its picture blended straight in)
            let (ref g, ka, kb) = self.bgates[gi as usize];
            let o = l * spl;
            let src = if st.is_b() { &self.b[o + ka..o + kb] } else { &self.a[o + ka..o + kb] };
            for ((o, &v), &gv) in out[ka..kb].iter_mut().zip(src).zip(&g[ka..kb]) {
                *o += gv * (v - *o);
            }
        } else if gi >= 0 {
            let (ref g, ka, kb) = self.bgates[gi as usize];
            let mut mix = std::mem::take(&mut s.mix);
            let m = &mut mix[..kb - ka];
            cov = self.mix_into(st, l, ka, kb, m, s);
            for ((o, &v), &gv) in out[ka..kb].iter_mut().zip(m.iter()).zip(&g[ka..kb]) {
                *o += gv * (v - *o);
            }
            s.mix = mix;
        }
        let (k0, k1) = self.vbi_win[l];
        if k1 > k0 && !self.vbi_blank {
            // the programme source's data (blanked: the reference's blanking as it is)
            let o = l * spl;
            let src = if st.b_air() { &self.b[o..o + spl] } else { &self.a[o..o + spl] };
            let f = self.vbi_fade as f32;
            for k in k0..k1 {
                let u = ((k - k0) as f32 / f).min((k1 - 1 - k) as f32 / f).clamp(0.0, 1.0);
                let w = 0.5 - 0.5 * (std::f32::consts::PI * u).cos();
                out[k] += w * (src[k] - out[k]);
            }
        }
        cov
    }

    /// The mixer's output for samples `ka..kb` of line `l` (state `st`) into `m`; returns the
    /// key's sum over the picture's samples among them (0 outside the keys).
    fn mix_into(&self, st: Xs, l: usize, ka: usize, kb: usize, m: &mut [f32], s: &mut Scr) -> f32 {
        let o = l * self.spl;
        let ar = &self.a[o + ka..o + kb];
        let br = &self.b[o + ka..o + kb];
        if st.is_a() {
            m.copy_from_slice(ar);
            return 0.0;
        }
        if st.is_b() {
            m.copy_from_slice(br);
            return 0.0;
        }
        let (vb, span, t) = (self.vb, self.span, st.t);
        let yar = &self.ya[o + ka..o + kb];
        let ybr = &self.yb[o + ka..o + kb];
        let rp = self.rp;
        match st.kind {
            Kind::Cut => m.copy_from_slice(ar),
            Kind::Mix => {
                if self.secam {
                    let (ca, cb) = (t < 0.5, t >= 0.5);
                    for j in 0..m.len() {
                        let lum = yar[j] + t * (ybr[j] - yar[j]);
                        let ch = if ca {
                            ar[j] - yar[j]
                        } else if cb {
                            br[j] - ybr[j]
                        } else {
                            0.0
                        };
                        m[j] = lum + ch;
                    }
                } else {
                    for j in 0..m.len() {
                        m[j] = ar[j] + t * (br[j] - ar[j]);
                    }
                }
            }
            Kind::Add => {
                let ga = (2.0 * (1.0 - t)).min(1.0);
                let gb = (2.0 * t).min(1.0);
                let clip = vb + 1.1 * span;
                if self.secam {
                    for j in 0..m.len() {
                        let lum = vb + ga * (yar[j] - vb) + gb * (ybr[j] - vb);
                        let ch = if t < 0.5 { ar[j] - yar[j] } else { br[j] - ybr[j] };
                        m[j] = (lum + ch).min(clip);
                    }
                } else {
                    for j in 0..m.len() {
                        m[j] = (vb + ga * (ar[j] - vb) + gb * (br[j] - vb)).min(clip);
                    }
                }
            }
            Kind::Nam => {
                let ga = (2.0 * (1.0 - t)).min(1.0);
                let gb = (2.0 * t).min(1.0);
                let inv_x = 1.0 / (0.02 * span);
                for j in 0..m.len() {
                    let w = (0.5 + (gb * (ybr[j] - vb) - ga * (yar[j] - vb)) * inv_x).clamp(0.0, 1.0);
                    let va = vb + ga * (ar[j] - vb);
                    let vbb = vb + gb * (br[j] - vb);
                    m[j] = va + w * (vbb - va);
                }
            }
            Kind::Wipe => self.wipe(st, l, ka, kb, ar, br, m, s),
            Kind::LKey => {
                let k = &mut s.k[..kb - ka];
                let inv_span = 1.0 / span;
                let (clip, gain) = (rp.key_clip, rp.key_gain);
                // (the key source inverted before the clip: the clip stays the threshold)
                let (k_sign, k_off) = if rp.key_inv { (-1.0, 1.0) } else { (1.0, 0.0) };
                for j in 0..m.len() {
                    let lum = k_off + k_sign * (ybr[j] - vb) * inv_span;
                    k[j] = ((lum - clip) * gain).clamp(0.0, 1.0);
                }
                self.masked(l, ka, k);
                if self.secam {
                    // (FM chroma is not mixed: the luma faded, the chroma switched half way)
                    for j in 0..m.len() {
                        let w = t * k[j];
                        let lum = yar[j] + w * (ybr[j] - yar[j]);
                        let ch = if w >= 0.5 { br[j] - ybr[j] } else { ar[j] - yar[j] };
                        m[j] = lum + ch;
                    }
                } else {
                    for j in 0..m.len() {
                        m[j] = ar[j] + t * k[j] * (br[j] - ar[j]);
                    }
                }
                return self.coverage(l, ka, kb, t, &s.k[..kb - ka]);
            }
            Kind::CKey => {
                if self.secam {
                    m.copy_from_slice(ar);
                    return 0.0;
                }
                let k = &mut s.k[..kb - ka];
                let [x1, x2, y1, y2] = self.keyc[l];
                let zr = &self.zr[o + ka..o + kb];
                let zi = &self.zi[o + ka..o + kb];
                for j in 0..m.len() {
                    let xx = x1 * zr[j] + x2 * zi[j];
                    let yy = y1 * zr[j] + y2 * zi[j];
                    let kraw = (xx - yy.abs() * rp.ck_cot) * (1.0 / 0.443);
                    let matte = ((kraw - rp.ck_clip) * rp.ck_gain).clamp(0.0, 1.0);
                    k[j] = if rp.key_inv { matte } else { 1.0 - matte };
                }
                self.masked(l, ka, k);
                for j in 0..m.len() {
                    m[j] = ar[j] + t * k[j] * (br[j] - ar[j]);
                }
                return self.coverage(l, ka, kb, t, &s.k[..kb - ka]);
            }
        }
        0.0
    }

    /// The wipe: the generator's waveform against the T level, the soft edge and the border,
    /// the key signals band-limited.
    #[allow(clippy::too_many_arguments)]
    fn wipe(&self, st: Xs, l: usize, ka: usize, kb: usize, ar: &[f32], br: &[f32], m: &mut [f32], s: &mut Scr) {
        let rp = self.rp;
        let len = kb - ka;
        rp.wg.line(&self.xl_tab[ka..kb], &self.dy_tab[ka..kb], self.ys[l], m);
        let sft = rp.soft.max(1e-3);
        let bw = rp.border;
        let th = st.t * (1.0 + sft + bw) - 0.5 * (sft + bw);
        let inv_s = 1.0 / sft;
        let hb = 0.5 * bw;
        let (wsign, woff) = if st.rev { (-1.0, 1.0) } else { (1.0, 0.0) };
        let (kv, ko) = (&mut s.k[..len], &mut s.k2[..len]);
        let (mut lo, mut hi, mut bmax) = (1.0f32, 0.0f32, 0.0f32);
        for j in 0..len {
            let d = woff + wsign * m[j] - th;
            let v = (0.5 - (d + hb) * inv_s).clamp(0.0, 1.0);
            let a = (0.5 + (d - hb) * inv_s).clamp(0.0, 1.0);
            let b = (1.0 - a - v).max(0.0);
            kv[j] = v;
            ko[j] = b;
            lo = lo.min(v);
            hi = hi.max(v);
            bmax = bmax.max(b);
        }
        // (an edge on the line: the key processor's bandwidth)
        if hi - lo > 1e-6 || bmax > 0.0 {
            key_filter(kv, &mut s.f);
            if bmax > 0.0 {
                key_filter(ko, &mut s.f);
            }
            for (v, b) in kv.iter_mut().zip(ko.iter_mut()) {
                *v = v.clamp(0.0, 1.0);
                *b = b.clamp(0.0, 1.0 - *v);
            }
        }
        // (a line all A or all B, or with no border on it: the plain sums)
        if bmax == 0.0 {
            if hi == 0.0 {
                m.copy_from_slice(ar);
            } else if lo == 1.0 {
                m.copy_from_slice(br);
            } else {
                for j in 0..len {
                    let v = kv[j];
                    m[j] = (1.0 - v) * ar[j] + v * br[j];
                }
            }
            return;
        }
        for j in 0..len {
            let (v, b) = (kv[j], ko[j]);
            m[j] = (1.0 - v - b) * ar[j] + v * br[j];
        }
        // (the border, made only where it is: luma and chroma on the reference's subcarrier)
        let bl = self.vb + self.span * rp.border_luma;
        let (bzr, bzi) = self.bordz[l];
        let (s0, c0) = self.sc[l];
        let (bsr, bcr) = (&self.bs[ka..kb], &self.bc[ka..kb]);
        for j in 0..len {
            let b = ko[j];
            if b > 0.0 {
                let sn = s0 * bcr[j] + c0 * bsr[j];
                let cs = c0 * bcr[j] - s0 * bsr[j];
                m[j] += b * (bl + bzr * cs - bzi * sn);
            }
        }
    }

    /// (v0.8.133) The key's sum (faded by T) over the picture's samples of line `l` among
    /// `ka..kb` (`k` from `ka`).
    fn coverage(&self, l: usize, ka: usize, kb: usize, t: f32, k: &[f32]) -> f32 {
        let (pa, pb) = self.pic[l];
        let (a, b) = (pa.max(ka), pb.min(kb));
        if b <= a {
            return 0.0;
        }
        // (partial sums in eight lanes, which vectorise)
        let k = &k[a - ka..b - ka];
        let mut acc = [0.0f32; 8];
        let ch = k.chunks_exact(8);
        let rest: f32 = ch.remainder().iter().sum();
        for c in ch {
            for i in 0..8 {
                acc[i] += c[i];
            }
        }
        t * (acc.iter().sum::<f32>() + rest)
    }

    /// (v0.8.133) The key mask on a line's key `k` (from sample `ka`): the box's window across
    /// times its window down, through the mask's mode.
    fn masked(&self, l: usize, ka: usize, k: &mut [f32]) {
        let mk = self.rp.mask;
        if mk.mode == 0 {
            return;
        }
        let my = Mask::win(self.ys[l], mk.t, mk.b, mk.isy);
        let xs = &self.xs[ka..ka + k.len()];
        for (kv, &x) in k.iter_mut().zip(xs) {
            *kv = mk.apply(*kv, Mask::win(x, mk.l, mk.r, mk.isx) * my);
        }
    }
}

/// (v0.8.133) B's luma over its picture (1 % and 99 % of its samples, % of black … white) and,
/// with its chroma envelope (`z`: the envelope's real and imaginary parts and the reference's
/// V-switch per line), its strongest hue (vectorscope °): what the keys are aimed by. Every
/// fourth line and sample.
fn aim(yb: &[f32], z: Option<(&[f32], &[f32], &[f32])>, pic: &[(usize, usize)], spl: usize, vb: f32, span: f32) -> (f32, f32, f32) {
    let mut hist = [0u32; 101];
    let mut hue = [0.0f32; 36];
    let mut cnt = 0u32;
    for (l, &(ka, kb)) in pic.iter().enumerate().step_by(4) {
        if kb < ka + 32 {
            continue;
        }
        let o = l * spl;
        for k in (ka + 8..kb - 8).step_by(4) {
            let y = (100.0 * (yb[o + k] - vb) / span).round().clamp(0.0, 100.0) as usize;
            hist[y] += 1;
            cnt += 1;
            if let Some((zr, zi, alt)) = z {
                let (u, v) = (-zi[o + k] / span, alt[l] * zr[o + k] / span);
                let m2 = u * u + v * v;
                if m2 > 0.05 * 0.05 {
                    let a = v.atan2(u).to_degrees().rem_euclid(360.0);
                    hue[((a / 10.0) as usize).min(35)] += m2;
                }
            }
        }
    }
    if cnt == 0 {
        return (f32::NAN, f32::NAN, f32::NAN);
    }
    let q = |f: f32| -> f32 {
        let target = (f * cnt as f32) as u32;
        let mut acc = 0;
        for (i, &h) in hist.iter().enumerate() {
            acc += h;
            if acc > target {
                return i as f32;
            }
        }
        100.0
    };
    let (pk, &pw) = hue.iter().enumerate().fold((0, &0.0f32), |a, b| if b.1 > a.1 { b } else { a });
    let h = if pw <= 0.0 {
        f32::NAN
    } else {
        // (the peak bin and its neighbours, their centres weighted)
        let (mut c, mut s) = (0.0f32, 0.0f32);
        for d in [35, 0, 1] {
            let i = (pk + d) % 36;
            let a = ((i as f32 + 0.5) * 10.0).to_radians();
            c += hue[i] * a.cos();
            s += hue[i] * a.sin();
        }
        s.atan2(c).to_degrees().rem_euclid(360.0)
    };
    (q(0.01), q(0.99), h)
}

impl Stage for Switcher {
    fn inputs(&self) -> &'static [&'static str] {
        &[wire::VIDEO, wire::B_VIDEO]
    }
    fn params(&self) -> &ParamSet {
        &self.p
    }
    fn params_mut(&mut self) -> &mut ParamSet {
        &mut self.p
    }
    fn reset(&mut self, std: &Standard) {
        self.rebuild(std);
    }
    fn set_salt(&mut self, salt: u64) {
        self.rng = Rng(ntsc_base::dsp::salted(0x5157_C4E2_0BAD_F00D, salt));
    }

    fn process(&mut self, ctx: &Ctx, blk: &mut Block) {
        self.process_inner(ctx, blk);
    }
    fn readout(&mut self) -> Option<Vec<f32>> {
        std::mem::take(&mut self.fresh).then(|| self.live.clone())
    }
}

impl Switcher {
    /// One frame through the mixer (see the module docs for the signal flow).
    fn process_inner(&mut self, ctx: &Ctx, blk: &mut Block) {
        if ctx.std.system != self.std.system || ctx.std.spl != self.std.spl {
            self.rebuild(ctx.std);
        }
        let std = self.std.clone();
        let spl = std.spl;
        let lines = std.lines;
        let n = spl * lines;
        if blk.video.len() != n {
            return;
        }
        let mode = self.p.idx("mode");
        let new = self.advance_state((1.0 / std.frame_rate) as f32);
        let prev = self.prev.unwrap_or(new);
        self.prev = Some(new);
        let secam = std.color == ColorSystem::Secam;
        let pal = std.color == ColorSystem::Pal;
        // ((v0.8.133) the live values: the take, the lever, the effect; the rest below)
        self.fresh = true;
        self.live.fill(f32::NAN);
        self.live[live::T] = self.t_eff;
        self.live[live::AUTO] = if self.auto_active {
            1.0
        } else if self.paused {
            2.0
        } else {
            0.0
        };
        self.live[live::LEVER] = self.attached as u8 as f32;
        self.live[live::MODE] = mode as f32;
        let b_ok = blk.wire(wire::B_VIDEO).is_some_and(|b| b.len() == n);
        self.live[live::B_IN] = b_ok as u8 as f32;
        // (no picture on B: A passes)
        self.live[live::ON_AIR] = if !b_ok || (mode == 0) {
            0.0
        } else {
            match new.kind {
                Kind::Cut => (new.t >= 0.5) as u8 as f32,
                Kind::CKey if secam => 0.0,
                _ => 2.0,
            }
        };
        let Some(bin) = blk.wire(wire::B_VIDEO).filter(|b| b.len() == n) else {
            self.ring_n = 0;
            return;
        };
        let p = self.p.clone();
        // ---- B's time base ----
        let nn = n as f64;
        let tmode = p.idx("b_timing");
        let free = tmode == 1;
        let hd = p.get("h_phase") as f64 * 1e-6 * std.fs;
        let vd = if tmode != 0 { p.get("v_phase").round() as f64 * spl as f64 } else { 0.0 };
        // the delay B reaches the output with (samples): free-running, growing with the slip
        // (always from the past: 40 … N + 40); held (genlocked, line-locked), as set — B late
        // positive, early by up to half a line read within this frame, early by more from
        // the frame before
        let eps = if free { p.get("drift") as f64 / std.field_rate } else { 0.0 };
        let (d_frame, shift) = if free {
            let d0 = hd + vd + self.d_drift;
            self.d_drift = (self.d_drift + eps * nn).rem_euclid(nn);
            let d = d0.rem_euclid(nn);
            (if d < 40.0 { d + nn } else { d }, d0)
        } else {
            self.d_drift = 0.0;
            let d = hd + vd;
            (if d < -0.5 * spl as f64 { d + nn } else { d }, d)
        };
        let direct_b = !free && d_frame == 0.0;
        if !direct_b {
            // B's history (kept while it is re-timed: taking it then shows the frames it had);
            // re-timing starts with the frame in every slot — no black, no stale frames
            let slot = ((self.ring_w / n as u64) % 3) as usize;
            if self.ring_n == 0 {
                for s in 0..3 {
                    self.ring[s * n..(s + 1) * n].copy_from_slice(bin);
                }
            } else {
                self.ring[slot * n..(slot + 1) * n].copy_from_slice(bin);
            }
            self.ring_w += n as u64;
            self.ring_n = (self.ring_n + 1).min(3);
            self.live[live::B_SHIFT] = (((shift + 0.5 * nn).rem_euclid(nn) - 0.5 * nn) / spl as f64) as f32;
        } else {
            self.ring_n = 0;
        }
        // ---- the inputs' bursts against the reference (the figures even in bypass) ----
        let sc: Vec<(f32, f32)> = (0..lines)
            .map(|l| {
                let ph = 2.0 * PI * std.sc_phase(ctx.abs_start + (l * spl) as u64);
                (ph.sin() as f32, ph.cos() as f32)
            })
            .collect();
        let alt: Vec<f32> = (0..lines).map(|l| if pal { std.pal_vswitch(ctx.frame, l) } else { 1.0 }).collect();
        let err = p.get("sc_err") as f64 * PI / 180.0;
        let ue = (err.cos() as f32, err.sin() as f32);
        let mut map_a = [1.0f32, 0.0, 0.0, 0.0];
        let mut map_b = [ue.0, ue.1, 0.0, 0.0];
        if !secam {
            let cf = p.idx("cframe").min(CFRAMES.len() - 1);
            let a = &blk.video;
            let ia = analyse_bursts(a, &std, self.burst_win, &self.burst_w, &self.burst_line, &sc, &self.base_s, &self.base_c, ctx.frame);
            let fa = framing(&std, &ia, 0.0, &alt, cf, (1.0, 0.0), self.burst_win);
            map_a = fa.map;
            self.live[live::A_SC] = fa.sc;
            self.live[live::A_VFLIP] = fa.vflip;
            self.live[live::A_TURN] = fa.turn;
            if free {
                // (its subcarrier runs off: no colour framing, the SC error's turn alone)
                self.live[live::B_TURN] = if is_identity(&map_b) { f32::NAN } else { p.get("sc_err") };
            } else {
                let ib = analyse_bursts(bin, &std, self.burst_win, &self.burst_w, &self.burst_line, &sc, &self.base_s, &self.base_c, ctx.frame);
                let fb = framing(&std, &ib, d_frame, &alt, cf, ue, self.burst_win);
                map_b = fb.map;
                self.live[live::B_SC] = fb.sc;
                self.live[live::B_VFLIP] = fb.vflip;
                self.live[live::B_TURN] = fb.turn;
            }
        }
        if mode == 0 {
            // A (bypass): A untouched
            return;
        }
        let pass = p.idx("sync_mode") == 1;
        let hot = p.idx("cut_type") == 1;
        let vbi_blank = p.idx("vbi_mode") == 1;
        // ---- B as the mixer sees it: re-timed ----
        let mut b_buf = !direct_b;
        if !direct_b {
            let ring = &self.ring;
            let rl = ring.len() as f64;
            // (the frame's first sample in the ring)
            let base = ((self.ring_w - n as u64) % ring.len() as u64) as f64;
            if free {
                // out(n) = B(n − d(n)), d(n) = d0 + slip·t, wrapped per line into [40, N + 40)
                let d0 = d_frame;
                let step = 1.0 - eps;
                self.bbuf.par_chunks_mut(spl).enumerate().for_each(|(l, o)| {
                    let ls = (l * spl) as f64;
                    let mut d = (d0 + eps * ls).rem_euclid(nn);
                    if d < 40.0 {
                        d += nn;
                    }
                    let mut p0 = base + ls - d;
                    if p0 < 0.0 {
                        p0 += rl;
                    }
                    ring_line(ring, p0, step, o);
                });
            } else if d_frame.fract() == 0.0 {
                // a whole number of samples: copied (an early B's end from the frame's start)
                let di = d_frame as i64;
                let (rlu, b0) = (ring.len() as i64, base as i64);
                let mut m = 0i64;
                while m < n as i64 {
                    let mut src = m - di;
                    // (the run up to the frame's end, or to where the source wraps)
                    let mut run = n as i64 - m;
                    if src >= n as i64 {
                        src -= n as i64;
                    } else if src < n as i64 && src + run > n as i64 {
                        run = n as i64 - src;
                    }
                    let pos = (b0 + src).rem_euclid(rlu);
                    let run = run.min(rlu - pos);
                    let (m0, p0) = (m as usize, pos as usize);
                    self.bbuf[m0..m0 + run as usize].copy_from_slice(&ring[p0..p0 + run as usize]);
                    m += run;
                }
            } else {
                // a fixed delay: one interpolation phase for every sample — Catmull-Rom's
                // weights for it (the source's sample before, its own, the two after)
                let nd = -d_frame;
                let df = nd.floor();
                let t = (nd - df) as f32;
                let w = [t * (-0.5 + t * (1.0 - 0.5 * t)), 1.0 + t * t * (-2.5 + 1.5 * t), t * (0.5 + t * (2.0 - 1.5 * t)), t * t * (-0.5 + 0.5 * t)];
                let (di, rlu, b0, ni) = (df as i64, ring.len() as i64, base as i64, n as i64);
                self.bbuf.par_chunks_mut(spl).enumerate().for_each(|(l, o)| {
                    // (the line's first sample's source in the frame: before it, the frame before;
                    // from its end — B early —, the frame's start)
                    let s0 = (l * spl) as i64 + di;
                    let (lo, hi) = (s0 - 1, s0 + spl as i64 + 2);
                    if hi <= ni && b0 + lo >= 0 && b0 + hi <= rlu {
                        let r = &ring[(b0 + lo) as usize..(b0 + hi) as usize];
                        for (j, v) in o.iter_mut().enumerate() {
                            *v = w[0] * r[j] + w[1] * r[j + 1] + w[2] * r[j + 2] + w[3] * r[j + 3];
                        }
                    } else {
                        let at = |q: i64| ring[(b0 + if q >= ni { q - ni } else { q }).rem_euclid(rlu) as usize];
                        for (j, v) in o.iter_mut().enumerate() {
                            let q = s0 + j as i64;
                            *v = w[0] * at(q - 1) + w[1] * at(q) + w[2] * at(q + 1) + w[3] * at(q + 2);
                        }
                    }
                });
            }
        }
        let kinds = [prev.kind, new.kind];
        let any = |k: Kind| kinds.contains(&k);
        let keying = any(Kind::LKey) || any(Kind::CKey);
        let need_z = !secam && any(Kind::CKey);
        let need_yb = any(Kind::LKey) || any(Kind::Nam) || (secam && (any(Kind::Mix) || any(Kind::Add)));
        let need_ya = any(Kind::Nam) || (secam && (any(Kind::Mix) || any(Kind::Add) || any(Kind::LKey)));
        // the lines and samples of the inputs that matter: the pictures (studio), all
        // (pass-through)
        let mask: Vec<bool> = (0..lines).map(|l| pass || self.line_gate[l] >= 0).collect();
        let range = if pass { (0, spl) } else { (self.gates[0].1, self.gates[0].2) };
        // (SECAM: the blend's gates start before the picture, at the back porch's carrier)
        let srange = if pass { (0, spl) } else { (self.bgates[0].1, self.bgates[0].2) };
        let mut a_buf = false;
        let mut z_ok = false;
        if !secam {
            // B: the colour framing / SC error, and the chroma key's envelope
            if !is_identity(&map_b) || need_z {
                chroma_pass(
                    if b_buf { &self.bbuf } else { bin },
                    spl,
                    &sc,
                    &self.base_s,
                    &self.base_c,
                    &self.lpf,
                    &mask,
                    range,
                    map_b,
                    &mut self.btmp,
                    &mut self.zr,
                    &mut self.zi,
                    &mut self.yb,
                );
                std::mem::swap(&mut self.bbuf, &mut self.btmp);
                b_buf = true;
                z_ok = true;
            } else if need_yb || keying {
                // luma only: real band-pass (same response as the complex pass)
                fir_frame(if b_buf { &self.bbuf } else { bin }, &self.bp, &mut self.yb, spl, true, &mask, range);
            }
            // A: its colour framing
            if !is_identity(&map_a) {
                chroma_pass(
                    &blk.video,
                    spl,
                    &sc,
                    &self.base_s,
                    &self.base_c,
                    &self.lpf,
                    &mask,
                    range,
                    map_a,
                    &mut self.abuf,
                    &mut self.azr,
                    &mut self.azi,
                    &mut self.ya,
                );
                a_buf = true;
            } else if need_ya {
                fir_frame(&blk.video, &self.bp, &mut self.ya, spl, true, &mask, range);
            }
        } else {
            // (chroma key is not possible on SECAM — FM chroma has no
            // fixed hue phase — so a chroma keyer passes A unchanged)
            if need_yb || keying {
                fir_frame(if b_buf { &self.bbuf } else { bin }, &self.luma_lpf, &mut self.yb, spl, false, &mask, srange);
            }
            if need_ya {
                fir_frame(&blk.video, &self.luma_lpf, &mut self.ya, spl, false, &mask, srange);
            }
        }
        let span = std.v_white - std.v_black;
        // ---- per-line key / border constants (the reference's subcarrier and V-switch) ----
        let hue = p.get("ck_hue") * std::f32::consts::PI / 180.0;
        let (sh, ch) = hue.sin_cos();
        let is = 1.0 / span;
        let keyc: Vec<[f32; 4]> = alt.iter().map(|&al| [al * sh * is, -ch * is, al * ch * is, sh * is]).collect();
        let bh = p.get("border_hue") * std::f32::consts::PI / 180.0;
        let bsat = if secam { 0.0 } else { p.get("border_sat") };
        let (bu, bv) = (bsat * bh.cos(), bsat * bh.sin());
        let bordz: Vec<(f32, f32)> = alt.iter().map(|&al| (span * al * bv, -span * bu)).collect();
        let acc = p.get("ck_accept").clamp(10.0, 180.0) * std::f32::consts::PI / 180.0;
        let wg = Wg::new(&p);
        if any(Kind::Wipe) {
            wg.tables(&self.xs, &mut self.xl_tab, &mut self.dy_tab);
        }
        let rp = Rp {
            wg,
            mask: Mask::new(&p),
            soft: p.get("soft"),
            border: p.get("border"),
            border_luma: p.get("border_luma"),
            key_clip: p.get("key_clip"),
            key_gain: p.get("key_gain"),
            key_inv: p.on("key_invert"),
            ck_cot: 1.0 / (0.5 * acc).tan().max(1e-3),
            ck_clip: p.get("ck_clip"),
            ck_gain: p.get("ck_gain"),
        };
        // ---- switch timing ----
        let discrete = prev.kind != new.kind || prev.rev != new.rev || (prev.kind == Kind::Cut && prev.t != new.t);
        let continuous = !discrete && prev.t != new.t;
        let split: Option<usize> = (hot && discrete).then(|| ((self.rng.uniform() as f64 * nn) as usize).min(n - 1));
        let interp = hot && continuous;
        let mid = Xs { t: 0.5 * (prev.t + new.t), ..new };
        // (SMPTE RP 168's switching point: 525 line 10, 625 line 6, 30 µs in; field 2's)
        let sp1 = if std.scan == Scan::L525 { 9 } else { 5 };
        let sp2 = sp1 + lines.div_ceil(2);
        let ks_vi = ((std.lead as f64 + 30e-6 * std.fs).round() as usize).min(spl - 1);
        let st_of = |l: usize| -> Xs {
            if prev == new {
                new
            } else if hot {
                match split {
                    Some(s) if l < s / spl => prev,
                    _ if interp => Xs { t: prev.t + (new.t - prev.t) * (l + 1) as f32 / lines as f32, ..new },
                    _ => new,
                }
            } else if l < sp1 {
                prev
            } else if continuous && l < sp2 {
                mid
            } else {
                new
            }
        };
        let mut out = std::mem::take(&mut self.out);
        out.resize(n, 0.0);
        let rc = Rc {
            a: if a_buf { &self.abuf } else { &blk.video },
            b: if b_buf { &self.bbuf } else { bin },
            zr: &self.zr,
            zi: &self.zi,
            ya: &self.ya,
            yb: &self.yb,
            xs: &self.xs,
            ys: &self.ys,
            xl_tab: &self.xl_tab,
            dy_tab: &self.dy_tab,
            bgates: &self.bgates,
            line_gate: &self.line_gate,
            pic: &self.pic,
            vbi_win: &self.vbi_win,
            vbi_fade: self.vbi_fade,
            vbi_blank,
            sc: &sc,
            bs: &self.base_s,
            bc: &self.base_c,
            ref_lines: &self.ref_lines[(ctx.frame % 2) as usize],
            half_tmpl: &self.half_tmpl,
            burst_env: &self.burst_env,
            brange: self.brange,
            alt: &alt,
            burst_amp: std.burst_amp,
            pal,
            keyc: &keyc,
            bordz: &bordz,
            spl,
            vb: std.v_black,
            span,
            pass,
            secam,
            rp,
        };
        let keyed: f32 = out.par_chunks_mut(spl).enumerate().map_init(|| Scr::new(spl), |s, (l, o)| rc.line(st_of(l), l, o, s)).sum();
        // the lines where the state changes part way: the state before up to the sample
        let mut scr = Scr::new(spl);
        let mut tmp = vec![0.0f32; spl];
        let mut patch = |l: usize, ks: usize, before: Xs, transient: bool| {
            rc.line(before, l, &mut tmp, &mut scr);
            let o = &mut out[l * spl..(l + 1) * spl];
            let jump = o[ks] - tmp[ks];
            o[..ks].copy_from_slice(&tmp[..ks]);
            // (a hot cut: the crosspoint's switching transient — charge injection, ~100 ns)
            if transient && jump.abs() > 0.005 {
                let s = l * spl + ks;
                let tau = 100e-9 * std.fs;
                let amp = 0.06 * jump.signum();
                for (m, v) in out[s..(s + 12).min(n)].iter_mut().enumerate() {
                    *v += amp * (-(m as f64) / tau).exp() as f32;
                }
            }
        };
        if let Some(s) = split {
            patch(s / spl, s % spl, prev, true);
        } else if !hot && prev != new {
            patch(sp1, ks_vi, prev, false);
            if continuous {
                patch(sp2, ks_vi, mid, false);
            }
        }
        if matches!(new.kind, Kind::LKey | Kind::CKey) && !(new.kind == Kind::CKey && secam) {
            self.live[live::KEY] = 100.0 * keyed / self.pic_n;
        }
        // (what the keys are aimed by: B's luma, its strongest hue)
        if matches!(new.kind, Kind::LKey | Kind::CKey) {
            let z = (z_ok && new.kind == Kind::CKey).then(|| (&self.zr[..], &self.zi[..], &alt[..]));
            let (lo, hi, h) = aim(&self.yb, z, &self.pic, spl, std.v_black, span);
            self.live[live::B_LO] = lo;
            self.live[live::B_HI] = hi;
            self.live[live::B_HUE] = h;
        }
        std::mem::swap(&mut blk.video, &mut out);
        self.out = out;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use ntsc_base::standard::System;

    /// Three frames of flat A (0.30 V) and B (0.55 V) through a mixer with the settings `kv`;
    /// the last frame's output and the mixer.
    fn flat(std: &Standard, kv: &[(&str, f32)]) -> (Vec<f32>, Switcher) {
        let n = std.samples_per_frame();
        let mut s = Switcher::new(std);
        for &(k, v) in kv {
            s.p.set(k, v);
        }
        let mut out = Vec::new();
        for f in 0..3u64 {
            let ctx = Ctx { std, frame: f, abs_start: f * n as u64 };
            let mut b = Block { video: vec![0.30; n], ..Block::new() };
            b.set_wire(wire::B_VIDEO, vec![0.55; n]);
            s.process(&ctx, &mut b);
            out = b.video;
        }
        (out, s)
    }

    /// The picture's samples well inside the active area (line, sample) with their picture
    /// position (x across, y down; 0…1).
    fn picture(s: &Switcher) -> Vec<(usize, usize, f32, f32)> {
        let mut v = Vec::new();
        for l in 0..s.std.lines {
            if s.line_gate[l] != 0 {
                continue;
            }
            let (ref g, ka, kb) = s.gates[0];
            for k in (ka..kb).step_by(7) {
                if g[k] > 0.999 {
                    v.push((l, k, s.xs[k], s.ys[l]));
                }
            }
        }
        v
    }

    /// A frame of composite like the encoder's: the line table's syncs and burst (the burst
    /// turned by `turn` degrees; none with `burst` false), an 8-step luma staircase under eight
    /// chroma phases (turned with the burst), the picture moved `shift` samples late.
    fn frame(std: &Standard, f: u64, turn: f64, burst: bool, shift: usize) -> Vec<f32> {
        let spl = std.spl;
        let tab = std.line_table(f % 2);
        let mut out = vec![0.0f32; spl * std.lines];
        let pal = std.color == ColorSystem::Pal;
        let span = (std.v_white - std.v_black) as f64;
        let tr = turn.to_radians();
        for (i, li) in tab.iter().enumerate() {
            let n0 = f * (spl * std.lines) as u64 + (i * spl) as u64;
            let alt = if pal { std.pal_vswitch(f, i) as f64 } else { 1.0 };
            for k in 0..spl {
                let t = std.t_of(k as f64);
                let hh = 0.5 / std.fh;
                let pulse = |t: f64, w: f64| rc_step(t, std.sync_rise) - rc_step(t - w, std.sync_rise);
                let pw = |p: Pulse| match p {
                    Pulse::HSync => std.hsync_w,
                    Pulse::Eq => std.eq_w,
                    Pulse::Broad => std.broad_w,
                    Pulse::None => 0.0,
                };
                let mut v = std.v_sync as f64 * (pulse(t, pw(li.first)) + pulse(t - hh, pw(li.second)));
                let th = 2.0 * PI * std.sc_phase(n0 + k as u64) + tr;
                if burst && li.burst && std.color != ColorSystem::Secam {
                    let b0 = std.burst_start;
                    let b1 = b0 + std.burst_cycles / std.fsc;
                    let env = rc_step(t - b0, std.burst_rise) - rc_step(t - b1, std.burst_rise);
                    let a = std.burst_amp as f64;
                    v += env * if pal { a * std::f64::consts::FRAC_1_SQRT_2 * (-th.sin() + alt * th.cos()) } else { -a * th.sin() };
                }
                if let Some((_, gate)) = li.video {
                    let tp = t - shift as f64 / std.fs;
                    // (the encoder's gates: the half lines' pictures on their halves)
                    let (g0, g1) = match gate {
                        Gate::Full => (std.active_start, std.active_end),
                        Gate::FirstHalf => (std.active_start, hh),
                        Gate::SecondHalf => (hh + 6.6e-6, std.active_end),
                    };
                    let g = rc_step(tp - g0, std.blank_rise) - rc_step(tp - g1, std.blank_rise);
                    let x = ((tp - std.active_start) / (std.active_end - std.active_start)).clamp(0.0, 0.999);
                    let bar = (8.0 * x).floor();
                    let y = std.v_black as f64 + span * 0.8 * bar / 7.0;
                    let ph = bar * PI / 4.0;
                    let (u, w) = (0.25 * span * ph.cos(), 0.25 * span * ph.sin());
                    let c = if std.color == ColorSystem::Secam { 0.0 } else { u * th.sin() + alt * w * th.cos() };
                    v += g * (y + c);
                }
                out[i * spl + k] = v as f32;
            }
        }
        out
    }

    /// `frames` frames of A and B (`frame`'s, with their turns, bursts and shifts) through a
    /// mixer with the settings `kv`: the last output and the mixer.
    fn run(std: &Standard, kv: &[(&str, f32)], a: (f64, bool, usize), b: (f64, bool, usize), frames: u64) -> (Vec<f32>, Switcher) {
        let n = std.samples_per_frame();
        let mut s = Switcher::new(std);
        for &(k, v) in kv {
            s.p.set(k, v);
        }
        let mut out = Vec::new();
        for f in 0..frames {
            let ctx = Ctx { std, frame: f, abs_start: f * n as u64 };
            let mut blk = Block { video: frame(std, f, a.0, a.1, a.2), ..Block::new() };
            blk.set_wire(wire::B_VIDEO, frame(std, f, b.0, b.1, b.2));
            s.process(&ctx, &mut blk);
            out = blk.video;
        }
        (out, s)
    }

    /// (v0.8.133) Every wipe pattern, plain and with the modifiers turned, starts with A whole
    /// at T = 0 and ends with B whole at T = 1 (the bus flip); half way, both are on screen;
    /// unmoved and unturned, the pattern reaches its ends: B on nearly all of the picture just
    /// before T = 1, nearly none just after T = 0.
    #[test]
    fn wipes_start_with_a_and_end_with_b() {
        let std = Standard::new(System::NtscM);
        let mods: [&[(&str, f32)]; 5] = [
            &[],
            &[("rotation", 37.0), ("pos_x", 20.0), ("pos_y", -30.0), ("aspect", 2.5)],
            &[("mult_h", 3.0), ("mult_v", 2.0), ("rotation", -120.0)],
            &[("mod_amp", 6.0), ("mod_freq", 7.0), ("aspect", 0.4), ("pos_x", -45.0)],
            &[("mult_h", 2.0), ("mult_v", 3.0), ("soft", 0.0), ("reverse", 1.0)],
        ];
        for pat in 0..PATTERNS.len() {
            for (mi, m) in mods.iter().enumerate() {
                let mut kv: Vec<(&str, f32)> = vec![("mode", 6.0), ("pattern", pat as f32)];
                kv.extend_from_slice(m);
                for (t, want) in [(0.0f32, 0.30f32), (1.0, 0.55)] {
                    kv.push(("tbar", t));
                    let (o, s) = flat(&std, &kv);
                    kv.pop();
                    let bad = picture(&s).into_iter().filter(|&(l, k, _, _)| (o[l * std.spl + k] - want).abs() > 1e-3).count();
                    assert_eq!(bad, 0, "pattern {} {m:?} at T = {t}", PATTERNS[pat]);
                }
                let share = |t: f32| {
                    let mut kv = kv.clone();
                    kv.push(("tbar", t));
                    let (o, s) = flat(&std, &kv);
                    let px = picture(&s);
                    px.iter().filter(|&&(l, k, _, _)| (o[l * std.spl + k] - 0.55).abs() < 1e-3).count() as f32 / px.len() as f32
                };
                let h = share(0.5);
                // (half way is half the waveform's travel, not half the area)
                assert!(h > 0.02 && h < 0.98, "pattern {} {m:?}: B on {h:.2} at T = ½", PATTERNS[pat]);
                if mi == 0 || mi == 4 {
                    let (s0, s1) = (share(0.02), share(0.98));
                    assert!(s0 < 0.1 && s1 > 0.85, "pattern {} {m:?}: B on {s0:.2} at T = 0.02, {s1:.2} at 0.98", PATTERNS[pat]);
                }
            }
        }
    }

    /// (v0.8.133) The generator's first five patterns: the old waveforms (the circle now the
    /// parabola law, 1.44·r²), limited to 0…1.
    #[test]
    fn the_generator_makes_the_old_patterns() {
        let std = Standard::new(System::NtscM);
        let mut s = Switcher::new(&std);
        for pat in 0..5 {
            let mut p = s.p.clone();
            p.set("pattern", pat as f32);
            let g = Wg::new(&p);
            let (_, ka, kb) = s.gates[0];
            g.tables(&s.xs, &mut s.xl_tab, &mut s.dy_tab);
            for y in [0.1f32, 0.37, 0.5, 0.83] {
                let mut w = vec![0.0; kb - ka];
                g.line(&s.xl_tab[ka..kb], &s.dy_tab[ka..kb], y, &mut w);
                for (&x, &wv) in s.xs[ka..kb].iter().zip(&w) {
                    let old = match pat {
                        0 => x,
                        1 => y,
                        2 => 2.0 * (x - 0.5).abs().max((y - 0.5).abs()),
                        3 => 1.44 * (((x - 0.5) * (4.0 / 3.0)).powi(2) + (y - 0.5).powi(2)),
                        _ => 0.5 * (x + y),
                    }
                    .clamp(0.0, 1.0);
                    assert!((wv - old).abs() < 1e-4, "pattern {pat} at ({x}, {y}): {wv} vs {old}");
                }
            }
        }
    }

    /// (v0.8.163) The help's `WipeFig` gives the waveform the stage's generator draws, for every
    /// pattern, plain and with every modifier turned (moved, turned, stretched, repeated,
    /// modulated). (The clock may differ on a sample that falls on its 12 o'clock seam.)
    #[test]
    fn the_help_figure_is_the_generator() {
        let std = Standard::new(System::NtscM);
        let mut s = Switcher::new(&std);
        for pat in 0..PATTERNS.len() {
            for mods in [false, true] {
                let mut p = s.p.clone();
                p.set("pattern", pat as f32);
                if mods {
                    for (k, v) in [("rotation", 30.0), ("pos_x", 12.0), ("pos_y", -8.0), ("aspect", 1.5), ("mult_h", 2.0), ("mult_v", 3.0), ("mod_amp", 3.0), ("mod_freq", 5.0)] {
                        p.set(k, v);
                    }
                }
                let g = Wg::new(&p);
                let f = WipeFig::new(&p);
                let (_, ka, kb) = s.gates[0];
                g.tables(&s.xs, &mut s.xl_tab, &mut s.dy_tab);
                let mut bad = 0;
                for y in [0.1f32, 0.37, 0.5, 0.83] {
                    let mut w = vec![0.0; kb - ka];
                    g.line(&s.xl_tab[ka..kb], &s.dy_tab[ka..kb], y, &mut w);
                    for (&x, &wv) in s.xs[ka..kb].iter().zip(&w) {
                        if (wv - f.w(x, y)).abs() > 1e-4 {
                            bad += 1;
                        }
                    }
                }
                assert!(bad == 0 || (pat == 10 && bad <= 2), "pattern {} (modifiers {mods}): {bad} samples differ", PATTERNS[pat]);
            }
        }
    }

    /// (v0.8.133) The waveform stays in 0…1 on every sample of every line, whatever the
    /// modifiers (a sweep over their extremes); straight edges and the corner span all of it.
    #[test]
    fn the_generator_stays_in_range() {
        let std = Standard::new(System::PalBG);
        let mut s = Switcher::new(&std);
        let mut rng = Rng(7);
        for _ in 0..120 {
            let mut p = s.p.clone();
            let pat = (rng.uniform() * PATTERNS.len() as f32) as usize % PATTERNS.len();
            p.set("pattern", pat as f32);
            p.set("rotation", -180.0 + 360.0 * rng.uniform());
            p.set("pos_x", -50.0 + 100.0 * rng.uniform());
            p.set("pos_y", -50.0 + 100.0 * rng.uniform());
            p.set("aspect", 0.25 * 16f32.powf(rng.uniform()));
            p.set("mult_h", 1.0 + (8.0 * rng.uniform()).floor());
            p.set("mult_v", 1.0 + (8.0 * rng.uniform()).floor());
            p.set("mod_amp", if rng.uniform() < 0.5 { 0.0 } else { 10.0 * rng.uniform() });
            let g = Wg::new(&p);
            g.tables(&s.xs, &mut s.xl_tab, &mut s.dy_tab);
            let (mut lo, mut hi) = (f32::MAX, f32::MIN);
            for l in 0..std.lines {
                let Some(&(ka, kb)) = s.pic.get(l).filter(|r| r.1 > r.0) else { continue };
                let mut w = vec![0.0; kb - ka];
                g.line(&s.xl_tab[ka..kb], &s.dy_tab[ka..kb], s.ys[l], &mut w);
                for &v in &w {
                    assert!((0.0..=1.0).contains(&v), "pattern {pat}: {v}");
                    lo = lo.min(v);
                    hi = hi.max(v);
                }
            }
            if matches!(pat, 0 | 1 | 4 | 9) && p.get("mod_amp") == 0.0 {
                assert!(lo < 0.03 && hi > 0.97, "pattern {pat}: {lo}…{hi}");
            }
        }
    }

    /// (v0.8.133) The centred shapes' size follows T alone: a box's area at T = 0.3 is the same
    /// turned or moved (it was 9 % to 25 % before); the circle's radius grows as √T.
    #[test]
    fn a_shape_keeps_its_size_turned_or_moved() {
        let std = Standard::new(System::NtscM);
        let area = |kv: &[(&str, f32)]| {
            let mut v: Vec<(&str, f32)> = vec![("mode", 6.0), ("tbar", 0.3), ("soft", 0.0)];
            v.extend_from_slice(kv);
            let (o, s) = flat(&std, &v);
            let px = picture(&s);
            px.iter().filter(|&&(l, k, _, _)| o[l * std.spl + k] > 0.425).count() as f32 / px.len() as f32
        };
        let a0 = area(&[("pattern", 2.0)]);
        for kv in [&[("pattern", 2.0), ("rotation", 30.0)][..], &[("pattern", 2.0), ("rotation", 45.0)], &[("pattern", 2.0), ("pos_x", 20.0)]] {
            let a = area(kv);
            assert!((a - a0).abs() < 0.01, "{kv:?}: {a:.3} vs {a0:.3}");
        }
        // (the circle at T: r² = T·r_corner² → its area π·T·r_c² / (4/3) of the picture)
        let rc2 = 0.25 * (16.0 / 9.0 + 1.0);
        for t in [0.1f32, 0.3] {
            let (o, s) = flat(&std, &[("mode", 6.0), ("tbar", t), ("soft", 0.0), ("pattern", 3.0)]);
            let px = picture(&s);
            let a = px.iter().filter(|&&(l, k, _, _)| o[l * std.spl + k] > 0.425).count() as f32 / px.len() as f32;
            let want = std::f32::consts::PI * t * rc2 / (4.0 / 3.0);
            assert!((a - want).abs() < 0.01, "circle at {t}: {a:.3} vs {want:.3}");
        }
    }

    /// (v0.8.133) H multiples repeat a horizontal wipe across the picture: four of them, four
    /// B bars half way; turned 90°, its edge runs across the picture; the modulation waves an
    /// H wipe's edge down the picture, fixed on the screen.
    #[test]
    fn multiples_rotation_and_modulation_shape_the_wipe() {
        let std = Standard::new(System::NtscM);
        let (o, s) = flat(&std, &[("mode", 6.0), ("tbar", 0.5), ("mult_h", 4.0)]);
        let l = (s.std.lines / 4..s.std.lines).find(|&l| s.line_gate[l] == 0).unwrap();
        let (_, ka, kb) = s.gates[0];
        let line = &o[l * std.spl + ka + 8..l * std.spl + kb - 8];
        // (B's bars: the runs above half way between A and B)
        let bars = line.windows(2).filter(|w| w[0] < 0.425 && w[1] >= 0.425).count() + (line[0] >= 0.425) as usize;
        assert_eq!(bars, 4, "four bars");
        let (o, s) = flat(&std, &[("mode", 6.0), ("tbar", 0.5), ("rotation", 90.0)]);
        for (l, _, _, _) in picture(&s).into_iter().step_by(50) {
            let row = &o[l * std.spl + ka + 10..l * std.spl + kb - 10];
            let (mn, mx) = row.iter().fold((f32::MAX, f32::MIN), |(a, b), &v| (a.min(v), b.max(v)));
            assert!(mx - mn < 0.01, "line {l}: {mn}…{mx}");
        }
        // (the edge's place on each line: where the output crosses half way)
        // (from inside the picture: the blanking's edge is a crossing too)
        let edge = |o: &[f32], l: usize| -> f32 {
            let row = &o[l * std.spl + ka + 20..l * std.spl + kb - 20];
            let j = row.windows(2).position(|w| (w[0] - 0.425) * (w[1] - 0.425) <= 0.0).unwrap_or(0);
            s.xs[ka + 20 + j]
        };
        let (o, s) = flat(&std, &[("mode", 6.0), ("tbar", 0.5), ("mod_amp", 5.0), ("mod_freq", 2.0)]);
        let ls: Vec<usize> = (0..std.lines).filter(|&l| s.line_gate[l] == 0).collect();
        let xe: Vec<f32> = ls.iter().map(|&l| edge(&o, l)).collect();
        let (mn, mx) = xe.iter().fold((f32::MAX, f32::MIN), |(a, b), &v| (a.min(v), b.max(v)));
        // (±5 % of the height = ±3.75 % of the width)
        assert!((mx - mn - 0.075).abs() < 0.01, "the edge waves {mn:.3}…{mx:.3}");
        for (&l, &x) in ls.iter().zip(&xe).step_by(37) {
            let want = 0.5 - 0.05 * 0.75 * sin_turns(2.0 * s.ys[l]);
            assert!((x - want).abs() < 0.006, "line {l}: the edge at {x:.3}, {want:.3} wanted");
        }
    }

    /// (v0.8.133) The wipe's direction: one way — back from B, A comes in from the same side
    /// B did —, flip-flop — the pattern runs back.
    #[test]
    fn the_wipe_runs_one_way_or_flip_flops() {
        let std = Standard::new(System::NtscM);
        let n = std.samples_per_frame();
        for (dir, back_left_b) in [(0.0f32, false), (2.0, true)] {
            let mut s = Switcher::new(&std);
            s.p.set("mode", 6.0);
            s.p.set("reverse", dir);
            let mut out = Vec::new();
            for (f, t) in [0.0f32, 0.5, 1.0, 0.5].into_iter().enumerate() {
                s.p.set("tbar", t);
                let ctx = Ctx { std: &std, frame: f as u64, abs_start: f as u64 * n as u64 };
                let mut b = Block { video: vec![0.30; n], ..Block::new() };
                b.set_wire(wire::B_VIDEO, vec![0.55; n]);
                s.process(&ctx, &mut b);
                out = b.video;
            }
            let l = (std.lines / 3..std.lines).find(|&l| s.line_gate[l] == 0).unwrap();
            let (_, ka, kb) = s.gates[0];
            let left = out[l * std.spl + ka + (kb - ka) / 8];
            assert_eq!((left - 0.55).abs() < 1e-3, back_left_b, "direction {dir}: left {left}");
        }
    }

    /// (v0.8.133) The key mask: inhibit inside cuts the key out of the box, inhibit outside
    /// holds it to the box, force inside / outside put the foreground in / around the box
    /// whatever the key; the key's coverage follows.
    #[test]
    fn key_mask_inhibits_and_forces() {
        let std = Standard::new(System::NtscM);
        // (B's luma 0.55 V is above the clip: the key is on everywhere; clip 1.0: off everywhere)
        let inside = |x: f32, y: f32| (0.3..0.7).contains(&x) && (0.3..0.7).contains(&y);
        let edge = |x: f32, y: f32| ((x - 0.3).abs() < 0.03 || (x - 0.7).abs() < 0.03) || ((y - 0.3).abs() < 0.03 || (y - 0.7).abs() < 0.03);
        let box_ = [("mask_l", 30.0), ("mask_r", 70.0), ("mask_t", 30.0), ("mask_b", 70.0), ("mask_soft", 0.2)];
        for (mask, clip, in_v, out_v) in [(1.0f32, 0.0f32, 0.30f32, 0.55f32), (2.0, 0.0, 0.55, 0.30), (3.0, 1.0, 0.55, 0.30), (4.0, 1.0, 0.30, 0.55)] {
            let mut kv = vec![("mode", 7.0), ("tbar", 1.0), ("key_clip", clip), ("mask", mask)];
            kv.extend_from_slice(&box_);
            let (o, s) = flat(&std, &kv);
            for (l, k, x, y) in picture(&s) {
                if edge(x, y) {
                    continue;
                }
                let want = if inside(x, y) { in_v } else { out_v };
                assert!((o[l * std.spl + k] - want).abs() < 1e-3, "mask {mask}: ({x:.2}, {y:.2}) {} vs {want}", o[l * std.spl + k]);
            }
            let cov = s.live[live::KEY];
            let want = if in_v > out_v { 16.0 } else { 84.0 };
            assert!((cov - want).abs() < 4.0, "mask {mask}: coverage {cov} vs ≈ {want}");
        }
    }

    /// (v0.8.133) The luma key's clip is its threshold (the key starts there, full 1 / gain
    /// above), the inverted key's source is 1 − Y; the coverage is a share of the picture in
    /// pass-through too.
    #[test]
    fn the_luma_key_clips_at_its_threshold() {
        let std = Standard::new(System::NtscM);
        let span = std.v_white - std.v_black;
        let y = (0.55 - std.v_black) / span;
        for (clip, inv, want) in [(y - 0.01, false, 0.55 - 0.9 * 0.25), (y + 0.01, false, 0.30), (1.0 - y - 0.05, true, 0.55)] {
            let (o, s) = flat(&std, &[("mode", 7.0), ("tbar", 1.0), ("key_clip", clip), ("key_gain", 10.0), ("key_invert", inv as u8 as f32)]);
            let (l, k, _, _) = picture(&s)[400];
            // (key 0.1 at 1 % above the clip: 10 % of B; at the B / A values)
            let k_want = ((if inv { 1.0 - y } else { y } - clip) * 10.0).clamp(0.0, 1.0);
            let v_want = 0.30 + k_want * 0.25;
            assert!((o[l * std.spl + k] - v_want).abs() < 1e-3, "clip {clip} inv {inv}: {} vs {v_want} ({want})", o[l * std.spl + k]);
        }
        let (_, s) = flat(&std, &[("mode", 7.0), ("tbar", 1.0), ("key_clip", 0.0), ("sync_mode", 1.0)]);
        let cov = s.live[live::KEY];
        assert!((cov - 100.0).abs() < 1.0, "pass-through coverage {cov}");
    }

    /// The data of the vertical-interval lines follows the programme
    /// source (B on air: B's captions, not A's), or is blanked; a key
    /// keeps the background's (A).
    #[test]
    fn vbi_data_follows_the_programme_source() {
        let std = Standard::new(System::NtscM);
        let run = |mode: f32, vbi: f32| -> (Vec<f32>, Vec<(usize, usize)>) {
            let (o, s) = flat(&std, &[("mode", mode), ("vbi_mode", vbi), ("tbar", 1.0)]);
            (o, s.vbi_win.clone())
        };
        let probe = |o: &[f32], w: &[(usize, usize)]| -> f32 {
            let (l, &(k0, k1)) = w.iter().enumerate().find(|(_, w)| w.1 > w.0).unwrap();
            o[l * std.spl + (k0 + k1) / 2]
        };
        let (o, w) = run(1.0, 0.0);
        assert!((probe(&o, &w) - 0.55).abs() < 1e-6, "B on air: B's data line");
        let (o, w) = run(1.0, 1.0);
        assert!(probe(&o, &w).abs() < 1e-6, "blanked");
        let (o, w) = run(7.0, 0.0);
        assert!((probe(&o, &w) - 0.30).abs() < 1e-6, "key: background A");
        let (o, w) = run(0.0, 1.0);
        assert!((probe(&o, &w) - 0.30).abs() < 1e-6, "A (bypass) stays a bypass");
    }

    /// (v0.8.133) The reference: the output's sync and burst are the mixer's — A moved 2 µs
    /// late or without a burst changes neither; A's picture moves against the blanking; B's
    /// colour holds with a black-and-white A.
    #[test]
    fn the_reference_is_the_mixers_own() {
        for sys in [System::NtscM, System::PalBG] {
            let std = Standard::new(sys);
            let spl = std.spl;
            let sh = (2e-6 * std.fs).round() as usize;
            let (o0, s) = run(&std, &[("mode", 2.0)], (0.0, true, 0), (0.0, true, 0), 3);
            let (o1, _) = run(&std, &[("mode", 2.0)], (0.0, false, sh), (0.0, true, 0), 3);
            // (the sync, porch and burst: the same)
            let k_end = s.gates[0].1;
            for l in (0..std.lines).step_by(11) {
                for k in 0..k_end {
                    assert!((o0[l * spl + k] - o1[l * spl + k]).abs() < 1e-5, "{sys:?} line {l} sample {k}");
                }
            }
            // (and the reference is the encoder's: a timed A comes out as it went in — but for
            // the blanking's edges, its own times the mixer's)
            let edge = |i: usize| {
                let (l, k) = (i / spl, i % spl);
                let g = s.line_gate[l];
                g >= 0 && {
                    let v = s.gates[g as usize].0[k];
                    v > 1e-4 && v < 0.9999
                }
            };
            let a = frame(&std, 2, 0.0, true, 0);
            let bad = (0..std.lines * spl).filter(|&i| !edge(i) && (o0[i] - a[i]).abs() > 1e-4).count();
            assert_eq!(bad, 0, "{sys:?}: samples off the input");
            assert_eq!(s.live[live::ON_AIR], 0.0);
            // B on air under a burstless A: its colours turned by nothing
            let (o2, s2) = run(&std, &[("mode", 1.0)], (0.0, false, 0), (0.0, true, 0), 3);
            let b = frame(&std, 2, 0.0, true, 0);
            let bad = (0..std.lines * spl).filter(|&i| !edge(i) && (o2[i] - b[i]).abs() > 1e-4).count();
            assert_eq!(bad, 0, "{sys:?}: B under a burstless A, samples off");
            assert!(s2.live[live::A_SC].is_nan(), "no burst on A");
        }
    }

    /// (v0.8.133) Colour framing: B 190° off (NTSC) — *Off* leaves it, *Auto SC match* turns it
    /// all back, *Colour frame* the 180° of the colour-frame sequence, the 10° left; the burst's
    /// figure is the same in all three.
    #[test]
    fn colour_framing_turns_whole_steps_or_all() {
        let std = Standard::new(System::NtscM);
        for (cf, turn) in [(0.0f32, f32::NAN), (1.0, -190.0), (2.0, -180.0)] {
            let (_, s) = run(&std, &[("mode", 3.0), ("tbar", 0.5), ("cframe", cf)], (0.0, true, 0), (190.0, true, 0), 2);
            let sc = s.live[live::B_SC];
            assert!(((sc - 190.0 + 180.0).rem_euclid(360.0) - 180.0).abs() < 1.0, "cframe {cf}: B's burst {sc}");
            let got = s.live[live::B_TURN];
            if turn.is_nan() {
                assert!(got.is_nan(), "cframe {cf}: turned {got}");
            } else {
                assert!(((got - turn + 180.0).rem_euclid(360.0) - 180.0).abs() < 1.0, "cframe {cf}: turned {got}, {turn} wanted");
            }
            assert!(s.live[live::A_TURN].is_nan(), "A on the reference: not turned");
        }
    }

    /// (v0.8.133) The take: in Cut it cuts at once; an auto transition held by a press goes on
    /// with the next; the lever, detached after it, takes over where it meets T.
    #[test]
    fn the_take_cuts_holds_and_the_lever_meets_t() {
        let std = Standard::new(System::NtscM);
        let mut s = Switcher::new(&std);
        s.p.set("mode", 2.0);
        assert_eq!(s.advance_state(0.04), Xs::cut(0.0));
        s.p.set("auto", 1.0);
        assert_eq!(s.advance_state(0.04), Xs::cut(1.0), "a cut at once");
        let mut s = Switcher::new(&std);
        s.p.set("mode", 3.0);
        s.p.set("dur", 1.0);
        s.advance_state(0.1);
        s.p.set("auto", 1.0);
        for _ in 0..3 {
            s.advance_state(0.1);
        }
        assert!((s.t_eff - 0.3).abs() < 1e-4, "running: {}", s.t_eff);
        s.p.set("auto", 0.0);
        s.advance_state(0.1);
        s.advance_state(0.1);
        assert!((s.t_eff - 0.3).abs() < 1e-4 && s.paused, "held: {}", s.t_eff);
        s.p.set("auto", 1.0);
        for _ in 0..10 {
            s.advance_state(0.1);
        }
        assert_eq!(s.t_eff, 1.0, "gone on to B");
        assert!(!s.attached, "the lever (at A) detached");
        s.p.set("tbar", 0.4);
        s.advance_state(0.1);
        assert_eq!(s.t_eff, 1.0, "the lever below T: nothing");
        s.p.set("tbar", 1.0);
        s.advance_state(0.1);
        s.p.set("tbar", 0.7);
        s.advance_state(0.1);
        assert!(s.attached && (s.t_eff - 0.7).abs() < 1e-6, "met: the lever takes over");
    }

    /// (v0.8.133) A genlocked B early by 1 µs: re-timed within the frame — no frame of delay,
    /// no black frame — its timing figure signed.
    #[test]
    fn an_early_b_is_read_within_the_frame() {
        let std = Standard::new(System::NtscM);
        let spl = std.spl;
        let n = std.samples_per_frame();
        let d = (1e-6 * std.fs).round() as usize;
        // (B 1 µs late — the whole of it, its subcarrier with it — into a mixer that takes it
        // 1 µs early: B as it was made, on the first frame)
        let b = frame(&std, 0, 0.0, true, 0);
        let late: Vec<f32> = (0..n).map(|m| b[(m + n - d) % n]).collect();
        let mut s = Switcher::new(&std);
        s.p.set("mode", 1.0);
        s.p.set("h_phase", -(d as f32) / std.fs as f32 * 1e6);
        let ctx = Ctx { std: &std, frame: 0, abs_start: 0 };
        let mut blk = Block { video: frame(&std, 0, 0.0, true, 0), ..Block::new() };
        blk.set_wire(wire::B_VIDEO, late);
        s.process(&ctx, &mut blk);
        let o = blk.video;
        let (_, ka, kb) = s.gates[0];
        for l in (40..200).step_by(13) {
            for k in ka + 20..kb - 20 {
                assert!((o[l * spl + k] - b[l * spl + k]).abs() < 1e-4, "line {l} sample {k}");
            }
        }
        let sh = s.live[live::B_SHIFT];
        assert!((sh * spl as f32 + d as f32).abs() < 0.01, "B's timing {sh} lines");
        assert!(s.live[live::B_TURN].is_nan(), "its burst on the reference: not turned");
    }

    /// (v0.8.133) The readout: no picture on B — A on air; a SECAM chroma key — A; the
    /// burst figures in bypass.
    #[test]
    fn readout_says_what_is_on_air() {
        let std = Standard::new(System::NtscM);
        let n = std.samples_per_frame();
        let mut s = Switcher::new(&std);
        s.p.set("mode", 3.0);
        s.p.set("tbar", 0.5);
        let ctx = Ctx { std: &std, frame: 0, abs_start: 0 };
        let mut b = Block { video: vec![0.30; n], ..Block::new() };
        s.process(&ctx, &mut b);
        assert_eq!(s.live[live::ON_AIR], 0.0);
        assert_eq!(s.live[live::B_IN], 0.0);
        let secam = Standard::new(System::SecamL);
        let (_, s) = flat(&secam, &[("mode", 8.0), ("tbar", 1.0)]);
        assert_eq!(s.live[live::ON_AIR], 0.0, "SECAM chroma key: A");
        let (_, s) = run(&std, &[("mode", 0.0)], (0.0, true, 0), (30.0, true, 0), 2);
        assert!((s.live[live::B_SC] - 30.0).abs() < 1.0, "bypass: B's burst {}", s.live[live::B_SC]);
    }
}
