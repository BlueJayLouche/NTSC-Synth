//! Tape condition, editing history, head clogs and the playback servos.
//!
//! * **Tape condition** is stored along the tape (tape position in samples
//!   of the record time base, like the dropouts), so a paused / searched /
//!   re-read tape shows the same damage at the same place:
//!   - a slowly varying *condition map* C(t) ∈ [0, 1] (value noise on a
//!     ~15 s scale) modulates every wear effect along the tape when
//!     "condition varies along tape" is on;
//!   - stretched / crinkled sections (events): a wavy time-base error across
//!     the field (the tape is locally longer → the track bends) plus a
//!     tracking offset (track pitch changes) for 0.3–2.5 s;
//!   - edit points and blank stretches (events, see below).
//! * **Editing history.** Recordings were made in pieces. Every edit point
//!   is an event on the tape:
//!   - pause-record (assemble): small control-track (CTL) discontinuity →
//!     a short servo hiccup; the first frames partly overlap the old
//!     recording (no flying erase head) → brief rainbow interference;
//!   - crash record: CTL break → full servo lock-up (roll), and several
//!     seconds of the old recording under the new one (the full-width erase
//!     head sits ahead of the drum) → rainbow moiré + colour beats;
//!   - insert edit (flying erase, CTL kept): a one-field glitch only.
//!   Optionally a blank (never recorded) stretch precedes an edit: snow, no
//!   sync, the servos free-run, then lock up again when the recording
//!   starts. A tape leader (blank) can precede the whole recording.
//! * **Servos** (playback deck, per half-line of output time):
//!   - drum phase σ (samples by which the tape is read late): on play
//!     start / after a CTL break the drum is off phase (the head-switch
//!     point and the picture sit a few lines off and drift back), then a
//!     2nd-order phase loop locks σ to a whole frame; the speed error is
//!     limited to 0.3 % so the line rate barely changes;
//!   - capstan phase x (track pitches): tracking offset that drifts (noise
//!     bars move) and locks to an even track (correct azimuth).
//!   - auto tracking: removes the static tracking error (manual tracking +
//!     interchange head-height offset) with a decaying search oscillation,
//!     then keeps a small hunting wobble (deck dependent).
//!   - damaged control track: random CTL drop-outs kick both loops.
//! * **Head clogs** (output time): oxide (from shedding / mould tape) builds
//!   up on a head: that head loses most of its output for 0.15–3 s →
//!   every other field turns to snow (one head) or the whole picture (both).

use ntsc_base::dsp::Rng;
use std::collections::VecDeque;
use std::f64::consts::PI;

/// SplitMix64 hash.
#[inline]
pub fn hash64(mut z: u64) -> u64 {
    z = z.wrapping_add(0x9E37_79B9_7F4A_7C15);
    z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    z ^ (z >> 31)
}

/// Seed of the snag events (video and sound read the same events).
pub const SNAG_SEED: u64 = 0x5A47_0001_C0DE_7EA7;

/// Tape snags / capstan slips at `rate_min` per minute (mean), stateless in
/// stream time `t` (s): one possible event per 1 s slot, hashed from
/// `seed` and the slot, starting at a random point of it and lasting
/// 0.3–1.5 s. During an event the tape first slows and then the capstan
/// servo catches up (it re-locks to the control-track phase), so the speed
/// deficit integrates to zero: s(u) = d·sin(2πu). Returns (speed deficit,
/// fraction of normal speed; lag behind the undisturbed tape, s).
pub fn snag(seed: u64, t: f64, rate_min: f64, depth: f64) -> (f64, f64) {
    if rate_min <= 0.0 || depth <= 0.0 || !t.is_finite() {
        return (0.0, 0.0);
    }
    let p = (rate_min / 60.0).min(1.0);
    let k0 = t.floor() as i64;
    let (mut s, mut lag) = (0.0, 0.0);
    for k in k0 - 2..=k0 {
        let hk = hash64(seed ^ (k as u64).wrapping_mul(0xD1B5_4A32_D192_ED03));
        if h01(hk) >= p {
            continue;
        }
        let start = k as f64 + h01(hk ^ 1);
        let dur = 0.3 + 1.2 * h01(hk ^ 2);
        let u = (t - start) / dur;
        if !(0.0..1.0).contains(&u) {
            continue;
        }
        let d = depth * (0.4 + 0.6 * h01(hk ^ 3));
        let w = 2.0 * PI * u;
        s += d * w.sin();
        lag += d * dur / (2.0 * PI) * (1.0 - w.cos());
    }
    (s, lag)
}

/// Uniform [0, 1) from a hash.
#[inline]
pub fn h01(z: u64) -> f64 {
    (hash64(z) >> 11) as f64 * (1.0 / (1u64 << 53) as f64)
}

/// Smooth value noise in [0, 1] (cubic Hermite between hashed knots at
/// integer t).
pub fn vnoise(seed: u64, t: f64) -> f64 {
    let i = t.floor();
    let f = t - i;
    let a = h01(seed ^ (i as i64 as u64).wrapping_mul(0x9E37));
    let b = h01(seed ^ ((i as i64 + 1) as u64).wrapping_mul(0x9E37));
    let s = f * f * (3.0 - 2.0 * f);
    a + (b - a) * s
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum EvKind {
    /// Stretch / crinkle: peak time-base displacement (samples), cycles of
    /// the wave across the field, tracking offset (pitches), random 0…1
    /// seeding the event's noise shape.
    Crinkle { amp: f32, cyc: f32, trk: f32, ph: f32 },
    /// Edit point: 1 = assemble (pause-record), 2 = crash record, 3 = insert.
    Edit(u8),
    /// Unrecorded tape.
    Blank,
}

#[derive(Clone, Copy, Debug)]
pub struct TapeEv {
    pub start: f64,
    pub len: f64,
    pub kind: EvKind,
}

/// Tape-condition and editing settings (from the stage parameters).
#[derive(Clone, Debug, Default)]
pub struct TapeCfg {
    pub wear: f64,
    pub crease: f64,
    pub crease_top: bool,
    pub crinkle: f64,
    pub mould: f64,
    pub age: f64,
    pub cond_var: bool,
    /// 0 none, 1 assemble, 2 crash, 3 insert.
    pub edits: u8,
    pub edit_every_s: f64,
    pub blank_prob: f64,
    pub leader_s: f64,
}

pub struct TapeEvents {
    pub evs: VecDeque<TapeEv>,
    max_len: f64,
    next_crinkle: f64,
    next_edit: f64,
    started: bool,
    pub seed: u64,
    rng: Rng,
}

impl TapeEvents {
    pub fn new(seed: u64) -> Self {
        TapeEvents {
            evs: VecDeque::new(),
            max_len: 0.0,
            next_crinkle: f64::NAN,
            next_edit: f64::NAN,
            started: false,
            seed,
            rng: Rng(seed | 1),
        }
    }

    /// Condition map C(t) at tape position p (samples): 0.5 when uniform.
    pub fn cond(&self, c: &TapeCfg, p: f64, fs: f64) -> f64 {
        if c.cond_var {
            vnoise(self.seed ^ 0xC0DE, p / fs / 15.0)
        } else {
            0.5
        }
    }

    fn push(&mut self, e: TapeEv) {
        self.max_len = self.max_len.max(e.len);
        // keep sorted by start (new events are almost always the latest)
        let mut i = self.evs.len();
        while i > 0 && self.evs[i - 1].start > e.start {
            i -= 1;
        }
        self.evs.insert(i, e);
    }

    /// Generate the events of newly recorded tape [t0, t1).
    pub fn generate(&mut self, c: &TapeCfg, t0: i64, t1: i64, fs: f64, field: f64) {
        let (a, b) = (t0 as f64, t1 as f64);
        if !self.started {
            self.started = true;
            if c.leader_s > 0.0 {
                // the recording starts after a stretch of blank leader
                self.push(TapeEv { start: a, len: c.leader_s * fs, kind: EvKind::Blank });
            }
        }
        // stretched / crinkled sections (Poisson, rate ∝ crinkle · condition)
        if c.crinkle > 0.0 {
            let rate = c.crinkle * 20.0 / 60.0 / fs; // per sample at C = 0.5
            // (re-drawn too when far beyond the current rate's reach: the
            // crinkle setting was raised; Poisson, so a fresh draw is exact)
            if !self.next_crinkle.is_finite() || self.next_crinkle < a - fs || self.next_crinkle > b + 10.0 / rate {
                self.next_crinkle = a - (self.rng.uniform() as f64).max(1e-9).ln() / rate;
            }
            while self.next_crinkle < b {
                let p = self.next_crinkle;
                // thinning by the condition map: more where the tape is worse
                let k = 0.25 + 1.5 * self.cond(c, p, fs);
                let r = |rng: &mut Rng| rng.uniform() as f64;
                if r(&mut self.rng) < k {
                    let len = (0.3 + 2.2 * r(&mut self.rng)) * fs;
                    let amp = (0.4 + 2.6 * c.crinkle * r(&mut self.rng)) * 1e-6 * fs * if r(&mut self.rng) < 0.5 { -1.0 } else { 1.0 };
                    let cyc = 1.0 + 4.0 * r(&mut self.rng);
                    let trk = (r(&mut self.rng) - 0.5) * 1.2 * c.crinkle;
                    let ph = r(&mut self.rng);
                    self.push(TapeEv { start: p, len, kind: EvKind::Crinkle { amp: amp as f32, cyc: cyc as f32, trk: trk as f32, ph: ph as f32 } });
                }
                self.next_crinkle += -(self.rng.uniform() as f64).max(1e-9).ln() / rate;
            }
        } else {
            self.next_crinkle = f64::NAN;
        }
        // edit points, optionally preceded by blank tape
        if c.edits > 0 {
            let every = c.edit_every_s.max(1.0) * fs;
            // (re-drawn too when further away than the current interval
            // allows — at most 1.3 intervals after a blank stretch of <= 3 s:
            // `edit every` was shortened)
            if !self.next_edit.is_finite() || self.next_edit < a - 2.0 * every || self.next_edit > b + 1.5 * every + 3.0 * fs {
                self.next_edit = a + every * (0.5 + self.rng.uniform() as f64);
            }
            while self.next_edit < b {
                let mut p = self.next_edit;
                if (self.rng.uniform() as f64) < c.blank_prob {
                    let len = (0.5 + 2.5 * self.rng.uniform() as f64) * fs;
                    self.push(TapeEv { start: p, len, kind: EvKind::Blank });
                    p += len;
                }
                // window over which the edit affects playback
                let len = match c.edits {
                    2 => 4.0 * fs,
                    1 => 3.0 * field,
                    _ => field,
                };
                // edit points fall on a field start of the recording (the
                // deck switches on the head-switch pulse): close enough here
                self.push(TapeEv { start: p, len, kind: EvKind::Edit(c.edits) });
                self.next_edit = p + every * (0.7 + 0.6 * self.rng.uniform() as f64);
            }
        } else {
            self.next_edit = f64::NAN;
        }
    }

    /// Drop events that ended before tape position `keep_from`.
    pub fn prune(&mut self, keep_from: f64) {
        while self.evs.front().is_some_and(|e| e.start + self.max_len < keep_from && e.start + e.len < keep_from) {
            self.evs.pop_front();
        }
        if self.evs.is_empty() {
            self.max_len = 0.0;
        }
    }

    /// Events overlapping tape position p.
    pub fn at(&self, p: f64) -> impl Iterator<Item = &TapeEv> {
        let lo = p - self.max_len;
        let i = self.evs.partition_point(|e| e.start < lo);
        self.evs.range(i..).take_while(move |e| e.start <= p).filter(move |e| p < e.start + e.len)
    }

    /// Is tape position p unrecorded?
    pub fn blank(&self, p: f64) -> bool {
        self.at(p).any(|e| e.kind == EvKind::Blank)
    }

    /// First edit point or end of a blank stretch in (p0, p1]: its kind.
    pub fn crossing(&self, p0: f64, p1: f64) -> Option<EvKind> {
        if p1 <= p0 {
            return None;
        }
        let lo = p0 - self.max_len;
        let i = self.evs.partition_point(|e| e.start < lo);
        for e in self.evs.range(i..) {
            if e.start > p1 {
                break;
            }
            match e.kind {
                EvKind::Edit(_) if e.start > p0 && e.start <= p1 => return Some(e.kind),
                EvKind::Blank => {
                    let end = e.start + e.len;
                    if end > p0 && end <= p1 {
                        return Some(EvKind::Blank);
                    }
                }
                _ => {}
            }
        }
        None
    }
}

/// Largest drum speed error (fraction): 0.3 % keeps the line-rate change
/// (horizontal picture size) imperceptible during lock-up.
const SIGV_MAX: f64 = 0.003;

/// (v0.8.120) Play start: the capstan brings the tape up from rest in
/// about this long (s) before its control-track phase loop takes over.
const SPIN_S: f64 = 0.3;
/// (v0.8.120) Smallest auto-tracking search swing (track pitches): the
/// deck always sweeps, even when the tracking was already right.
const AUTO_MIN: f64 = 0.7;

/// Servo / clog settings for one half-line step.
#[derive(Clone, Debug, Default)]
pub struct ServoCfg {
    pub lock_s: f64,
    pub auto_track: bool,
    /// Static tracking error the auto-tracking cancels (pitches).
    pub static_trk: f64,
    pub hunt: f64,
    /// Random CTL drop-outs per second.
    pub ctl_rate: f64,
    /// Random head clogs per second, forced clog (bit 0 = head A, bit 1 = B).
    pub clog_rate: f64,
    pub clog_force: u8,
    /// (v0.8.124) The control track's marks come once per frame of this deck's tracks, so the
    /// capstan's phase loop can lock to them. False when a record deck of another TV system
    /// made the recording: it writes the marks from the input's vertical sync (field sync ÷ 2:
    /// Beeching, *Domestic Videocassette Recorders*, the servo chapter's Table 4.1) while its
    /// drum, unable to lock to that sync, writes tracks at its own rate — the marks then come at
    /// the input's frame rate against tracks at the deck's, the phase loop cannot follow, and
    /// the capstan runs on its speed loop: the tracking wanders as on a tape without control
    /// track (the noise bars drift, auto-tracking hunts, the servo is never locked).
    pub ctl_lock: bool,
    /// (v0.8.131) The drum's lock point against an external sync (phase lag, samples, 0 … a
    /// frame); None: its own reference (a whole number of frames).
    pub ref_off: Option<f64>,
}

/// Drum / capstan servo + auto tracking + head clogs, stepped per
/// half-line of output time.
pub struct Servo {
    /// Drum phase lag (samples) and its rate (samples per second).
    pub sig: f64,
    sigv: f64,
    /// Capstan tracking offset (pitches) and its rate (pitches / s).
    pub x: f64,
    xv: f64,
    /// CTL present (false on blank tape: the loops free-run).
    pub ctl: bool,
    /// (v0.8.124) The capstan's phase loop can lock to the control track (`ServoCfg::ctl_lock`).
    cap_lock: bool,
    /// Time since the last lock-up start (s) and auto-tracking state.
    t_auto: f64,
    auto0: f64,
    pub auto_off: f64,
    hunt_ph: f64,
    /// Pending kick (strength) to apply at the next step (play start).
    pub pending: f64,
    /// (v0.8.120) Time left of the capstan's spin-up from rest (s).
    spin: f64,
    clog: [f64; 2],
    clog_tgt: [f64; 2],
    clog_left: [f64; 2],
    rng: Rng,
    /// Frame length (samples): the drum locks σ to a multiple of it.
    frame: f64,
    /// (v0.8.131) The reference the drum locks to now (`ServoCfg::ref_off`): a new one is
    /// locked to afresh.
    ref_now: Option<f64>,
    fs: f64,
}

impl Servo {
    /// (v0.8.124) The drum's frame (samples): a record deck of another TV system writes its
    /// tracks at its own rate (`Deck::set_tracks`).
    pub fn set_frame(&mut self, frame: f64) {
        self.frame = frame;
    }

    pub fn new(seed: u64, frame: f64, fs: f64) -> Self {
        Servo {
            sig: 0.0,
            sigv: 0.0,
            x: 0.0,
            xv: 0.0,
            ctl: true,
            cap_lock: true,
            t_auto: 1e9,
            auto0: 0.0,
            auto_off: 0.0,
            hunt_ph: 0.0,
            pending: 0.0,
            spin: 0.0,
            clog: [0.0; 2],
            clog_tgt: [0.0; 2],
            clog_left: [0.0; 2],
            rng: Rng(seed | 1),
            frame,
            ref_now: None,
            fs,
        }
    }

    /// (v0.8.120) Both loops settled (the face's status): no spin-up left, the capstan within
    /// 0.15 track of its lock point, the drum within 0.2 % of a frame of its; with control
    /// track.
    pub fn locked(&self) -> bool {
        let ex = self.x - 2.0 * (self.x * 0.5).round();
        let e = self.drum_err();
        self.ctl && self.cap_lock && self.spin <= 0.0 && ex.abs() < 0.15 && e.abs() < 0.002 * self.frame
    }

    /// (v0.8.131) The drum's phase error: σ against the nearest lock point (whole frames from
    /// its reference's offset).
    fn drum_err(&self) -> f64 {
        let off = self.ref_now.unwrap_or(0.0);
        let s = self.sig - off;
        s - (s / self.frame).round() * self.frame
    }

    /// Start a lock-up of the given strength (1 = full lock-up from play
    /// start / CTL break, small = hiccup).
    fn kick(&mut self, k: f64, c: &ServoCfg) {
        let u = |r: &mut Rng| r.uniform() as f64;
        let sgn = |r: &mut Rng| if r.uniform() < 0.5 { -1.0 } else { 1.0 };
        // Drum: a phase error only (the picture jumps / drifts vertically a
        // little, then locks). The drum's speed error is kept tiny (see
        // SIGV_MAX): a real speed error changes the line rate, which looks
        // like the picture zooming horizontally.
        if k >= 0.9 {
            self.sig += (u(&mut self.rng) - 0.5) * 0.06 * self.frame;
        } else {
            self.sig += k * (u(&mut self.rng) - 0.5) * 0.06 * self.frame;
        }
        self.sigv = 0.0;
        let _ = sgn(&mut self.rng); // (unused draw: keeps the random sequence)
        // capstan: lands off-track and drifts
        self.x += k * (u(&mut self.rng) - 0.5) * 3.0;
        self.xv += k * sgn(&mut self.rng) * (0.5 + u(&mut self.rng)) * 2.0;
        if c.auto_track {
            self.t_auto = 0.0;
        }
    }

    /// Advance by dt seconds. `crossing`: an edit / blank boundary read in
    /// this step; `in_blank`: reading unrecorded tape.
    pub fn step(&mut self, dt: f64, c: &ServoCfg, crossing: Option<EvKind>, in_blank: bool) {
        if self.pending > 0.0 {
            let k = self.pending;
            self.pending = 0.0;
            self.kick(k, c);
            // (v0.8.120) play start: the tape starts from rest (the head
            // path then crosses a track per field, as in still) and comes
            // up to speed; the bars roll through, slow down and are pulled
            // out by the control-track lock
            self.xv = -2.0 * self.fs / self.frame;
            self.spin = SPIN_S;
        }
        match crossing {
            Some(EvKind::Edit(2)) | Some(EvKind::Blank) => self.kick(1.0, c),
            Some(EvKind::Edit(1)) => self.kick(0.15, c),
            _ => {}
        }
        if c.ctl_rate > 0.0 && (self.rng.uniform() as f64) < c.ctl_rate * dt {
            let k = 0.3 + 0.3 * self.rng.uniform() as f64;
            self.kick(k, c);
        }
        self.ctl = !in_blank;
        self.cap_lock = c.ctl_lock;
        let tl = c.lock_s.max(0.05);
        // (v0.8.131) the drum's reference: a small move (a drifting reference, under 1/16 of a
        // frame) is followed by the phase loop; a new one (the Ext sync jack patched or unpatched,
        // or a jump) is locked to afresh — the drum alone (the capstan keeps its track): the read
        // point put a lock-up's phase error from the new lock point, the lag kept within
        // [−60 samples, a frame − 60) (the picture rolls a little, then holds)
        let relock = match (self.ref_now, c.ref_off) {
            (Some(a), Some(b)) => {
                let d = (b - a).rem_euclid(self.frame);
                if d.min(self.frame - d) < self.frame / 16.0 {
                    self.ref_now = Some(b);
                    false
                } else {
                    true
                }
            }
            (None, None) => false,
            _ => true,
        };
        if relock {
            self.ref_now = c.ref_off;
            let e = (self.rng.uniform() as f64 - 0.5) * 0.06 * self.frame;
            self.sig = (c.ref_off.unwrap_or(0.0) + e + 60.0).rem_euclid(self.frame) - 60.0;
            self.sigv = 0.0;
        }
        if self.ctl {
            // drum: 2nd-order phase loop to the nearest whole frame (of its reference)
            let wn = 5.0 / tl;
            let e = self.drum_err();
            let a = -2.0 * 0.9 * wn * self.sigv - wn * wn * e;
            self.sigv += a * dt;
        } else {
            // no CTL: the drum's free-running speed error wanders
            self.sigv += 0.002 * self.fs * self.rng.gauss() as f64 * dt.sqrt() - 0.5 * self.sigv * dt;
        }
        if self.spin > 0.0 {
            // capstan spin-up (torque limited): the speed error falls
            // linearly to zero, the phase loop takes over from there
            self.spin -= dt;
            let acc = 2.0 * self.fs / self.frame / SPIN_S;
            if self.spin > 0.0 {
                self.xv = (self.xv + acc * dt).min(0.0);
            } else {
                // up to speed, ~9 tracks behind: the tape is where it is
                // (whole frames do not matter to the deck); keep the read
                // near the recording so picture and sound stay together
                self.xv = 0.0;
                self.x -= 2.0 * (self.x * 0.5).round();
            }
        } else if self.ctl && c.ctl_lock {
            // capstan: lock to the nearest even track (CTL marks every frame)
            let wc = 3.0 / tl;
            let ex = self.x - 2.0 * (self.x * 0.5).round();
            let ax = -2.0 * 0.8 * wc * self.xv - wc * wc * ex;
            self.xv += ax * dt;
        } else {
            // no CTL: the capstan's free-running speed error wanders
            self.xv += 0.5 * self.rng.gauss() as f64 * dt.sqrt() - 0.5 * self.xv * dt;
        }
        let vmax = SIGV_MAX * self.fs;
        self.sigv = self.sigv.clamp(-vmax, vmax);
        self.sig += self.sigv * dt;
        // σ is continuous (no modulo: wrapping at a frame boundary while the
        // loop sits locked there would make the read position jump by a
        // frame back and forth). It must not go negative beyond the read
        // head-room (that would read tape not yet recorded) nor drift too
        // far into the past: those cases skip a whole frame (a picture jump).
        if self.sig < -60.0 {
            self.sig += self.frame;
        } else if self.sig > 2.5 * self.frame {
            self.sig -= self.frame;
        }
        self.x += self.xv * dt;
        if self.x.abs() > 8.0 {
            self.x -= 2.0 * (self.x * 0.5).round();
        }
        // auto tracking: decaying search around the optimum, then hunting
        if c.auto_track {
            if self.t_auto > 1e8 {
                self.t_auto = 0.0;
            }
            if self.t_auto == 0.0 {
                // (v0.8.120) at least AUTO_MIN: the search is visible even
                // when the record and play decks match
                self.auto0 = if c.static_trk.abs() < AUTO_MIN { AUTO_MIN.copysign(if c.static_trk == 0.0 { 1.0 } else { c.static_trk }) } else { c.static_trk };
            }
            self.t_auto += dt;
            let t = self.t_auto;
            self.hunt_ph += dt * 0.4;
            let search = self.auto0 * (-t / 0.8).exp() * (2.0 * PI * t / 0.7).cos();
            // the deck cancels the static error; what remains is the search
            // residue and the hunting wobble
            self.auto_off = -c.static_trk + search + c.hunt * (2.0 * PI * self.hunt_ph).sin();
        } else {
            self.t_auto = 1e9;
            self.auto_off = 0.0;
        }
        // head clogs
        for hd in 0..2 {
            if self.clog_left[hd] > 0.0 {
                self.clog_left[hd] -= dt;
                if self.clog_left[hd] <= 0.0 {
                    self.clog_tgt[hd] = 0.0;
                }
            } else if c.clog_rate > 0.0 && (self.rng.uniform() as f64) < c.clog_rate * dt * 0.5 {
                let both = self.rng.uniform() < 0.2;
                let d = 0.15 * 20f64.powf(self.rng.uniform() as f64);
                let depth = 0.9 + 0.1 * self.rng.uniform() as f64;
                for h2 in 0..2 {
                    if h2 == hd || both {
                        self.clog_left[h2] = d;
                        self.clog_tgt[h2] = depth;
                    }
                }
            }
            let forced = if c.clog_force & (1 << hd) != 0 { 1.0 } else { 0.0 };
            let tgt = self.clog_tgt[hd].max(forced);
            // build-up / clearing over a couple of fields
            self.clog[hd] += (tgt - self.clog[hd]) * (dt / 0.03).min(1.0);
        }
    }

    /// Output loss factor (0 = clean, 1 = no output) of head A / B.
    pub fn clog(&self, head: usize) -> f64 {
        self.clog[head & 1]
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn snags_slow_down_then_catch_up() {
        // over many seconds some events happen; the lag is never negative
        // and returns to zero between events
        let (mut any, mut max_lag) = (false, 0.0f64);
        let mut t = 0.0;
        while t < 120.0 {
            let (s, lag) = snag(7, t, 10.0, 0.5);
            assert!(lag >= -1e-12 && s.abs() <= 1.5);
            any |= lag > 0.0;
            max_lag = max_lag.max(lag);
            t += 0.01;
        }
        assert!(any && max_lag < 0.5);
        assert_eq!(snag(7, 3.3, 0.0, 0.5), (0.0, 0.0));
    }

    #[test]
    fn crinkles_generated() {
        let mut t = TapeEvents::new(0x1234 ^ 0x7A9E);
        let c = TapeCfg { crinkle: 1.0, cond_var: true, ..Default::default() };
        let fs = 14.318e6;
        let mut n = 0;
        let mut t0 = 0i64;
        for _ in 0..600 {
            t.generate(&c, t0, t0 + 145600, fs, 238875.0);
            t0 += 145600;
        }
        for e in &t.evs {
            if matches!(e.kind, EvKind::Crinkle { .. }) {
                n += 1;
            }
        }
        println!("crinkles {n} over {:.1} s, next {}", t0 as f64 / fs, t.next_crinkle);
        let mut t2 = TapeEvents::new(0x1234_5678 ^ 0x7A9E);
        let c2 = TapeCfg { crinkle: 1.0, cond_var: false, ..Default::default() };
        let mut a = 0i64;
        for _ in 0..600 {
            t2.generate(&c2, a, a + 145600, fs, 238875.0);
            a += 145600;
        }
        for e in &t2.evs {
            println!("ev at {:.2}s len {:.2}s {:?}", e.start / fs, e.len / fs, e.kind);
        }
        assert!(n > 0);
    }
}
