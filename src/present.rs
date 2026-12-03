//! Field presentation on the monitor.
//!
//! The UI thread runs once per monitor refresh (FIFO vsync). This presenter
//! measures the real refresh rate and takes the fields from the display
//! queue at the field rate; the simulation runs ahead into the bounded queue
//! (paced by it being full), so CPU spikes shorter than the queue depth are
//! invisible. Two ways to show them:
//!
//! * Whole fields: a new picture every `k` refreshes, k = round(refresh /
//!   field_rate) (60 Hz → 1, 120 Hz → 2, 240 Hz → 4). When refresh/k is
//!   within 0.6 % of the field rate the stream is "genlocked" to the
//!   monitor: every field is shown for exactly k refreshes — no judder, no
//!   dropped or doubled fields. (A 59.94 Hz signal then plays at the
//!   monitor's 60.000 Hz, 0.1 % fast; the audio output resampler absorbs
//!   it.) Off a multiple (165 Hz: 2.76 refreshes per field) the cadence is
//!   uneven (3,3,3,2 refreshes: 18 / 12 ms), and fast motion — a roll, a
//!   tear — jerks at ~15 Hz.
//! * Beam scan (v0.8.97): on every refresh the screen as the beam has drawn
//!   it up to that refresh's signal moment — each row of the next picture
//!   goes in when its newest line was drawn (`FieldImg::row_age`), the rows
//!   keep their last content (the phosphor's fade is in the pictures). Each
//!   line appears at its true time ± ½ refresh, whatever the refresh: what
//!   a CRT does, and what high-refresh "CRT beam simulators" do. A picture
//!   without line times (frame pairs, the capture card's pictures) goes in
//!   whole when the beam reaches it (the nearest-refresh cadence).
//!
//! `PresMode::Auto` (default): beam scan at real time when the refresh is
//! not integer-locked to the field rate, whole fields when it is (already
//! judder-free, one upload per field). Frame pairs (`deint` 0: the picture
//! changes once a frame by design) and the capture card's pictures have no
//! line times: Auto shows them whole (Beam scan too, in effect).

use ntsc_core::pipeline::{DisplayQueue, FieldImg};
use std::collections::VecDeque;
use std::time::Instant;

/// Field presentation (Display setting `scan_pres`, by choice index).
#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub enum PresMode {
    /// Beam scan when not integer-locked (at real time, pictures with line
    /// times), whole fields otherwise.
    #[default]
    Auto,
    Whole,
    Beam,
}

impl PresMode {
    pub fn from_idx(i: usize) -> Self {
        match i {
            1 => PresMode::Whole,
            2 => PresMode::Beam,
            _ => PresMode::Auto,
        }
    }
}

/// What a refresh shows.
pub enum Shown<'a> {
    /// A new whole picture (whole-field presentation; the caller bobs it).
    Field(FieldImg),
    /// Beam scan: the screen as drawn so far (RGBA w×h, bob applied), its
    /// rows in `runs` ([start, end) row ranges) changed since the last
    /// refresh — only those need uploading.
    Rows { rgba: &'a [u8], w: usize, h: usize, runs: &'a [(usize, usize)] },
}

#[derive(Default, Clone, Copy)]
pub struct PresentStats {
    pub refresh: f64,
    /// The refresh has been measured (≥ 61 refreshes); before, a guess.
    pub measured: bool,
    pub field_rate: f64,
    pub k: u32,
    pub locked: bool,
    /// Beam-scan presentation in use; the last picture had line times
    /// (else it went in whole).
    pub beam: bool,
    pub line_times: bool,
    pub queue: usize,
    /// Fields that were due but not ready (shown as a repeat; beam scan:
    /// field periods the beam waited).
    pub late_fields: u64,
    /// Refreshes the UI thread missed (window dragged, OS stall...).
    pub missed_vsyncs: u64,
    pub shown: u64,
}

pub struct Presenter {
    last_t: Option<Instant>,
    times: VecDeque<Instant>,
    refresh: f64,
    vsync: u64,
    next_due: u64,
    /// Field periods since the last field was taken (unlocked whole fields:
    /// the nearest-refresh cadence; beam scan: the beam's position in the
    /// picture being drawn, 0..1).
    phase: f64,
    started: bool,
    field_rate: f64,
    /// Simulation speed (fields are taken at field rate × speed).
    pub speed: f64,
    pub mode: PresMode,
    /// Bob display (`deint` 1): the beam draws the bobbed pictures.
    pub bob: bool,
    /// A TV window's queue: filled at the main screen's pace, its oldest
    /// dropped when full (it never holds the simulation back). About to
    /// drop, its beam takes fields 1 % faster (no drift between the two
    /// presenters' clocks; the main queue is the simulation's pace and is
    /// full by design, so it is not chased).
    pub follow: bool,
    /// Beam scan: the screen (RGBA, `scr_w`×`scr_h`), the picture being
    /// drawn into it (bob applied), each of its rows' moment in the
    /// picture's period (0..1), the rows in that order and how many are in.
    scr: Vec<u8>,
    scr_w: usize,
    scr_h: usize,
    tgt: Vec<u8>,
    sw: Vec<f32>,
    order: Vec<u32>,
    drawn: usize,
    has_cur: bool,
    beam_on: bool,
    /// Field periods the beam has waited for a late field (this wait).
    wait: f64,
    /// The pictures coming carry line times (`FieldImg::row_age`).
    q_times: bool,
    dirty: Vec<u32>,
    runs: Vec<(usize, usize)>,
    /// (v0.8.126) Whole fields due and in the queue but not yet shown (one is shown a refresh:
    /// after the window stalled, the rest on the refreshes after, which there are to spare).
    debt: u32,
    /// (v0.8.126) Count losses and repeats in `lost` (the main screen; a TV window's presenter
    /// keeps its own figures only).
    pub count: bool,
    pub stats: PresentStats,
}

const PREBUFFER: usize = 4;
/// Refreshes measured before the estimate counts (the lock decision needs it).
const MEASURE: usize = 61;

impl Presenter {
    pub fn new() -> Self {
        Presenter {
            last_t: None,
            times: VecDeque::with_capacity(400),
            refresh: 0.0,
            vsync: 0,
            next_due: 0,
            phase: 0.0,
            started: false,
            field_rate: 59.94,
            speed: 1.0,
            mode: PresMode::Auto,
            bob: false,
            follow: false,
            scr: Vec::new(),
            scr_w: 0,
            scr_h: 0,
            tgt: Vec::new(),
            sw: Vec::new(),
            order: Vec::new(),
            drawn: 0,
            has_cur: false,
            beam_on: false,
            wait: 0.0,
            q_times: false,
            dirty: Vec::new(),
            runs: Vec::new(),
            debt: 0,
            count: false,
            stats: PresentStats::default(),
        }
    }

    /// A presenter on a monitor whose refresh is known already (a new TV
    /// window: the main screen's estimate, 0 = none).
    pub fn with_refresh(refresh: f64) -> Self {
        let mut p = Self::new();
        p.refresh = refresh.max(0.0);
        p
    }

    /// The refresh rate measured so far (0: none yet).
    pub fn refresh(&self) -> f64 {
        self.refresh
    }

    /// Start the cadence afresh (back from slow motion, which takes the
    /// fields itself): pre-buffer again and restart the beam. The measured
    /// refresh is kept — before v0.8.97 a new presenter assumed 60 Hz until
    /// 61 refreshes were measured: on a 165 Hz monitor that is k = 1,
    /// "locked", one field per refresh — the simulation ran 2.76× fast for
    /// the first ~0.4 s. The measuring window starts again (the refreshes
    /// in slow motion were not counted here).
    pub fn restart(&mut self) {
        self.started = false;
        self.debt = 0;
        self.phase = 0.0;
        self.has_cur = false;
        self.wait = 0.0;
        self.last_t = None;
        self.times.clear();
    }

    /// Refresh rate = frames / elapsed time over a sliding window. With FIFO
    /// presentation the *average* call interval is exactly the refresh period,
    /// even though individual intervals jitter (frames in flight).
    fn update_refresh(&mut self, now: Instant) {
        self.times.push_back(now);
        if self.times.len() > 361 {
            self.times.pop_front();
        }
        if self.times.len() < MEASURE {
            return;
        }
        let r = self.window_rate();
        if self.refresh == 0.0 || ((r - self.refresh) / self.refresh).abs() > 0.03 {
            self.refresh = r;
        } else {
            self.refresh += 0.02 * (r - self.refresh);
        }
    }

    fn window_rate(&self) -> f64 {
        let span = (*self.times.back().unwrap() - *self.times.front().unwrap()).as_secs_f64();
        (self.times.len() - 1) as f64 / span.max(1e-6)
    }

    /// The refresh to pace by: the measured one; before it exists the
    /// average of the refreshes seen so far (from 4 on; a monitor is not
    /// assumed to be 60 Hz), else 60 Hz.
    fn refresh_now(&self) -> f64 {
        if self.refresh > 0.0 {
            self.refresh
        } else if self.times.len() >= 4 {
            self.window_rate()
        } else {
            60.0
        }
    }

    /// Call once per UI frame. Returns what to show now (None: the screen
    /// stays as it is). `dq`: the main screen's queue, or a TV window's.
    pub fn tick(&mut self, dq: &DisplayQueue, now: Instant) -> Option<Shown<'_>> {
        let dt = self.last_t.map(|t| (now - t).as_secs_f64()).unwrap_or(0.0);
        self.last_t = Some(now);
        // a stall (file dialog, window drag) would skew the window's average
        // for its whole length: start the window again, keep the estimate
        if dt * self.refresh_now() > 2.5 {
            self.times.clear();
        }
        self.update_refresh(now);
        let refresh = self.refresh_now();
        // FIFO: every call presents exactly one refresh. Count calls, not time
        // (individual intervals jitter with 2 frames in flight). Only a real
        // stall (> 2.5 periods) is counted as missed refreshes.
        let stall = dt * refresh > 2.5;
        let steps = if stall { (dt * refresh).round() as u64 } else { 1 };
        if steps > 1 {
            self.stats.missed_vsyncs += steps - 1;
        }
        self.vsync += steps;

        let mut q = dq.q.lock().unwrap();
        if let Some(f) = q.front() {
            self.field_rate = f.field_rate * self.speed.clamp(1e-7, 1.0);
            self.q_times = f.height > 0 && f.row_age.len() == f.height;
        }
        let k = ((refresh / self.field_rate).round() as u32).max(1);
        // (locked only on a measured refresh: a guess could lock wrongly)
        let locked = self.refresh > 0.0 && ((refresh / (k as f64 * self.field_rate)) - 1.0).abs() < 0.006;
        let beam = match self.mode {
            PresMode::Whole => false,
            PresMode::Beam => true,
            // (at real time: a TV window in slow motion keeps whole fields;
            // pictures without line times — frame pairs, the capture card —
            // are whole pictures: the nearest-refresh cadence)
            PresMode::Auto => !locked && self.speed >= 0.999 && self.q_times,
        };
        self.stats.refresh = refresh;
        self.stats.measured = self.refresh > 0.0;
        self.stats.field_rate = self.field_rate;
        self.stats.k = k;
        self.stats.locked = locked;
        self.stats.beam = beam;
        self.stats.queue = q.len();

        if !self.started {
            if q.len() >= PREBUFFER {
                self.started = true;
                self.next_due = self.vsync;
                // (beam: the first picture goes in now, whole)
                self.phase = 1.0;
                self.has_cur = false;
            } else {
                return None;
            }
        }
        if beam != self.beam_on {
            // (whole → beam: the next picture goes in whole when the beam
            // reaches it, the phase carried on — the locked cadence leaves
            // a stale one, in 0..1. beam → whole: the next field is due at
            // once)
            self.phase = self.phase.clamp(0.0, 1.0);
            self.next_due = self.vsync;
            self.has_cur = false;
            self.beam_on = beam;
        }
        if beam {
            return self.beam_tick(q, dq, steps, refresh, stall);
        }
        // how many fields are due on this refresh
        let due = if locked {
            let mut n = 0;
            while self.vsync >= self.next_due {
                self.next_due += k as u64;
                n += 1;
            }
            n
        } else {
            // not an integer multiple: nearest-refresh cadence (uneven)
            self.phase += steps as f64 * self.field_rate / refresh;
            let n = self.phase.floor() as u32;
            self.phase -= n as f64;
            // the locked cadence's clock follows (no burst of fields on re-lock)
            self.next_due = self.vsync + 1;
            n
        };
        // after a stall no more fields can be due than the queue holds (the
        // simulation waits while it is full): the rest are not "late"
        let due = due.min(dq.capacity as u32);
        // (v0.8.126) every field shown: one a refresh — the fields due and waiting beyond it
        // (after the window stalled) on the refreshes after, which there are to spare (a field
        // lasts k ≥ 2 refreshes, or 2.75 at 165 Hz: the cadence catches up within a field or
        // two). Before, all due fields were taken at once and only the last shown: a field
        // lost at every stall of 2.5 refreshes or more. Only locked at one refresh a field
        // (60 Hz) is there none to spare: there the rest are dropped (counted), or the picture
        // would trail the sound for good.
        let mut want = self.debt + due;
        let avail = q.len() as u32;
        if want > avail {
            // due and not made yet: the screen shows the last field again (the simulation late)
            let late = (want - avail).min(due);
            self.stats.late_fields += late as u64;
            if self.count && late > 0 {
                ntsc_core::lost::repeated(ntsc_core::lost::Place::Screen, late as u64, "a field due on the screen was not made yet: the last one shown again");
            }
            want = avail;
        }
        let mut out = None;
        if want > 0 {
            let spare = !(locked && k == 1);
            let skip = if spare { 0 } else { want - 1 };
            for _ in 0..skip {
                q.pop_front();
            }
            if self.count && skip > 0 {
                ntsc_core::lost::lost(ntsc_core::lost::Place::Screen, skip as u64, &format!("{} fields due at one refresh after the window missed {} refreshes, locked at one refresh a field: none to spare", want, steps.saturating_sub(1)));
            }
            out = q.pop_front();
            self.stats.shown += 1;
            self.debt = if spare { want - 1 } else { 0 };
            dq.cv.notify_all();
        }
        out.map(Shown::Field)
    }

    /// Beam scan: the beam's clock runs at field rate × speed per refresh
    /// (refreshes counted, as above: an even step of field_rate / refresh
    /// field periods, 0.362 at 165.449 Hz); each picture's rows go in as it
    /// passes their moment; at the end of a picture the next one comes from
    /// the queue (taking it frees a place: the simulation goes on at the
    /// field rate). None there yet: the beam waits at the end of its
    /// picture (a late field) and carries on when one comes.
    fn beam_tick(&mut self, q: std::sync::MutexGuard<'_, VecDeque<FieldImg>>, dq: &DisplayQueue, steps: u64, refresh: f64, stall: bool) -> Option<Shown<'_>> {
        let mut inc = steps as f64 * self.field_rate / refresh;
        if self.follow && q.len() + 2 > dq.capacity {
            inc *= 1.01;
        }
        // (v0.8.157) the display queue's lock is held only to take a field out of it (below),
        // not while the rows go in (`reveal`) or a picture is loaded (`load`): the receiver
        // queueing its next field no longer waits for that copying
        drop(q);
        // (after a stall: at most the queue's worth of fields, as above)
        self.phase = (self.phase + inc).min(dq.capacity as f64);
        self.next_due = self.vsync + 1;
        self.dirty.clear();
        let mut took = false;
        // (v0.8.126) at most one new picture a refresh while there are refreshes to spare (a
        // field a refresh at most: below the refresh rate): a picture loaded and drawn over in
        // the same refresh never reached the screen — after a stall the beam ran through two or
        // more. The backlog goes on the refreshes after (each picture then whole at once).
        let spare = self.field_rate / refresh < 0.98;
        let mut loaded = 0u32;
        loop {
            if self.has_cur {
                self.reveal(self.phase.min(1.0));
                if self.phase < 1.0 {
                    break;
                }
            } else if self.phase < 1.0 {
                break;
            }
            if spare && loaded >= 1 {
                break;
            }
            // the beam is at the end of its picture: the next one
            let next = dq.q.lock().unwrap().pop_front();
            match next {
                Some(f) => {
                    if loaded >= 1 && self.count {
                        ntsc_core::lost::lost(ntsc_core::lost::Place::Screen, 1, "beam scan: a field drawn over in the refresh it came (no refresh to spare)");
                    }
                    self.load(f);
                    self.phase -= 1.0;
                    self.wait = 0.0;
                    self.stats.shown += 1;
                    took = true;
                    loaded += 1;
                }
                None => {
                    // late: waits there (a stall's excess is not "late")
                    if !stall {
                        let before = self.wait.ceil();
                        self.wait += self.phase - 1.0;
                        let late = (self.wait.ceil() - before).max(0.0) as u64;
                        self.stats.late_fields += late;
                        if self.count && late > 0 {
                            ntsc_core::lost::repeated(ntsc_core::lost::Place::Screen, late, "beam scan: the next field was not made yet: the beam waited (the last one stays)");
                        }
                    }
                    self.phase = 1.0;
                    break;
                }
            }
        }
        if took {
            dq.cv.notify_all();
        }
        if self.dirty.is_empty() {
            return None;
        }
        // changed rows → row ranges (gaps of ≤ 8 rows merged: interlaced
        // rows change every other row, one upload per band)
        self.dirty.sort_unstable();
        self.runs.clear();
        for &r in &self.dirty {
            let r = r as usize;
            match self.runs.last_mut() {
                Some(l) if r <= l.1 + 8 => l.1 = r + 1,
                _ => self.runs.push((r, r + 1)),
            }
        }
        Some(Shown::Rows { rgba: &self.scr, w: self.scr_w, h: self.scr_h, runs: &self.runs })
    }

    /// The beam reaches picture `f`: its rows (bobbed with `bob`) and when
    /// each goes in: row moment = 1 − its age (the picture's instant is the
    /// end of its period; a row that last changed a field period or more
    /// before is the same as in the last picture: at once). A row nothing
    /// lit in the window (age 2: a gap row of paired lines, lost
    /// interlace, a rolling picture's blank bar — its fade still changes
    /// it) goes in with the lit rows next to it (the beam passes its height
    /// then; at once when none is within 4 rows — all of them at once made
    /// a rolling picture change ~230 rows on one refresh in three). Bob's
    /// rows between the field's lines go in when both their neighbours
    /// have. No line times, a new screen or another picture size: the
    /// whole picture at once.
    fn load(&mut self, f: FieldImg) {
        let (w, h) = (f.width, f.height);
        let ok = f.rgba.len() == w * h * 4;
        let fresh = !self.has_cur || self.scr_w != w || self.scr_h != h || self.scr.len() != w * h * 4;
        if fresh {
            self.scr = vec![0; w * h * 4];
            (self.scr_w, self.scr_h) = (w, h);
        }
        if !ok {
            // (a malformed picture: nothing to draw, the beam goes on)
            self.tgt.clear();
            self.sw.clear();
            self.order.clear();
            self.drawn = 0;
            self.has_cur = true;
            return;
        }
        if self.bob {
            ntsc_core::record::bob_rgba(&f.rgba, w, h, f.row_parity, &mut self.tgt);
        } else {
            self.tgt = f.rgba;
        }
        self.stats.line_times = f.row_age.len() == h;
        self.sw.clear();
        if fresh || f.row_age.len() != h {
            self.sw.resize(h, 0.0);
        } else {
            self.sw.extend(f.row_age.iter().map(|&a| if a < 2.0 { (1.0 - a).clamp(0.0, 1.0) } else { f32::NAN }));
            for r in 0..h {
                if self.sw[r].is_nan() {
                    // (the nearest lit row above and below, the later of the two)
                    let up = (1..=4).filter_map(|d| r.checked_sub(d)).map(|i| f.row_age[i]).find(|&a| a < 2.0);
                    let dn = (1..=4).map(|d| r + d).filter(|&i| i < h).map(|i| f.row_age[i]).find(|&a| a < 2.0);
                    let m = |a: f32| (1.0 - a).clamp(0.0, 1.0);
                    self.sw[r] = match (up, dn) {
                        (Some(a), Some(b)) => m(a).max(m(b)),
                        (Some(a), None) | (None, Some(a)) => m(a),
                        (None, None) => 0.0,
                    };
                }
            }
            if self.bob {
                let p = f.row_parity as usize;
                for r in (0..h).filter(|r| r % 2 != p) {
                    // (bob_rgba's neighbours)
                    let a = if r >= 1 { r - 1 } else { r + 1 };
                    let b = if r + 1 < h { r + 1 } else { a };
                    let (sa, sb) = (self.sw.get(a).copied().unwrap_or(0.0), self.sw.get(b).copied().unwrap_or(0.0));
                    self.sw[r] = sa.max(sb);
                }
            }
        }
        self.order.clear();
        self.order.extend(0..h as u32);
        let sw = &self.sw;
        self.order.sort_by(|&a, &b| sw[a as usize].total_cmp(&sw[b as usize]));
        self.drawn = 0;
        self.has_cur = true;
    }

    /// The rows whose moment the beam has passed (`p`, 0..1 of the
    /// picture's period) go on the screen (rows already showing that
    /// content are not marked changed).
    fn reveal(&mut self, p: f64) {
        let n = self.scr_w * 4;
        if self.tgt.len() != n * self.scr_h || self.scr.len() != self.tgt.len() {
            return;
        }
        while self.drawn < self.order.len() && self.sw[self.order[self.drawn] as usize] as f64 <= p {
            let r = self.order[self.drawn] as usize;
            self.drawn += 1;
            let (dst, src) = (&mut self.scr[r * n..(r + 1) * n], &self.tgt[r * n..(r + 1) * n]);
            if dst != src {
                dst.copy_from_slice(src);
                self.dirty.push(r as u32);
            }
        }
    }
}

/// Slow motion: draws each field the way the beam does — line by line,
/// pixel by pixel, over the field's (slowed) period — on top of what is
/// already on the screen. With `fade`, the
/// phosphor glow decays as on a real CRT (time constant `tau` in signal
/// time), so only the band just drawn is lit, as a high-speed camera sees
/// a TV.
pub struct SlowScan {
    /// What the screen holds (last content drawn on each row), RGBA.
    shown: Vec<u8>,
    /// Signal time each row was last drawn (s).
    row_t: Vec<f64>,
    /// Field being drawn: image, signal time of its start, its period (s).
    cur: Option<(FieldImg, f64, f64)>,
    /// Signal time elapsed since the current field started (s).
    pos: f64,
    /// Signal time of the next field's start.
    sim_t: f64,
    out: Vec<u8>,
    pub fade: bool,
    pub tau: f64,
    /// Beam position of the last frame: (picture row, pixel), None in the
    /// vertical interval.
    pub beam: Option<(usize, usize)>,
    /// Frame line number (1-based) under the beam.
    pub line: usize,
}

impl SlowScan {
    pub fn new() -> Self {
        SlowScan { shown: Vec::new(), row_t: Vec::new(), cur: None, pos: 0.0, sim_t: 0.0, out: Vec::new(), fade: true, tau: 2e-3, beam: None, line: 0 }
    }

    /// Signal time at which picture row `r` of field `f` (starting at
    /// signal time `t0`, period `ft`) begins.
    fn row_time(f: &FieldImg, t0: f64, ft: f64, r: usize) -> f64 {
        let lines_f = f.lines as f64 * 0.5;
        let v0 = Self::v0(f);
        let k = (r - f.row_parity as usize) / 2;
        t0 + (v0 + k as f64) / lines_f * ft
    }

    /// Field lines from the field's start to its first picture row.
    fn v0(f: &FieldImg) -> f64 {
        (f.row_parity as f64 + f.rbh as f64) * 0.5
    }

    /// Advance the beam by `dt` seconds of signal time.
    pub fn advance(&mut self, dt: f64) {
        self.pos += dt.max(0.0);
    }

    /// The beam has finished the current field (or none has come yet).
    pub fn need_field(&self) -> bool {
        match &self.cur {
            None => true,
            Some((_, _, ft)) => self.pos >= *ft,
        }
    }

    /// The next field: the previous one is completed and the beam carries
    /// on into this one (time past the end of the last field moves over).
    pub fn start(&mut self, f: FieldImg) {
        let ft = 1.0 / f.field_rate.max(1.0);
        match self.cur.as_ref() {
            // (up to two whole fields carry over, so speeds near 1× can take
            // more than one field per UI frame and keep their rate)
            Some((_, _, pft)) => self.pos = (self.pos - pft).clamp(0.0, ft * 2.0),
            None => self.pos = 0.0,
        }
        self.finish();
        let t0 = self.sim_t;
        self.sim_t += ft;
        self.cur = Some((f, t0, ft));
    }

    /// Complete the field being drawn (its rows go on the screen).
    pub fn finish(&mut self) {
        if let Some((f, t0, ft)) = self.cur.take() {
            let (w, h) = (f.width, f.height);
            if self.shown.len() != w * h * 4 || f.rgba.len() != w * h * 4 {
                self.shown = f.rgba.clone();
                self.row_t = vec![t0; h];
                return;
            }
            for r in (f.row_parity as usize..h).step_by(2) {
                self.shown[r * w * 4..(r + 1) * w * 4].copy_from_slice(&f.rgba[r * w * 4..(r + 1) * w * 4]);
                self.row_t[r] = Self::row_time(&f, t0, ft, r);
            }
        }
    }

    /// The picture now: (rgba, width, height, field row parity, apl), or
    /// None when nothing has arrived yet.
    pub fn frame(&mut self) -> Option<(&[u8], usize, usize, u8, f32)> {
        let (f, t0, ft) = self.cur.as_ref()?;
        let (w, h) = (f.width, f.height);
        if self.shown.len() != w * h * 4 || f.rgba.len() != w * h * 4 || self.row_t.len() != h {
            self.shown = vec![0; w * h * 4];
            self.row_t = vec![f64::NEG_INFINITY; h];
        }
        let p = (self.pos / ft).clamp(0.0, 1.0);
        let t_now = t0 + p * ft;
        // beam: field lines from the start of the field; the picture rows of
        // this field follow the vertical interval
        let lines_f = f.lines as f64 * 0.5;
        let v0 = Self::v0(f);
        let pos = p * lines_f;
        self.line = (f.line0 as usize - 1 + pos as usize) % (f.lines as usize).max(1) + 1;
        let fr = pos - v0;
        self.out.clone_from(&self.shown);
        let mut row_t = self.row_t.clone();
        self.beam = None;
        let mut cur_row: Option<(usize, usize)> = None;
        if fr >= 0.0 {
            let k = fr.floor() as usize; // field row
            let frac = fr - k as f64;
            let [a, b] = f.line_pic;
            let x = (((frac as f32 - a) / (b - a)).clamp(0.0, 1.0) * w as f32) as usize;
            let par = f.row_parity as usize;
            let n_rows = (h - par).div_ceil(2);
            for j in 0..k.min(n_rows) {
                let r = par + 2 * j;
                self.out[r * w * 4..(r + 1) * w * 4].copy_from_slice(&f.rgba[r * w * 4..(r + 1) * w * 4]);
                row_t[r] = Self::row_time(f, *t0, *ft, r);
            }
            if k < n_rows {
                // the row being drawn: new up to the beam (put in after the
                // fade below), the old content after it keeps fading
                let r = par + 2 * k;
                self.beam = Some((r, x.min(w - 1)));
                cur_row = Some((r, x));
            }
        }
        // phosphor decay since each row was drawn
        if self.fade {
            let tau = self.tau.max(1e-6);
            for (r, row) in self.out.chunks_exact_mut(w * 4).enumerate() {
                let g = (-(t_now - row_t[r]).max(0.0) / tau).exp() as f32;
                if g < 0.999 {
                    let gi = (g * 256.0) as u32;
                    for px in row.chunks_exact_mut(4) {
                        px[0] = ((px[0] as u32 * gi) >> 8) as u8;
                        px[1] = ((px[1] as u32 * gi) >> 8) as u8;
                        px[2] = ((px[2] as u32 * gi) >> 8) as u8;
                    }
                }
            }
        }
        if let Some((r, x)) = cur_row {
            self.out[r * w * 4..r * w * 4 + x * 4].copy_from_slice(&f.rgba[r * w * 4..r * w * 4 + x * 4]);
        }
        Some((&self.out, w, h, f.row_parity, f.apl))
    }

    /// The composite under the beam for the scope: the `nl` field lines
    /// ending with the beam's line, how many samples of them the beam has
    /// drawn so far, samples per line and the frame line number of the
    /// first (1-based). None without a field or its composite.
    pub fn scope(&self, nl: usize) -> Option<(&[f32], usize, usize, usize)> {
        let (f, _, ft) = self.cur.as_ref()?;
        let spl = f.spl;
        if spl == 0 || f.raw.len() < spl {
            return None;
        }
        let lines_f = f.lines as f64 * 0.5;
        let pos = (self.pos / ft).clamp(0.0, 1.0) * lines_f;
        let total = f.raw.len() / spl;
        let k = (pos as usize).min(total - 1);
        let first = (k + 1).saturating_sub(nl.max(1));
        let shown = (k - first) * spl + (((pos - k as f64).clamp(0.0, 1.0)) * spl as f64) as usize;
        Some((&f.raw[first * spl..(k + 1) * spl], shown, spl, f.line0 as usize + first))
    }

    /// Back to normal speed.
    pub fn reset(&mut self) {
        self.cur = None;
        self.beam = None;
        self.pos = 0.0;
    }
}

impl Default for SlowScan {
    fn default() -> Self {
        Self::new()
    }
}

/// Bob deinterlace of a field (see `record::bob_rgba`).
pub fn bob(f: &FieldImg, out: &mut Vec<u8>) {
    ntsc_core::record::bob_rgba(&f.rgba, f.width, f.height, f.row_parity, out);
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::Duration;

    fn empty(rate: f64) -> FieldImg {
        FieldImg { rgba: vec![], row_age: vec![], width: 0, height: 0, row_parity: 0, apl: 0.0, field_rate: rate, lines: 525, line_pic: [0.17, 0.95], raw: Default::default(), spl: 910, rbh: 37.0, line0: 4 }
    }

    /// Test pictures, 525-line interlace by time (locked): picture n's
    /// newest field (rows of parity n % 2) has its line k drawn 20 + k
    /// lines after the field's start, the instant is 4 lines into the next
    /// field; the other rows hold the field before (picture n − 1's rows,
    /// a field older). Each row's first pixel holds its picture number.
    const W: usize = 2;
    const H: usize = 480;
    fn age(r: usize) -> f32 {
        // (the field before: one more field period, as the decoder caps it)
        ((262.5 + 4.0 - 20.0 - (r / 2) as f64) / 262.5) as f32
    }
    fn pic(n: u32, ages: bool) -> FieldImg {
        let par = (n % 2) as usize;
        let mut rgba = vec![0u8; W * H * 4];
        let mut row_age = vec![0f32; H];
        for r in 0..H {
            let m = if r % 2 == par { n } else { n.saturating_sub(1) };
            rgba[r * W * 4..r * W * 4 + 4].copy_from_slice(&m.to_le_bytes());
            row_age[r] = if r % 2 == par { age(r) } else { (age(r) + 1.0).min(2.0) };
        }
        FieldImg { rgba, row_age: if ages { row_age } else { vec![] }, width: W, height: H, row_parity: par as u8, ..empty(59.94) }
    }
    /// The signal moment the screen shows (field periods): the newest
    /// row's picture number minus that row's age in it.
    fn moment(scr: &[u8]) -> f64 {
        (0..H)
            .map(|r| {
                let m = u32::from_le_bytes(scr[r * W * 4..r * W * 4 + 4].try_into().unwrap());
                m as f64 - age(r) as f64
            })
            .fold(f64::NEG_INFINITY, f64::max)
    }

    /// Runs `n` refreshes at `hz` (call times jittering ±1.8 ms, two frames
    /// in flight) with the queue kept at `fill` pictures (`gap`: refreshes
    /// with no new pictures). Returns per refresh the moment shown and the
    /// fields taken so far.
    fn run(p: &mut Presenter, hz: f64, n: u64, fill: usize, ages: bool, gap: std::ops::Range<u64>) -> Vec<(f64, u64)> {
        let sh = ntsc_core::pipeline::Shared::new();
        let t0 = Instant::now();
        let mut rng = 12345u64;
        let mut next = 1u32;
        let mut scr = vec![0u8; W * H * 4];
        let mut out = Vec::new();
        for i in 0..n {
            if !gap.contains(&i) {
                let mut q = sh.display.q.lock().unwrap();
                while q.len() < fill {
                    q.push_back(pic(next, ages));
                    next += 1;
                }
            }
            rng ^= rng << 13;
            rng ^= rng >> 7;
            rng ^= rng << 17;
            let jit = ((rng % 3600) as f64 / 1e6) - 0.0018;
            let t = t0 + Duration::from_secs_f64(i as f64 / hz + jit + 0.002);
            match p.tick(&sh.display, t) {
                Some(Shown::Field(f)) => scr.copy_from_slice(&f.rgba),
                Some(Shown::Rows { rgba, runs, .. }) => {
                    for &(a, b) in runs {
                        scr[a * W * 4..b * W * 4].copy_from_slice(&rgba[a * W * 4..b * W * 4]);
                    }
                }
                None => {}
            }
            out.push((moment(&scr), p.stats.shown));
        }
        out
    }

    /// The largest error of the per-refresh step of the shown moment
    /// against field_rate / refresh, from refresh `from` on.
    fn step_err(v: &[(f64, u64)], from: usize, hz: f64) -> f64 {
        let nom = 59.94 / hz;
        v[from..].windows(2).map(|w| (w[1].0 - w[0].0 - nom).abs()).fold(0.0, f64::max)
    }

    /// 240 Hz monitor, UI call times jittering ±1.8 ms (two frames in flight):
    /// every 59.94 Hz field must be shown for exactly 4 refreshes.
    #[test]
    fn cadence_is_exact_under_jitter() {
        let sh = ntsc_core::pipeline::Shared::new();
        let mut p = Presenter::new();
        let t0 = Instant::now();
        let period = 1.0 / 240.0;
        let mut rng = 12345u64;
        let mut shown_at = Vec::new();
        for i in 0..4000u64 {
            {
                let mut q = sh.display.q.lock().unwrap();
                while q.len() < 6 {
                    q.push_back(empty(59.94));
                }
            }
            rng ^= rng << 13;
            rng ^= rng >> 7;
            rng ^= rng << 17;
            let jit = ((rng % 3600) as f64 / 1e6) - 0.0018;
            let t = t0 + Duration::from_secs_f64(i as f64 * period + jit + 0.002);
            if p.tick(&sh.display, t).is_some() {
                shown_at.push(i);
            }
        }
        let gaps: Vec<u64> = shown_at.windows(2).skip(100).map(|w| w[1] - w[0]).collect();
        assert!(p.stats.locked && p.stats.k == 4, "k {} locked {}", p.stats.k, p.stats.locked);
        assert!(!p.stats.beam, "Auto beam-scans a locked monitor");
        assert!(gaps.iter().all(|&g| g == 4), "uneven cadence: {:?}", &gaps[..gaps.len().min(40)]);
        assert_eq!(p.stats.missed_vsyncs, 0);
    }

    /// 165.449 Hz (2.76 refreshes per field, the owner's monitor): with beam
    /// scan (Auto) the moment shown advances evenly — every refresh by
    /// field_rate / refresh, within the vertical interval (22.5 lines, no
    /// rows to draw: 0.086 field) and a row; the requirement is ≤ one
    /// refresh period (0.362) — and the queue is consumed at the field rate.
    /// Whole fields on the same monitor: steps of 0 or 1 field (3,3,3,2
    /// cadence), off by more than a refresh period — the judder.
    #[test]
    fn beam_scan_is_even_at_165() {
        let hz = 165.449;
        let nom = 59.94 / hz;
        let mut p = Presenter::new();
        let v = run(&mut p, hz, 4000, 8, true, 0..0);
        assert!(p.stats.beam && !p.stats.locked && p.stats.line_times, "beam {} locked {}", p.stats.beam, p.stats.locked);
        let e = step_err(&v, 200, hz);
        assert!(e < 0.1 && e <= nom, "beam: step error {e:.4} field periods (nominal step {nom:.4})");
        let rate = (v[3999].1 - v[1000].1) as f64 / 2999.0 * hz;
        eprintln!("beam: step error {e:.4} field periods (nominal {nom:.4}), fields taken at {rate:.3} /s");
        assert!((rate - 59.94).abs() < 0.1, "fields taken at {rate:.3} /s");
        assert_eq!((p.stats.late_fields, p.stats.missed_vsyncs), (0, 0));

        let mut p = Presenter::new();
        p.mode = PresMode::Whole;
        let v = run(&mut p, hz, 4000, 8, true, 0..0);
        assert!(!p.stats.beam);
        let e = step_err(&v, 200, hz);
        eprintln!("whole fields: step error {e:.4}");
        assert!(e > nom, "whole fields: step error {e:.4} (expected the 2/3 cadence's)");
        // (Beam scan chosen: the same as Auto here)
        let mut p = Presenter::new();
        p.mode = PresMode::Beam;
        let v = run(&mut p, hz, 2000, 8, true, 0..0);
        assert!(step_err(&v, 200, hz) < 0.1);
    }

    /// Back from slow motion (`restart`), the measured refresh is kept:
    /// the queue is taken at the field rate at once — before v0.8.97 the
    /// new presenter assumed 60 Hz (k = 1, "locked"): one field per
    /// refresh, 2.76× fast, until 61 refreshes were measured. A brand-new
    /// presenter (a TV window, the start) guesses from the refreshes seen.
    #[test]
    fn restart_keeps_the_refresh() {
        let hz = 165.449;
        for mode in [PresMode::Auto, PresMode::Whole] {
            let mut p = Presenter::new();
            p.mode = mode;
            let a = run(&mut p, hz, 1500, 8, true, 0..0);
            // (the first refreshes: the guess, not 60 Hz)
            let first = a[200].1;
            assert!(first <= 80, "{mode:?}: {first} fields in the first 200 refreshes (field rate: 72)");
            let r = p.refresh();
            assert!((r - hz).abs() < 0.5, "{mode:?}: measured {r}");
            p.restart();
            let b = run(&mut p, hz, 400, 8, true, 0..0);
            assert!((p.refresh() - r).abs() < 0.5);
            // 200 refreshes = 72.5 fields (the first goes in at once)
            let n = b[199].1 - b[0].1;
            eprintln!("{mode:?}: first 200 refreshes {first} fields; after restart {n} fields in 199 refreshes");
            assert!((71..=74).contains(&n), "{mode:?}: {n} fields in 200 refreshes after the restart");
            assert_eq!(p.stats.missed_vsyncs, 0, "{mode:?}: the restart counted missed refreshes");
            if mode == PresMode::Auto {
                assert!(step_err(&b, 3, hz) < 0.1, "{mode:?}: uneven after the restart");
            }
            let mut w = Presenter::with_refresh(r);
            w.mode = mode;
            let c = run(&mut w, hz, 200, 8, true, 0..0);
            assert!((70..=75).contains(&c[199].1), "{mode:?}: new window took {} fields in 200 refreshes", c[199].1);
        }
    }

    /// (v0.8.126, owner: "not a single frame can be lost") The window stalls (a UI frame of 4–7
    /// refreshes, every 300 refreshes): at 165 Hz every picture still reaches the screen, whole
    /// fields and beam scan alike — the ones due during the stall shown one a refresh after it —
    /// and the cadence is back within a few refreshes. Locked at one refresh a field (60 Hz) none
    /// can wait: the ones beyond the first are dropped, and counted.
    #[test]
    fn a_stalled_window_loses_no_field() {
        for (hz, mode, spare) in [(165.449, PresMode::Whole, true), (165.449, PresMode::Auto, true), (59.94, PresMode::Whole, false)] {
            let sh = ntsc_core::pipeline::Shared::new();
            let mut p = Presenter::with_refresh(hz);
            p.mode = mode;
            p.count = true;
            let t0 = Instant::now();
            let (mut next, mut t) = (1u32, 0.0f64);
            let mut scr = vec![0u8; W * H * 4];
            let mut seen: Vec<u32> = Vec::new();
            let before = ntsc_core::lost::counts()[ntsc_core::lost::Place::Screen as usize].0;
            for i in 0..3000u64 {
                {
                    let mut q = sh.display.q.lock().unwrap();
                    while q.len() < 8 {
                        q.push_back(pic(next, true));
                        next += 1;
                    }
                }
                // (a stall of 4..7 refreshes every 300)
                t += if i % 300 == 299 { (4 + i / 300 % 4) as f64 } else { 1.0 } / hz;
                match p.tick(&sh.display, t0 + Duration::from_secs_f64(t + 0.002)) {
                    Some(Shown::Field(f)) => scr.copy_from_slice(&f.rgba),
                    Some(Shown::Rows { rgba, runs, .. }) => {
                        for &(a, b) in runs {
                            scr[a * W * 4..b * W * 4].copy_from_slice(&rgba[a * W * 4..b * W * 4]);
                        }
                    }
                    None => {}
                }
                // the newest picture on the screen (row 0 of its parity)
                let newest = (0..2).map(|r| u32::from_le_bytes(scr[r * W * 4..r * W * 4 + 4].try_into().unwrap())).max().unwrap();
                if seen.last() != Some(&newest) {
                    seen.push(newest);
                }
            }
            let gaps = seen.windows(2).filter(|w| w[1] != w[0] + 1).count();
            let lost = ntsc_core::lost::counts()[ntsc_core::lost::Place::Screen as usize].0 - before;
            eprintln!("{hz} Hz {mode:?}: {} pictures, {gaps} skipped in the sequence, {lost} counted lost", seen.len());
            if spare {
                assert_eq!(gaps, 0, "{hz} Hz {mode:?}: pictures skipped");
                assert_eq!(lost, 0);
            } else {
                assert!(gaps > 0 && lost >= gaps as u64, "{hz} Hz: {gaps} gaps, {lost} counted");
            }
        }
    }

    /// Locked monitors stay on whole fields in Auto: 120 Hz (NTSC, k = 2)
    /// and 100 Hz (PAL, k = 2): every field exactly k refreshes.
    #[test]
    fn auto_stays_whole_when_locked() {
        for (hz, fr) in [(120.0, 59.94), (100.0, 50.0)] {
            let sh = ntsc_core::pipeline::Shared::new();
            let mut p = Presenter::new();
            let t0 = Instant::now();
            let mut shown_at = Vec::new();
            for i in 0..3000u64 {
                {
                    let mut q = sh.display.q.lock().unwrap();
                    while q.len() < 8 {
                        q.push_back(empty(fr));
                    }
                }
                let t = t0 + Duration::from_secs_f64(i as f64 / hz + 0.002 + 0.002 * ((i * 7919 % 13) as f64 / 13.0 - 0.5));
                match p.tick(&sh.display, t) {
                    Some(Shown::Field(_)) => shown_at.push(i),
                    Some(Shown::Rows { .. }) if i > 400 => panic!("{hz} Hz: beam scan after the lock"),
                    _ => {}
                }
            }
            assert!(p.stats.locked && !p.stats.beam && p.stats.k == 2, "{hz} Hz: locked {} beam {} k {}", p.stats.locked, p.stats.beam, p.stats.k);
            let gaps: Vec<u64> = shown_at.windows(2).skip(200).map(|w| w[1] - w[0]).collect();
            assert!(gaps.iter().all(|&g| g == 2), "{hz} Hz: uneven cadence {:?}", &gaps[..gaps.len().min(30)]);
        }
    }

    /// The queue runs empty: the beam waits at the end of its picture (late
    /// fields counted), then carries on at the field rate from there — no
    /// burst to catch up.
    #[test]
    fn beam_waits_for_a_late_field() {
        let hz = 165.449;
        let nom = 59.94 / hz;
        let mut p = Presenter::new();
        let v = run(&mut p, hz, 1500, 4, true, 1000..1030);
        assert!(p.stats.late_fields >= 5, "late {}", p.stats.late_fields);
        // (held during the gap, then the normal step again)
        let after = v[1040..].windows(2).map(|w| w[1].0 - w[0].0).fold(0.0, f64::max);
        assert!(after < nom + 0.1, "burst after the wait: step {after:.3}");
        assert!(step_err(&v, 1040, hz) < 0.1);
    }

    /// Pictures without line times (frame pairs, the capture card) go in
    /// whole when the beam reaches them; bob: the screen ends each picture
    /// as its bobbed picture.
    #[test]
    fn beam_whole_pictures_and_bob() {
        let hz = 165.449;
        let sh = ntsc_core::pipeline::Shared::new();
        let mut p = Presenter::new();
        p.mode = PresMode::Beam;
        let t0 = Instant::now();
        let mut updates = 0;
        for i in 0..2000u64 {
            {
                let mut q = sh.display.q.lock().unwrap();
                while q.len() < 8 {
                    q.push_back(pic(i as u32 + 1, false));
                }
            }
            let before = p.stats.shown;
            if let Some(Shown::Rows { .. }) = p.tick(&sh.display, t0 + Duration::from_secs_f64(i as f64 / hz)) {
                assert!(p.stats.shown > before, "rows changed between pictures");
                updates += 1;
            }
        }
        assert!(!p.stats.line_times && updates > 600);

        let mut p = Presenter::new();
        p.mode = PresMode::Beam;
        p.bob = true;
        let mut q = Vec::new();
        for n in 1..=6 {
            q.push(pic(n, true));
        }
        let last = pic(6, true);
        let mut want = Vec::new();
        ntsc_core::record::bob_rgba(&last.rgba, W, H, last.row_parity, &mut want);
        {
            let mut dq = sh.display.q.lock().unwrap();
            dq.clear();
            dq.extend(q);
        }
        let mut scr = vec![0u8; W * H * 4];
        for i in 0..40u64 {
            if let Some(Shown::Rows { rgba, .. }) = p.tick(&sh.display, t0 + Duration::from_secs_f64(i as f64 / hz)) {
                scr.copy_from_slice(rgba);
            }
        }
        assert_eq!(p.stats.shown, 6);
        assert!(scr == want, "bob: the screen is not the last picture's bob");
    }

    /// The receiver's own pictures (encoder → TV, by time, stripes moving 3
    /// rows / 7 pixels a field) at 165.449 Hz: locked and rolling (analog
    /// sync, V hold +30 %). Whole fields put a picture's changes on one
    /// refresh in ~2.76 (the rest change nothing); beam scan spreads them
    /// over the refreshes. Locked: every refresh ~95 or ~73 new rows (the
    /// one with the vertical interval). Rolling: as the set's beam goes —
    /// more rows per refresh where its lines fall between rows (both
    /// light), none while it is off the screen (its retrace, a slow V's
    /// overscan: a refresh in 10 or fewer).
    #[test]
    fn beam_scan_receiver_pictures() {
        use ntsc_core::stage::{Block, FieldImage};
        use ntsc_core::standard::{Standard, System};
        let hz = 165.449;
        for hold in [0.0f32, 30.0] {
            let std = Standard::new(System::NtscM);
            let (w, h) = (std.width, std.height);
            let mut e = ntsc_core::encoder::Encoder::new(std.clone());
            let ep = ntsc_core::encoder::encoder_params();
            let mut d = ntsc_core::decoder::Decoder::new(std.clone());
            let mut dp = ntsc_core::decoder::decoder_params();
            dp.set("sync_mode", 1.0);
            dp.set("v_hold", hold);
            d.set_params(&dp);
            d.screen = true;
            let img = |n: usize| {
                let px: Vec<u8> = (0..w * h)
                    .flat_map(|i| {
                        let (x, y) = (i % w, i / w);
                        if (y + 3 * n) % 60 < 20 || (x + 7 * n) % 90 < 30 { [230, 200, 40] } else { [30, 60, 120] }
                    })
                    .collect();
                FieldImage::from_rgb8(w, h, &px)
            };
            let mut block = Block::new();
            let mut pics = VecDeque::new();
            for f in 0..60 {
                e.encode_block([&img(2 * f), &img(2 * f + 1)], &mut block, &ep);
                d.feed(&block.video.clone());
                for (rgba, par, apl, row_age) in d.fields_out.drain(..) {
                    if f >= 4 {
                        pics.push_back(FieldImg { rgba, row_age, width: w, height: h, row_parity: par, apl, ..empty(std.field_rate) });
                    }
                }
            }
            for mode in [PresMode::Whole, PresMode::Auto] {
                let sh = ntsc_core::pipeline::Shared::new();
                let mut src = pics.iter().map(|f| FieldImg { rgba: f.rgba.clone(), row_age: f.row_age.clone(), ..empty(f.field_rate) }).map(|mut g| {
                    (g.width, g.height) = (w, h);
                    g
                });
                let mut p = Presenter::with_refresh(hz);
                p.mode = mode;
                let t0 = Instant::now();
                let mut scr = vec![0u8; w * h * 4];
                let mut changed = Vec::new();
                for i in 0..250u64 {
                    {
                        let mut q = sh.display.q.lock().unwrap();
                        while q.len() < 8 {
                            match src.next() {
                                Some(f) => q.push_back(f),
                                None => break,
                            }
                        }
                    }
                    let before = scr.clone();
                    match p.tick(&sh.display, t0 + Duration::from_secs_f64(i as f64 / hz)) {
                        Some(Shown::Field(f)) => scr.copy_from_slice(&f.rgba),
                        Some(Shown::Rows { rgba, .. }) => scr.copy_from_slice(rgba),
                        None => {}
                    }
                    if i >= 20 && p.stats.queue > 0 {
                        changed.push((0..h).filter(|&r| scr[r * w * 4..(r + 1) * w * 4] != before[r * w * 4..(r + 1) * w * 4]).count());
                    }
                }
                let idle = changed.iter().filter(|&&c| c == 0).count();
                let most = changed.iter().copied().max().unwrap_or(0);
                eprintln!("hold {hold} {mode:?}: rows changed per refresh {:?}…; {idle} of {} refreshes unchanged", &changed[..12.min(changed.len())], changed.len());
                assert!(changed.len() > 100, "hold {hold}: {} refreshes", changed.len());
                if mode == PresMode::Whole {
                    assert!(idle * 2 > changed.len(), "hold {hold}: whole fields changed on {idle} refreshes only");
                } else {
                    assert!(p.stats.beam && p.stats.line_times);
                    if hold == 0.0 {
                        assert!(idle == 0 && most <= 100, "locked: beam scan: {idle} refreshes unchanged, at most {most} rows");
                    } else {
                        assert!(idle * 10 < changed.len(), "rolling: beam scan: {idle} of {} refreshes unchanged", changed.len());
                    }
                }
            }
        }
    }

    /// UI-thread cost (cargo test --release ... ui_cost -- --ignored
    /// --nocapture): one second at 165.449 Hz of a 720×480 picture, whole
    /// fields (a full ColorImage per field) against beam scan (the beam's
    /// rows + a ColorImage per changed run, every refresh).
    #[test]
    #[ignore]
    fn ui_cost() {
        let (w, h) = (720usize, 480usize);
        let hz = 165.449;
        let mk = |n: u32| {
            let par = (n % 2) as usize;
            let mut rgba = vec![0u8; w * h * 4];
            let mut row_age = vec![0f32; h];
            for r in 0..h {
                let v = if r % 2 == par { n } else { n.wrapping_sub(1) } as u8;
                rgba[r * w * 4..(r + 1) * w * 4].fill(v);
                row_age[r] = ((266.5 - 20.0 - (r / 2) as f64) / 262.5) as f32 + if r % 2 == par { 0.0 } else { 1.0 };
            }
            FieldImg { rgba, row_age, width: w, height: h, row_parity: par as u8, ..empty(59.94) }
        };
        for mode in [PresMode::Whole, PresMode::Beam] {
            let sh = ntsc_core::pipeline::Shared::new();
            let mut p = Presenter::with_refresh(hz);
            p.mode = mode;
            let t0 = Instant::now();
            let mut n = 1;
            let (mut busy, mut px) = (Duration::ZERO, 0usize);
            for i in 0..(hz as u64 * 3) {
                {
                    let mut q = sh.display.q.lock().unwrap();
                    while q.len() < 8 {
                        q.push_back(mk(n));
                        n += 1;
                    }
                }
                let t = Instant::now();
                match p.tick(&sh.display, t0 + Duration::from_secs_f64(i as f64 / hz)) {
                    Some(Shown::Field(f)) => {
                        let img = eframe::egui::ColorImage::from_rgba_unmultiplied([w, h], &f.rgba);
                        px += img.pixels.len();
                    }
                    Some(Shown::Rows { rgba, runs, .. }) => {
                        for &(a, b) in runs {
                            let img = eframe::egui::ColorImage::from_rgba_unmultiplied([w, b - a], &rgba[a * w * 4..b * w * 4]);
                            px += img.pixels.len();
                        }
                    }
                    None => {}
                }
                busy += t.elapsed();
            }
            eprintln!("{mode:?}: {:.2} ms of UI thread per second, {:.1} MB/s to the texture", busy.as_secs_f64() * 1e3 / 3.0, px as f64 * 4.0 / 3.0 / 1e6);
        }
    }
}
