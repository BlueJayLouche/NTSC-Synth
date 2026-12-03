//! Keeps the simulator a good neighbour to a host program running beside or around it, without
//! ever changing what it shows or plays. It measures the simulator's own GPU time (timestamps),
//! its simulation step and the hardware threads the process keeps busy, and shows them.
//!
//! Its only lever is invisible: how finely the frame's GPU work is cut into submissions. Windows
//! shares the GPU between processes at submission boundaries, so smaller pieces let the host's
//! work and presents in sooner. The pictures are the same whatever the piece size: the same
//! passes run in the same order, only in more command buffers.
//!
//! Each cut costs a little: the GPU can wait at each submission boundary. So the governor watches
//! the time between submissions. When another process' work shows up there it is sharing the GPU,
//! and the frame is cut finely: pieces of about 1.5 ms of GPU work, then 1.0 and 0.5 ms while over
//! the GPU budget. When nothing else is there, the frame goes in pieces of 4 ms, so fewer gaps.
//! Picture quality, resolution and sound are never touched, whatever the budget says.
//!
//! (NTSC Synth v0.8.125) Nor the frame rate: a finer cut is taken only while the frame's whole GPU
//! work (the host's tube camera's too) and the gaps the cut adds stay within `FIT` of the frame
//! period, and after a late frame the cut is the coarsest for `LATE_HOLD_S`. Before, a frame near
//! its budget was cut into 0.5 ms pieces whose gaps (0.4 ms each, partly the governor's own
//! submissions — read as another process) made it late; a late frame made more work the next,
//! and the tube settled at half its rate (owner's hiccup log 2026-11-12 08:18: 22 frames a second
//! in PAL with the tube camera, cut at 0.5 ms).

/// Budgets. The defaults are the budget for running beside NTSC Synth on an RTX 4070 and
/// Ryzen 7 7800X3D at 60 Hz.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GovernorSettings {
    pub enabled: bool,
    /// Mean GPU time of the simulator's own work per frame, ms.
    pub gpu_cap_ms: f32,
    /// No single frame's GPU work above this, ms.
    pub gpu_frame_max_ms: f32,
}

impl Default for GovernorSettings {
    fn default() -> Self {
        Self { enabled: true, gpu_cap_ms: 8.0, gpu_frame_max_ms: 10.0 }
    }
}

/// GPU work in one submission at each level while sharing the GPU, ms.
pub const SPLIT_LEVELS: [f32; 3] = [1.5, 1.0, 0.5];
/// GPU work in one submission while nothing else uses the GPU, ms.
pub const SPLIT_ALONE_MS: f32 = 4.0;
/// Mean time between two submissions that means another process' work is in there, and the
/// time that means nothing is, ms. Between them nothing changes.
const SHARED_GAP_MS: f32 = 0.25;
const ALONE_GAP_MS: f32 = 0.1;
/// (v0.8.125) The share of the frame period the frame's GPU work and the gaps of a finer cut may
/// fill; above it the coarsest cut. After a late frame, the coarsest cut for this long (s).
const FIT: f32 = 0.7;
const LATE_HOLD_S: f32 = 20.0;

/// What the governor measured, for a host to show.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct GovernorReading {
    /// GPU work per frame, mean over about a second, and the most in the last second, ms.
    pub gpu_ms: f32,
    pub gpu_max_ms: f32,
    /// The simulation step per frame, the same way, ms.
    pub cpu_ms: f32,
    pub cpu_max_ms: f32,
    /// Hardware threads the process keeps busy, mean over about a second.
    pub cpu_threads: f32,
    /// The level, and the GPU work per submission it asks for, ms.
    pub level: u32,
    pub split_ms: f32,
    /// Another process is using the GPU between our submissions; the mean time between two of
    /// them, ms.
    pub sharing: bool,
    pub gap_ms: f32,
    /// (v0.8.125) The frame's whole GPU work against its period (the host's frame), and whether
    /// the cut is held coarse after a late frame.
    pub frame_load: f32,
    pub late_hold: bool,
}

/// One measurement: a mean and a per-frame most, a level, and how long it has been over or under.
#[derive(Clone, Copy, Debug, Default)]
struct Track {
    mean: f32,
    max_now: f32,
    max_last: f32,
    late_now: u32,
    late_last: u32,
    over_s: f32,
    under_s: f32,
    level: u32,
    /// Seconds before the level may go back down after going up.
    hold_s: f32,
}

/// Over for this long: a level up. Under 70% of both limits for this long: a level down.
const UP_AFTER_S: f32 = 2.0;
const DOWN_AFTER_S: f32 = 5.0;
/// After a step up, no step down for this long, so it doesn't swing between two levels.
const HOLD_S: f32 = 20.0;

impl Track {
    fn update(&mut self, dt: f32, ms: f32, cap: f32, most: f32, top: u32, window: bool) {
        self.mean += (ms - self.mean) * (1.0 - (-dt).exp());
        self.max_now = self.max_now.max(ms);
        self.late_now += (ms > most) as u32;
        if window {
            self.max_last = self.max_now;
            self.late_last = self.late_now;
            self.max_now = 0.0;
            self.late_now = 0;
        }
        let max = self.max_last.max(self.max_now);
        // More than one frame over the most in a second counts; a single hitch doesn't.
        let over = self.mean > cap || self.late_last.max(self.late_now) > 1;
        let under = self.mean < cap * 0.7 && max < most * 0.7;
        self.over_s = if over { self.over_s + dt } else { 0.0 };
        self.under_s = if under { self.under_s + dt } else { 0.0 };
        self.hold_s = (self.hold_s - dt).max(0.0);
        if self.over_s >= UP_AFTER_S && self.level < top {
            self.level += 1;
            self.over_s = 0.0;
            self.hold_s = HOLD_S;
        } else if self.under_s >= DOWN_AFTER_S && self.level > 0 && self.hold_s <= 0.0 {
            self.level -= 1;
            self.under_s = 0.0;
        }
    }
}

#[derive(Clone, Debug)]
pub struct Governor {
    pub settings: GovernorSettings,
    gpu: Track,
    sim: Track,
    threads: Track,
    second: f32,
    /// Mean time between two submissions, ms; whether the GPU is shared; how long the gaps have
    /// said otherwise, s.
    gap: f32,
    sharing: bool,
    against_s: f32,
    /// (v0.8.125) The host's frame: its period, its whole GPU work and the part of it the cut
    /// applies to (ms), and how long the cut stays the coarsest after a late frame (s).
    period_ms: f32,
    work_ms: f32,
    cut_ms: f32,
    late_hold_s: f32,
}

impl Default for Governor {
    fn default() -> Self {
        Self::new(GovernorSettings::default())
    }
}

impl Governor {
    pub fn new(settings: GovernorSettings) -> Self {
        // Assume a neighbour until the gaps show there is none.
        Self {
            settings,
            gpu: Track::default(),
            sim: Track::default(),
            threads: Track::default(),
            second: 0.0,
            gap: 0.0,
            sharing: true,
            against_s: 0.0,
            period_ms: 0.0,
            work_ms: 0.0,
            cut_ms: 0.0,
            late_hold_s: 0.0,
        }
    }

    /// (v0.8.125) Once a frame, before `update`: the frame period (ms), the frame's whole GPU work
    /// (ms: everything the frame submits, the host's own passes too), the part of it that is cut
    /// (the renderer's), and whether the frame was late (a frame slot passed without one). A late
    /// frame holds the coarsest cut for `LATE_HOLD_S`.
    pub fn frame(&mut self, period_ms: f32, work_ms: f32, cut_ms: f32, late: bool) {
        self.period_ms = period_ms.max(0.0);
        self.work_ms = work_ms.max(0.0);
        self.cut_ms = cut_ms.max(0.0);
        if late {
            self.late_hold_s = LATE_HOLD_S;
        }
    }

    /// Once a frame: the frame's real duration (s), its GPU work and its simulation step (ms), and
    /// the hardware threads the process kept busy over the frame (CPU time over real time; 0 where
    /// it can't be measured). `gaps_ms` is the time between this frame's submissions in all
    /// (`GAP_LABEL` in the profile) and `submissions` how many there were.
    pub fn update(&mut self, dt: f32, gpu_ms: f32, sim_ms: f32, busy_threads: f32, gaps_ms: f32, submissions: u32) {
        let dt = dt.clamp(0.0, 0.25);
        self.second += dt;
        self.late_hold_s = (self.late_hold_s - dt).max(0.0);
        let window = self.second >= 1.0;
        if window {
            self.second = 0.0;
        }
        let s = self.settings;
        let top = SPLIT_LEVELS.len() as u32 - 1;
        self.gpu.update(dt, gpu_ms, s.gpu_cap_ms, s.gpu_frame_max_ms, top, window);
        self.sim.update(dt, sim_ms, f32::INFINITY, f32::INFINITY, 0, window);
        self.threads.update(dt, busy_threads, f32::INFINITY, f32::INFINITY, 0, window);
        if submissions > 1 {
            let per = gaps_ms / (submissions - 1) as f32;
            self.gap += (per - self.gap) * (1.0 - (-dt / 0.25).exp());
        }
        // Sharing shows within half a second; being alone has to hold for three.
        let against = if self.sharing { self.gap < ALONE_GAP_MS } else { self.gap > SHARED_GAP_MS };
        self.against_s = if against { self.against_s + dt } else { 0.0 };
        if self.against_s > if self.sharing { 3.0 } else { 0.5 } {
            self.sharing = !self.sharing;
            self.against_s = 0.0;
        }
        if !s.enabled {
            self.gpu.level = 0;
        }
    }

    pub fn level(&self) -> u32 {
        self.gpu.level
    }

    /// GPU work per submission to pass to `CrtRenderer::set_split_ms`. (v0.8.125) Never a cut
    /// whose gaps would take the frame past `FIT` of its period, and the coarsest while held after
    /// a late frame: the frame rate is not the governor's to spend.
    pub fn split_ms(&self) -> f32 {
        let want = if self.sharing || !self.settings.enabled { SPLIT_LEVELS[self.gpu.level as usize] } else { SPLIT_ALONE_MS };
        if self.late_hold_s > 0.0 {
            return SPLIT_ALONE_MS;
        }
        if self.period_ms <= 0.0 {
            return want;
        }
        // (each cut adds about one mean gap; the finest that fits, from the wanted one up)
        let fits = |split: f32| self.work_ms + (self.cut_ms / split).floor() * self.gap.max(0.0) <= FIT * self.period_ms;
        if fits(want) {
            return want;
        }
        SPLIT_LEVELS.iter().copied().filter(|&s| s > want).find(|&s| fits(s)).unwrap_or(SPLIT_ALONE_MS)
    }

    pub fn reading(&self) -> GovernorReading {
        GovernorReading {
            gpu_ms: self.gpu.mean,
            gpu_max_ms: self.gpu.max_last.max(self.gpu.max_now),
            cpu_ms: self.sim.mean,
            cpu_max_ms: self.sim.max_last.max(self.sim.max_now),
            cpu_threads: self.threads.mean,
            level: self.gpu.level,
            split_ms: self.split_ms(),
            sharing: self.sharing,
            gap_ms: self.gap,
            frame_load: if self.period_ms > 0.0 { self.work_ms / self.period_ms } else { 0.0 },
            late_hold: self.late_hold_s > 0.0,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn run(g: &mut Governor, seconds: f32, gpu: f32) {
        for _ in 0..(seconds * 60.0) as u32 {
            g.update(1.0 / 60.0, gpu, 6.0, 1.0, 4.0, 9);
        }
    }

    #[test]
    fn cuts_finer_when_over_and_back_when_well_under() {
        let mut g = Governor::new(GovernorSettings::default());
        run(&mut g, 1.0, 5.0);
        assert_eq!(g.split_ms(), 1.5);
        run(&mut g, 3.0, 12.0);
        assert_eq!(g.level(), 1, "{:?}", g.reading());
        run(&mut g, 2.0, 12.0);
        assert_eq!(g.split_ms(), 0.5);
        // Held after the last step, then back.
        run(&mut g, 10.0, 3.0);
        assert_eq!(g.level(), 2);
        run(&mut g, 20.0, 3.0);
        assert!(g.level() < 2);
    }

    #[test]
    fn frames_over_the_most_count_even_when_the_mean_is_fine() {
        let mut g = Governor::new(GovernorSettings::default());
        for i in 0..(4 * 60) {
            g.update(1.0 / 60.0, if i % 20 == 0 { 14.0 } else { 6.0 }, 6.0, 1.0, 4.0, 9);
        }
        assert_eq!(g.level(), 1, "{:?}", g.reading());
    }

    /// Alone, the frame goes in big pieces; another process showing up between them makes the
    /// cut fine again within half a second.
    #[test]
    fn cuts_coarsely_when_alone() {
        let mut g = Governor::new(GovernorSettings::default());
        for _ in 0..(4 * 60) {
            g.update(1.0 / 60.0, 6.0, 6.0, 1.0, 0.2, 9);
        }
        assert_eq!(g.split_ms(), SPLIT_ALONE_MS);
        for _ in 0..40 {
            g.update(1.0 / 60.0, 6.0, 6.0, 1.0, 4.0, 4);
        }
        assert_eq!(g.split_ms(), 1.5, "{:?}", g.reading());
    }

    /// (v0.8.125) The frame rate first: a frame near its period is not cut finer (the gaps would
    /// make it late), a late frame holds the coarsest cut for `LATE_HOLD_S`, and a light frame is
    /// cut as before.
    #[test]
    fn the_cut_never_costs_the_frame_its_slot() {
        let mut g = Governor::new(GovernorSettings::default());
        // over the budget and sharing, gaps of 0.3 ms between submissions: 0.5 ms wanted
        let step = |g: &mut Governor, period: f32, work: f32, late: bool| {
            g.frame(period, work, work, late);
            g.update(1.0 / 60.0, 12.0, 6.0, 1.0, 3.0, 11);
        };
        for _ in 0..(6 * 60) {
            step(&mut g, 16.7, 5.0, false);
        }
        assert_eq!(g.level(), 2, "{:?}", g.reading());
        assert!((g.reading().gap_ms - 0.3).abs() < 0.01, "{:?}", g.reading());
        // a light frame (5 ms of 16.7, 10 cuts at 0.5 ms: 8 ms): the wanted cut fits
        assert_eq!(g.split_ms(), 0.5, "{:?}", g.reading());
        // the owner's PAL frame: 7 ms of the renderer's and 14.7 of the tube camera's in 20 ms:
        // no finer cut fits — the coarsest
        g.frame(20.0, 21.7, 7.0, false);
        assert_eq!(g.split_ms(), SPLIT_ALONE_MS);
        // 9.5 ms of 16.7: 1.5 ms fits, 1.0 and 0.5 do not
        g.frame(16.7, 9.5, 9.5, false);
        let rd = g.reading();
        assert!((rd.frame_load - 9.5 / 16.7).abs() < 1e-5);
        // (1.5: 9.5 + 6 × 0.3 = 11.3 ≤ 11.69; 1.0: 9.5 + 9 × 0.3 = 12.2 > 11.69)
        assert_eq!(g.split_ms(), 1.5, "{:?}", g.reading());
        // a late frame: the coarsest for 20 s, light or not
        step(&mut g, 16.7, 5.0, true);
        assert_eq!(g.split_ms(), SPLIT_ALONE_MS);
        for _ in 0..(19 * 60) {
            step(&mut g, 16.7, 5.0, false);
        }
        assert!(g.reading().late_hold && g.split_ms() == SPLIT_ALONE_MS);
        for _ in 0..(2 * 60) {
            step(&mut g, 16.7, 5.0, false);
        }
        assert!(!g.reading().late_hold && g.split_ms() == 0.5, "{:?}", g.reading());
    }

    #[test]
    fn disabled_stays_at_the_coarsest_cut() {
        let mut g = Governor::new(GovernorSettings { enabled: false, ..Default::default() });
        run(&mut g, 10.0, 20.0);
        assert_eq!(g.level(), 0);
    }
}
