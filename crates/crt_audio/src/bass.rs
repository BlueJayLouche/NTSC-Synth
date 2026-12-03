//! The bass path. Everything below the crossover leaves the rays and goes through a wave solver on
//! the GPU, which hears the room's modes and the set's shape. This side runs on the audio thread and
//! stays small: a crossover, a few filters, and two rings shared with the render thread.
//!
//! The solver works a frame or two behind, so the rest of the sound waits the same time in a short
//! delay and the two parts arrive together. A step of the solver matches one low rate sample, so
//! the audio clock sets how many steps each frame runs and nothing can drift.

use std::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, AtomicUsize, Ordering};
use std::sync::Arc;

/// One choice of grid: cells up the room's height, and the crossover it can carry.
#[derive(Clone, Copy, Debug)]
pub struct Grid {
    pub name: &'static str,
    pub cells_up: u32,
    pub crossover: f32,
}

/// Finer grids reach higher and cost more. A cell count of ten to the wavelength keeps the wave's
/// speed true, which sets each crossover.
pub const GRIDS: [Grid; 3] = [
    Grid { name: "10 cm, to 250 Hz", cells_up: 27, crossover: 250.0 },
    Grid { name: "13.5 cm, to 200 Hz", cells_up: 20, crossover: 200.0 },
    Grid { name: "19 cm, to 140 Hz", cells_up: 14, crossover: 140.0 },
];

/// How long the rest of the sound waits for the bass at first, in seconds.
pub const WAIT: f32 = 0.04;
/// It waits longer each time the bass comes late, up to this. Slow frames need more.
const WAIT_STEP: f32 = 0.02;
const WAIT_MOST: f32 = 0.27;
/// Samples the sound takes to fade across to a longer wait.
const CROSSING: usize = 480;
/// Seconds between one lengthening of the wait and the next.
const LONGER_EVERY: f32 = 0.5;
const RING: usize = 1 << 13;
/// Where the very low bass shelf sits.
const DEEP_HZ: f32 = 60.0;
/// The bass's level at a setting of one, where it meets the sound above the crossover evenly.
const MEETS: f32 = 1.6;
/// The room's sound above the crossover rises by about 3 dB an octave as it falls, and this
/// carries that on down through the bass: a shelf this many dB high around this frequency.
const WARMTH: (f32, f32) = (14.0, 110.0);
/// The bass alone is held under this, so that a big note can't take the rest of the sound down.
const BASS_MOST: f32 = 0.7;

/// The cell size in metres, for a room of this height.
pub fn cell_size(grid: usize, height: f32) -> f32 {
    height / GRIDS[grid].cells_up as f32
}

/// Output samples to one solver step. The step must be short enough for the wave to stay stable
/// on this grid: one cell at the speed of sound along the cell's diagonal.
pub fn ratio(grid: usize, height: f32, rate: f32) -> usize {
    let shortest = cell_size(grid, height) / (crate::head::SPEED_OF_SOUND * 3f32.sqrt());
    ((rate * shortest).floor() as usize).max(1)
}

/// The two rings between the audio thread and the render thread.
pub struct Link {
    going: Vec<[AtomicU32; 2]>,
    sent: AtomicU64,
    taken: AtomicU64,
    back: Vec<[AtomicU32; 2]>,
    returned: AtomicU64,
    /// Samples of bass that arrived too late to play.
    pub late: AtomicU64,
    pub running: AtomicBool,
    /// Steps of delay in what comes back, to read past, for the solver's ears.
    pub ahead: AtomicUsize,
    pub grid: AtomicUsize,
    /// The level of the bass, as bits. At one, its pressure at the ears is true to the room's.
    pub gain: AtomicU32,
    /// How long the sound waits now, in milliseconds.
    pub wait_ms: AtomicU32,
    /// Below this many Hz, as bits, nothing goes in or comes out. A sealed box can't push air one
    /// way for long, and in a closed room the solver would pile that up as pressure.
    pub lowest: AtomicU32,
    /// The level of the very low bass in dB, as bits.
    pub deep_db: AtomicU32,
}

impl Link {
    pub fn new() -> Arc<Self> {
        let ring = || (0..RING).map(|_| [AtomicU32::new(0), AtomicU32::new(0)]).collect();
        Arc::new(Self {
            going: ring(),
            sent: AtomicU64::new(0),
            taken: AtomicU64::new(0),
            back: ring(),
            returned: AtomicU64::new(0),
            late: AtomicU64::new(0),
            running: AtomicBool::new(false),
            ahead: AtomicUsize::new(0),
            grid: AtomicUsize::new(1),
            gain: AtomicU32::new(1f32.to_bits()),
            wait_ms: AtomicU32::new(0),
            lowest: AtomicU32::new(30f32.to_bits()),
            deep_db: AtomicU32::new(0f32.to_bits()),
        })
    }

    fn send(&self, s: [f32; 2]) {
        let at = self.sent.load(Ordering::Relaxed);
        let slot = &self.going[at as usize % RING];
        slot[0].store(s[0].to_bits(), Ordering::Relaxed);
        slot[1].store(s[1].to_bits(), Ordering::Relaxed);
        self.sent.store(at + 1, Ordering::Release);
    }

    /// The render thread's side: what the solver should run next, at most `most` steps.
    pub fn take(&self, out: &mut Vec<[f32; 2]>, most: usize) {
        out.clear();
        let sent = self.sent.load(Ordering::Acquire);
        let mut taken = self.taken.load(Ordering::Relaxed);
        // Fallen a whole ring behind: skip ahead, and the ring back stays in step.
        if sent - taken > RING as u64 {
            taken = sent - RING as u64;
            self.returned.store(taken, Ordering::Release);
        }
        while taken < sent && out.len() < most {
            let slot = &self.going[taken as usize % RING];
            out.push([f32::from_bits(slot[0].load(Ordering::Relaxed)), f32::from_bits(slot[1].load(Ordering::Relaxed))]);
            taken += 1;
        }
        self.taken.store(taken, Ordering::Relaxed);
    }

    /// The render thread's side: what the ears heard, in the order the steps ran.
    pub fn give(&self, ears: &[[f32; 2]]) {
        let mut at = self.returned.load(Ordering::Relaxed);
        for e in ears {
            let slot = &self.back[at as usize % RING];
            slot[0].store(e[0].to_bits(), Ordering::Relaxed);
            slot[1].store(e[1].to_bits(), Ordering::Relaxed);
            at += 1;
        }
        self.returned.store(at, Ordering::Release);
    }

    fn read(&self, at: u64) -> Option<[f32; 2]> {
        let end = self.returned.load(Ordering::Acquire);
        if at >= end || at + RING as u64 <= end {
            return None;
        }
        let slot = &self.back[at as usize % RING];
        Some([f32::from_bits(slot[0].load(Ordering::Relaxed)), f32::from_bits(slot[1].load(Ordering::Relaxed))])
    }
}

#[derive(Clone, Copy, Default)]
struct Biquad {
    b: [f32; 3],
    a: [f32; 2],
    z: [f32; 2],
}

impl Biquad {
    /// Butterworth, from the bilinear transform.
    fn new(fc: f32, rate: f32, high: bool) -> Self {
        let w = 2.0 * std::f32::consts::PI * fc / rate;
        let (s, c) = w.sin_cos();
        let alpha = s * std::f32::consts::FRAC_1_SQRT_2;
        let n = 1.0 + alpha;
        let g = if high { (1.0 + c) / 2.0 } else { (1.0 - c) / 2.0 };
        let b = if high { [g, -2.0 * g, g] } else { [g, 2.0 * g, g] };
        Self { b: b.map(|v| v / n), a: [-2.0 * c / n, (1.0 - alpha) / n], z: [0.0; 2] }
    }

    /// A low shelf (Bristow-Johnson's cookbook).
    fn shelf(db: f32, fc: f32, rate: f32) -> Self {
        let a = 10f32.powf(db / 40.0);
        let w = 2.0 * std::f32::consts::PI * fc / rate;
        let (s, c) = w.sin_cos();
        let alpha = s * 0.5 * ((a + 1.0 / a) * (1.0 / 0.7 - 1.0) + 2.0).sqrt();
        let root = 2.0 * a.sqrt() * alpha;
        let n = (a + 1.0) + (a - 1.0) * c + root;
        Self {
            b: [a * ((a + 1.0) - (a - 1.0) * c + root) / n, 2.0 * a * ((a - 1.0) - (a + 1.0) * c) / n, a * ((a + 1.0) - (a - 1.0) * c - root) / n],
            a: [-2.0 * ((a - 1.0) + (a + 1.0) * c) / n, ((a + 1.0) + (a - 1.0) * c - root) / n],
            z: [0.0; 2],
        }
    }

    #[inline]
    fn run(&mut self, x: f32) -> f32 {
        let y = self.b[0] * x + self.z[0];
        self.z[0] = self.b[1] * x - self.a[0] * y + self.z[1];
        self.z[1] = self.b[2] * x - self.a[1] * y;
        y
    }
}

/// The audio thread's side.
pub struct Bass {
    link: Arc<Link>,
    rate: f32,
    height: f32,
    grid: usize,
    every: usize,
    wait: usize,
    /// The wait it had before it grew, while the rest of the sound fades across.
    old_wait: usize,
    crossing: usize,
    longer: bool,
    /// Samples since the wait last grew.
    since_longer: usize,
    /// The bass's own fade, which takes it down when a sample is late and back up after.
    level: f32,
    want: f32,
    ramp: f32,
    low: [[Biquad; 2]; 2],
    high: [[Biquad; 2]; 2],
    sub: [[Biquad; 2]; 2],
    warm: [Biquad; 2],
    deep: [Biquad; 2],
    /// Takes what the room's pressure drifts by out of what the ears hear.
    drain: [[Biquad; 2]; 2],
    tuned: (u32, u32),
    /// Turns down only the very biggest bass notes.
    hold: f32,
    release: f32,
    smooth: [[Biquad; 2]; 2],
    held: Vec<[f32; 2]>,
    at: usize,
    count: usize,
    from: [f32; 2],
    to: [f32; 2],
    /// The next step to read back, how many steps to wait first, and where in a step this is.
    reading: u64,
    pause: u64,
    phase: usize,
}

impl Bass {
    pub fn new(link: Arc<Link>, rate: f32, height: f32) -> Self {
        let mut me = Self {
            link,
            rate,
            height,
            grid: usize::MAX,
            every: 1,
            wait: 0,
            old_wait: 0,
            crossing: 0,
            longer: false,
            since_longer: usize::MAX / 2,
            level: 0.0,
            want: 0.0,
            ramp: 1.0 / (rate * 0.004),
            low: Default::default(),
            high: Default::default(),
            sub: Default::default(),
            warm: Default::default(),
            deep: Default::default(),
            drain: Default::default(),
            tuned: (0, 0),
            hold: 1.0,
            release: 1.0 / (rate * 0.15),
            smooth: Default::default(),
            held: Vec::new(),
            at: 0,
            count: 0,
            from: [0.0; 2],
            to: [0.0; 2],
            reading: 0,
            pause: 0,
            phase: 0,
        };
        me.choose(1);
        me
    }

    fn choose(&mut self, grid: usize) {
        let first = self.grid == usize::MAX;
        self.grid = grid;
        self.every = ratio(grid, self.height, self.rate);
        let fc = GRIDS[grid].crossover;
        let step = self.rate / self.every as f32;
        // New settings, with what the filters hold kept, so that a change can't click.
        let retune = |old: &mut [[Biquad; 2]; 2], new: Biquad| {
            for f in old.iter_mut().flatten() {
                let z = f.z;
                *f = new;
                f.z = z;
            }
        };
        retune(&mut self.low, Biquad::new(fc, self.rate, false));
        retune(&mut self.high, Biquad::new(fc, self.rate, true));
        // Takes away the corners of the straight lines between the slow samples.
        retune(&mut self.smooth, Biquad::new(step * 0.25, self.rate, false));
        for f in self.warm.iter_mut() {
            let z = f.z;
            *f = Biquad::shelf(WARMTH.0, WARMTH.1, step);
            f.z = z;
        }
        self.tune_deep();
        self.old_wait = self.wait;
        self.wait = (WAIT * step).ceil() as usize * self.every;
        self.crossing = if first { 0 } else { CROSSING };
        self.link.wait_ms.store((self.wait as f32 / self.rate * 1000.0) as u32, Ordering::Relaxed);
        if first {
            self.held = vec![[0.0; 2]; (WAIT_MOST * self.rate) as usize + 1];
        }
        // One solver step is now a different number of samples. Reading starts again from the
        // next step sent, after the whole wait, and what is already on its way is passed over.
        self.reading = self.link.sent.load(Ordering::Relaxed);
        self.pause = (self.wait / self.every) as u64;
        self.phase = 0;
        self.count = 0;
        self.want = 0.0;
        self.hold = 1.0;
    }

    /// Sets the very low bass filters from the panel's settings.
    fn tune_deep(&mut self) {
        let (lowest, deep) = (self.link.lowest.load(Ordering::Relaxed), self.link.deep_db.load(Ordering::Relaxed));
        self.tuned = (lowest, deep);
        let step = self.rate / self.every as f32;
        let hz = f32::from_bits(lowest).clamp(10.0, step * 0.25);
        let cut = Biquad::new(hz, step, true);
        for f in self.sub.iter_mut().chain(self.drain.iter_mut()).flatten() {
            let z = f.z;
            *f = cut;
            f.z = z;
        }
        for f in self.deep.iter_mut() {
            let z = f.z;
            *f = Biquad::shelf(f32::from_bits(deep), DEEP_HZ, step);
            f.z = z;
        }
    }

    /// Splits the speakers' signal: the low part goes to the solver, and `io` becomes the rest, delayed.
    pub fn before(&mut self, io: &mut [[f32; 2]]) {
        if !self.link.running.load(Ordering::Relaxed) {
            return;
        }
        let grid = self.link.grid.load(Ordering::Relaxed);
        if grid != self.grid {
            self.choose(grid);
        }
        if (self.link.lowest.load(Ordering::Relaxed), self.link.deep_db.load(Ordering::Relaxed)) != self.tuned {
            self.tune_deep();
        }
        // Late bass has faded out by now, so it can jump to its new place. The rest of the
        // sound fades across to its own, so that this can't be heard as a skip.
        // Only once in a while: a single stall of the render thread can last many audio blocks, and
        // nothing that happened then says that the wait is too short.
        self.since_longer += io.len();
        if self.longer && self.since_longer < (self.rate * LONGER_EVERY) as usize {
            self.longer = false;
        }
        if self.longer {
            self.longer = false;
            self.since_longer = 0;
            self.old_wait = self.wait;
            self.crossing = CROSSING;
            let step = (WAIT_STEP * self.rate / self.every as f32).ceil() as usize * self.every;
            let most = (WAIT_MOST * self.rate) as usize / self.every * self.every;
            let wait = (self.wait + step).min(most);
            self.pause += ((wait - self.wait) / self.every) as u64;
            self.wait = wait;
            self.link.wait_ms.store((self.wait as f32 / self.rate * 1000.0) as u32, Ordering::Relaxed);
        }
        let size = self.held.len();
        for s in io.iter_mut() {
            let mut low = [0.0; 2];
            for c in 0..2 {
                let once = self.low[c][0].run(s[c]);
                low[c] = self.low[c][1].run(once);
                let once = self.high[c][0].run(s[c]);
                s[c] = self.high[c][1].run(once);
            }
            self.count += 1;
            if self.count >= self.every {
                self.count = 0;
                for c in 0..2 {
                    let once = self.sub[c][0].run(low[c]);
                    let once = self.sub[c][1].run(once);
                    let once = self.warm[c].run(once);
                    low[c] = self.deep[c].run(once);
                }
                self.link.send(low);
            }
            self.held[self.at] = *s;
            *s = self.held[(self.at + size - self.wait) % size];
            if self.crossing > 0 {
                let old = self.held[(self.at + size - self.old_wait) % size];
                let t = self.crossing as f32 / CROSSING as f32;
                *s = [s[0] + (old[0] - s[0]) * t, s[1] + (old[1] - s[1]) * t];
                self.crossing -= 1;
            }
            self.at = (self.at + 1) % size;
        }
    }

    /// Adds what the solver heard to the ears' signal.
    pub fn after(&mut self, ears: &mut [[f32; 2]], volume: f32) {
        if !self.link.running.load(Ordering::Relaxed) {
            return;
        }
        let gain = f32::from_bits(self.link.gain.load(Ordering::Relaxed)) * volume * MEETS;
        for e in ears.iter_mut() {
            let phase = self.phase;
            self.phase = (phase + 1) % self.every;
            if phase == 0 {
                self.from = self.to;
                if self.pause > 0 {
                    self.pause -= 1;
                } else {
                    match self.link.read(self.reading + self.link.ahead.load(Ordering::Relaxed) as u64) {
                        Some(v) => {
                            for c in 0..2 {
                                let once = self.drain[c][0].run(v[c]);
                                self.to[c] = self.drain[c][1].run(once);
                            }
                            self.want = 1.0;
                        }
                        // Nothing has come back since the sound began: the GPU hasn't started.
                        None if self.link.returned.load(Ordering::Acquire) == 0 => {}
                        None => {
                            // Not back yet: hold the last sample and fade, instead of a step to nothing.
                            self.link.late.fetch_add(1, Ordering::Relaxed);
                            self.want = 0.0;
                            self.longer = true;
                        }
                    }
                    self.reading += 1;
                }
            }
            let t = phase as f32 / self.every as f32;
            let mut out = [0.0; 2];
            for c in 0..2 {
                let v = self.from[c] + (self.to[c] - self.from[c]) * t;
                let once = self.smooth[c][0].run(v);
                out[c] = self.smooth[c][1].run(once) * gain * self.level;
            }
            // Slow enough for a bass note to pass through unbent.
            let top = out[0].abs().max(out[1].abs()) * self.hold;
            self.hold = if top > BASS_MOST { self.hold * BASS_MOST / top } else { (self.hold + self.release).min(1.0) };
            e[0] += out[0] * self.hold;
            e[1] += out[1] * self.hold;
            self.level = if self.want > self.level { (self.level + self.ramp).min(1.0) } else { (self.level - self.ramp).max(0.0) };
        }
    }
}

/// Keeps the ears' signal under full scale without touching anything below it. It looks a
/// millisecond ahead, so a peak is turned down smoothly before it comes.
pub struct Limiter {
    held: Vec<[f32; 2]>,
    at: usize,
    gain: f32,
    release: f32,
    fall: f32,
    reach: usize,
    peak_left: usize,
    peak: f32,
}

impl Limiter {
    const CEILING: f32 = 0.97;

    pub fn new(rate: f32) -> Self {
        let reach = (rate * 0.001) as usize;
        Self {
            held: vec![[0.0; 2]; reach.max(1)],
            at: 0,
            gain: 1.0,
            release: 1.0 / (rate * 0.2),
            fall: 1.0 / reach.max(1) as f32,
            reach,
            peak_left: 0,
            peak: 0.0,
        }
    }

    pub fn run(&mut self, io: &mut [[f32; 2]]) {
        for s in io.iter_mut() {
            let level = s[0].abs().max(s[1].abs());
            if level >= self.peak || self.peak_left == 0 {
                self.peak = level;
                self.peak_left = self.reach;
            } else {
                self.peak_left -= 1;
            }
            let want = if self.peak > Self::CEILING { Self::CEILING / self.peak } else { 1.0 };
            self.gain = if want < self.gain { (self.gain - self.fall).max(want) } else { (self.gain + self.release).min(want) };
            let out = std::mem::replace(&mut self.held[self.at], *s);
            self.at = (self.at + 1) % self.held.len();
            *s = [(out[0] * self.gain).clamp(-1.0, 1.0), (out[1] * self.gain).clamp(-1.0, 1.0)];
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// With a solver that just hands the signal back, the two parts add up to an even response.
    #[test]
    fn the_limiter_holds_the_ceiling_and_leaves_the_rest() {
        let mut l = Limiter::new(48_000.0);
        let mut quiet: Vec<[f32; 2]> = (0..4800).map(|n| [0.5 * (n as f32 * 0.05).sin(); 2]).collect();
        let was = quiet.clone();
        l.run(&mut quiet);
        assert!((quiet[2000][0] - was[2000 - 48][0]).abs() < 1e-5);
        let mut loud: Vec<[f32; 2]> = (0..4800).map(|n| [3.0 * (n as f32 * 0.05).sin(); 2]).collect();
        l.run(&mut loud);
        assert!(loud.iter().skip(200).all(|s| s[0].abs() <= 1.0));
    }

    /// A solver that runs 120 ms behind is too late at first. The wait grows to meet it, and
    /// from then on nothing is late.
    #[test]
    fn the_wait_grows_to_meet_slow_frames() {
        let link = Link::new();
        link.running.store(true, Ordering::Relaxed);
        let mut bass = Bass::new(link.clone(), 48_000.0, 2.7);
        let (mut buffer, mut delayed) = (Vec::new(), std::collections::VecDeque::new());
        let mut late_at_half = 0;
        for block in 0..600 {
            let mut io = vec![[0.1f32; 2]; 512];
            bass.before(&mut io);
            link.take(&mut buffer, 4096);
            delayed.push_back(buffer.clone());
            if delayed.len() > 12 {
                link.give(&delayed.pop_front().unwrap());
            }
            bass.after(&mut io, 1.0);
            if block == 300 {
                late_at_half = link.late.load(Ordering::Relaxed);
            }
        }
        assert!(late_at_half > 0, "it should start late");
        assert_eq!(link.late.load(Ordering::Relaxed), late_at_half, "still late after growing");
        assert!(link.wait_ms.load(Ordering::Relaxed) > 100);
    }

    /// Changing the grid while sound plays must not lose the bass.
    #[test]
    fn the_bass_survives_a_change_of_grid() {
        let link = Link::new();
        link.running.store(true, Ordering::Relaxed);
        let mut bass = Bass::new(link.clone(), 48_000.0, 2.7);
        let mut buffer = Vec::new();
        let mut time = 0usize;
        for grid in [1, 2, 0, 1, 2] {
            link.grid.store(grid, Ordering::Relaxed);
            let mut energy = 0.0f32;
            for block in 0..150 {
                let mut io: Vec<[f32; 2]> = (0..512)
                    .map(|n| [(2.0 * std::f32::consts::PI * 80.0 * (time + n) as f32 / 48_000.0).sin() * 0.2; 2])
                    .collect();
                time += 512;
                bass.before(&mut io);
                link.take(&mut buffer, 4096);
                link.give(&buffer);
                io.fill([0.0; 2]);
                bass.after(&mut io, 1.0);
                if block > 75 {
                    energy += io.iter().map(|s| s[0] * s[0]).sum::<f32>();
                }
            }
            assert!(energy > 1.0, "grid {grid} lost the bass: {energy}");
        }
        assert_eq!(link.late.load(Ordering::Relaxed), 0);
    }

    #[test]
    fn parts_add_up_evenly() {
        let rate = 48_000.0;
        let link = Link::new();
        link.running.store(true, Ordering::Relaxed);
        let mut bass = Bass::new(link.clone(), rate, 2.7);
        let mut out = Vec::new();
        let (mut got, mut buffer) = (Vec::new(), Vec::new());
        for block in 0..400 {
            let mut io = vec![[0.0f32; 2]; 512];
            if block == 2 {
                io[0] = [1.0, 1.0];
            }
            bass.before(&mut io);
            link.take(&mut buffer, 4096);
            link.give(&buffer);
            bass.after(&mut io, 1.0);
            got.extend(io.iter().map(|s| s[0]));
            out.push(());
        }
        let level = |f: f32| {
            let (mut re, mut im) = (0.0f64, 0.0f64);
            for (n, v) in got.iter().enumerate() {
                let p = 2.0 * std::f64::consts::PI * f as f64 * n as f64 / rate as f64;
                re += *v as f64 * p.cos();
                im += *v as f64 * p.sin();
            }
            10.0 * (re * re + im * im).log10()
        };
        link.gain.store(1f32.to_bits(), Ordering::Relaxed);
        for f in [400.0, 1000.0, 5000.0] {
            let db = level(f);
            assert!(db.abs() < 1.5, "{f} Hz is {db:.2} dB");
        }
    }
}
