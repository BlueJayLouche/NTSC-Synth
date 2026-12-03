//! CRTX's RTX sound (v0.8.105, DECISIONS 296): the CRT Simulator's room
//! sound by rays, as its own app runs it (`crt_app/src/sound.rs`), with NTSC
//! Synth's speaker output as the source. The programme audio plays on the
//! set's two speakers; `crt_audio` carries it through the TV's small speaker
//! and case, the room (ray-traced echograms, the wave solver's bass) and a
//! head to the two ears.
//!
//! * Audio thread: NTSC Synth's output callback (`audio.rs`) hands its block
//!   (device rate, after the volume) to [`process`]; the [`Ears`] installed
//!   there (speaker, case, bass, binaural, limiter) replace it with the ears'
//!   signal. Never waits: a lock taken elsewhere passes the block unchanged.
//! * Tube thread: [`Room`] (the app's `SoundOutput` without its device) loads
//!   the heads, feeds the wave solver, sends the direct paths and the GPU's
//!   echograms to a worker that builds the room responses.

use crt_audio::bass::{self, Bass, Limiter, Link};
use crt_audio::binaural::{Binaural, Controls, BLOCK};
use crt_audio::head::{direct_paths, Head};
use crt_audio::hrtf::Heads;
use crt_audio::ir::{IrBuilder, Listening, SoundView};
use crt_audio::speaker::{TvSpeaker, Vibration};
use crt_audio::test_sound::{TestPlayer, TestSound};
use crt_gpu::SoundReading;
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::sync::mpsc::{sync_channel, SyncSender};
use std::sync::{Arc, Mutex};

/// The ears' signal runs about 8 dB over the speakers' on a loud programme;
/// this keeps volume 1 clear of full scale (the CRT app's value).
const HEADROOM: f32 = 0.4;
/// Matches the room in crt_gpu.
const ROOM_HEIGHT: f32 = 2.7;

/// The output device's rate (Hz; 0: no device open), set by NTSC Synth's
/// audio output when it opens a stream.
pub static DEVICE_RATE: AtomicU32 = AtomicU32::new(0);
/// The speakers play (NTSC Synth's speaker output on, real time): set by the
/// receiver every frame.
pub static SPEAKERS: AtomicBool = AtomicBool::new(false);

/// The audio thread's side, installed in [`EARS`] while the room sound runs.
pub struct Ears {
    /// The [`Room`] that installed it (a room dropped after its successor
    /// was made must not take the successor's ears out).
    room: u64,
    rate: u32,
    binaural: Binaural,
    bass: Bass,
    limit: Limiter,
    tv: TvSpeaker,
    case: Vibration,
    test: Option<(TestSound, TestPlayer)>,
    shared: Arc<Flags>,
    stereo: Vec<[f32; 2]>,
}

static EARS: Mutex<Option<Ears>> = Mutex::new(None);
static ROOMS: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);

/// NTSC Synth's output callback: its block (`ch` interleaved channels at
/// `rate`) through the ears, when the room sound runs at this rate. Never
/// waits for the lock.
pub fn process(block: &mut [f32], ch: usize, rate: u32) {
    let Ok(mut g) = EARS.try_lock() else { return };
    let Some(e) = g.as_mut() else { return };
    if e.rate != rate || ch == 0 {
        return;
    }
    let t0 = std::time::Instant::now();
    e.mix(block, ch);
    let us = t0.elapsed().as_micros() as u64;
    e.shared.callback_most.fetch_max(us.min(u32::MAX as u64) as u32, Ordering::Relaxed);
}

impl Ears {
    fn mix(&mut self, block: &mut [f32], ch: usize) {
        let on = self.shared.on.load(Ordering::Relaxed);
        self.binaural.on = on;
        let volume = f32::from_bits(self.shared.volume.load(Ordering::Relaxed));
        self.binaural.volume = volume * if on { HEADROOM } else { 1.0 };
        // the test sound chosen in the CRTX tab plays instead of the programme
        let want = *self.shared.test.lock().unwrap();
        if self.test.as_ref().map(|t| t.0) != want {
            self.test = want.map(|t| (t, TestPlayer::new(t, self.rate as f32)));
        }
        for part in block.chunks_mut(ch * self.stereo.len()) {
            let n = part.len() / ch;
            let stereo = &mut self.stereo[..n];
            for (s, f) in stereo.iter_mut().zip(part.chunks(ch)) {
                *s = if ch >= 2 { [f[0], f[1]] } else { [f[0], f[0]] };
            }
            if let Some((_, p)) = self.test.as_mut() {
                for s in stereo.iter_mut() {
                    *s = p.next();
                }
            }
            self.tv.process(stereo);
            self.case.process(stereo);
            if on {
                self.bass.before(stereo);
            }
            self.binaural.process(stereo);
            if on {
                self.bass.after(stereo, self.binaural.volume);
                self.limit.run(stereo);
            }
            for (f, s) in part.chunks_mut(ch).zip(stereo.iter()) {
                if ch >= 2 {
                    f[0] = s[0];
                    f[1] = s[1];
                    for o in f[2..].iter_mut() {
                        *o = 0.0;
                    }
                } else {
                    f[0] = 0.5 * (s[0] + s[1]);
                }
            }
        }
    }
}

/// What the worker hears about.
enum News {
    Reading(SoundReading, bool),
    Early(Vec<f32>),
    Now(Listening, [[f32; 3]; 2]),
}

/// Settings the audio thread reads.
#[derive(Default)]
struct Flags {
    on: AtomicBool,
    volume: AtomicU32,
    want_view: AtomicBool,
    test: Mutex<Option<TestSound>>,
    /// The ears' longest run in a callback since last read, µs.
    callback_most: AtomicU32,
}

/// The tube thread's side of the room sound.
pub struct Room {
    id: u64,
    rate: f32,
    flags: Arc<Flags>,
    controls: std::sync::mpsc::Sender<[crt_audio::head::DirectPath; 4]>,
    news: SyncSender<News>,
    heads: Arc<Heads>,
    decay: Arc<Mutex<[f32; 8]>>,
    view: Arc<Mutex<Option<Arc<SoundView>>>>,
    link: Arc<Link>,
    tv_speaker: Arc<AtomicBool>,
    vibration: Arc<AtomicBool>,
    moved: bool,
}

impl Room {
    /// Load the heads at the output's rate (48 kHz when no device is open
    /// yet), install the ears in the audio callback and start the worker.
    pub fn start() -> Room {
        let r = DEVICE_RATE.load(Ordering::Relaxed);
        let rate = if r > 0 { r as f32 } else { 48_000.0 };
        let heads = Arc::new(Heads::load(rate));
        let flags = Arc::new(Flags::default());
        flags.on.store(true, Ordering::Relaxed);
        flags.volume.store(1f32.to_bits(), Ordering::Relaxed);
        let link = Link::new();
        let (tv_speaker, vibration) = (Arc::new(AtomicBool::new(false)), Arc::new(AtomicBool::new(false)));
        let (binaural, controls) = Binaural::new(rate, heads.clone());
        let id = ROOMS.fetch_add(1, Ordering::Relaxed) + 1;
        let ears = Ears {
            room: id,
            rate: rate as u32,
            binaural,
            bass: Bass::new(link.clone(), rate, ROOM_HEIGHT),
            limit: Limiter::new(rate),
            tv: TvSpeaker::new(rate, tv_speaker.clone()),
            case: Vibration::new(rate, vibration.clone()),
            test: None,
            shared: flags.clone(),
            stereo: vec![[0.0; 2]; 16384],
        };
        *EARS.lock().unwrap() = Some(ears);
        let Controls { paths, responses, spent } = controls;
        let (send, get) = sync_channel::<News>(8);
        let decay = Arc::new(Mutex::new([0.0; 8]));
        let view: Arc<Mutex<Option<Arc<SoundView>>>> = Arc::new(Mutex::new(None));
        let (d2, h2, v2, f2) = (decay.clone(), heads.clone(), view.clone(), flags.clone());
        // the worker that builds the responses, so the audio thread never does
        // (the CRT app's, unchanged)
        crt_gpu::os::spawn("crtx room sound", crt_gpu::os::Priority::BelowNormal, move || {
            let mut builder = IrBuilder::new(rate, BLOCK, h2);
            let mut listening: Option<Listening> = None;
            let (mut built, mut held) = (None::<Listening>, 0);
            let mut where_ = [[0.0f32; 3]; 2];
            let mut readings = 0u32;
            while let Ok(first) = get.recv() {
                let (mut early, mut late, mut fresh) = (false, false, false);
                let mut take = |n: News, builder: &mut IrBuilder| match n {
                    News::Reading(r, moved) => {
                        builder.add(&r.field, &r.echoes, r.frames, moved);
                        builder.set_arrivals(&r.arrivals);
                        readings += 1;
                        late |= readings % 5 == 1;
                        fresh = true;
                    }
                    News::Early(e) => {
                        builder.set_early(&e);
                        early = true;
                    }
                    News::Now(l, speakers) => {
                        where_ = speakers;
                        let was = listening.replace(l);
                        early |= !l.gpu && was != Some(l);
                        late |= was.map_or(true, |w| (w.set, w.order, w.spread) != (l.set, l.order, l.spread));
                    }
                };
                take(first, &mut builder);
                while let Ok(n) = get.try_recv() {
                    take(n, &mut builder);
                }
                let Some(l) = listening else { continue };
                if early {
                    let same = built == Some(l);
                    if same && held < 9 {
                        held += 1;
                        early = false;
                    } else {
                        held = 0;
                        built = Some(l);
                    }
                }
                if early {
                    builder.build_early(&l);
                    if responses.send(builder.early_part()).is_err() {
                        return;
                    }
                }
                if late {
                    builder.build_late(&l);
                    if responses.send(builder.late_part()).is_err() {
                        return;
                    }
                }
                if fresh && f2.want_view.load(Ordering::Relaxed) {
                    *v2.lock().unwrap() = Some(Arc::new(builder.view(&l, where_)));
                }
                while spent.try_recv().is_ok() {}
                if late {
                    *d2.lock().unwrap() = builder.decay_times();
                }
            }
        });
        Room { id, rate, flags, controls: paths, news: send, heads, decay, view, link, tv_speaker, vibration, moved: false }
    }

    pub fn rate(&self) -> f32 {
        self.rate
    }

    /// The ears were made for another output rate than the device's now.
    pub fn stale(&self) -> bool {
        let r = DEVICE_RATE.load(Ordering::Relaxed);
        r > 0 && r != self.rate as u32
    }

    /// The whole path on (else the speakers go straight out) and its volume.
    pub fn set(&self, on: bool, volume: f32) {
        self.flags.on.store(on, Ordering::Relaxed);
        self.flags.volume.store(volume.to_bits(), Ordering::Relaxed);
    }

    /// The test sound in place of the programme (None: the programme).
    pub fn set_test(&self, t: Option<TestSound>) {
        *self.flags.test.lock().unwrap() = t;
    }

    pub fn moved(&mut self) {
        self.moved = true;
    }

    pub fn heads(&self) -> &Arc<Heads> {
        &self.heads
    }

    pub fn head_names(&self) -> Vec<String> {
        self.heads.sets.iter().map(|s| s.name.clone()).collect()
    }

    /// Whether the bass goes through the wave solver, and how.
    pub fn bass_run(&self, on: bool, live: &crt_core::LiveParams) {
        self.link.running.store(on, Ordering::Relaxed);
        self.link.ahead.store(if live.sound_wave_head { crt_audio::solver_ears::LEAD } else { 0 }, Ordering::Relaxed);
        self.link.grid.store(live.sound_wave_grid, Ordering::Relaxed);
        self.tv_speaker.store(live.sound_tv_speaker, Ordering::Relaxed);
        self.vibration.store(live.sound_vibration, Ordering::Relaxed);
        self.link.gain.store(live.sound_bass_level.to_bits(), Ordering::Relaxed);
        self.link.lowest.store(live.sound_lowest.to_bits(), Ordering::Relaxed);
        self.link.deep_db.store(live.sound_deep_db.to_bits(), Ordering::Relaxed);
    }

    pub fn bass_take(&self, out: &mut Vec<[f32; 2]>, most: usize) {
        self.link.take(out, most);
    }

    pub fn bass_give(&self, ears: &[[f32; 2]]) {
        self.link.give(ears);
    }

    /// Seconds in one solver step.
    pub fn bass_step(&self, grid: usize) -> f32 {
        bass::ratio(grid, ROOM_HEIGHT, self.rate) as f32 / self.rate
    }

    /// How long the sound waits for the bass (ms), and bass samples too late to play.
    pub fn bass_wait(&self) -> u32 {
        self.link.wait_ms.load(Ordering::Relaxed)
    }

    pub fn bass_late(&self) -> u64 {
        self.link.late.load(Ordering::Relaxed)
    }

    /// The sound's delay against the speakers' (ms): the convolution block
    /// and, with the wave solver's bass, its wait.
    pub fn delay_ms(&self, wave: bool) -> f32 {
        BLOCK as f32 / self.rate * 1000.0 + if wave { self.bass_wait() as f32 } else { 0.0 }
    }

    pub fn want_view(&self, want: bool) {
        self.flags.want_view.store(want, Ordering::Relaxed);
    }

    pub fn view(&self) -> Option<Arc<SoundView>> {
        self.view.lock().unwrap().clone()
    }

    /// Reverberation time at 1 kHz from the rays (s).
    pub fn decay(&self) -> f32 {
        self.decay.lock().unwrap()[4]
    }

    /// The ears' longest run in an audio callback since the last call (µs).
    pub fn callback_most(&self) -> u32 {
        self.flags.callback_most.swap(0, Ordering::Relaxed)
    }

    /// One frame's news: the direct paths now, and the GPU's echoes.
    pub fn update(&mut self, listening: Listening, speakers: [[f32; 3]; 2], open: &[[f32; 8]; 4], early: Option<Vec<f32>>, reading: Option<SoundReading>) {
        let head: &Head = &listening.head;
        let mut paths = direct_paths(head, listening.set, &self.heads.sets[listening.set], speakers, open, listening.blend, listening.near);
        for p in paths.iter_mut() {
            p.delay = (p.delay + listening.offset / crt_audio::head::SPEED_OF_SOUND).max(0.0);
        }
        let _ = self.controls.send(paths);
        let _ = self.news.try_send(News::Now(listening, speakers));
        if let Some(e) = early {
            let _ = self.news.try_send(News::Early(e));
        }
        if let Some(r) = reading {
            if self.news.try_send(News::Reading(r, self.moved)).is_ok() {
                self.moved = false;
            }
        }
    }
}

impl Drop for Room {
    /// Its ears leave the audio callback (the speakers play as before) —
    /// only its own: a room made again (another output rate) installed new
    /// ones before this one went (v0.8.105: this took the new room's ears
    /// out, and the sound stayed off until switched off and on).
    fn drop(&mut self) {
        let mut e = EARS.lock().unwrap();
        if e.as_ref().is_some_and(|e| e.room == self.id) {
            *e = None;
        }
    }
}
