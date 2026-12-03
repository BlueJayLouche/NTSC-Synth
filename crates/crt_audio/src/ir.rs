//! From the rays' records to the responses the sound plays through.
//!
//! An early room is a run of separate echoes, each a true copy of the sound. So the first 80 ms
//! are built from echoes where the rays can tell them: exact mirror reflections, and the mirror
//! paths the rays bring back, gathered into one echo per path. Scattered energy is recorded by
//! speaker, band, arrival direction and time, and only its envelope means anything. Each direction
//! gets its own random arrivals, shaped band by band by that envelope (Schroder 2011; Vorlander
//! 2020). They start sparse, at the rate a room of this size has reflections, and they are only as
//! dense as noise by the end of the 80 ms. The tail is noise. Each direction's signal is encoded into
//! Ambisonics, turned to the head and decoded through the head's filters. Different noise for
//! each direction is what makes the room surround the listener instead of sitting in the middle
//! of the head. The exact mirror reflections go through the head's measured response at their
//! true direction.
//!
//! The first 80 ms decide how a room feels, and they are rebuilt often at full Ambisonic order.
//! The tail is rebuilt less often, from 12 directions at second order at most, because a tail
//! has little direction in it.

use crate::bands::{band_gain, BANDS};
use crate::conv::{Partitioned, Partitioner};
use crate::head::{Head, SPEED_OF_SOUND};
use crate::hrtf::{likeness_hz, EarTable, Heads, LIKENESS_BANDS};
use crate::sh::{channels, real_sh};
use crate::*;
use realfft::num_complex::Complex32;
use realfft::{ComplexToReal, RealFftPlanner, RealToComplex};
use std::collections::HashMap;
use std::sync::Arc;

/// One exact arrival, from the GPU.
#[derive(Clone, Copy, Debug)]
pub struct Arrival {
    pub speaker: usize,
    /// Where it comes from, in the room's frame.
    pub direction: [f32; 3],
    pub metres: f32,
    /// Energy kept in each band after the surfaces and the air.
    pub energy: [f32; BANDS],
    /// Bounces of an exact reflection. Zero for a traced echo, `SCATTER_POINT` for a scatter point.
    pub bounces: u8,
}

/// What shapes the responses besides the rays.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Listening {
    pub head: Head,
    /// Which of the heads.
    pub set: usize,
    /// Ambisonic order. Zero means no direction: the room in the middle of the head.
    pub order: usize,
    pub exact: bool,
    /// Echoes taken from the mirror paths the rays find.
    pub traced: bool,
    /// Sparse arrivals in place of smooth noise for the rest of the first 80 ms.
    pub sparse: bool,
    /// The GPU builds all of the first 80 ms but the traced echoes.
    pub gpu: bool,
    /// Metres the sound's travel is held behind the true distance, so that a fast camera doesn't
    /// bend the pitch. It applies to the direct sound and every early arrival alike.
    pub offset: f32,
    /// The tail is made as unlike between the ears as a diffuse room's is.
    pub spread: bool,
    /// The direct sound blends the nearest head filters.
    pub blend: bool,
    /// The direct sound allows for being close to the head.
    pub near: bool,
}

/// The groups of early sound, in the order the views list them.
pub const LAYERS: [&str; 8] = ["One bounce", "Two bounces", "Three bounces", "Four or more bounces", "Traced echoes", "Scatter points", "Scatter paths", "The rest of the first 80 ms"];

/// `Arrival::bounces` of a fixed scatter point on a surface.
pub const SCATTER_POINT: u8 = 255;
/// `Arrival::bounces` of an arrival from a fixed scatter path.
pub const SCATTER_PATH: u8 = 254;

/// One separate arrival, for the debugging views.
#[derive(Clone, Copy, Debug)]
pub struct Stem {
    pub speaker: usize,
    /// Index into `LAYERS`.
    pub layer: usize,
    pub ms: f32,
    /// Level against the direct sound.
    pub db: f32,
    /// Where it comes from, in the room's frame.
    pub direction: [f32; 3],
}

/// What reaches the head in the first 80 ms, for the debugging views.
#[derive(Clone, Debug, Default)]
pub struct SoundView {
    pub stems: Vec<Stem>,
    /// The sound not in `stems`, as time in ms and level against the direct sound in dB.
    pub rest: Vec<(f32, f32)>,
    /// That same sound by direction and speaker: where from, and level in dB.
    pub rest_dirs: Vec<(usize, [f32; 3], f32)>,
    /// Length of each direction's spike from 0 to 1, for each speaker in turn.
    pub spikes: Vec<f32>,
    /// How many arrivals each of `LAYERS` holds, and their total level against the direct sound.
    pub layers: [(usize, f32); 8],
}

/// One echo gathered from many rays.
#[derive(Clone, Copy)]
struct Echo {
    speaker: usize,
    /// Each sum is weighted by energy.
    direction: [f32; 3],
    metres: f32,
    weight: f32,
    energy: [f32; BANDS],
}

const NOISE_LEN: usize = 1 << 17;
const LATE_ORDER: usize = 2;
const LATE_GROUPS: usize = 12;
const EARLY_FFT: usize = 1 << 13;
const LATE_FFT: usize = 1 << 17;
const IMAGE_FFT: usize = 512;
/// Traced echoes kept for each speaker, strongest first.
const MOST_ECHOES: usize = 1024;
/// Volume of the room in cubic metres, for how fast reflections grow denser.
const ROOM_VOLUME: f32 = 249.0;

/// Echoes closer than this in path length are taken for one.
const ECHO_METRES: f32 = 0.1;

/// What a direction's envelope shapes.
#[derive(Clone, Copy)]
enum Source {
    /// Noise read from this offset.
    Noise(usize),
    /// Sparse arrivals of this direction.
    Sparse(usize),
}

fn nearest_record_direction(v: [f32; 3]) -> usize {
    (0..DIRECTIONS)
        .max_by(|a, b| {
            let dot = |k: usize| {
                let d = direction(k);
                d[0] * v[0] + d[1] * v[1] + d[2] * v[2]
            };
            dot(*a).total_cmp(&dot(*b))
        })
        .unwrap()
}

fn field_at(speaker: usize, band: usize, dir: usize, bin: usize) -> usize {
    ((speaker * BANDS + band) * DIRECTIONS + dir) * TIME_BINS + bin
}

/// The start of a time bin, in samples at the record rate.
fn bin_start(bin: usize) -> usize {
    if bin <= EARLY_BINS {
        bin * EARLY_STEP
    } else {
        EARLY_BINS * EARLY_STEP + (bin - EARLY_BINS) * LATE_STEP
    }
}

struct Spectra {
    forward: Arc<dyn RealToComplex<f32>>,
    inverse: Arc<dyn ComplexToReal<f32>>,
    /// Decoder spectra for the head and order in use: channels by ears.
    decoders: Vec<Vec<Complex32>>,
    size: usize,
}

impl Spectra {
    fn new(size: usize) -> Self {
        let mut planner = RealFftPlanner::new();
        Self { forward: planner.plan_fft_forward(size), inverse: planner.plan_fft_inverse(size), decoders: Vec::new(), size }
    }

    fn load(&mut self, heads: &Heads, set: usize, order: usize, keep: usize) {
        let taps = heads.decoder_taps;
        let source = order.max(1);
        let mut time = vec![0.0f32; self.size];
        self.decoders.clear();
        for c in 0..keep {
            for ear in 0..2 {
                time.fill(0.0);
                time[..taps].copy_from_slice(heads.sets[set].decoder(taps, source, c, ear));
                let mut s = self.forward.make_output_vec();
                self.forward.process(&mut time, &mut s).unwrap();
                self.decoders.push(s);
            }
        }
    }

    /// Encoded channels to one ear's signal, written into `out` from its start.
    fn decode(&self, channel_spectra: &[Vec<Complex32>], ear: usize, out: &mut [f32]) {
        let mut sum = self.ear_spectrum(channel_spectra, ear);
        self.finish(&mut sum, out);
    }

    /// One ear's spectrum from the encoded channels.
    fn ear_spectrum(&self, channel_spectra: &[Vec<Complex32>], ear: usize) -> Vec<Complex32> {
        let mut sum = self.forward.make_output_vec();
        for (c, a) in channel_spectra.iter().enumerate() {
            for ((s, x), d) in sum.iter_mut().zip(a).zip(&self.decoders[c * 2 + ear]) {
                *s += x * d;
            }
        }
        sum
    }

    /// A spectrum back into time, added into `out` from its start.
    fn finish(&self, sum: &mut [Complex32], out: &mut [f32]) {
        sum[0].im = 0.0;
        let last = sum.len() - 1;
        sum[last].im = 0.0;
        let mut time = self.inverse.make_output_vec();
        self.inverse.process(sum, &mut time).unwrap();
        let scale = 1.0 / self.size as f32;
        for (o, t) in out.iter_mut().zip(&time) {
            *o += t * scale;
        }
    }
}

/// What the tail needs to come out of the decoders as alike between the ears as real ears would
/// be, in the sound as it really arrives (after Zotter and Frank 2013, the diffuse field
/// covariance constraint). A low order decoder can't keep the ears apart at high frequencies. How
/// alike real ears are depends on where the sound comes from, so both sides of this are worked out
/// from each band's energy by direction, not from a perfectly even room. Both are sums over small
/// tables made once for each head.
struct Likeness {
    /// Which head and how many channels these were made for.
    made: (usize, usize),
    ears: EarTable,
    /// For each band, channels by channels: what a pair of channels gives through the decoders.
    cross: Vec<f32>,
    left: Vec<f32>,
    right: Vec<f32>,
}

impl Likeness {
    fn new(heads: &Heads, set: usize, late: &Spectra, keep: usize, rate: f32) -> Self {
        let bins = late.decoders[0].len();
        let hz = rate * 0.5 / (bins - 1) as f32;
        // The decoders are short, so their spectra are smooth and every few bins will do.
        let every = ((bins - 1) * 2 / (8 * heads.decoder_taps)).max(1);
        let size = LIKENESS_BANDS * keep * keep;
        let (mut cross, mut left, mut right) = (vec![0.0; size], vec![0.0; size], vec![0.0; size]);
        for b in 0..LIKENESS_BANDS {
            let from = (likeness_hz(b) / 1.1225 / hz) as usize;
            let to = ((likeness_hz(b) * 1.1225 / hz) as usize).max(from + 1);
            for c in 0..keep {
                for k in 0..keep {
                    let (lc, lk) = (&late.decoders[c * 2], &late.decoders[k * 2]);
                    let (rc, rk) = (&late.decoders[c * 2 + 1], &late.decoders[k * 2 + 1]);
                    let at = (b * keep + c) * keep + k;
                    for i in (from..to.min(bins)).step_by(every) {
                        cross[at] += (lc[i] * rk[i].conj()).re;
                        left[at] += (lc[i] * lk[i].conj()).re;
                        right[at] += (rc[i] * rk[i].conj()).re;
                    }
                }
            }
        }
        Self { made: (set, keep), ears: heads.ear_table(set, rate), cross, left, right }
    }

    /// `energy` is one speaker's tail for each record direction by band. `nearest` is the head's
    /// measured direction for each record direction, and `y` the harmonics of each of the tail's
    /// groups, whose energies are `groups`.
    fn gains(&self, energy: &[f32], nearest: &[usize], groups: &[[f32; BANDS]], y: &[[f32; crate::sh::MAX_CHANNELS]]) -> LikenessGains {
        let keep = self.made.1;
        let (mut sum_gain, mut difference_gain) = ([1.0f32; LIKENESS_BANDS], [1.0f32; LIKENESS_BANDS]);
        for b in 0..LIKENESS_BANDS {
            let octave = band_of(likeness_hz(b));
            let (mut cross, mut ll, mut rr) = (0.0f32, 0.0f32, 0.0f32);
            for (d, near) in nearest.iter().enumerate() {
                let e = energy[d * BANDS + octave];
                cross += e * self.ears.cross[*near][b];
                ll += e * self.ears.left[*near][b];
                rr += e * self.ears.right[*near][b];
            }
            let (mut have, mut have_l, mut have_r) = (0.0f32, 0.0f32, 0.0f32);
            for (g, e) in y.iter().zip(groups) {
                for c in 0..keep {
                    for k in 0..keep {
                        let w = e[octave] * g[c] * g[k];
                        let at = (b * keep + c) * keep + k;
                        have += w * self.cross[at];
                        have_l += w * self.left[at];
                        have_r += w * self.right[at];
                    }
                }
            }
            if ll > 0.0 && rr > 0.0 && have_l > 0.0 && have_r > 0.0 {
                let want = (cross / (ll * rr).sqrt()).clamp(-0.98, 0.98);
                let have = (have / (have_l * have_r).sqrt()).clamp(-0.98, 0.98);
                sum_gain[b] = ((1.0 + want) / (1.0 + have)).sqrt().clamp(0.25, 4.0);
                difference_gain[b] = ((1.0 - want) / (1.0 - have)).sqrt().clamp(0.25, 4.0);
            }
        }
        (sum_gain, difference_gain)
    }
}

/// The record band a frequency falls in.
fn band_of(hz: f32) -> usize {
    (hz / 62.5).log2().round().clamp(0.0, BANDS as f32 - 1.0) as usize
}

type LikenessGains = ([f32; LIKENESS_BANDS], [f32; LIKENESS_BANDS]);

/// Applies those scales to the two ears' spectra. This costs no filtering of its own: it happens
/// between the two transforms of the tail. Gains change smoothly from band to band, so that this
/// can't ring in time.
fn set_likeness(left: &mut [Complex32], right: &mut [Complex32], gains: &LikenessGains, rate: f32) {
    let hz = rate * 0.5 / (left.len() - 1) as f32;
    let (sum_gain, difference_gain) = gains;
    let first = likeness_hz(0);
    let thirds = 3.0 * std::f32::consts::LOG2_E;
    for (i, (l, r)) in left.iter_mut().zip(right.iter_mut()).enumerate() {
        let at = (((i as f32 * hz).max(first * 0.5) / first).ln() * thirds).clamp(-3.0, (LIKENESS_BANDS - 1) as f32);
        // Below the first band it fades to nothing: the bass is the solver's.
        let (s, d) = if at < 0.0 {
            let t = (at + 3.0) / 3.0;
            (1.0 + (sum_gain[0] - 1.0) * t, 1.0 + (difference_gain[0] - 1.0) * t)
        } else {
            let b = (at as usize).min(LIKENESS_BANDS - 2);
            let t = at - b as f32;
            (sum_gain[b] + (sum_gain[b + 1] - sum_gain[b]) * t, difference_gain[b] + (difference_gain[b + 1] - difference_gain[b]) * t)
        };
        let (m, e) = ((*l + *r) * 0.5 * s, (*l - *r) * 0.5 * d);
        *l = m + e;
        *r = m - e;
    }
}

/// Builds the four responses from a run of readings.
pub struct IrBuilder {
    rate: f32,
    len: usize,
    early_len: usize,
    heads: Arc<Heads>,
    field: Vec<f32>,
    seen: u32,
    arrivals: Vec<Arrival>,
    noise: Vec<f32>,
    /// Sparse random arrivals for each direction and band, for the first 80 ms.
    sparse: Vec<f32>,
    /// Echoes gathered so far, by speaker, distance and direction.
    echoes: HashMap<(usize, u32, usize), Echo>,
    partitioner: Partitioner,
    early: Spectra,
    late: Spectra,
    image_fwd: Arc<dyn RealToComplex<f32>>,
    image_inv: Arc<dyn ComplexToReal<f32>>,
    /// Each band's gain at each bin of the image transform.
    image_bands: Vec<[f32; BANDS]>,
    groups: [usize; DIRECTIONS],
    group_dirs: [[f32; 3]; LATE_GROUPS],
    /// How alike a diffuse room leaves the ears of this head.
    likeness: Option<Likeness>,
    irs_early: [Vec<f32>; PAIRS],
    gpu_early: [Vec<f32>; PAIRS],
    /// The early part last sent, to tell how alike the next one is.
    last_early: [Vec<f32>; PAIRS],
    irs_late: [Vec<f32>; PAIRS],
    irs: [Vec<f32>; PAIRS],
    loaded: Option<(usize, usize)>,
}

impl IrBuilder {
    pub fn new(rate: f32, block: usize, heads: Arc<Heads>) -> Self {
        let ratio = rate / RECORD_RATE;
        let len = ((bin_start(TIME_BINS) as f32 * ratio) as usize).min(LATE_FFT - heads.decoder_taps);
        let early_len = (bin_start(EARLY_BINS) as f32 * ratio) as usize;
        let mut planner = RealFftPlanner::<f32>::new();
        let (fwd, inv) = (planner.plan_fft_forward(NOISE_LEN), planner.plan_fft_inverse(NOISE_LEN));
        // One white noise, split into bands. Each direction reads it from its own place.
        let mut seed = 0x1234_5678u32;
        let mut white: Vec<f32> = (0..NOISE_LEN)
            .map(|_| {
                let mut sum = 0.0;
                for _ in 0..4 {
                    seed ^= seed << 13;
                    seed ^= seed >> 17;
                    seed ^= seed << 5;
                    sum += seed as f32 / u32::MAX as f32 - 0.5;
                }
                sum * 1.7320508
            })
            .collect();
        let mut spec = fwd.make_output_vec();
        fwd.process(&mut white, &mut spec).unwrap();
        let hz = rate / NOISE_LEN as f32;
        let mut noise = vec![0.0f32; BANDS * NOISE_LEN];
        for band in 0..BANDS {
            // Noise bands add as powers.
            let mut s: Vec<Complex32> = spec.iter().enumerate().map(|(i, c)| *c * band_gain(band, i as f32 * hz).sqrt()).collect();
            s[0].im = 0.0;
            let last = s.len() - 1;
            s[last].im = 0.0;
            let mut t = inv.make_output_vec();
            inv.process(&mut s, &mut t).unwrap();
            for (o, v) in noise[band * NOISE_LEN..(band + 1) * NOISE_LEN].iter_mut().zip(&t) {
                *o = v / NOISE_LEN as f32;
            }
        }
        // Random arrivals for the first 80 ms. The rate of reflections in a room grows with the
        // square of time (Kuttruff), shared here among the directions. Each is as loud as it
        // must be for the average power to be one, so the envelopes shape it just as they do noise.
        let mut sparse = vec![0.0f32; DIRECTIONS * BANDS * early_len];
        let (spike_fwd, spike_inv) = (planner.plan_fft_forward(EARLY_FFT), planner.plan_fft_inverse(EARLY_FFT));
        let spike_hz = rate / EARLY_FFT as f32;
        let filters: Vec<Vec<f32>> = (0..BANDS).map(|b| (0..=EARLY_FFT / 2).map(|i| band_gain(b, i as f32 * spike_hz)).collect()).collect();
        for dir in 0..DIRECTIONS {
            let mut time = vec![0.0f32; EARLY_FFT];
            for (n, t) in time[..early_len].iter_mut().enumerate() {
                let at = n as f32 / rate;
                let c = SPEED_OF_SOUND;
                let per_second = (4.0 * std::f32::consts::PI * c * c * c * at * at / ROOM_VOLUME).max(40.0) / DIRECTIONS as f32;
                let chance = (per_second / rate).min(1.0);
                seed ^= seed << 13;
                seed ^= seed >> 17;
                seed ^= seed << 5;
                if (seed as f32 / u32::MAX as f32) < chance {
                    *t = if seed & 1 == 0 { 1.0 } else { -1.0 } / chance.sqrt();
                }
            }
            let mut spec = spike_fwd.make_output_vec();
            spike_fwd.process(&mut time, &mut spec).unwrap();
            for band in 0..BANDS {
                let mut s: Vec<Complex32> = spec.iter().zip(&filters[band]).map(|(c, g)| *c * *g).collect();
                s[0].im = 0.0;
                let last = s.len() - 1;
                s[last].im = 0.0;
                spike_inv.process(&mut s, &mut time).unwrap();
                let at = (dir * BANDS + band) * early_len;
                for (o, v) in sparse[at..at + early_len].iter_mut().zip(&time) {
                    *o = v / EARLY_FFT as f32;
                }
            }
        }
        // Twelve directions for the tail: the corners of an icosahedron.
        let t = 1.618_034f32;
        let n = (1.0 + t * t).sqrt();
        let corners: [[f32; 3]; LATE_GROUPS] = [
            [-1.0, t, 0.0], [1.0, t, 0.0], [-1.0, -t, 0.0], [1.0, -t, 0.0], [0.0, -1.0, t], [0.0, 1.0, t],
            [0.0, -1.0, -t], [0.0, 1.0, -t], [t, 0.0, -1.0], [t, 0.0, 1.0], [-t, 0.0, -1.0], [-t, 0.0, 1.0],
        ];
        let group_dirs = corners.map(|c| c.map(|v| v / n));
        let groups = std::array::from_fn(|k| {
            let d = direction(k);
            (0..LATE_GROUPS).max_by(|a, b| {
                let dot = |g: usize| group_dirs[g][0] * d[0] + group_dirs[g][1] * d[1] + group_dirs[g][2] * d[2];
                dot(*a).total_cmp(&dot(*b))
            }).unwrap()
        });
        let image_hz = rate / IMAGE_FFT as f32;
        let image_bands = (0..=IMAGE_FFT / 2).map(|i| std::array::from_fn(|b| band_gain(b, i as f32 * image_hz))).collect();
        Self {
            rate,
            len,
            early_len,
            heads,
            field: vec![0.0; FIELD_WORDS],
            seen: 0,
            arrivals: Vec::new(),
            noise,
            sparse,
            echoes: HashMap::new(),
            partitioner: Partitioner::new(block),
            early: Spectra::new(EARLY_FFT),
            late: Spectra::new(LATE_FFT),
            likeness: None,
            image_fwd: planner.plan_fft_forward(IMAGE_FFT),
            image_inv: planner.plan_fft_inverse(IMAGE_FFT),
            image_bands,
            groups,
            group_dirs,
            irs_early: std::array::from_fn(|_| vec![0.0; EARLY_FFT.min(len)]),
            gpu_early: std::array::from_fn(|_| Vec::new()),
            last_early: std::array::from_fn(|_| Vec::new()),
            irs_late: std::array::from_fn(|_| vec![0.0; len]),
            irs: std::array::from_fn(|_| vec![0.0; len]),
            loaded: None,
        }
    }

    /// Takes a new reading. The running average starts as a plain mean and settles to a
    /// quarter new each reading, which follows changes within about half a second.
    pub fn add(&mut self, field: &[u32], echoes: &[Arrival], frames: u32, moved: bool) {
        self.seen = if moved { 2 } else { self.seen + 1 };
        let k = (1.0 / self.seen as f32).max(0.25);
        let scale = 1.0 / (SOUND_FIX * frames.max(1) as f32);
        for (m, v) in self.field.iter_mut().zip(field) {
            *m += (*v as f32 * scale - *m) * k;
        }
        // Rays down one path arrive within a few centimetres and degrees of each other. Those
        // from one reading add up to that echo's energy, which then joins the running average.
        if moved {
            self.echoes.clear();
        }
        let share = 1.0 / frames.max(1) as f32;
        let mut fresh: HashMap<(usize, u32, usize), Echo> = HashMap::new();
        for a in echoes {
            let weight: f32 = a.energy.iter().sum();
            if !(weight > 0.0) {
                continue;
            }
            let key = (a.speaker, (a.metres / ECHO_METRES) as u32, nearest_record_direction(a.direction));
            let e = fresh.entry(key).or_insert(Echo { speaker: a.speaker, direction: [0.0; 3], metres: 0.0, weight: 0.0, energy: [0.0; BANDS] });
            for i in 0..3 {
                e.direction[i] += a.direction[i] * weight;
            }
            e.metres += a.metres * weight;
            e.weight += weight;
            for i in 0..BANDS {
                e.energy[i] += a.energy[i] * share;
            }
        }
        for e in self.echoes.values_mut() {
            e.energy = e.energy.map(|v| v * (1.0 - k));
        }
        for (key, new) in fresh {
            let e = self.echoes.entry(key).or_insert(Echo { energy: [0.0; BANDS], ..new });
            e.direction = new.direction;
            e.metres = new.metres;
            e.weight = new.weight;
            for i in 0..BANDS {
                e.energy[i] += new.energy[i] * k;
            }
        }
        self.echoes.retain(|_, e| e.energy.iter().fold(0.0f32, |a, b| a.max(*b)) > 1e-7);
    }

    /// Echoes found by the rays now in use.
    pub fn echo_count(&self) -> usize {
        self.echoes.len()
    }

    /// The strongest traced echoes of each speaker.
    fn traced(&self) -> Vec<Arrival> {
        let mut out = Vec::new();
        for speaker in 0..SPEAKERS {
            let mut list: Vec<&Echo> = self.echoes.values().filter(|e| e.speaker == speaker).collect();
            list.sort_by(|a, b| b.energy.iter().sum::<f32>().total_cmp(&a.energy.iter().sum::<f32>()));
            for e in list.into_iter().take(MOST_ECHOES) {
                let d = e.direction;
                let l = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt().max(1e-9);
                let metres = e.metres / e.weight.max(1e-12);
                // An image source of this energy at this distance: held as 1 / (4 pi r^2).
                let keep = 4.0 * std::f32::consts::PI * metres * metres;
                out.push(Arrival { speaker, direction: [d[0] / l, d[1] / l, d[2] / l], metres, energy: e.energy.map(|v| v * keep), bounces: 0 });
            }
        }
        out
    }

    pub fn set_arrivals(&mut self, arrivals: &[Arrival]) {
        self.arrivals.clear();
        self.arrivals.extend_from_slice(arrivals);
    }

    /// Writes this direction's sound over `first..last` of the time bins into `out`.
    fn shaped(&self, energy: impl Fn(usize, usize) -> f32, source: Source, first: usize, last: usize, out: &mut [f32]) {
        let ratio = self.rate / RECORD_RATE;
        let four_pi = 4.0 * std::f32::consts::PI;
        for band in 0..BANDS {
            let noise = &self.noise[band * NOISE_LEN..(band + 1) * NOISE_LEN];
            let spikes = match source {
                Source::Sparse(dir) => &self.sparse[(dir * BANDS + band) * self.early_len..][..self.early_len],
                Source::Noise(_) => &[][..],
            };
            let mut was = 0.0f32;
            for bin in first..last {
                let from = (bin_start(bin) as f32 * ratio) as usize;
                let to = ((bin_start(bin + 1) as f32 * ratio) as usize).min(out.len());
                if from >= to {
                    break;
                }
                let now = (energy(band, bin) * four_pi / (to - from) as f32).sqrt();
                // The tail carries straight on from the first 80 ms, with no fade in from silence.
                if bin == first && first > 0 {
                    was = now;
                }
                if now == 0.0 && was == 0.0 {
                    continue;
                }
                let fade = 1.0 / (to - from) as f32;
                match source {
                    Source::Noise(offset) => {
                        for n in from..to {
                            let w = (n - from) as f32 * fade;
                            out[n] += (was + (now - was) * w) * noise[(n + offset) & (NOISE_LEN - 1)];
                        }
                    }
                    Source::Sparse(_) => {
                        for n in from..to.min(self.early_len) {
                            let w = (n - from) as f32 * fade;
                            out[n] += (was + (now - was) * w) * spikes[n];
                        }
                    }
                }
                was = now;
            }
        }
    }

    /// The first 80 ms and the exact reflections, for the head as it is now.
    pub fn build_early(&mut self, l: &Listening) {
        let order = l.order;
        let keep = channels(order);
        let heads = self.heads.clone();
        if self.loaded != Some((l.set, order)) {
            self.early.load(&heads, l.set, order, keep);
            self.late.load(&heads, l.set, order.min(LATE_ORDER), channels(order.min(LATE_ORDER)));
            self.loaded = Some((l.set, order));
        }
        for ir in self.irs_early.iter_mut() {
            ir.fill(0.0);
        }
        let mut one = vec![0.0f32; self.early_len];
        let mut time = vec![0.0f32; EARLY_FFT];
        for speaker in 0..SPEAKERS {
            if l.gpu {
                break;
            }
            let mut encoded = vec![vec![0.0f32; EARLY_FFT]; keep];
            for dir in 0..DIRECTIONS {
                let any = (0..BANDS).any(|b| (0..EARLY_BINS).any(|t| self.field[field_at(speaker, b, dir, t)] > 0.0));
                if !any {
                    continue;
                }
                one.fill(0.0);
                let field = &self.field;
                let offset = (speaker * 7919 + dir * 8191 + 13) * 37;
                // The other speaker borrows another direction's arrivals, so the two differ.
                let source = if l.sparse { Source::Sparse((dir + speaker * 23) % DIRECTIONS) } else { Source::Noise(offset) };
                self.shaped(|b, t| field[field_at(speaker, b, dir, t)], source, 0, EARLY_BINS, &mut one);
                let y = real_sh(order, l.head.local(direction(dir)));
                for c in 0..keep {
                    let g = y[c];
                    for (e, v) in encoded[c].iter_mut().zip(&one) {
                        *e += g * v;
                    }
                }
            }
            let mut spectra = Vec::with_capacity(keep);
            for e in encoded.iter_mut() {
                time.copy_from_slice(e);
                let mut s = self.early.forward.make_output_vec();
                self.early.forward.process(&mut time, &mut s).unwrap();
                spectra.push(s);
            }
            for ear in 0..2 {
                let out = &mut self.irs_early[speaker * 2 + ear];
                self.early.decode(&spectra, ear, &mut out[..EARLY_FFT.min(self.len)]);
            }
        }
        for (out, add) in self.irs_early.iter_mut().zip(&self.gpu_early) {
            for (o, a) in out.iter_mut().zip(add) {
                *o += a;
            }
        }
        if l.traced {
            let traced = self.traced();
            self.add_arrivals(l, &traced);
        }
    }

    /// The early part of the responses from the GPU's head filter, four in a row.
    pub fn set_early(&mut self, early: &[f32]) {
        let each = early.len() / PAIRS;
        for (p, out) in self.gpu_early.iter_mut().enumerate() {
            out.clear();
            out.extend_from_slice(&early[p * each..(p + 1) * each]);
        }
    }

    /// Puts each arrival through the head's measured response at its direction, shared among
    /// a few threads because there can be well over a thousand of them.
    fn add_arrivals(&mut self, l: &Listening, arrivals: &[Arrival]) {
        let shared = self.heads.clone();
        let heads = &*shared;
        let set = &heads.sets[l.set];
        let taps = heads.taps;
        let half = IMAGE_FFT / 2;
        let last = self.irs_early[0].len();
        let (fwd, inv, bands, rate) = (&self.image_fwd, &self.image_inv, &self.image_bands, self.rate);
        let threads = std::thread::available_parallelism().map_or(1, |n| n.get()).clamp(1, 4);
        let parts: Vec<Vec<Vec<f32>>> = std::thread::scope(|scope| {
            let jobs: Vec<_> = arrivals
                .chunks(arrivals.len().div_ceil(threads).max(1))
                .map(|part| {
                    scope.spawn(move || {
                        let mut out = vec![vec![0.0f32; last]; PAIRS];
                        let mut time = vec![0.0f32; IMAGE_FFT];
                        let mut spec = fwd.make_output_vec();
                        let mut gain = vec![0.0f32; bands.len()];
                        for a in part {
                            let d = set.nearest(l.head.local(a.direction));
                            let gains: [f32; BANDS] = a.energy.map(|e| e.max(0.0).sqrt() / a.metres.max(0.1));
                            for (g, b) in gain.iter_mut().zip(bands) {
                                *g = gains.iter().zip(b).map(|(a, b)| a * b).sum();
                            }
                            let start = ((a.metres + l.offset) / SPEED_OF_SOUND * rate - heads.lead).round() as isize - half as isize;
                            for ear in 0..2 {
                                time.fill(0.0);
                                time[..taps].copy_from_slice(set.response(taps, d, ear));
                                fwd.process(&mut time, &mut spec).unwrap();
                                for (s, g) in spec.iter_mut().zip(&gain) {
                                    *s *= *g;
                                }
                                inv.process(&mut spec, &mut time).unwrap();
                                let out = &mut out[a.speaker * 2 + ear];
                                let scale = 1.0 / IMAGE_FFT as f32;
                                for i in 0..IMAGE_FFT {
                                    let at = start + i as isize;
                                    if at >= 0 && (at as usize) < last {
                                        // Zero phase band gains sit around the start of the transform.
                                        out[at as usize] += time[(i + half) % IMAGE_FFT] * scale;
                                    }
                                }
                            }
                        }
                        out
                    })
                })
                .collect();
            jobs.into_iter().map(|j| j.join().unwrap()).collect()
        });
        for part in parts {
            for (out, add) in self.irs_early.iter_mut().zip(part) {
                for (o, a) in out.iter_mut().zip(add) {
                    *o += a;
                }
            }
        }
    }

    /// The tail after 80 ms.
    pub fn build_late(&mut self, l: &Listening) {
        let order = l.order.min(LATE_ORDER);
        let keep = channels(order);
        for ir in self.irs_late.iter_mut() {
            ir.fill(0.0);
        }
        if self.loaded.is_none() {
            return;
        }
        let mut one = vec![0.0f32; self.len];
        let mut time = vec![0.0f32; LATE_FFT];
        for speaker in 0..SPEAKERS {
            let mut encoded = vec![vec![0.0f32; LATE_FFT]; keep];
            // Each group's energy, added up once.
            let mut summed = vec![0.0f32; LATE_GROUPS * BANDS * TIME_BINS];
            for d in 0..DIRECTIONS {
                let group = self.groups[d];
                for b in 0..BANDS {
                    for t in EARLY_BINS..TIME_BINS {
                        summed[(group * BANDS + b) * TIME_BINS + t] += self.field[field_at(speaker, b, d, t)];
                    }
                }
            }
            for group in 0..LATE_GROUPS {
                one.fill(0.0);
                let summed = &summed;
                let sum = |b: usize, t: usize| summed[(group * BANDS + b) * TIME_BINS + t];
                self.shaped(sum, Source::Noise((speaker * 104_729 + group * 31_337 + 7) * 11), EARLY_BINS, TIME_BINS, &mut one);
                let y = real_sh(order, l.head.local(self.group_dirs[group]));
                for c in 0..keep {
                    let g = y[c];
                    for (e, v) in encoded[c].iter_mut().zip(&one) {
                        *e += g * v;
                    }
                }
            }
            let mut spectra = Vec::with_capacity(keep);
            for e in encoded.iter_mut() {
                time.copy_from_slice(e);
                let mut s = self.late.forward.make_output_vec();
                self.late.forward.process(&mut time, &mut s).unwrap();
                spectra.push(s);
            }
            if l.spread {
                if self.likeness.as_ref().map_or(true, |k| k.made != (l.set, keep)) {
                    self.likeness = Some(Likeness::new(&self.heads, l.set, &self.late, keep, self.rate));
                }
                // The tail's energy by direction and band, and by group.
                let mut energy = vec![0.0f32; DIRECTIONS * BANDS];
                let mut in_group = [[0.0f32; BANDS]; LATE_GROUPS];
                for d in 0..DIRECTIONS {
                    for b in 0..BANDS {
                        let e: f32 = (EARLY_BINS..TIME_BINS).map(|t| self.field[field_at(speaker, b, d, t)]).sum();
                        energy[d * BANDS + b] = e;
                        in_group[self.groups[d]][b] += e;
                    }
                }
                let set = &self.heads.sets[l.set];
                let nearest: Vec<usize> = (0..DIRECTIONS).map(|d| set.nearest(l.head.local(direction(d)))).collect();
                let y: Vec<_> = self.group_dirs.iter().map(|g| real_sh(order, l.head.local(*g))).collect();
                let gains = self.likeness.as_ref().unwrap().gains(&energy, &nearest, &in_group, &y);
                let (mut left, mut right) = (self.late.ear_spectrum(&spectra, 0), self.late.ear_spectrum(&spectra, 1));
                set_likeness(&mut left, &mut right, &gains, self.rate);
                self.late.finish(&mut left, &mut self.irs_late[speaker * 2]);
                self.late.finish(&mut right, &mut self.irs_late[speaker * 2 + 1]);
            } else {
                for ear in 0..2 {
                    let out = &mut self.irs_late[speaker * 2 + ear];
                    self.late.decode(&spectra, ear, out);
                }
            }
        }
    }

    /// Puts the two parts together, for `ir`.
    pub fn join(&mut self) {
        for p in 0..PAIRS {
            self.irs[p].copy_from_slice(&self.irs_late[p]);
            for (o, a) in self.irs[p].iter_mut().zip(&self.irs_early[p]) {
                *o += a;
            }
        }
    }

    pub fn ir(&self, pair: usize) -> &[f32] {
        &self.irs[pair]
    }

    /// The first part of the responses, ready to convolve. Changes many times a second.
    pub fn early_part(&mut self) -> Partitioned {
        let (mut both, mut was, mut now) = (0.0f32, 0.0f32, 0.0f32);
        for (a, b) in self.irs_early.iter().zip(&self.last_early) {
            for (x, y) in a.iter().zip(b) {
                both += x * y;
                now += x * x;
                was += y * y;
            }
        }
        let mut part = self.partitioner.cut_part(&self.irs_early, 0, false);
        part.like = both / (was * now).sqrt().max(1e-12);
        for (a, b) in self.irs_early.iter().zip(self.last_early.iter_mut()) {
            b.clear();
            b.extend_from_slice(a);
        }
        part
    }

    /// The tail, cut to where it has anything left in it.
    pub fn late_part(&self) -> Partitioned {
        let first = self.early_len / crate::binaural::BLOCK;
        let trimmed: [Vec<f32>; PAIRS] = std::array::from_fn(|p| {
            let ir = &self.irs_late[p];
            let peak = ir.iter().fold(0.0f32, |a, v| a.max(v.abs()));
            let end = ir.iter().rposition(|v| v.abs() > peak * 1e-4).map_or(0, |i| i + 1);
            ir[..end].to_vec()
        });
        self.partitioner.cut_part(&trimmed, first, true)
    }

    /// Reverberation time in seconds in each band, by Schroeder's backward integration from
    /// -5 to -25 dB of the energy from both speakers.
    pub fn decay_times(&self) -> [f32; BANDS] {
        std::array::from_fn(|band| {
            let mut bins = [0.0f64; TIME_BINS];
            for s in 0..SPEAKERS {
                for d in 0..DIRECTIONS {
                    for (t, v) in bins.iter_mut().enumerate() {
                        *v += self.field[field_at(s, band, d, t)] as f64;
                    }
                }
            }
            let mut left = [0.0f64; TIME_BINS + 1];
            for i in (0..TIME_BINS).rev() {
                left[i] = left[i + 1] + bins[i];
            }
            let total = left[0];
            if total <= 0.0 {
                return 0.0;
            }
            let at = |db: f64| {
                let want = total * 10f64.powf(db / 10.0);
                (0..TIME_BINS).find(|&i| left[i] >= want && left[i + 1] < want).map(|i| {
                    let f = (left[i] - want) / (left[i] - left[i + 1]).max(1e-30);
                    (bin_start(i) as f64 + f * (bin_start(i + 1) - bin_start(i)) as f64) / RECORD_RATE as f64
                })
            };
            match (at(-5.0), at(-25.0)) {
                (Some(a), Some(b)) if b > a => ((b - a) * 3.0) as f32,
                _ => 0.0,
            }
        })
    }

    /// What reaches the head in the first 80 ms, with the settings of `l`.
    pub fn view(&self, l: &Listening, speakers: [[f32; 3]; 2]) -> SoundView {
        let db = |e: f32| 10.0 * e.max(1e-12).log10();
        let centre = l.head.centre;
        let far = |s: &[f32; 3]| (0..3).map(|k| (s[k] - centre[k]).powi(2)).sum::<f32>().max(0.01);
        // The direct sound of a speaker with no surface in its way, and of the two together.
        let both = speakers.iter().map(|s| 1.0 / far(s)).sum::<f32>();
        let direct = both * 0.5;
        let mut view = SoundView::default();
        let mut total = [0.0f32; 8];
        let mut by_dir = vec![0.0f32; DIRECTIONS * SPEAKERS];
        let nearest = |d: [f32; 3]| {
            (0..DIRECTIONS)
                .map(|k| (k, direction(k)))
                .max_by(|a, b| {
                    let dot = |v: [f32; 3]| v[0] * d[0] + v[1] * d[1] + v[2] * d[2];
                    dot(a.1).total_cmp(&dot(b.1))
                })
                .map_or(0, |v| v.0)
        };
        let exact: Vec<Arrival> = self.arrivals.iter().filter(|a| l.exact || a.bounces >= SCATTER_PATH).copied().collect();
        let traced = if l.traced { self.traced() } else { Vec::new() };
        for a in exact.iter().chain(&traced) {
            let e = a.energy.iter().sum::<f32>() / BANDS as f32 / (a.metres * a.metres).max(0.01);
            if e <= 0.0 {
                continue;
            }
            let layer = match a.bounces {
                0 => 4,
                SCATTER_POINT => 5,
                SCATTER_PATH => 6,
                n => (n as usize - 1).min(3),
            };
            total[layer] += e;
            view.layers[layer].0 += 1;
            by_dir[a.speaker * DIRECTIONS + nearest(a.direction)] += e;
            // Far too many to draw one by one, and the table holds their total.
            if a.bounces == SCATTER_PATH {
                continue;
            }
            view.stems.push(Stem { speaker: a.speaker, layer, ms: a.metres / SPEED_OF_SOUND * 1000.0, db: db(e / direct), direction: a.direction });
        }
        // The field's bands add up to one ray's sum over the eight bands, so this is their mean,
        // as `shaped` plays it and in the same terms as the arrivals above.
        let scale = 4.0 * std::f32::consts::PI / BANDS as f32;
        for t in 0..EARLY_BINS {
            let mut sum = 0.0;
            for speaker in 0..SPEAKERS {
                for d in 0..DIRECTIONS {
                    let e: f32 = (0..BANDS).map(|b| self.field[field_at(speaker, b, d, t)]).sum::<f32>() * scale;
                    by_dir[speaker * DIRECTIONS + d] += e;
                    sum += e;
                }
            }
            total[7] += sum;
            view.rest.push(((bin_start(t) as f32 / RECORD_RATE) * 1000.0, db(sum / both)));
        }
        for speaker in 0..SPEAKERS {
            for d in 0..DIRECTIONS {
                let e: f32 = (0..BANDS).map(|b| (0..EARLY_BINS).map(|t| self.field[field_at(speaker, b, d, t)]).sum::<f32>()).sum::<f32>() * scale;
                if e > 0.0 {
                    view.rest_dirs.push((speaker, direction(d), db(e / direct)));
                }
            }
        }
        view.layers[7].0 = view.rest_dirs.len();
        for (layer, e) in view.layers.iter_mut().zip(total) {
            layer.1 = db(e / both);
        }
        let most = by_dir.iter().fold(0.0f32, |a, b| a.max(*b)).max(1e-12);
        // A range of 20 dB shows the strong arrivals, without drawing every faint one.
        view.spikes = by_dir.iter().map(|e| (1.0 + db(*e / most) / 20.0).clamp(0.0, 1.0)).collect();
        view
    }

    /// How much of the room's energy arrives from each record direction, for checking.
    pub fn direction_energy(&self, speaker: usize, first: usize, last: usize) -> [f32; DIRECTIONS] {
        std::array::from_fn(|d| (0..BANDS).map(|b| (first..last).map(|t| self.field[field_at(speaker, b, d, t)]).sum::<f32>()).sum())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ears_too_alike_are_brought_to_the_likeness_asked_for() {
        // Two spectra that share part of a pseudo random signal, 0.5 alike.
        let bins = 1 << 15;
        let mut state = 1u32;
        let mut noise = || {
            state = state.wrapping_mul(1664525).wrapping_add(1013904223);
            (state >> 8) as f32 / 8388608.0 - 1.0
        };
        let mut pick = || Complex32::new(noise(), noise());
        let shared: Vec<Complex32> = (0..bins).map(|_| pick()).collect();
        let mut left: Vec<Complex32> = shared.iter().map(|s| *s + pick()).collect();
        let mut right: Vec<Complex32> = shared.iter().map(|s| *s + pick()).collect();
        // From 0.5 to 0.
        let gains = ([(1.0f32 / 1.5).sqrt(); LIKENESS_BANDS], [(1.0f32 / 0.5).sqrt(); LIKENESS_BANDS]);
        set_likeness(&mut left, &mut right, &gains, 48_000.0);
        let (from, to) = (bins / 8, bins / 2);
        let cross: f32 = left[from..to].iter().zip(&right[from..to]).map(|(l, r)| (l * r.conj()).re).sum();
        let power = |v: &[Complex32]| v[from..to].iter().map(|x| x.norm_sqr()).sum::<f32>();
        let alike = cross / (power(&left) * power(&right)).sqrt();
        assert!(alike.abs() < 0.03, "{alike}");
    }
}
