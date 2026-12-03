//! The heads: measured responses of real ears, and filters that decode Ambisonics through
//! them. Baked by tools/bake_heads.py from the published measurements:
//! - KU100 dummy head: Bernschutz, TH Koln, 2013.
//! - MIT KEMAR dummy head: Gardner and Martin, 1995.
//! - CIPIC person 010: Algazi et al., 2001.
//!
//! Directions here are head-relative: x out of the nose, y out of the left ear, z up.

use crate::sh::channels;
use crate::RECORD_RATE;

static DATA: &[u8] = include_bytes!("../data/heads.bin");

pub struct HeadData {
    pub name: String,
    directions: Vec<[f32; 3]>,
    /// Directions by ears by taps.
    responses: Vec<f32>,
    /// For each order from 1, channels by ears by decoder taps.
    decoders: Vec<Vec<f32>>,
}

pub struct Heads {
    pub taps: usize,
    pub decoder_taps: usize,
    pub max_order: usize,
    /// Samples before the sound in every response, to take off delays.
    pub lead: f32,
    pub sets: Vec<HeadData>,
}

fn word(at: &mut usize) -> u32 {
    let v = u32::from_le_bytes([DATA[*at], DATA[*at + 1], DATA[*at + 2], DATA[*at + 3]]);
    *at += 4;
    v
}

fn real(at: &mut usize) -> f32 {
    f32::from_bits(word(at))
}

/// One filter's taps, read at a new sample rate.
fn retime(from: &[f32], ratio: f32, out: &mut [f32]) {
    for (i, o) in out.iter_mut().enumerate() {
        let t = i as f32 / ratio;
        let n = t as usize;
        let f = t - n as f32;
        let a = from.get(n).copied().unwrap_or(0.0);
        let b = from.get(n + 1).copied().unwrap_or(0.0);
        *o = (a + (b - a) * f) / ratio;
    }
}

impl Heads {
    /// The heads built into the program, for output at `rate`.
    pub fn load(rate: f32) -> Self {
        let mut at = 0;
        let (count, taps, decoder_taps, max_order, lead) =
            (word(&mut at) as usize, word(&mut at) as usize, word(&mut at) as usize, word(&mut at) as usize, word(&mut at) as f32);
        let ratio = rate / RECORD_RATE;
        let same = (ratio - 1.0).abs() < 1e-4;
        let mut sets = Vec::new();
        for _ in 0..count {
            let n = word(&mut at) as usize;
            let name = String::from_utf8_lossy(&DATA[at..at + n]).into_owned();
            at += n;
            let m = word(&mut at) as usize;
            let scale = real(&mut at);
            let directions: Vec<[f32; 3]> = (0..m).map(|_| [real(&mut at), real(&mut at), real(&mut at)]).collect();
            let mut shorts = |n: usize| -> Vec<f32> {
                let v = DATA[at..at + n * 2].chunks_exact(2).map(|b| i16::from_le_bytes([b[0], b[1]]) as f32 * scale).collect();
                at += n * 2;
                v
            };
            let mut responses = shorts(m * 2 * taps);
            let mut decoders: Vec<Vec<f32>> = (1..=max_order).map(|o| shorts(channels(o) * 2 * decoder_taps)).collect();
            if !same {
                for (list, t) in std::iter::once((&mut responses, taps)).chain(decoders.iter_mut().map(|d| (d, decoder_taps))) {
                    let mut out = vec![0.0; t];
                    for f in list.chunks_exact_mut(t) {
                        retime(f, ratio, &mut out);
                        f.copy_from_slice(&out);
                    }
                }
            }
            sets.push(HeadData { name, directions, responses, decoders });
        }
        Self { taps, decoder_taps, max_order, lead: lead * ratio, sets }
    }
}

/// The head's filters as the GPU uses them: for each direction and ear, four bands of 192 taps,
/// so that an arrival's filter is a sum of four with its band gains. Matches arrive.comp.
pub const FILTER_TAPS: usize = 192;
/// Taps of each filter before the head's own start.
pub const FILTER_PRE: usize = 64;
/// Cells along each side of the table that finds the nearest direction.
pub const LOOKUP: usize = 32;

/// Thirds of an octave that the tail's likeness between the ears is set in.
pub const LIKENESS_BANDS: usize = 19;

/// The middle of one of those bands, in hertz.
pub fn likeness_hz(band: usize) -> f32 {
    250.0 * 2f32.powf(band as f32 / 3.0)
}

/// A head's real ears, band by band for each measured direction: the product of the two ears'
/// spectra, and each ear's power. Adding these up over where the sound comes from gives how alike
/// the ears are in that sound.
pub struct EarTable {
    pub cross: Vec<[f32; LIKENESS_BANDS]>,
    pub left: Vec<[f32; LIKENESS_BANDS]>,
    pub right: Vec<[f32; LIKENESS_BANDS]>,
}

impl Heads {
    pub fn ear_table(&self, set: usize, rate: f32) -> EarTable {
        use realfft::RealFftPlanner;
        const SIZE: usize = 2048;
        let data = &self.sets[set];
        let fwd = RealFftPlanner::<f32>::new().plan_fft_forward(SIZE);
        let (mut time, mut l, mut r) = (vec![0.0f32; SIZE], fwd.make_output_vec(), fwd.make_output_vec());
        let hz = rate / SIZE as f32;
        let edges: [(usize, usize); LIKENESS_BANDS] = std::array::from_fn(|b| {
            let from = ((likeness_hz(b) / 1.1225 / hz).ceil() as usize).min(l.len() - 1);
            (from, ((likeness_hz(b) * 1.1225 / hz).ceil() as usize).clamp(from + 1, l.len()))
        });
        let mut table = EarTable { cross: Vec::new(), left: Vec::new(), right: Vec::new() };
        for d in 0..data.directions.len() {
            time.fill(0.0);
            time[..self.taps].copy_from_slice(data.response(self.taps, d, 0));
            fwd.process(&mut time, &mut l).unwrap();
            time.fill(0.0);
            time[..self.taps].copy_from_slice(data.response(self.taps, d, 1));
            fwd.process(&mut time, &mut r).unwrap();
            table.cross.push(edges.map(|(a, b)| l[a..b].iter().zip(&r[a..b]).map(|(x, y)| (x * y.conj()).re).sum()));
            table.left.push(edges.map(|(a, b)| l[a..b].iter().map(|x| x.norm_sqr()).sum()));
            table.right.push(edges.map(|(a, b)| r[a..b].iter().map(|x| x.norm_sqr()).sum()));
        }
        table
    }

    pub fn filter_table(&self, set: usize, rate: f32) -> (Vec<f32>, Vec<u32>) {
        use crate::bands::band_gain;
        use realfft::RealFftPlanner;
        const SIZE: usize = 512;
        const GROUPS: [&[usize]; 4] = [&[0, 1, 2], &[3, 4], &[5, 6], &[7]];
        let data = &self.sets[set];
        let mut planner = RealFftPlanner::<f32>::new();
        let (fwd, inv) = (planner.plan_fft_forward(SIZE), planner.plan_fft_inverse(SIZE));
        let hz = rate / SIZE as f32;
        let gains: Vec<Vec<f32>> = GROUPS.iter().map(|g| (0..=SIZE / 2).map(|i| g.iter().map(|b| band_gain(*b, i as f32 * hz)).sum()).collect()).collect();
        let n = data.directions.len();
        let mut table = vec![0.0f32; n * 2 * 4 * FILTER_TAPS];
        let (mut time, mut spec, mut band) = (vec![0.0f32; SIZE], fwd.make_output_vec(), fwd.make_output_vec());
        for d in 0..n {
            for ear in 0..2 {
                time.fill(0.0);
                time[..self.taps.min(SIZE)].copy_from_slice(&data.response(self.taps, d, ear)[..self.taps.min(SIZE)]);
                fwd.process(&mut time, &mut spec).unwrap();
                for (b, g) in gains.iter().enumerate() {
                    for ((o, s), v) in band.iter_mut().zip(&spec).zip(g) {
                        *o = *s * *v;
                    }
                    inv.process(&mut band, &mut time).unwrap();
                    let out = &mut table[((d * 2 + ear) * 4 + b) * FILTER_TAPS..][..FILTER_TAPS];
                    for (k, o) in out.iter_mut().enumerate() {
                        *o = time[(k + SIZE - FILTER_PRE) % SIZE] / SIZE as f32;
                    }
                }
            }
        }
        let mut lookup = vec![0u32; 6 * LOOKUP * LOOKUP];
        for face in 0..6 {
            for y in 0..LOOKUP {
                for x in 0..LOOKUP {
                    let (u, v) = ((x as f32 + 0.5) / LOOKUP as f32 * 2.0 - 1.0, (y as f32 + 0.5) / LOOKUP as f32 * 2.0 - 1.0);
                    let s = if face % 2 == 0 { 1.0 } else { -1.0 };
                    let p = match face / 2 {
                        0 => [s, u, v],
                        1 => [u, s, v],
                        _ => [u, v, s],
                    };
                    let l = (p[0] * p[0] + p[1] * p[1] + p[2] * p[2]).sqrt();
                    lookup[(face * LOOKUP + y) * LOOKUP + x] = data.nearest(p.map(|c| c / l)) as u32;
                }
            }
        }
        (table, lookup)
    }
}

impl HeadData {
    /// The three measured directions closest to `v`, each with its share. The shares add to one.
    pub fn nearest_three(&self, v: [f32; 3]) -> [(usize, f32); 3] {
        let mut best = [(0usize, -2.0f32); 3];
        for (i, d) in self.directions.iter().enumerate() {
            let c = d[0] * v[0] + d[1] * v[1] + d[2] * v[2];
            if c > best[2].1 {
                best[2] = (i, c);
                if best[2].1 > best[1].1 {
                    best.swap(1, 2);
                }
                if best[1].1 > best[0].1 {
                    best.swap(0, 1);
                }
            }
        }
        let weight = best.map(|(_, c)| 1.0 / (1.0 - c).max(1e-5));
        let sum: f32 = weight.iter().sum();
        [(best[0].0, weight[0] / sum), (best[1].0, weight[1] / sum), (best[2].0, weight[2] / sum)]
    }

    /// The measured direction closest to `v`.
    pub fn direction_count(&self) -> usize {
        self.directions.len()
    }

    pub fn direction(&self, d: usize) -> [f32; 3] {
        self.directions[d]
    }

    pub fn nearest(&self, v: [f32; 3]) -> usize {
        let (mut best, mut most) = (0, -2.0);
        for (i, d) in self.directions.iter().enumerate() {
            let c = d[0] * v[0] + d[1] * v[1] + d[2] * v[2];
            if c > most {
                most = c;
                best = i;
            }
        }
        best
    }

    /// One ear's response at a direction. Ear 0 is left.
    pub fn response(&self, taps: usize, direction: usize, ear: usize) -> &[f32] {
        &self.responses[(direction * 2 + ear) * taps..][..taps]
    }

    /// The filter from an Ambisonic channel to an ear.
    pub fn decoder(&self, taps: usize, order: usize, channel: usize, ear: usize) -> &[f32] {
        &self.decoders[order - 1][(channel * 2 + ear) * taps..][..taps]
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sh::real_sh;
    use realfft::RealFftPlanner;

    fn level(ir: &[f32], from: f32, to: f32) -> f32 {
        let n = 1024;
        let fft = RealFftPlanner::<f32>::new().plan_fft_forward(n);
        let mut t = vec![0.0; n];
        t[..ir.len().min(n)].copy_from_slice(&ir[..ir.len().min(n)]);
        let s = fft.make_output_vec().len();
        let mut spec = fft.make_output_vec();
        fft.process(&mut t, &mut spec).unwrap();
        let hz = 48000.0 / n as f32;
        let (a, b) = ((from / hz) as usize, ((to / hz) as usize).min(s - 1));
        10.0 * (spec[a..b].iter().map(|c| c.norm_sqr()).sum::<f32>() / (b - a) as f32).log10()
    }

    #[test]
    fn every_head_is_left_way_round() {
        let heads = Heads::load(RECORD_RATE);
        assert_eq!(heads.sets.len(), 3);
        for set in &heads.sets {
            let d = set.nearest([0.0, 1.0, 0.0]);
            let (l, r) = (set.response(heads.taps, d, 0), set.response(heads.taps, d, 1));
            let onset = |x: &[f32]| x.iter().position(|v| v.abs() > 0.2 * x.iter().fold(0.0f32, |a, b| a.max(b.abs()))).unwrap();
            let (hi_l, hi_r) = (level(l, 4000.0, 8000.0), level(r, 4000.0, 8000.0));
            println!("{}: left source onsets {} {} samples, 4-8 kHz level {hi_l:.1} {hi_r:.1} dB", set.name, onset(l), onset(r));
            assert!(onset(l) + 10 < onset(r), "{}", set.name);
            assert!(hi_l > hi_r + 5.0, "{}", set.name);
        }
    }

    #[test]
    fn a_decoder_rebuilds_the_head() {
        let heads = Heads::load(RECORD_RATE);
        let set = &heads.sets[0];
        let order = 5;
        for dir in [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [-1.0f32, 0.0, 0.0]] {
            let y = real_sh(order, dir);
            let mut rebuilt = vec![0.0f32; heads.decoder_taps];
            for c in 0..channels(order) {
                for (o, t) in rebuilt.iter_mut().zip(set.decoder(heads.decoder_taps, order, c, 0)) {
                    *o += y[c] * t;
                }
            }
            let real = set.response(heads.taps, set.nearest(dir), 0);
            for (a, b) in [(300.0, 1000.0), (1000.0, 3000.0), (3000.0, 8000.0)] {
                let (x, w) = (level(&rebuilt, a, b), level(real, a, b));
                println!("{dir:?} {a}-{b} Hz: decoded {x:.1} dB, measured {w:.1} dB");
                assert!((x - w).abs() < 6.0);
            }
        }
    }
}
