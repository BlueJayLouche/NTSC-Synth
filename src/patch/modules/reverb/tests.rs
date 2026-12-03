//! (v0.8.160) The reverb's checks: each type decays at its decay time, its tail is dense (no
//! ringing comb — the "can" of v0.8.159), an audio wire is reverberated in real time, the
//! convolution is exact and without latency, old saved reverbs load as the plate they were, every
//! type stays stable at the knobs' ends; `render` (ignored) writes listening files.

use super::*;
use crate::patch::{PMod, Raster};
use crate::standard::System;

const SR: f64 = 48000.0;

fn knobs_of(p: &ParamSet) -> Knobs {
    let g = |i: usize| p.0[i].value;
    Knobs {
        pre_ms: g(K_PRE),
        rt: g(K_DECAY),
        damp: g(K_DAMP),
        bw: g(K_BW),
        id1: g(K_ID1),
        id2: g(K_ID2),
        dd1: g(K_DD1),
        exc: g(K_EXC),
        rate: g(K_RATE),
        width: g(K_WIDTH),
        early: g(K_EARLY),
        lowcut: g(K_LOWCUT),
    }
}

/// A reverb of type `ty` at 48 kHz with the module's defaults and `set` (key, value).
fn verb(ty: usize, set: &[(&str, f32)]) -> (Verb, Knobs) {
    let mut m = reverb();
    let p = m.params_mut();
    p.set("type", ty as f32);
    for &(k, v) in set {
        p.set(k, v);
    }
    let irn = p.idx("ir");
    if ty == T_CONV {
        ir_now("", irn, SR);
    }
    let size = p.get("size") as f64;
    let b = Build { ty, sr: SR as u32, size: (size * 100.0).round() as i32, ir: if ty == T_CONV { ir_key("", irn, SR) } else { String::new() } };
    let k = knobs_of(p);
    (Verb::new(b.clone(), size, &b.ir, "", irn), k)
}

/// The response (left, right) of `v` to `xl`, `xr`.
fn respond(v: &mut Verb, k: Knobs, xl: &[f32], xr: &[f32]) -> (Vec<f32>, Vec<f32>) {
    let n = xl.len();
    let (mut l, mut r) = (vec![0.0; n], vec![0.0; n]);
    v.run(xl, xr, &mut l, &mut r, |_| k);
    (l, r)
}

fn impulse(n: usize) -> Vec<f32> {
    let mut x = vec![0.0; n];
    x[0] = 1.0;
    x
}

/// The response of type `ty` to an impulse (both inputs), `secs` long.
fn ir(ty: usize, secs: f64, set: &[(&str, f32)]) -> (Vec<f32>, Vec<f32>) {
    let (mut v, k) = verb(ty, set);
    let x = impulse((secs * SR) as usize);
    respond(&mut v, k, &x, &x)
}

/// Band-limited to an octave around `fc` (two band-passes).
fn band(x: &[f32], fc: f64) -> Vec<f32> {
    let mut hp = [Bq::pass(fc / 1.41, 0.707, SR, true), Bq::pass(fc / 1.41, 0.707, SR, true)];
    let mut lp = [Bq::pass(fc * 1.41, 0.707, SR, false), Bq::pass(fc * 1.41, 0.707, SR, false)];
    x.iter()
        .map(|&v| {
            let a = hp[0].run(v);
            let b = hp[1].run(a);
            let c = lp[0].run(b);
            lp[1].run(c)
        })
        .collect()
}

/// Normalised echo density (Abel & Huang 2006) of `x` in [a, b) s: the share of samples beyond
/// one standard deviation in 20 ms windows over a Gaussian's share (1 = as dense as noise).
fn echo_density(x: &[f32], a: f64, b: f64) -> f64 {
    let w = (0.02 * SR) as usize;
    let mut tot = 0.0;
    let mut cnt = 0;
    let mut s = (a * SR) as usize;
    while s + w <= ((b * SR) as usize).min(x.len()) {
        let win = &x[s..s + w];
        let sd = (win.iter().map(|&v| (v as f64).powi(2)).sum::<f64>() / w as f64).sqrt();
        let out = win.iter().filter(|&&v| (v as f64).abs() > sd).count() as f64 / w as f64;
        tot += out / 0.3173;
        cnt += 1;
        s += w / 2;
    }
    tot / cnt.max(1) as f64
}

/// The highest normalised autocorrelation of `x` in [a, b) s at lags 0.3 … 25 ms: a comb (a
/// short loop ringing, the "can") comes out near 1, a reverb's tail low.
fn comb(x: &[f32], a: f64, b: f64) -> f64 {
    let s = &x[(a * SR) as usize..((b * SR) as usize).min(x.len())];
    let e: f64 = s.iter().map(|&v| (v as f64).powi(2)).sum();
    let mut best = 0.0f64;
    for lag in (0.0003 * SR) as usize..(0.025 * SR) as usize {
        let c: f64 = s.iter().zip(&s[lag..]).map(|(&p, &q)| p as f64 * q as f64).sum();
        best = best.max(c / e);
    }
    best
}

const ALGO: [usize; 7] = [T_HALL, T_ROOM, T_CHAMBER, T_CATHEDRAL, T_PLATE, T_SPRING3, T_SPRING2];

#[test]
fn every_type_decays_at_its_decay_time() {
    // the decay time measured (T20 of the octave at 1 kHz, Schroeder) within 25 % of the knob
    for &ty in &ALGO {
        for rt in [1.0f32, 3.0] {
            let (l, r) = ir(ty, (rt as f64 * 1.6).max(2.0), &[("decay", rt), ("damping", 0.0)]);
            let (bl, br) = (band(&l, 1000.0), band(&r, 1000.0));
            let t = decay_time(&bl, &br, SR).unwrap();
            assert!((t / rt as f64 - 1.0).abs() < 0.25, "{}: decay {rt} s measured {t:.2} s", TYPES[ty]);
        }
    }
}

#[test]
fn damping_shortens_the_highs() {
    for &ty in &[T_HALL, T_PLATE, T_SPRING3] {
        let (l, r) = ir(ty, 4.0, &[("decay", 2.5), ("damping", 0.7)]);
        let lo = decay_time(&band(&l, 500.0), &band(&r, 500.0), SR).unwrap();
        let hi = decay_time(&band(&l, 4000.0), &band(&r, 4000.0), SR).unwrap();
        assert!(hi < 0.8 * lo, "{}: 500 Hz {lo:.2} s, 4 kHz {hi:.2} s", TYPES[ty]);
    }
}

#[test]
fn tails_are_dense_and_ring_no_comb() {
    // (where each type's late tail is: rooms soon, halls later)
    let spans: [(usize, f64, f64); 6] = [(T_HALL, 0.2, 0.8), (T_ROOM, 0.12, 0.6), (T_CHAMBER, 0.15, 0.7), (T_CATHEDRAL, 0.3, 1.2), (T_PLATE, 0.15, 0.8), (T_CONV, 0.25, 0.9)];
    for (ty, a, b) in spans {
        let (l, r) = ir(ty, b + 0.1, &[("decay", 2.0)]);
        for (side, x) in [(0, &l), (1, &r)] {
            let ned = echo_density(x, a, b);
            let c = comb(x, a, b);
            assert!(ned > 0.75, "{} side {side}: echo density {ned:.2}", TYPES[ty]);
            assert!(c < 0.35, "{} side {side}: comb {c:.2}", TYPES[ty]);
        }
    }
    // a spring echoes (its round trips: 66 … 82 ms) but rings no short comb either
    for ty in [T_SPRING3, T_SPRING2] {
        let (l, _) = ir(ty, 1.0, &[("decay", 2.0)]);
        let c = comb(&l, 0.2, 0.9);
        assert!(c < 0.5, "{}: comb {c:.2}", TYPES[ty]);
    }
}

#[test]
fn a_spring_chirps_low_notes_last() {
    // the first arrival through a spring: the highs before the lows (its dispersion)
    let (l, _) = ir(T_SPRING2, 0.2, &[("decay", 2.0), ("damping", 0.0)]);
    let peak_at = |fc: f64| {
        let b = band(&l[..(0.12 * SR) as usize], fc);
        b.iter().enumerate().max_by(|x, y| x.1.abs().total_cmp(&y.1.abs())).unwrap().0 as f64 / SR
    };
    let (lo, hi) = (peak_at(200.0), peak_at(3000.0));
    assert!(hi < lo - 0.004 && hi > 0.02, "3 kHz at {:.1} ms, 200 Hz at {:.1} ms", hi * 1e3, lo * 1e3);
}

#[test]
fn levels_are_alike() {
    // a 2 s reverb's response energy near 0.25 (its wet level for a steady sound about half the
    // dry), every type within a factor of 2
    for ty in ALGO.iter().copied().chain([T_CONV]) {
        let (l, r) = ir(ty, 4.0, &[("decay", 2.0)]);
        let e: f64 = l.iter().chain(&r).map(|&v| (v as f64).powi(2)).sum::<f64>() / 2.0;
        eprintln!("{}: {e:.3}", TYPES[ty]);
        assert!(e > 0.125 && e < 0.5, "{}: energy {e:.3}", TYPES[ty]);
    }
}

#[test]
fn the_sound_gets_two_different_sides() {
    // a sound on the left only: both sides answer, not alike (decorrelated tails)
    for ty in [T_HALL, T_PLATE, T_CONV, T_SPRING3] {
        let (mut v, k) = verb(ty, &[("decay", 2.0)]);
        let n = (1.2 * SR) as usize;
        let (l, r) = respond(&mut v, k, &impulse(n), &vec![0.0; n]);
        let s = (0.2 * SR) as usize;
        let (a, b) = (&l[s..], &r[s..]);
        let ea: f64 = a.iter().map(|&x| (x as f64).powi(2)).sum();
        let eb: f64 = b.iter().map(|&x| (x as f64).powi(2)).sum();
        let c: f64 = a.iter().zip(b).map(|(&x, &y)| x as f64 * y as f64).sum::<f64>() / (ea * eb).sqrt();
        assert!(ea > 1e-4 && eb > 1e-4 && c.abs() < 0.6, "{}: {ea} {eb} correlation {c:.2}", TYPES[ty]);
    }
}

#[test]
fn a_steady_tone_does_not_warble() {
    // a 1 kHz tone: what comes out stays within ±15 Hz of it (the modulation a slight drift,
    // not a flanger)
    for ty in [T_HALL, T_CATHEDRAL, T_PLATE] {
        let (mut v, k) = verb(ty, &[("decay", 3.0)]);
        let n = 3 * SR as usize;
        let x: Vec<f32> = (0..n).map(|i| (2.0 * PI * 1000.0 * i as f64 / SR).sin() as f32 * 0.5).collect();
        let (l, _) = respond(&mut v, k, &x, &x);
        let seg = &l[n - 65536..];
        let mut buf: Vec<C> = seg.iter().enumerate().map(|(i, &v)| C::new(v * (0.5 - 0.5 * (2.0 * PI * i as f64 / 65536.0).cos()) as f32, 0.0)).collect();
        FftPlanner::new().plan_fft_forward(65536).process(&mut buf);
        let df = SR / 65536.0;
        let (mut near, mut all) = (0.0f64, 0.0f64);
        for (i, b) in buf.iter().enumerate().take(32768).skip(1) {
            let e = b.norm_sqr() as f64;
            all += e;
            if ((i as f64 * df) - 1000.0).abs() <= 15.0 {
                near += e;
            }
        }
        assert!(near / all > 0.95, "{}: {:.1} % within ±15 Hz", TYPES[ty], 100.0 * near / all);
    }
}

#[test]
fn every_type_stays_stable_at_the_knobs_ends() {
    let mut rng = Rng(12345);
    let n = (6.0 * SR) as usize;
    let x: Vec<f32> = (0..n).map(|_| rng.uni() as f32 * 0.5).collect();
    for ty in ALGO.iter().copied().chain([T_CONV]) {
        let (mut v, k) = verb(ty, &[("decay", 20.0), ("size", 2.0), ("damping", 0.0), ("in_diff1", 0.95), ("in_diff2", 0.95), ("dec_diff1", 0.95), ("excursion", 32.0), ("mod_rate", 10.0), ("bandwidth", 1.0), ("lowcut", 20.0)]);
        let (l, r) = respond(&mut v, k, &x, &x);
        let m = l.iter().chain(&r).fold(0.0f32, |a, &v| if v.is_finite() { a.max(v.abs()) } else { f32::INFINITY });
        assert!(m < 50.0, "{}: peak {m}", TYPES[ty]);
    }
}

#[test]
fn convolution_is_exact_and_without_latency() {
    // an impulse response across the head and both stages against the direct sum
    let mut rng = Rng(777);
    let len = 30_000;
    let hl: Vec<f32> = (0..len).map(|i| rng.uni() as f32 * (-(i as f32) / 6000.0).exp()).collect();
    let hr: Vec<f32> = (0..len).map(|i| rng.uni() as f32 * (-(i as f32) / 6000.0).exp()).collect();
    let mut c = Conv::new();
    c.take_ir(Arc::new(IrSpec::new(&hl, &hr)));
    let n = 40_000;
    let x: Vec<f32> = (0..n).map(|i| if i < 20_000 { rng.uni() as f32 } else { 0.0 }).collect();
    let (mut yl, mut yr) = (vec![0.0; n], vec![0.0; n]);
    // (in pieces of odd sizes, as frames come)
    let mut s = 0;
    for step in [1601usize, 1602, 333, 4099, 1].iter().cycle() {
        if s >= n {
            break;
        }
        let e = (s + step).min(n);
        let (a, b) = (&mut yl[s..e], &mut yr[s..e]);
        c.run(&x[s..e], &x[s..e], a, b);
        s = e;
    }
    let mut err = 0.0f64;
    let mut peak = 0.0f64;
    for i in (0..n).step_by(97) {
        let (mut a, mut b) = (0.0f64, 0.0f64);
        for m in 0..len.min(i + 1) {
            a += x[i - m] as f64 * hl[m] as f64;
            b += x[i - m] as f64 * hr[m] as f64;
        }
        err = err.max((a - yl[i] as f64).abs()).max((b - yr[i] as f64).abs());
        peak = peak.max(a.abs()).max(b.abs());
    }
    assert!(err < 1e-4 * peak, "error {err} of {peak}");
    // an impulse comes back as the response itself from the first sample
    let mut c = Conv::new();
    c.take_ir(Arc::new(IrSpec::new(&hl, &hr)));
    let x = impulse(len);
    let (mut yl, mut yr) = (vec![0.0; len], vec![0.0; len]);
    c.run(&x, &x, &mut yl, &mut yr);
    for i in [0usize, 1, 255, 256, 8191, 8192, 12000, 29_999] {
        assert!((yl[i] - hl[i]).abs() < 1e-4 && (yr[i] - hr[i]).abs() < 1e-4, "tap {i}: {} {} vs {} {}", yl[i], yr[i], hl[i], hr[i]);
    }
}

#[test]
fn the_rooms_decay_as_built() {
    for (i, name) in IRS.iter().enumerate() {
        let (l, r, rt) = room_ir(i, SR);
        let t = decay_time(&band(&l, 1000.0), &band(&r, 1000.0), SR).unwrap();
        assert!((t / rt - 1.0).abs() < 0.25, "{name}: built for {rt:.2} s, measured {t:.2} s");
        // and no direct sound: the first arrival after the source-listener path
        assert!(l.iter().take(64).all(|v| v.abs() < 1e-3), "{name}: something in the first samples");
    }
}

#[test]
fn wav_impulse_responses_load() {
    let dir = std::env::temp_dir().join(format!("reverb_wav_{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let sr_in = 44100u32;
    let len = 44100usize;
    let mut rng = Rng(99);
    let h: Vec<f32> = (0..len).map(|i| if i < 441 { 0.0 } else { rng.uni() as f32 * 0.8 * (-6.9 * (i as f32 / sr_in as f32) / 0.6).exp() }).collect();
    // 16-bit stereo PCM and 32-bit float mono
    let wav = |bits: u16, tag: u16, ch: u16| -> Vec<u8> {
        let mut data = Vec::new();
        for &v in &h {
            for _ in 0..ch {
                match bits {
                    16 => data.extend_from_slice(&((v * 32767.0) as i16).to_le_bytes()),
                    _ => data.extend_from_slice(&v.to_le_bytes()),
                }
            }
        }
        let mut b = Vec::new();
        b.extend_from_slice(b"RIFF");
        b.extend_from_slice(&(36 + data.len() as u32).to_le_bytes());
        b.extend_from_slice(b"WAVEfmt ");
        b.extend_from_slice(&16u32.to_le_bytes());
        b.extend_from_slice(&tag.to_le_bytes());
        b.extend_from_slice(&ch.to_le_bytes());
        b.extend_from_slice(&sr_in.to_le_bytes());
        b.extend_from_slice(&(sr_in * ch as u32 * bits as u32 / 8).to_le_bytes());
        b.extend_from_slice(&(ch * bits / 8).to_le_bytes());
        b.extend_from_slice(&bits.to_le_bytes());
        b.extend_from_slice(b"data");
        b.extend_from_slice(&(data.len() as u32).to_le_bytes());
        b.extend_from_slice(&data);
        b
    };
    for (name, bytes) in [("a.wav", wav(16, 1, 2)), ("b.wav", wav(32, 3, 1))] {
        let p = dir.join(name);
        std::fs::write(&p, bytes).unwrap();
        let (l, r, rt) = load_ir_file(p.to_str().unwrap(), SR).unwrap();
        // resampled to 48 kHz, the 10 ms of silence before it cut, its 0.6 s decay found
        assert!((l.len() as f64 - (len - 441) as f64 * SR / sr_in as f64).abs() < 200.0, "{name}: {}", l.len());
        assert!((rt - 0.6).abs() < 0.12, "{name}: decay {rt:.2}");
        assert_eq!(l, r);
    }
    std::fs::remove_dir_all(&dir).ok();
}

/// One call of the module on `n` samples (In 1–3) with programme audio `audio`.
fn run(m: &mut Box<dyn Module>, std: &Standard, ins: [Option<&[f32]>; 3], n: usize, audio: &mut (Vec<f32>, Vec<f32>), frame: u64) -> Vec<Vec<f32>> {
    let r = Raster::new(std);
    let pm: Vec<PMod> = Vec::new();
    let used = [true; 3];
    let mut outs: Vec<Vec<f32>> = (0..3).map(|_| vec![0.0; n]).collect();
    let mut io = Io { std, r: &r, abs: frame * n as u64, frame, n, ins: &ins, outs: outs.iter_mut().map(|o| &mut o[..]).collect(), band_in: &[], band_out: Vec::new(), pm: &pm, audio, audio2: None, used: &used, native: None, t0: 0.0, hold: 1 };
    m.process(&mut io);
    outs
}

#[test]
fn an_audio_wire_reverberates_in_real_time() {
    // v0.8.159's fault: an audio wire (the video rate) through the default reverb rang a ~1 ms
    // comb. Now: an impulse on a wire decays at the decay time in seconds, its first reflections
    // milliseconds later
    let std = Standard::new(System::NtscM);
    let n = Raster::new(&std).frame_len;
    let mut m = reverb();
    m.params_mut().set("mix", 1.0);
    m.params_mut().set("decay", 1.0);
    let frames = 60;
    let mut audio48 = Vec::new();
    for f in 0..frames {
        let mut x = vec![0.0f32; n];
        if f == 0 {
            // (an impulse a 48 kHz sample long, as an audio wire carries it)
            for v in x.iter_mut().take(298) {
                *v = 1.0;
            }
        }
        let o = run(&mut m, &std, [Some(&x), None, None], n, &mut (vec![0.0; 1602], vec![0.0; 1602]), f);
        // back to 48 kHz: the wire's mean over each audio sample's span
        for k in 0..1602 {
            let (a, b) = (super::super::fx::jx(k, n, 1602), super::super::fx::jx(k + 1, n, 1602));
            audio48.push(o[0][a..b.max(a + 1)].iter().sum::<f32>() / (b - a).max(1) as f32);
        }
    }
    let t = decay_time(&band(&audio48, 1000.0), &band(&audio48, 1000.0), SR).unwrap();
    assert!((t - 1.0).abs() < 0.25, "decay {t:.2} s");
    // nothing back in the first 5 ms (the reflections need their paths)
    let early: f32 = audio48[2..240].iter().map(|v| v * v).sum();
    let all: f32 = audio48.iter().map(|v| v * v).sum();
    assert!(early < 0.01 * all, "{early} of {all} in the first 5 ms");
}

#[test]
fn an_old_saved_reverb_loads_as_the_same_plate_in_real_time() {
    let v = serde_json::json!({"nodes": [{"id": 1, "kind": "fx_reverb", "params": {"predelay": 0.0, "size": 1.0, "decay": 0.5, "damping": 0.0005, "bandwidth": 0.9995, "in_diff1": 0.75, "in_diff2": 0.625, "dec_diff1": 0.7, "excursion": 16.0, "mod_rate": 1.0, "mix": 0.3, "timebase": 0.0, "arate": 44100.0, "sound": 1.0}, "pos": [0, 0]}], "cables": []});
    let std = Standard::new(System::NtscM);
    let p = crate::preset::patch_from_json(&v, &std);
    let ps = &p.nodes[0].params;
    assert_eq!(ps.idx("type"), T_PLATE);
    assert_eq!(ps.idx("timebase"), 1);
    // Dattorro's decay 0.5 is a 1.81 s plate
    assert!((ps.get("decay") - 1.81).abs() < 0.02, "{}", ps.get("decay"));
    assert!(ps.get("damping") < 0.01 && ps.get("bandwidth") > 0.99);
    // a reverb saved since keeps its type
    let v2 = serde_json::json!({"nodes": [{"id": 1, "kind": "fx_reverb", "params": {"type": 5.0, "decay": 3.0, "timebase": 0.0}, "pos": [0, 0]}], "cables": []});
    let p2 = crate::preset::patch_from_json(&v2, &std);
    assert_eq!(p2.nodes[0].params.idx("type"), T_SPRING3);
    assert_eq!(p2.nodes[0].params.idx("timebase"), 0);
}

/// (v0.8.160) Listening files: REVERB_RENDER=<dir> writes dry.wav (drums, a plucked phrase,
/// clicks; 48 kHz stereo 16-bit) and, per type (and per built-in room for the convolution), the
/// sound through it at Mix 0.4 and the wet sound alone.
#[test]
#[ignore]
fn render() {
    let Ok(dir) = std::env::var("REVERB_RENDER") else { return };
    std::fs::create_dir_all(&dir).unwrap();
    let n = (9.0 * SR) as usize;
    let mut dry = vec![0.0f32; n];
    let mut rng = Rng(2026);
    let add = |at: f64, f: &dyn Fn(f64) -> f64, dur: f64, dry: &mut Vec<f32>| {
        let a = (at * SR) as usize;
        for i in 0..(dur * SR) as usize {
            if a + i < dry.len() {
                dry[a + i] += f(i as f64 / SR) as f32;
            }
        }
    };
    // a drum pattern: kick (a falling sine), snare (noise and a tone), hi-hat clicks
    let mut noise: Vec<f64> = (0..(0.3 * SR) as usize).map(|_| rng.uni()).collect();
    let mut lp = 0.0;
    for v in noise.iter_mut() {
        lp += 0.5 * (*v - lp);
        *v = lp;
    }
    let kick = |t: f64| (2.0 * PI * (50.0 * t + 60.0 * (1.0 - (-t * 30.0).exp()) / 30.0)).sin() * (-t * 12.0).exp() * 0.9;
    let snare = |t: f64| (noise[((t * SR) as usize).min(noise.len() - 1)] * 0.8 + (2.0 * PI * 190.0 * t).sin() * 0.4) * (-t * 22.0).exp();
    for b in 0..8 {
        let t0 = 0.25 + b as f64 * 0.5;
        if b % 2 == 0 {
            add(t0, &kick, 0.5, &mut dry);
        } else {
            add(t0, &snare, 0.3, &mut dry);
        }
    }
    // a plucked phrase (Karplus-Strong-like: decaying harmonics), then silence for the tails
    for (i, &f0) in [220.0, 277.18, 329.63, 440.0, 329.63, 277.18].iter().enumerate() {
        let pl = move |t: f64| (1..8).map(|h| (2.0 * PI * f0 * h as f64 * t).sin() / h as f64 * (-t * (2.0 + h as f64 * 1.5)).exp()).sum::<f64>() * 0.35;
        add(4.5 + i as f64 * 0.3, &pl, 1.5, &mut dry);
    }
    // clicks
    for c in 0..3 {
        add(7.0 + c as f64 * 0.6, &|t: f64| if t < 1.0 / SR { 0.9 } else { 0.0 }, 0.01, &mut dry);
    }
    let write = |name: &str, l: &[f32], r: &[f32]| {
        let mut data = Vec::with_capacity(l.len() * 4);
        let peak = l.iter().chain(r).fold(0.0f32, |a, &v| a.max(v.abs())).max(1.0);
        for (&a, &b) in l.iter().zip(r) {
            data.extend_from_slice(&((a / peak * 32000.0) as i16).to_le_bytes());
            data.extend_from_slice(&((b / peak * 32000.0) as i16).to_le_bytes());
        }
        let mut f = Vec::new();
        f.extend_from_slice(b"RIFF");
        f.extend_from_slice(&(36 + data.len() as u32).to_le_bytes());
        f.extend_from_slice(b"WAVEfmt ");
        f.extend_from_slice(&16u32.to_le_bytes());
        f.extend_from_slice(&1u16.to_le_bytes());
        f.extend_from_slice(&2u16.to_le_bytes());
        f.extend_from_slice(&48000u32.to_le_bytes());
        f.extend_from_slice(&(48000u32 * 4).to_le_bytes());
        f.extend_from_slice(&4u16.to_le_bytes());
        f.extend_from_slice(&16u16.to_le_bytes());
        f.extend_from_slice(b"data");
        f.extend_from_slice(&(data.len() as u32).to_le_bytes());
        f.extend_from_slice(&data);
        std::fs::write(format!("{dir}/{name}.wav"), f).unwrap();
    };
    write("00_dry", &dry, &dry);
    let mut runs: Vec<(String, usize, Vec<(&str, f32)>)> = Vec::new();
    for (ty, name) in TYPES.iter().enumerate().take(T_CONV) {
        runs.push((format!("{}_{}", ty + 1, name.split(' ').next().unwrap().to_lowercase() + if ty == T_SPRING2 { "2" } else { "" }), ty, vec![]));
    }
    for (i, name) in IRS.iter().enumerate() {
        runs.push((format!("8_conv_{}", name.replace(' ', "_").to_lowercase()), T_CONV, vec![("ir", i as f32)]));
    }
    for (name, ty, set) in runs {
        let decay = match ty {
            T_ROOM => 0.8,
            T_CHAMBER => 1.6,
            T_CATHEDRAL => 5.0,
            T_PLATE => 2.2,
            T_SPRING3 | T_SPRING2 => 2.6,
            _ => 2.2,
        };
        let mut s = set.clone();
        s.push(("decay", decay));
        let (mut v, k) = verb(ty, &s);
        let (wl, wr) = respond(&mut v, k, &dry, &dry);
        let mix = 0.4f32;
        let ml: Vec<f32> = dry.iter().zip(&wl).map(|(&d, &w)| d + mix * (w - d)).collect();
        let mr: Vec<f32> = dry.iter().zip(&wr).map(|(&d, &w)| d + mix * (w - d)).collect();
        write(&format!("{name}_mix40"), &ml, &mr);
        write(&format!("{name}_wet"), &wl, &wr);
    }
}
