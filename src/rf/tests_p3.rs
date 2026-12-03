//! P3 tests: the RF module on the CPU reference tracer (levels against the calibration, P.372
//! noise, convolution delay, crossfades, scene JSON). `cargo test … --lib -- rf_`.

use super::module::Rf;
use super::physics::C0;
use super::scene_json::{AntJ, Data, SceneJ, WallJ};
use super::worker::{fa_db, set_synchronous, KT0_DBM_HZ};
use crate::patch::band::{self, BandFrame};
use crate::patch::{Io, Module, Raster};
use crate::standard::{Standard, System};
use rustfft::num_complex::Complex32 as C;
use std::f64::consts::{PI, TAU};

/// One RF module on a test bench, frame by frame (synchronous worker).
struct Bench {
    std: Standard,
    r: Raster,
    m: Rf,
    f: usize,
}

impl Bench {
    fn new(sys: System, set: &[(&str, f32)], scene: &SceneJ) -> Self {
        set_synchronous(true);
        let std = Standard::new(sys);
        let r = Raster::new(&std);
        let mut m = Rf::new(&std);
        m.params_mut().set("env_noise", 0.0);
        for &(k, v) in set {
            m.params_mut().set(k, v);
        }
        m.reset(&std);
        m.set_data(&Data { v: 1, scene: scene.clone(), ..Default::default() }.to_json());
        Bench { std, r, m, f: 0 }
    }
    fn rate(&self) -> usize {
        [2, 3, 4][self.m.params().idx("rate").min(2)]
    }
    fn fs(&self) -> f64 {
        self.std.fs * self.rate() as f64
    }
    fn centre(&self) -> f64 {
        band::centre_of(self.m.params().get("start") as f64, self.std.fs, self.rate())
    }
    fn n(&self) -> usize {
        self.r.frame_len
    }
    /// One frame: signal inputs (index, samples), band inputs 1–4; returns the four probe jacks
    /// (all patched).
    fn frame(&mut self, ins: &[(usize, &[f32])], bins: [Option<&BandFrame>; 4]) -> Vec<BandFrame> {
        let n = self.r.frame_len;
        let na = (crate::stage::AUDIO_RATE / self.std.frame_rate).round() as usize;
        let mut ins_all: Vec<Option<&[f32]>> = vec![None; 12];
        for &(i, x) in ins {
            ins_all[i] = Some(x);
        }
        let mut bands: Vec<Option<&BandFrame>> = vec![None; 12];
        for (k, b) in bins.iter().enumerate() {
            bands[8 + k] = *b;
        }
        let mut outs: Vec<BandFrame> = (0..4).map(|_| BandFrame::default()).collect();
        let pm = Vec::new();
        let mut audio = (vec![0.0; na], vec![0.0; na]);
        let used = [true; 4];
        {
            let band_out: Vec<Option<&mut BandFrame>> = outs.iter_mut().map(Some).collect();
            let mut io = Io { std: &self.std, r: &self.r, abs: (self.f * n) as u64, frame: self.f as u64, n, ins: &ins_all, outs: vec![&mut [][..], &mut [][..], &mut [][..], &mut [][..]], band_in: &bands, band_out, pm: &pm, audio: &mut audio, audio2: None, used: &used, native: None, t0: 0.0, hold: 1 };
            self.m.process(&mut io);
        }
        self.f += 1;
        outs
    }
    /// A band frame at this module's band with `x(i)` (stream sample i).
    fn band_frame(&self, x: impl Fn(usize) -> C) -> BandFrame {
        let nb = self.n() * self.rate();
        let i0 = self.f * nb;
        BandFrame { centre_hz: self.centre(), fs: self.fs(), r: self.rate() as u8, data: (0..nb).map(|i| x(i0 + i)).collect() }
    }
}

fn tx_b1(pos: [f64; 2], kind: &str) -> AntJ {
    AntJ { id: 1, role: "tx".into(), kind: kind.into(), pos, feed: "b1".into(), ..Default::default() }
}
fn probe(id: u32, pos: [f64; 2], out: u32) -> AntJ {
    AntJ { id, role: "rx".into(), kind: "isotropic".into(), pos, out, ..Default::default() }
}

/// Complex amplitude of a tone at baseband `f_bb` (Hz) in `x` (samples at fs from stream index i0).
fn tone_amp(x: &[C], fs: f64, f_bb: f64, i0: usize) -> (f64, f64) {
    let (mut re, mut im) = (0.0f64, 0.0f64);
    for (i, v) in x.iter().enumerate() {
        let w = -TAU * (f_bb * (i0 + i) as f64 / fs).rem_euclid(1.0);
        re += v.re as f64 * w.cos() - v.im as f64 * w.sin();
        im += v.re as f64 * w.sin() + v.im as f64 * w.cos();
    }
    let k = x.len() as f64;
    (re / k, im / k)
}

/// Free space, isotropic TX and probe: at the calibration distance the probe power is the TX
/// power less 3D Friis free-space loss 20·log10(4πd/λ) (±0.1 dB) across the inner 90 % of the
/// band (±0.15 dB 1.25 MHz from its edges: the FIR's 160-tap precursor); at 2 × and 4 × the distance 3.01 / 6.02 dB less (2D spreading, owner I.1);
/// a 200 m calibration moves the level as the calibration says.
#[test]
fn rf_level_matches_friis_at_the_calibration_distance() {
    let _cap = super::test_cap::Cap::new("rf_level_matches_friis_at_the_calibration_distance", 120.0);
    for (cal, dists) in [(100.0, [100.0, 200.0, 400.0]), (200.0, [200.0, 100.0, 50.0])] {
        let mut sc = SceneJ::default();
        sc.ants = vec![tx_b1([0.0, 0.0], "isotropic"), probe(2, [dists[0], 0.0], 1), probe(3, [dists[1], 0.0], 2), probe(4, [0.0, dists[2]], 3)];
        let mut b = Bench::new(System::NtscM, &[("rate", 1.0), ("cal_m", cal as f32)], &sc);
        let (fs, c) = (b.fs(), b.centre());
        // (across the band, to 1.25 MHz from its edges: channel 2's vision carrier with the
        // band starting at 54 MHz)
        for f_rf in [c - 0.5 * fs + 1.25e6, c - 0.38 * fs, c, c + 0.38 * fs, c + 0.5 * fs - 1.25e6] {
            let fb = f_rf - c;
            let dbm = -10.0;
            let a = band::dbm_amp(dbm) as f32;
            let mut out = Vec::new();
            for _ in 0..2 {
                let bf = b.band_frame(|i| {
                    let ph = (fb * i as f64 / fs).rem_euclid(1.0) * TAU;
                    C::new(ph.cos() as f32, ph.sin() as f32) * a
                });
                let i0 = b.f * bf.data.len();
                out = b.frame(&[], [Some(&bf), None, None, None]).into_iter().map(|o| (o, i0)).collect();
            }
            let lam = C0 / f_rf;
            let level = |k: usize| -> f64 {
                let (o, i0) = &out[k];
                let (re, im) = tone_amp(&o.data[o.data.len() / 4..], fs, fb, i0 + o.data.len() / 4);
                10.0 * (re * re + im * im).log10()
            };
            let friis = |d: f64| dbm - 20.0 * (4.0 * PI * d / lam).log10();
            let l0 = level(0);
            eprintln!("cal {cal} m, {:.1} MHz: {:.3} dBm at {} m (3D Friis {:.3}), {:.3} at {} m, {:.3} at {} m", f_rf / 1e6, l0, dists[0], friis(dists[0]), level(1), dists[1], level(2), dists[2]);
            // (1.25 MHz from the band edges the FIR's precursor (DECISIONS 209) leaves an error
            // that depends on the path's fractional delay: up to 0.5 dB with P3's 32 taps, ≤ 0.12
            // with P7's 160 — DECISIONS 273)
            let edge = (f_rf - c).abs() > 0.45 * fs;
            let tol = if edge { 0.15 } else { 0.1 };
            assert!((l0 - friis(cal)).abs() < tol, "at the calibration distance: {l0} vs {}", friis(cal));
            for k in 1..3 {
                let want = friis(cal) - 10.0 * (dists[k] / cal).log10();
                assert!((level(k) - want).abs() < tol, "2D spreading at {} m: {} vs {want}", dists[k], level(k));
            }
        }
        assert_eq!(b.m.channel().unwrap().pre, super::channel::PRE_DEFAULT);
    }
}

/// An impulse into a band feed arrives at each probe at its free-space delay τ·fs plus the
/// common 32-sample bulk delay (DECISIONS 209 / 218), ±0.05 samples, the same for both probes,
/// also when it straddles an overlap-save block boundary and a frame boundary.
#[test]
fn rf_convolution_impulse_arrives_at_the_path_delay() {
    let _cap = super::test_cap::Cap::new("rf_convolution_impulse_arrives_at_the_path_delay", 120.0);
    let mut sc = SceneJ::default();
    let (d1, d2) = (60.0, 437.5);
    sc.ants = vec![tx_b1([0.0, 0.0], "isotropic"), probe(2, [d1, 0.0], 1), probe(3, [0.0, -d2], 2)];
    let mut b = Bench::new(System::PalBG, &[("rate", 1.0)], &sc);
    let fs = b.fs();
    let nb = b.n() * b.rate();
    // warm up (the channel), then frames with an impulse at sample i0 of the stream
    b.frame(&[], [None; 4]);
    let hop = 3 * b.m.channel().unwrap().l + 1;
    for at in [1000usize, 2 * hop - 5, nb - 40] {
        let start = b.f * nb;
        let imp = start + at;
        let mut ys: Vec<Vec<C>> = vec![Vec::new(); 2];
        for _ in 0..2 {
            let bf = b.band_frame(|i| if i == imp { C::new(1.0, 0.0) } else { C::new(0.0, 0.0) });
            let o = b.frame(&[], [Some(&bf), None, None, None]);
            for k in 0..2 {
                ys[k].extend_from_slice(&o[k].data);
            }
        }
        for (k, d) in [d1, d2].iter().enumerate() {
            // group delay at the band centre from the phase slope of the response's DFT
            let y = &ys[k];
            let w0 = at.saturating_sub(64);
            let dft = |nu: f64| -> (f64, f64) {
                let (mut re, mut im) = (0.0, 0.0);
                for (i, v) in y.iter().enumerate().skip(w0).take(4096) {
                    let w = -TAU * nu * (i - w0) as f64;
                    re += v.re as f64 * w.cos() - v.im as f64 * w.sin();
                    im += v.re as f64 * w.sin() + v.im as f64 * w.cos();
                }
                (re, im)
            };
            let dn = 1.0 / 4096.0;
            let (a, bb) = (dft(-dn), dft(dn));
            let ph = (bb.1 * a.0 - bb.0 * a.1).atan2(bb.0 * a.0 + bb.1 * a.1);
            let gd = -ph / (TAU * 2.0 * dn) + w0 as f64 - at as f64;
            let want = b.m.channel().unwrap().pre as f64 + d / C0 * fs;
            eprintln!("impulse at {at}: probe {} ({d} m) arrives {gd:.4} samples after, want {want:.4}", k + 1);
            assert!((gd - want).abs() < 0.05, "probe {}: {gd} vs {want}", k + 1);
        }
    }
}

/// Residential P.372 noise at a probe (no transmitter): the jack's power over the band equals
/// ∫ kT0·F_a(f) df (±0.2 dB), coloured by F_a's slope (the band's top quarter vs its bottom
/// quarter ±0.5 dB of the model); an LNA gain of 10 dB adds 10 dB.
#[test]
fn rf_environmental_noise_follows_itu_p372() {
    let _cap = super::test_cap::Cap::new("rf_environmental_noise_follows_itu_p372", 120.0);
    for (env, gain) in [(3usize, 0.0), (4, 10.0), (1, 0.0)] {
        let mut sc = SceneJ::default();
        let mut p = probe(2, [10.0, 0.0], 1);
        p.gain = gain;
        sc.ants = vec![p];
        let mut b = Bench::new(System::NtscM, &[("rate", 1.0)], &sc);
        b.m.params_mut().set("env_noise", env as f32);
        let mut o = b.frame(&[], [None; 4]);
        o = if o[0].data.is_empty() { b.frame(&[], [None; 4]) } else { o };
        let x = &o[0].data;
        let (fs, c) = (b.fs(), b.centre());
        let p_meas = 10.0 * (x.iter().map(|v| v.norm_sqr() as f64).sum::<f64>() / x.len() as f64).log10();
        let m = 4096;
        let df = fs / m as f64;
        let model = |f0: f64, f1: f64| -> f64 {
            let k = 400;
            let s: f64 = (0..k).map(|i| 10f64.powf((KT0_DBM_HZ + fa_db(env, f0 + (i as f64 + 0.5) * (f1 - f0) / k as f64).unwrap()) / 10.0)).sum::<f64>() * (f1 - f0) / k as f64;
            10.0 * s.log10() + gain
        };
        let want = model(c - fs / 2.0, c + fs / 2.0);
        // spectrum: averaged periodograms
        let mut planner = rustfft::FftPlanner::<f32>::new();
        let fft = planner.plan_fft_forward(m);
        let mut psd = vec![0.0f64; m];
        let nseg = x.len() / m;
        for s in 0..nseg {
            let mut buf = x[s * m..(s + 1) * m].to_vec();
            fft.process(&mut buf);
            for (k, v) in buf.iter().enumerate() {
                psd[k] += v.norm_sqr() as f64;
            }
        }
        let band_pow = |lo: f64, hi: f64| -> f64 {
            let mut s = 0.0;
            for k in 0..m {
                let nu = if k < m / 2 { k as f64 } else { k as f64 - m as f64 };
                let f = c + nu * df;
                if f >= lo && f < hi {
                    s += psd[k];
                }
            }
            s
        };
        let (q0, q3) = (band_pow(c - fs / 2.0, c - fs / 4.0), band_pow(c + fs / 4.0, c + fs / 2.0));
        let slope = 10.0 * (q3 / q0).log10();
        let slope_want = model(c + fs / 4.0, c + fs / 2.0) - model(c - fs / 2.0, c - fs / 4.0);
        eprintln!("noise {env}: {p_meas:.2} dBm over the band (model {want:.2}); top vs bottom quarter {slope:.2} dB (model {slope_want:.2})");
        assert!((p_meas - want).abs() < 0.2, "noise level {p_meas} vs {want}");
        assert!((slope - slope_want).abs() < 0.5, "noise slope {slope} vs {slope_want}");
    }
}

/// (v0.8.136, owner: "BAND IN doesn't seem to work unless I boost it 50DB with the amplified
/// settings. is this normal?") A band-fed TX radiates its cable's power × its Amplifier, a
/// modulator-fed TX its Power at full level: in the same place, an unmodulated WFM carrier on
/// Audio 1 from a +20 dBm TX and a −30 dBm CW band cable (an SDR's Band out: its −20 dBFS
/// transmitter at −10 dBm full scale) into a TX with a 0 dB amplifier reach the probe 50.0 dB
/// apart (±0.05 dB), and level (±0.05 dB) with a +50 dB amplifier. The face's probe chip sums the
/// band-fed TX's reception from the module's spectrum of the cable (`vals::BAND_SPEC`) through
/// the pair's |H|²: within 0.3 dB of the tone's measured level; `vals::BAND_DBM` reads the cable
/// (±0.05 dB).
#[test]
fn rf_band_feed_radiates_its_cable_power_times_the_amplifier() {
    let _cap = super::test_cap::Cap::new("rf_band_feed_radiates_its_cable_power_times_the_amplifier", 120.0);
    let f_mhz = 10.0f32;
    let run = |feed: &str, amp_db: f64| -> (f64, f64, f64) {
        let mut sc = SceneJ::default();
        sc.ants = vec![AntJ { id: 1, role: "tx".into(), kind: "isotropic".into(), pos: [0.0, 0.0], feed: feed.into(), dbm: 20.0, amp_db, ..Default::default() }, probe(2, [100.0, 0.0], 1)];
        let mut b = Bench::new(System::NtscM, &[("rate", 1.0), ("a1_f", f_mhz)], &sc);
        let fs = b.fs();
        // (the carrier's offset from the band centre: the modulators' `fband`)
        let fb = f_mhz as f64 * 1e6 - 0.5 * fs;
        let n = b.n();
        let a = band::dbm_amp(-30.0) as f32;
        let zero = vec![0.0f32; n];
        let (mut lvl, mut chip, mut cable) = (0.0, 0.0, 0.0);
        for _ in 0..3 {
            let bf = b.band_frame(|i| {
                let ph = (fb * i as f64 / fs).rem_euclid(1.0) * TAU;
                C::new(ph.cos() as f32, ph.sin() as f32) * a
            });
            let i0 = b.f * bf.data.len();
            let o = if feed == "a1" { b.frame(&[(4, &zero)], [None; 4]) } else { b.frame(&[], [Some(&bf), None, None, None]) };
            let d = &o[0].data;
            let (re, im) = tone_amp(&d[d.len() / 4..], fs, fb, i0 + d.len() / 4);
            lvl = 10.0 * (re * re + im * im).log10();
            if feed != "a1" {
                // the face's chip: Σ spectrum(cable) · |H|² of the (TX, probe) pair
                let Some(crate::patch::Viz::Rf { vals, ov, .. }) = b.m.take_viz() else { panic!("no face values") };
                let ov = ov.or_else(|| b.m.channel().map(|c| c.ov.clone())).expect("overlay");
                let p = ov.pairs.iter().find(|p| p.tx_id == 1 && p.rx_id == 2).expect("pair");
                assert!(!p.dbm);
                let s = &vals[super::module::vals::BAND_SPEC..][..super::worker::OV_H];
                let mw: f64 = s.iter().zip(&p.h_db).map(|(s, h)| *s as f64 * 10f64.powf(*h as f64 / 10.0)).sum();
                chip = 10.0 * mw.log10();
                cable = vals[super::module::vals::BAND_DBM] as f64;
            }
        }
        (lvl, chip, cable)
    };
    let (l_mod, _, _) = run("a1", 0.0);
    let (l_b0, chip0, cable0) = run("b1", 0.0);
    let (l_b50, chip50, _) = run("b1", 50.0);
    eprintln!("probe: modulator +20 dBm {l_mod:.3} dBm, band −30 dBm × 0 dB {l_b0:.3} (chip {chip0:.3}, cable {cable0:.3}), × 50 dB {l_b50:.3} (chip {chip50:.3})");
    assert!(((l_mod - l_b0) - 50.0).abs() < 0.05, "{l_mod} vs {l_b0}");
    assert!((l_mod - l_b50).abs() < 0.05, "{l_mod} vs {l_b50}");
    assert!((chip0 - l_b0).abs() < 0.3 && (chip50 - l_b50).abs() < 0.3, "chip {chip0} / {chip50} vs {l_b0} / {l_b50}");
    assert!((cable0 + 30.0).abs() < 0.05, "cable {cable0}");
}

/// A probe dragged back and forth (λ/8 per frame, a realistic drag speed) does not click: the
/// FM-demodulated tone of a WFM transmitter on Audio 1 is as smooth (max |second difference| of
/// the 48 kHz audio) as with the probe at rest — the channel crossfades over each frame. The
/// same change without the crossfade would click.
#[test]
fn rf_channel_change_crossfades_without_click() {
    let _cap = super::test_cap::Cap::new("rf_channel_change_crossfades_without_click", 120.0);
    let std = Standard::new(System::NtscM);
    let f_mhz = 10.0f32;
    let mk = |x: f64| {
        let mut sc = SceneJ::default();
        sc.ants = vec![AntJ { id: 1, role: "tx".into(), kind: "isotropic".into(), pos: [0.0, 0.0], feed: "a1".into(), ..Default::default() }, probe(2, [x, 0.0], 1)];
        sc
    };
    let run = |moving: bool, fade: bool| -> Vec<f64> {
        let mut b = Bench::new(System::NtscM, &[("rate", 0.0), ("a1_f", f_mhz), ("a1_dev", 20.0), ("a1_emph", 0.0)], &mk(80.0));
        let n = b.n();
        let fs = b.fs();
        let fb = (f_mhz as f64 * 1e6).clamp(0.0, fs) - fs * 0.5;
        let lam = C0 / (b.centre() + fb);
        let mut aud = Vec::new();
        let mut prev = C::new(1.0, 0.0);
        let mut first = true;
        for fr in 0..12 {
            if moving && fr >= 4 {
                if !fade {
                    // (no crossfade: the module forgets the old channel before the frame)
                    b.m.reset_channel_for_test();
                }
                b.m.set_data(&Data { v: 1, scene: mk(80.0 + if fr % 2 == 0 { lam / 8.0 } else { 0.0 }), ..Default::default() }.to_json());
            }
            // a 1 kHz tone (0.5 V)
            let x: Vec<f32> = (0..n).map(|i| 0.5 * (TAU * 1e3 * ((fr * n + i) as f64 / std.fs)).sin() as f32).collect();
            let o = b.frame(&[(4, &x)], [None; 4]);
            let y = &o[0].data;
            // FM discriminator at the band rate, then a box average to ~48 kHz
            let step = (fs / 48e3) as usize;
            let mut acc = 0.0;
            for (i, v) in y.iter().enumerate() {
                let ph = -TAU * (fb * ((fr * y.len() + i) as f64 / fs)).rem_euclid(1.0);
                let z = *v * C::new(ph.cos() as f32, ph.sin() as f32);
                if !first {
                    acc += (z * prev.conj()).arg() as f64;
                }
                first = false;
                prev = z;
                if i % step == step - 1 {
                    aud.push(acc / step as f64);
                    acc = 0.0;
                }
            }
        }
        aud
    };
    let d2 = |a: &[f64]| a.windows(3).map(|w| (w[2] - 2.0 * w[1] + w[0]).abs()).fold(0.0, f64::max);
    let na = 1601;
    let steady = d2(&run(false, true)[3 * na..]);
    let moving = d2(&run(true, true)[4 * na..]);
    let abrupt = d2(&run(true, false)[4 * na..]);
    eprintln!("probe drag: steady max |d2| {steady:.5}, moving with crossfade {moving:.5}, without {abrupt:.5}");
    assert!(moving < steady * 1.3, "click while the probe moves: {moving} vs {steady}");
    assert!(abrupt > steady * 3.0, "the test should see an abrupt change ({abrupt} vs {steady})");
}

/// Scene JSON: unknown fields survive a load / save, missing ones take defaults, enums are
/// strings; a broken JSON falls back to the default scene with an error.
#[test]
fn rf_scene_json_round_trip_keeps_unknown_fields() {
    let _cap = super::test_cap::Cap::new("rf_scene_json_round_trip_keeps_unknown_fields", 120.0);
    let s = r#"{"v":1,"future":{"x":1},"scene":{"walls":[{"a":[0,0],"b":[10,0],"mat":"glass","later":true}],"ants":[{"role":"rx","pos":[5,5],"type":"yagi","p":{"n":6}}]}}"#;
    let (d, err) = Data::parse(s);
    assert!(err.is_none());
    assert_eq!(d.scene.walls[0].mat, "glass");
    assert_eq!(d.scene.walls[0].t, 0.2);
    assert_eq!(d.scene.ants[0].out, 1);
    assert_eq!(d.scene.world.w, 160.0);
    let back = d.to_json();
    assert!(back.contains("\"future\"") && back.contains("\"later\":true"), "{back}");
    let (d2, _) = Data::parse(&back);
    assert_eq!(d, d2);
    let (d3, err) = Data::parse("{not json");
    assert!(err.is_some() && !d3.scene.ants.is_empty());
    let mut w = Vec::new();
    let g = SceneJ { walls: vec![WallJ { id: 1, a: [0.0, 0.0], b: [1.0, 0.0], mat: "unobtainium".into(), t: 0.1, extra: Default::default() }], ..Default::default() }.geometry(&mut w);
    assert_eq!(g.walls.len(), 1);
    assert_eq!(w.len(), 1);
}

/// The ghost scene of the simtest chain (a metal wall 150 m behind the probe, 50 m from the TX):
/// an impulse arrives twice, the echo 300 m / c later (±0.05 samples, peaks of the band-limited
/// pulse, parabolic interpolation) and √(50/350) weaker (2D spreading, PEC Γ = −1: −8.45 dB
/// ± 0.3 dB, the wall ends' diffraction beside it).
#[test]
fn rf_metal_wall_ghost_arrives_at_its_path_delay() {
    let _cap = super::test_cap::Cap::new("rf_metal_wall_ghost_arrives_at_its_path_delay", 120.0);
    let mut sc = SceneJ::default();
    sc.walls = vec![WallJ { id: 1, a: [220.0, 20.0], b: [220.0, 180.0], mat: "metal".into(), t: 0.01, extra: Default::default() }];
    sc.ants = vec![AntJ { id: 1, role: "tx".into(), kind: "isotropic".into(), pos: [20.0, 100.0], feed: "b1".into(), ..Default::default() }, probe(2, [70.0, 100.0], 1)];
    let mut b = Bench::new(System::NtscM, &[("rate", 1.0)], &sc);
    let fs = b.fs();
    b.frame(&[], [None; 4]);
    let nb = b.n() * b.rate();
    let imp = b.f * nb + 5000;
    let bf = b.band_frame(|i| if i == imp { C::new(1.0, 0.0) } else { C::new(0.0, 0.0) });
    let o = b.frame(&[], [Some(&bf), None, None, None]);
    let y: Vec<f64> = o[0].data[5000..5000 + 400].iter().map(|v| v.norm() as f64).collect();
    let peak = |lo: usize, hi: usize| -> (f64, f64) {
        let k = (lo..hi).max_by(|&a, &c| y[a].partial_cmp(&y[c]).unwrap()).unwrap();
        let (a, m, c) = (y[k - 1], y[k], y[k + 1]);
        let d = 0.5 * (a - c) / (a - 2.0 * m + c);
        (k as f64 + d, m)
    };
    let pre = super::channel::PRE_DEFAULT as f64;
    let t1 = pre + 50.0 / C0 * fs;
    let t2 = pre + 350.0 / C0 * fs;
    let (p1, a1) = peak(t1 as usize - 5, t1 as usize + 5);
    let (p2, a2) = peak(t2 as usize - 5, t2 as usize + 5);
    let lvl = 20.0 * (a2 / a1).log10();
    eprintln!("ghost: direct at {p1:.3} (τ·fs + 32 = {t1:.3}), echo at {p2:.3} ({t2:.3}): lag {:.3} samples (want {:.3}), {lvl:.2} dB", p2 - p1, t2 - t1);
    assert!(((p2 - p1) - (t2 - t1)).abs() < 0.05, "echo lag {} vs {}", p2 - p1, t2 - t1);
    assert!((lvl - 10.0 * (50.0f64 / 350.0).log10()).abs() < 0.3, "echo level {lvl} dB");
}

/// Convolution cost (PAL ×3, 1 feed → 1 jack, N = 8192): `Conv::run` against two bare FFTs per
/// block (the design's OLS measurement: 5.2 ns per sample for forward + multiply + inverse).
#[test]
#[ignore]
fn rf_conv_bench() {
    let cap = super::test_cap::Cap::new("rf_conv_bench", 120.0);
    use super::channel::Band;
    use super::conv::Conv;
    use super::worker::{ChannelSet, Pair};
    let (l, n) = (2048usize, 8192usize);
    let nb = 709_379 * 3;
    let band = Band::from_start(54e6, 53.2e6);
    let mut h = vec![C::new(0.0, 0.0); n];
    h[3] = C::new(1.0 / n as f32, 0.0);
    let mk = |noise: bool| ChannelSet { version: 1, serial: 1, band, l, n, pre: 32, pairs: vec![Pair { feed: 0, out: 0, h: h.clone() }], noise: vec![noise.then(|| vec![1e-3f32; n]), None, None, None], noise_dbm: [0.0; 4], stats: Default::default(), ov: Default::default() };
    let x: Vec<C> = (0..nb).map(|i| C::new((i as f32 * 0.01).sin(), 0.0)).collect();
    for noise in [false, true] {
        let set = mk(noise);
        let mut conv = Conv::default();
        let mut o = Vec::new();
        let feeds: Vec<Option<&[C]>> = (0..12).map(|f| (f == 0).then_some(&x[..])).collect();
        for k in 0..4 {
            let t0 = std::time::Instant::now();
            {
                let mut outs: Vec<Option<&mut Vec<C>>> = vec![Some(&mut o), None, None, None];
                conv.run(&feeds, nb, &set, None, &mut outs);
            }
            if k == 3 {
                let ns = t0.elapsed().as_secs_f64() * 1e9 / nb as f64;
                eprintln!("conv (noise {noise}): {:.2} ms per frame, {ns:.2} ns/sample wall", t0.elapsed().as_secs_f64() * 1e3);
                assert!(ns.is_finite() && ns > 0.0);
            }
            cap.check("conv frames");
        }
    }
    let mut p = rustfft::FftPlanner::<f32>::new();
    let (f, i) = (p.plan_fft_forward(n), p.plan_fft_inverse(n));
    let mut buf = vec![C::new(0.1, 0.0); n];
    let mut sc = vec![C::new(0.0, 0.0); f.get_inplace_scratch_len()];
    let t0 = std::time::Instant::now();
    let blocks = nb / (n - l + 1) + 1;
    for _ in 0..blocks {
        f.process_with_scratch(&mut buf, &mut sc);
        i.process_with_scratch(&mut buf, &mut sc);
    }
    eprintln!("bare FFT pairs, one thread: {:.2} ms per frame, {:.2} ns/sample", t0.elapsed().as_secs_f64() * 1e3, t0.elapsed().as_secs_f64() * 1e9 / nb as f64);
}

/// Channel update time (design C7: ≤ 3 s) of the example scenes with the CPU defaults, on the
/// tracer's own pool (a quarter of the machine: 1 thread here).
#[test]
#[ignore]
fn rf_update_time_of_the_examples() {
    // (quick: the ghost and the office floor, the lightest and the heaviest; RF_BENCH: all)
    let cap = super::test_cap::Cap::new("rf_update_time_of_the_examples", 90.0);
    for (name, sc) in super::test_cap::pick(super::scene_json::examples(), &[0, 4]) {
        let t0 = std::time::Instant::now();
        // (quick: the channel only — the synchronous mode would also draw the CPU heatmap, ~20 s
        // of the office floor here, which `rf_heatmap_update_time` measures)
        let hm = if super::test_cap::bench() { 1.0 } else { 0.0 };
        let mut b = Bench::new(System::NtscM, &[("rate", 1.0), ("hm", hm)], &sc);
        b.m.params_mut().set("env_noise", 3.0);
        b.frame(&[], [None; 4]);
        let st = &b.m.channel().unwrap().stats;
        eprintln!("{name}: {} TX, {} probes, {} paths: trace {:.0} ms, channel {:.0} ms (total {:.0} ms, {} pool threads)", st.txs, st.probes, st.paths, st.ms_trace, st.ms_channel, t0.elapsed().as_secs_f64() * 1e3, super::worker::pool().current_num_threads());
        assert!(st.paths > 0, "{name}: no paths");
        cap.check(name);
    }
}
