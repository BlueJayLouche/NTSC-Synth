//! (v0.8.136) The RF link's tests after its remaster (critic C14): the receiver's loop, timing,
//! paths, determinism, extremes, audio blocks, noise, AGC, noise inverter, detectors, AFT and the
//! sound decoders through the whole link.

use super::*;

/// A test link: its standard and module, the frames and audio samples so far, the audio's
/// fractional count (1601.6 a frame on 525 lines: the engine's count, never a fixed one).
struct Rig {
    s: Standard,
    rf: RfLink,
    f: u64,
    aud: usize,
    acc: f64,
}

impl Rig {
    fn new(sys: System, set: &[(&str, f32)]) -> Self {
        let s = Standard::new(sys);
        let mut rf = RfLink::new(&s);
        for (k, v) in set {
            rf.params_mut().set(k, *v);
        }
        Rig { s, rf, f: 0, aud: 0, acc: 0.0 }
    }

    /// One frame of `pic` with the programme's sound `snd(t)` = (L, R), t in seconds.
    fn frame(&mut self, pic: &[f32], snd: &dyn Fn(f64) -> (f32, f32)) -> Block {
        let n = self.s.samples_per_frame();
        self.acc += AUDIO_RATE / self.s.frame_rate;
        let na = self.acc.floor() as usize;
        self.acc -= na as f64;
        let (mut l, mut r) = (Vec::with_capacity(na), Vec::with_capacity(na));
        for j in 0..na {
            let (x, y) = snd((self.aud + j) as f64 / AUDIO_RATE);
            l.push(x);
            r.push(y);
        }
        self.aud += na;
        let ctx = Ctx { std: &self.s, frame: self.f, abs_start: self.f * n as u64 };
        let mut b = Block { video: pic.to_vec(), audio: l, audio_r: r, ..Block::new() };
        self.rf.process(&ctx, &mut b);
        self.f += 1;
        b
    }

    /// The PLL's VCO (Hz re the IF's vision carrier).
    fn vco(&self) -> f64 {
        self.rf.pll.omega as f64 * self.s.fs / PLL_B as f64
    }
}

fn quiet(_: f64) -> (f32, f32) {
    (0.0, 0.0)
}

/// A frame: H sync on every line, a grey picture with a white window in the middle third.
fn window(s: &Standard) -> Vec<f32> {
    let mut v = vec![0.0f32; s.samples_per_frame()];
    let sw = (s.hsync_w * s.fs) as usize;
    let (a, e) = ((s.active_start * s.fs) as usize, (s.active_end * s.fs) as usize);
    let third = (e - a) / 3;
    for line in v.chunks_exact_mut(s.spl) {
        line[s.lead..s.lead + sw].fill(s.v_sync);
        line[s.lead + a..s.lead + e].fill(0.3 * s.v_white);
        line[s.lead + a + third..s.lead + a + 2 * third].fill(0.9 * s.v_white);
    }
    v
}

/// The amplitude of the `f` Hz component of 48 kHz audio.
fn tone(a: &[f32], f: f64) -> f64 {
    let (mut c, mut q) = (0.0, 0.0);
    for (i, &v) in a.iter().enumerate() {
        let w = 2.0 * PI * f * i as f64 / AUDIO_RATE;
        c += v as f64 * w.cos();
        q += v as f64 * w.sin();
    }
    2.0 * (c * c + q * q).sqrt() / a.len() as f64
}

/// (C1) From rest, the PLL pulls in at any tuning the VCO reaches with the carrier on the IF's
/// curve (+1 MHz: the TDA9800 catches ±1.5 MHz at least; down the Nyquist slope the carrier
/// fades: −0.3 MHz), its VCO on the offset; before, the loop ended at ±0.28 MHz.
#[test]
fn pll_pulls_in() {
    for khz in [-300.0f32, -100.0, 100.0, 300.0, 600.0, 1000.0] {
        let mut g = Rig::new(System::NtscM, &[("fine_tune_khz", khz), ("aft", 0.0)]);
        let pic = window(&g.s);
        for _ in 0..4 {
            g.frame(&pic, &quiet);
        }
        let vco = g.vco();
        assert!(!g.rf.pll.hunt && (vco - khz as f64 * 1e3).abs() < 2e3, "{khz} kHz: hunting {}, VCO {vco:.0} Hz", g.rf.pll.hunt);
    }
}

/// (C1) An outage (the antenna's level down to nothing: noise alone) loses the lock; when the
/// signal comes back the loop locks again (an outage could strand the NCO for good before).
#[test]
fn pll_relocks_after_an_outage() {
    let mut g = Rig::new(System::NtscM, &[("fine_tune_khz", 200.0), ("aft", 0.0)]);
    let pic = window(&g.s);
    for _ in 0..3 {
        g.frame(&pic, &quiet);
    }
    assert!(!g.rf.pll.hunt, "locked first");
    g.rf.params_mut().set("level_dbuv", 0.0);
    for _ in 0..4 {
        g.frame(&pic, &quiet);
    }
    let lost = g.rf.pll.hunt;
    g.rf.params_mut().set("level_dbuv", 70.0);
    for _ in 0..4 {
        g.frame(&pic, &quiet);
    }
    let vco = g.vco();
    assert!(lost, "noise alone should lose the lock");
    assert!(!g.rf.pll.hunt && (vco - 200e3).abs() < 2e3, "hunting {}, VCO {vco:.0} Hz", g.rf.pll.hunt);
}

/// (C5) A 525-line frame ends on a 6-sample block: the NCO goes on by that block's length, so a
/// locked loop starts each frame with no phase step (¼ ω a frame before: 12° at +250 kHz).
#[test]
fn pll_reference_continues_across_frames() {
    let mut g = Rig::new(System::NtscM, &[("fine_tune_khz", 250.0), ("aft", 0.0)]);
    // (no sync: a steady carrier at blanking)
    let pic = vec![0.0f32; g.s.samples_per_frame()];
    for f in 0..5 {
        g.frame(&pic, &quiet);
        if f >= 2 {
            // the first block's phase error against its reference
            let (sr, si) = (g.rf.pb_r[0], g.rf.pb_i[0]);
            let (c, s) = sincos_poly(g.rf.pb_th[0]);
            let q = (si * c - sr * s) / (sr * sr + si * si).sqrt();
            assert!(q.abs() < 0.03, "frame {f}: the first block {:.1}° off", q.asin().to_degrees());
        }
    }
}

/// (C14) The output is the input exactly one line later on every kind of standard, with each
/// detector, on the clean path and on the channel's (a 1 Hz fine tuning takes it): a white line
/// moves down one, the sync stays in its place (within the envelope detector's quadrature
/// distortion of its edge: 0.2 µs on L's near-zero sync tip).
#[test]
fn vision_delay_is_one_line_everywhere() {
    for sys in [System::NtscM, System::PalBG, System::PalI, System::SecamL] {
        for det in 0..3 {
            for tune in [0.0f32, 0.001] {
                let mut g = Rig::new(sys, &[("detector", det as f32), ("fine_tune_khz", tune), ("aft", 0.0)]);
                let s = g.s.clone();
                let mut pic = window(&s);
                let (a, e) = ((s.active_start * s.fs) as usize, (s.active_end * s.fs) as usize);
                pic[50 * s.spl + s.lead + a..50 * s.spl + s.lead + e].fill(s.v_white);
                g.frame(&pic, &quiet);
                let b = g.frame(&pic, &quiet);
                // (in the grey third, left of the white window)
                let mid = s.lead + a + (e - a) / 6;
                let at = |l: usize| b.video[l * s.spl + mid];
                let what = format!("{sys:?}, detector {det}, tune {tune}");
                assert!(at(51) > 0.8 * s.v_white && at(50) < 0.5 * s.v_white, "{what}: line 50 {:.3} V, 51 {:.3} V", at(50), at(51));
                let edge = |v: &[f32]| {
                    let o = 100 * s.spl;
                    (o..o + s.spl).find(|&k| v[k] < 0.5 * s.v_sync).unwrap() - o
                };
                assert!(edge(&b.video).abs_diff(edge(&pic)) <= 3, "{what}: sync at {} for {}", edge(&b.video), edge(&pic));
            }
        }
    }
}

/// (C8) The clean path (no channel effect) gives the picture the channel's path does (its comb
/// the exact convolution of the two filters): a 1 Hz fine tuning changes nothing visible (the
/// noise off: the turning carrier takes another share of the same noise).
#[test]
fn clean_path_is_the_channel_path() {
    let run = |tune: f32| {
        let mut g = Rig::new(System::NtscM, &[("fine_tune_khz", tune), ("aft", 0.0), ("level_dbuv", 110.0), ("rf_agc_dbuv", 90.0), ("nf_db", 3.0)]);
        let pic = window(&g.s);
        let mut v = Vec::new();
        for _ in 0..3 {
            v = g.frame(&pic, &quiet).video;
        }
        v
    };
    let (a, b) = (run(0.0), run(0.001));
    let d = a.iter().zip(&b).map(|(x, y)| (x - y).abs()).fold(0.0f32, f32::max);
    assert!(d < 1e-3, "{d} V apart");
}

/// (C14) The same picture and sound, bit for bit, on one thread and on four (no parallel
/// reductions; every random source sequential).
#[test]
fn same_on_any_number_of_threads() {
    let go = |t: usize| {
        rayon::ThreadPoolBuilder::new().num_threads(t).build().unwrap().install(|| {
            let set = [("echo1_db", -12.0), ("impulse_rate", 300.0), ("level_dbuv", 45.0), ("cochannel_db", -30.0), ("fade_db", 3.0), ("detector", 2.0), ("rx_dg", 5.0)];
            let mut g = Rig::new(System::PalBG, &set);
            let pic = window(&g.s);
            let mut out = Vec::new();
            for _ in 0..3 {
                let b = g.frame(&pic, &|t| ((2.0 * PI * 1000.0 * t).sin() as f32 * 0.3, 0.0));
                out.extend(b.video);
                out.extend(b.audio);
                out.extend(b.audio_r);
            }
            out
        })
    };
    let (a, b) = (go(1), go(4));
    assert_eq!(a.len(), b.len());
    let bad = a.iter().zip(&b).position(|(x, y)| x.to_bits() != y.to_bits());
    assert!(bad.is_none(), "first difference at {bad:?}");
}

/// (C14) Every setting at its bottom, then at its top, on every standard: no panic, every
/// output finite.
#[test]
fn every_setting_at_its_ends() {
    for sys in System::ALL {
        for top in [false, true] {
            let mut g = Rig::new(sys, &[]);
            let ends: Vec<(&'static str, f32)> = g
                .rf
                .params()
                .0
                .iter()
                .map(|q| {
                    let (lo, hi) = match &q.kind {
                        ntsc_base::stage::ParamKind::Float { min, max, .. } => (*min, *max),
                        ntsc_base::stage::ParamKind::Int { min, max } => (*min as f32, *max as f32),
                        ntsc_base::stage::ParamKind::Bool => (0.0, 1.0),
                        ntsc_base::stage::ParamKind::Choice(o) => (0.0, (o.len() - 1) as f32),
                    };
                    (q.key, if top { hi } else { lo })
                })
                .collect();
            for (k, v) in ends {
                g.rf.params_mut().set(k, v);
            }
            let pic = window(&g.s);
            for _ in 0..2 {
                let b = g.frame(&pic, &|t| ((2.0 * PI * 440.0 * t).sin() as f32 * 0.9, 0.5));
                assert!(b.video.iter().chain(&b.audio).chain(&b.audio_r).all(|v| v.is_finite()), "{sys:?} at the {}", if top { "top" } else { "bottom" });
            }
        }
    }
}

/// (C7) Audio blocks the engine never sends — none, mono only, the sides of different lengths,
/// too few and too many samples — on every sound system: no panic, finite sound.
#[test]
fn odd_audio_blocks() {
    for sys in [System::NtscM, System::PalBG, System::PalI, System::NtscJ] {
        let mut g = Rig::new(sys, &[]);
        let s = g.s.clone();
        let pic = window(&s);
        let n = s.samples_per_frame();
        let na = (AUDIO_RATE / s.frame_rate).round() as usize;
        let tone = |k: usize| (0..k).map(|j| (j as f32 * 0.06).sin() * 0.5).collect::<Vec<f32>>();
        let blocks = [(Vec::new(), Vec::new()), (tone(na), Vec::new()), (tone(na), tone(na - 300)), (tone(na / 2), tone(na / 2)), (tone(2 * na), tone(2 * na))];
        for (f, (l, r)) in blocks.into_iter().enumerate() {
            let ctx = Ctx { std: &s, frame: f as u64, abs_start: f as u64 * n as u64 };
            let mut b = Block { video: pic.clone(), audio: l, audio_r: r, ..Block::new() };
            g.rf.process(&ctx, &mut b);
            assert!(b.audio.iter().chain(&b.audio_r).all(|v| v.is_finite()), "{sys:?} block {f}");
        }
    }
}

/// (C6) The snow's statistics are the same in every column: the noise table's segments change
/// in the sync tip (they changed 45 µs into the picture, a faint vertical line in the snow).
#[test]
fn snow_is_even_across_the_picture() {
    let mut g = Rig::new(System::NtscM, &[("level_dbuv", 35.0), ("aft", 0.0)]);
    let s = g.s.clone();
    let mut pic = vec![0.0f32; s.samples_per_frame()];
    let sw = (s.hsync_w * s.fs) as usize;
    for line in pic.chunks_exact_mut(s.spl) {
        line[s.lead..s.lead + sw].fill(s.v_sync);
        let a = s.lead + (s.active_start * s.fs) as usize;
        line[a..s.lead + (s.active_end * s.fs) as usize].fill(0.5 * s.v_white);
    }
    let (a, e) = (s.lead + (s.active_start * s.fs) as usize + 8, s.lead + (s.active_end * s.fs) as usize - 8);
    let mut var = vec![0.0f64; e - a];
    for _ in 0..4 {
        let b = g.frame(&pic, &quiet);
        // (a 5-tap mean: the display's luma band, where the seam showed)
        for l in 30..s.lines - 10 {
            let x = &b.video[l * s.spl..(l + 1) * s.spl];
            for (c, vv) in var.iter_mut().enumerate() {
                let k = a + c;
                let m = (x[k - 2] + x[k - 1] + x[k] + x[k + 1] + x[k + 2]) as f64 / 5.0 - 0.5 * s.v_white as f64;
                *vv += m * m;
            }
        }
    }
    let mut sorted = var.clone();
    sorted.sort_by(|x, y| x.total_cmp(y));
    let med = sorted[sorted.len() / 2];
    let worst = sorted[0] / med;
    assert!(worst > 0.85, "the quietest column has {worst:.2} of the median's noise");
}

/// (R7) The keyed AGC changes its gain at the end of each line's key window: a deeper sync tip on
/// one line moves the gain from there on — the line's picture before it untouched (the step sat
/// 45 µs into the picture before).
#[test]
fn keyed_agc_steps_in_the_blanking() {
    let run = |deep: bool| {
        let mut g = Rig::new(System::NtscM, &[("agc_mode", 1.0), ("agc_keyed_ms", 0.2), ("aft", 0.0)]);
        let s = g.s.clone();
        let mut pic = window(&s);
        if deep {
            let sw = (s.hsync_w * s.fs) as usize;
            pic[100 * s.spl + s.lead..100 * s.spl + s.lead + sw].fill(1.3 * s.v_sync);
        }
        g.frame(&window(&s), &quiet);
        (g.frame(&pic, &quiet).video, s)
    };
    let ((a, s), (b, _)) = (run(false), run(true));
    // (the link delays a line: input line 100's sync is the output's line 101)
    let (a0, a1) = (s.lead + (s.active_start * s.fs) as usize, s.lead + (s.active_end * s.fs) as usize);
    let diff = |l: usize| a[l * s.spl + a0..l * s.spl + a1].iter().zip(&b[l * s.spl + a0..l * s.spl + a1]).map(|(x, y)| (x - y).abs()).collect::<Vec<f32>>();
    let before = diff(100).into_iter().fold(0.0f32, f32::max);
    let after = diff(101).iter().sum::<f32>() / (a1 - a0) as f32;
    assert!(before < 2e-3 && after > 5e-3, "the picture before the deeper sync moved {before} V; after it {after} V");
}

/// (R4) The noise inverter: impulses past 143 % of the sync tip's carrier become blanking (they
/// reached the output far blacker than sync, where the TV's sync separator takes them).
#[test]
fn noise_inverter_takes_the_impulses() {
    let blacker = |inv: bool| {
        let mut g = Rig::new(System::NtscM, &[("impulse_rate", 400.0), ("impulse_amp", 5.0), ("noise_inv", if inv { 1.0 } else { 0.0 }), ("aft", 0.0)]);
        let s = g.s.clone();
        let pic = window(&s);
        let mut k = 0;
        for _ in 0..3 {
            let b = g.frame(&pic, &quiet);
            // (a carrier 50 % past the sync tip's: 0.57 V under the sync)
            k += b.video.iter().filter(|&&v| v < s.v_sync - 0.57).count();
        }
        (k, g.rf.inv_count)
    };
    let ((off, _), (on, caught)) = (blacker(false), blacker(true));
    assert!(off > 100 && on * 20 < off && caught > 5, "far blacker than sync: {off} samples without, {on} with ({caught} caught)");
}

/// (R8) The quasi-synchronous detector: its reference follows the sidebands' phase a little (one
/// tuned circuit, not a loop), so on tune its edges carry some quadrature distortion — half the
/// envelope detector's; tuned off its tank the reference's phase error (40° at 300 kHz) leaks
/// more: the edges ring, which the PLL's picture at the same tuning does not.
#[test]
fn quasi_sync_detector() {
    let line = |det: f32, khz: f32| {
        let mut g = Rig::new(System::NtscM, &[("detector", det), ("fine_tune_khz", khz), ("aft", 0.0)]);
        let s = g.s.clone();
        let pic = window(&s);
        let mut b = g.frame(&pic, &quiet);
        for _ in 0..2 {
            b = g.frame(&pic, &quiet);
        }
        b.video[200 * s.spl..201 * s.spl].to_vec()
    };
    let apart = |a: &[f32], b: &[f32]| a.iter().zip(b).map(|(x, y)| (x - y).abs()).fold(0.0f32, f32::max);
    let pll = line(1.0, 0.0);
    let (on, env) = (apart(&pll, &line(2.0, 0.0)), apart(&pll, &line(0.0, 0.0)));
    let off = apart(&line(1.0, 300.0), &line(2.0, 300.0));
    assert!(on < 0.7 * env && off > 1.5 * on, "against the PLL: quasi-sync {on} V on tune ({env} V the envelope), {off} V at 300 kHz");
}

/// (R3) The AFT takes 95 % of a mistuning out with its 0.3 s time constant (here 1 s: the rest
/// within 40 kHz of its 5 %), with each detector; the reference coil moves where it tunes to.
#[test]
fn aft_pulls_the_tuning_in() {
    for (det, coil) in [(1.0f32, 0.0f32), (0.0, 0.0), (2.0, 0.0), (1.0, 100.0)] {
        let mut g = Rig::new(System::NtscM, &[("fine_tune_khz", 300.0), ("detector", det), ("ref_coil_khz", coil)]);
        let pic = window(&g.s);
        for _ in 0..30 {
            g.frame(&pic, &quiet);
        }
        let left = 300e3 - g.rf.aft_hz;
        let want = coil as f64 * 1e3 + 0.05 * (300e3 - coil as f64 * 1e3);
        assert!((left - want).abs() < 40e3, "detector {det}, coil {coil} kHz: the carrier {left:.0} Hz off, {want:.0} expected");
    }
}

/// (H10) The front end: the antenna's level over the thermal noise (1.0 dBµV in 4.2 MHz) and the
/// noise figure, held from the RF AGC's take-over.
#[test]
fn front_end_cnr_from_level_and_noise_figure() {
    let s = Standard::new(System::NtscM);
    assert!((ktb_dbuv(&s) - 1.0).abs() < 0.05, "{}", ktb_dbuv(&s));
    let mut p = RfLink::new(&s).params().clone();
    for (lvl, want) in [(40.0f32, 31.0f64), (70.0, 61.0), (95.0, 61.0)] {
        p.set("level_dbuv", lvl);
        let c = front_end_cnr(&p, &s);
        assert!((c - want).abs() < 0.1, "{lvl} dBµV: {c:.2} dB");
    }
}

/// (R5) Positive modulation's peak-white AGC speeds up while black reads low: a 6 dB drop of the
/// signal (an echo against it) is taken back within the frame (three frames at the slow rate).
#[test]
fn positive_agc_recovers_fast() {
    let mut g = Rig::new(System::SecamL, &[("aft", 0.0)]);
    let s = g.s.clone();
    let pic = window(&s);
    for _ in 0..6 {
        g.frame(&pic, &quiet);
    }
    let g0 = g.rf.agc_gain();
    for (k, v) in [("echo1_us", 0.05f32), ("echo1_db", -6.0), ("echo1_deg", 180.0)] {
        g.rf.params_mut().set(k, v);
    }
    g.frame(&pic, &quiet);
    let g1 = g.rf.agc_gain();
    assert!(g1 > 1.8 * g0, "the gain {g0:.3} → {g1:.3} after a frame");
}

/// (T / sound) The sound systems through the whole link with the programme on the left alone:
/// BTSC, A2, NICAM and EIAJ decode it there, their stereo found (BTSC's pilot and its blend at
/// full stereo, A2's ident, NICAM locked without errors, EIAJ's control tone), the right far
/// under it — BTSC's held to about 30 dB by the picture's buzz on its pilot, as in sets.
#[test]
fn stereo_through_the_link() {
    for (sys, frames, sep) in [(System::NtscM, 60, 25.0), (System::PalBG, 50, 40.0), (System::PalI, 40, 50.0), (System::NtscJ, 50, 30.0)] {
        let mut g = Rig::new(sys, &[("aft", 0.0)]);
        let pic = window(&g.s);
        let (mut l, mut r) = (Vec::new(), Vec::new());
        for _ in 0..frames {
            let b = g.frame(&pic, &|t| ((2.0 * PI * 1000.0 * t).sin() as f32 * 0.3, 0.0));
            l.extend(b.audio);
            r.extend(b.audio_r);
        }
        let k = l.len() * 3 / 4;
        let (a, b) = (tone(&l[k..], 1000.0), tone(&r[k..], 1000.0));
        let m = g.rf.mrx.as_ref().unwrap();
        let found = match g.rf.snd_sys {
            SndSys::Btsc => m.btsc.stereo && m.blend > 0.95,
            SndSys::A2 => m.ident.stereo,
            SndSys::Nicam => m.nic.locked() && m.nic_ok && m.nic.err_rate == 0.0,
            SndSys::Eiaj => m.eiaj.mode == 1,
            _ => false,
        };
        let db = 20.0 * (a / b.max(1e-9)).log10();
        assert!(found && a > 0.25 && db > sep, "{sys:?}: stereo {found}, L {a:.3}, R {b:.5} ({db:.1} dB)");
    }
}

/// (R10) Quasi-split sound on FM: the IF mixed with the QSS mixer's own narrow-loop carrier
/// leaves the picture's line-rate quadrature out of the sound — the whine at fH well under
/// intercarrier's (with the PLL detector or the envelope's); the tuner's supply ripple, common to
/// both carriers, cancels in both.
#[test]
fn quasi_split_sound_leaves_the_whine_out() {
    let whine = |set: &[(&str, f32)]| {
        let mut all = vec![("sound_system", 1.0f32), ("aft", 0.0), ("fine_tune_khz", -200.0)];
        all.extend_from_slice(set);
        let mut g = Rig::new(System::NtscM, &all);
        let pic = window(&g.s);
        let mut a = Vec::new();
        for _ in 0..16 {
            a.extend(g.frame(&pic, &quiet).audio);
        }
        let k = a.len() / 2;
        20.0 * tone(&a[k..], 15_734.264).max(1e-12).log10()
    };
    let (ic, ic_env, qs) = (whine(&[]), whine(&[("detector", 0.0)]), whine(&[("sound_if", 1.0)]));
    assert!(qs < ic - 10.0 && qs < ic_env - 10.0, "fH whine: intercarrier {ic:.1} dB (envelope {ic_env:.1}), quasi-split {qs:.1} dB");
    // the supply's ripple on the oscillator: common to vision and sound, gone in both
    let hum = |sif: f32| {
        let mut g = Rig::new(System::NtscM, &[("sound_system", 1.0), ("aft", 0.0), ("sound_if", sif), ("ps_ripple", 0.3)]);
        let pic = window(&g.s);
        let mut a = Vec::new();
        for _ in 0..16 {
            a.extend(g.frame(&pic, &quiet).audio);
        }
        let k = a.len() / 2;
        20.0 * tone(&a[k..], 120.0).max(1e-12).log10()
    };
    let (h_ic, h_qs) = (hum(0.0), hum(1.0));
    assert!((h_qs - h_ic).abs() < 6.0, "120 Hz: intercarrier {h_ic:.1} dB, quasi-split {h_qs:.1} dB");
}

/// (v0.8.164) The help's channel figure (`link_curves`): the IF at half strength on the vision
/// carrier (the Nyquist slope), flat in the video, on its shelf at the sound carrier, the
/// vestige under the carrier; a coil turned off tune bends the curve where it sits.
#[test]
fn link_curves_for_the_help() {
    let s = Standard::new(System::NtscM);
    let p = RfLink::new(&s).params().clone();
    let at = |p: &ParamSet, f: f64| link_curves(p, &s, f);
    let (v0, i0) = at(&p, 0.0);
    assert!((v0 - 1.0).abs() < 1e-6 && (i0 - 0.5).abs() < 1e-6, "{v0} {i0}");
    let (v2, i2) = at(&p, 2.0e6);
    assert!((v2 - 1.0).abs() < 1e-6 && (i2 - 1.0).abs() < 1e-6, "{v2} {i2}");
    let (_, is) = at(&p, s.sound_offset);
    assert!((is - 0.1).abs() < 1e-6, "sound shelf {is}");
    let (vl, il) = at(&p, -1.5e6);
    assert!(vl < 0.6 && il < 0.01, "below the vestige {vl} {il}");
    let mut q = p.clone();
    q.set("if_c3", 0.8);
    let (_, i3) = at(&q, 3.58e6);
    let (_, i3p) = at(&p, 3.58e6);
    assert!((i3 - i3p).abs() > 0.02, "coil 3 at the colour: {i3p} -> {i3}");
}
