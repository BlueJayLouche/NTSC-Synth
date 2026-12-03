//! CRTX host tests: the receiver's drive into the tube (CPU), and (with a
//! Vulkan device that has ray query; skipped otherwise) whole frames.

use super::*;
use ntsc_base::stage::{Block, FieldImage};
use ntsc_base::standard::{Standard, System};
use ntsc_signal::decoder::{decoder_params, Decoder};
use ntsc_signal::encoder::{encoder_params, Encoder};

/// Drive packets of `frames` frames of colour bars through the real encoder
/// and receiver.
fn packets(sys: System, frames: usize) -> (Timing, Vec<Packet>) {
    let std = Standard::new(sys);
    let timing = Timing { fs: std.fs, fh: std.fh, field_rate: std.field_rate };
    let (w, h) = (std.width, std.height);
    let img = FieldImage::from_rgb8(w, h, &ntsc_base::pattern::color_bars(w, h, 0.0, false));
    let mut e = Encoder::new(std.clone());
    let mut d = Decoder::new(std.clone());
    d.set_params(&decoder_params());
    d.screen = true;
    d.want_drive = true;
    d.picture = false;
    let ep = encoder_params();
    let mut block = Block::new();
    let mut out = Vec::new();
    for _ in 0..frames {
        e.encode_block([&img, &img], &mut block, &ep);
        d.feed_block(&block);
        out.extend(d.drive_out.drain(..).map(|field| Packet { timing, field }));
    }
    (timing, out)
}

/// The tube runs from the receiver's drive at the signal's rates: H and V
/// drive seen at fH and the field rate, beam current flowing (bars), the
/// stream drawn in real-time steps without running out or jumping.
#[test]
fn receiver_drive_runs_the_tube() {
    for sys in [System::NtscM, System::PalBG] {
        let (timing, pk) = packets(sys, 26);
        let q = {
            let d = DriveQueue::new(64);
            *d.q.lock().unwrap() = pk.into();
            d
        };
        let sh = Shared {
            drive: q,
            settings: Mutex::new(Settings::default()),
            status: Mutex::new(Status::default()),
            frame: Mutex::new(None),
            spare: Mutex::new(Vec::new()),
            running: AtomicBool::new(true),
            consuming: AtomicBool::new(true),
            seq: AtomicU64::new(0),
            finished: AtomicBool::new(false),
        };
        let mut crt = tube_for(&TubeParams::default(), &Cabinet::default());
        let mut st = Stream::new();
        let live = LiveParams::hosted();
        let mut out = Vec::new();
        let span = timing.fs / 60.0;
        let mut last = FrameStats::default();
        let mut fields = 0;
        let mut drawn = 0.0;
        let mut counted = (0, 0);
        for _ in 0..40 {
            let (a, b) = st.take(&sh, &mut crt, span, 0.0);
            let (l, r) = st.account(a, b, span, timing.fs / timing.field_rate, timing.fs);
            counted = (counted.0 + l, counted.1 + r);
            drawn += b - a;
            last = crt.advance(a, b, &live, &mut out);
            fields += last.fields;
        }
        assert!(st.cursor.is_finite());
        assert_eq!((st.starved, st.jumps), (0, 0), "{sys:?}");
        // ((v0.8.126) every field drawn, none held)
        assert_eq!(counted, (0, 0), "{sys:?}");
        assert!((drawn - 40.0 * span).abs() < 1.0, "{sys:?}: drew {drawn} of {}", 40.0 * span);
        assert!((last.h_freq as f64 - timing.fh).abs() < 5.0, "{sys:?}: H {}", last.h_freq);
        assert!((last.v_freq as f64 - timing.field_rate).abs() < 0.3, "{sys:?}: V {}", last.v_freq);
        // (40 frames at 60 Hz: 2/3 s of fields)
        let want = 40.0 / 60.0 * timing.field_rate;
        assert!((fields as f64 - want).abs() <= 2.0, "{sys:?}: {fields} fields of {want}");
        assert!(crt.avg_current() > 1e-5, "{sys:?}: beam current {}", crt.avg_current());
        *PARKED.lock().unwrap() = Some((TubeParams::default(), Cabinet::default(), crt));
    }
}

/// With nothing in the queue the tube waits at the end of the drive (the
/// simulation behind real time), counted as starved; a packet far past the
/// drive (fields dropped in a stall) is a jump.
#[test]
fn stream_waits_for_drive_and_jumps_over_gaps() {
    let (_, mut pk) = packets(System::NtscM, 6);
    let late = pk.split_off(pk.len() - 2);
    let sh = Shared {
        drive: {
            let d = DriveQueue::new(64);
            *d.q.lock().unwrap() = pk.into();
            d
        },
        settings: Mutex::new(Settings::default()),
        status: Mutex::new(Status::default()),
        frame: Mutex::new(None),
        spare: Mutex::new(Vec::new()),
        running: AtomicBool::new(true),
        consuming: AtomicBool::new(true),
        seq: AtomicU64::new(0),
        finished: AtomicBool::new(false),
    };
    let mut crt = tube_for(&TubeParams::default(), &Cabinet::default());
    let mut st = Stream::new();
    let fs = crt.timing().fs;
    for _ in 0..30 {
        st.take(&sh, &mut crt, fs / 60.0, 0.0);
    }
    assert!(st.starved > 0);
    let held = st.cursor;
    assert!(held <= st.avail + 1e-6);
    // the next packets come 5 s later on the stream (dropped in between)
    {
        let mut q = sh.drive.q.lock().unwrap();
        for mut p in late {
            let d = 5.0 * fs;
            p.field.hdrive.iter_mut().for_each(|t| *t += d);
            p.field.vdrive += d;
            p.field.end += d;
            p.field.lines.iter_mut().for_each(|l| l.t0 += d);
            q.push_back(p);
        }
    }
    let (a, _) = st.take(&sh, &mut crt, fs / 60.0, 0.0);
    assert_eq!(st.jumps, 1);
    assert!(a > held + 4.0 * fs);
    *PARKED.lock().unwrap() = Some((TubeParams::default(), Cabinet::default(), crt));
}

/// (v0.8.126) The count of lost and repeated fields: a frame late by 3 fields' time jumps 3 field
/// lengths of stream, wherever the jump falls against the fields — 3 fields lost (each drawn
/// less than half); out of drive after the stream's first second, the frame time not drawn
/// counts as repeated fields; nothing counted while every field is drawn on time.
#[test]
fn stream_counts_lost_and_repeated_fields() {
    // (45 frames: 90 fields — 70 drawn, 3 jumped, 4 drawn, then the drive runs out)
    let timing = packets(System::NtscM, 1).0;
    let field = timing.fs / timing.field_rate;
    for offset in [0.0, 0.3, 0.7] {
        let sh = Shared {
            drive: {
                let d = DriveQueue::new(256);
                *d.q.lock().unwrap() = packets(System::NtscM, 45).1.into();
                d
            },
            settings: Mutex::new(Settings::default()),
            status: Mutex::new(Status::default()),
            frame: Mutex::new(None),
            spare: Mutex::new(Vec::new()),
            running: AtomicBool::new(true),
            consuming: AtomicBool::new(true),
            seq: AtomicU64::new(0),
            finished: AtomicBool::new(false),
        };
        let mut crt = tube_for(&TubeParams::default(), &Cabinet::default());
        let mut st = Stream::new();
        let mut frame = |st: &mut Stream, crt: &mut Crt, span: f64| {
            let (a, b) = st.take(&sh, crt, span, 0.0);
            st.account(a, b, span, field, timing.fs)
        };
        // (a part field first: the frames then fall `offset` into the fields)
        let mut sum = frame(&mut st, &mut crt, offset * field);
        for _ in 0..70 {
            let c = frame(&mut st, &mut crt, field);
            sum = (sum.0 + c.0, sum.1 + c.1);
        }
        assert_eq!(sum, (0, 0), "offset {offset}");
        // a frame 3 fields late: the stream jumps 3 field lengths, the frame draws one
        st.skip(3.0 * field);
        let mut c = frame(&mut st, &mut crt, field);
        for _ in 0..3 {
            let d = frame(&mut st, &mut crt, field);
            c = (c.0 + d.0, c.1 + d.1);
        }
        assert_eq!(c, (3, 0), "offset {offset}: (lost, repeated)");
        // out of drive: the frames owed with nothing to draw are held
        let mut held = (0, 0);
        for _ in 0..60 {
            let d = frame(&mut st, &mut crt, field);
            held = (held.0 + d.0, held.1 + d.1);
        }
        assert_eq!(held.0, 0);
        assert!(held.1 >= 10, "offset {offset}: {} repeated", held.1);
        *PARKED.lock().unwrap() = Some((TubeParams::default(), Cabinet::default(), crt));
    }
}

/// Whole frames on a Vulkan device with ray query (skipped without one):
/// the tube thread starts, takes the drive the receiver gives it in real
/// time (its H and V drive seen at the signal's rates) and hands over
/// RGBA16F frames of the view's size. With CRTX_TEST_LIT set, the screen's
/// centre must also light up with the picture: on Mesa's llvmpipe (this
/// project's Linux test machine) it stays dark — with the CRT Simulator's
/// own bench drive (`crt_core/examples/cpu_bench.rs`) too, so that check
/// is for a real GPU.
#[test]
#[ignore = "GPU: run with --ignored (minutes on a software Vulkan driver)"]
fn tube_thread_draws_frames() {
    let mut tube = TubeParams::default();
    // (a coarse mask for a software driver, as the CRT app's tests)
    if let Some(p) = std::env::var("CRT_TEST_PITCH").ok().and_then(|v| v.parse().ok()) {
        tube.mask_pitch = p;
        tube.slot_pitch_y = p;
    }
    let (timing, pk) = packets(System::NtscM, 150);
    // (a software driver draws a frame in about 0.3 s: at real time each
    // frame would hold 0.1 s of signal; CRTX_TEST_SPEED slows it)
    let speed = std::env::var("CRTX_TEST_SPEED").ok().and_then(|v| v.parse().ok()).unwrap_or(1.0);
    let s = Settings { size: (160, 120), tube, speed, ..Settings::default() };
    let warm = PowerState { warmth: 1.0, collapse: 1.0, ptc: 1.0, on_for: 100.0, off_for: 0.0 };
    let mut x = Crtx::start(s, warm);
    let sh = x.shared.clone();
    let centre = |f: &Frame| {
        let mut sum = 0.0;
        for y in 50..70 {
            for xx in 70..90 {
                let i = ((y * f.w + xx) * 4) as usize;
                sum += (0..3).map(|c| half(f.texels[i + c])).sum::<f32>();
            }
        }
        sum / 400.0
    };
    let t0 = Instant::now();
    let mut pk = pk.into_iter();
    let (mut before, mut after, mut locked_at) = (None, None, None);
    let mut pace_from: Option<(Instant, f64)> = None;
    let mut said = Instant::now();
    while t0.elapsed() < Duration::from_secs(900) && (after.is_none() || pace_from.is_some_and(|p| p.0.elapsed() < Duration::from_secs(10))) {
        let st = sh.status.lock().unwrap().clone();
        if let Phase::Failed(e) = st.phase {
            eprintln!("skipped: {e}");
            x.join();
            return;
        }
        if said.elapsed() > Duration::from_secs(10) {
            said = Instant::now();
            eprintln!("{:.0} s: {:?}, frames {}, frame {:.0} ms, H {:.0} Hz", t0.elapsed().as_secs_f32(), st.phase, sh.seq.load(Ordering::Relaxed), st.frame_ms, st.stats.h_freq);
        }
        if let Some(f) = sh.take_frame() {
            assert_eq!((f.w, f.h), (160, 120));
            assert_eq!(f.texels.len(), 160 * 120 * 4);
            if before.is_none() {
                before = Some(centre(&f));
            } else if let Some(n) = locked_at {
                if std::env::var("CRTX_TEST_TRACE").is_ok() {
                    eprintln!("frame {}: centre {}", f.seq, centre(&f));
                }
                if f.seq > n + 12 {
                    after = Some(centre(&f));
                    if let Ok(path) = std::env::var("CRTX_TEST_PPM") {
                        // (SDR as the view shows it: highlight roll-off, sRGB)
                        let enc = |v: f32| {
                            let v = v.max(0.0);
                            let v = (v / (1.0 + v / 6.0) * 1.1).clamp(0.0, 1.0);
                            let e = if v <= 0.0031308 { v * 12.92 } else { 1.055 * v.powf(1.0 / 2.4) - 0.055 };
                            (e * 255.0 + 0.5) as u8
                        };
                        let mut b = format!("P6 {} {} 255\n", f.w, f.h).into_bytes();
                        for p in f.texels.chunks(4) {
                            b.extend((0..3).map(|c| enc(half(p[c]))));
                        }
                        std::fs::write(path, b).unwrap();
                    }
                }
            }
            sh.give_back(f);
        }
        // the receiver's side, once the first frame (no drive) is in: the
        // queue kept full
        if before.is_some() && sh.consuming.load(Ordering::Relaxed) {
            let mut q = sh.drive.q.lock().unwrap();
            while q.len() < sh.drive.cap() {
                match pk.next() {
                    Some(p) => q.push_back(p),
                    None => break,
                }
            }
        }
        if locked_at.is_none() && (st.stats.h_freq as f64 - timing.fh).abs() < 5.0 && (st.stats.v_freq as f64 - timing.field_rate).abs() < 0.3 {
            locked_at = Some(sh.seq.load(Ordering::Relaxed));
            pace_from = st.at.map(|t| (t, st.drawn_s + st.short_s));
        }
        std::thread::sleep(Duration::from_millis(5));
    }
    let st = sh.status.lock().unwrap().clone();
    eprintln!(
        "device {} · {:?} · frame {:.1} ms · advance {:.2} ms · GPU {:.1} ms · centre {before:?} → {after:?} · H {:.0} Hz V {:.2} Hz · starved {} jumps {}",
        st.device,
        st.phase,
        st.frame_ms,
        st.advance_ms,
        st.profile.iter().map(|p| p.1).sum::<f32>(),
        st.stats.h_freq,
        st.stats.v_freq,
        st.starved,
        st.jumps
    );
    x.join();
    let (b, a) = (before.expect("no frame"), after.expect("the drive never reached the tube"));
    // the tube takes the stream at real time × speed (drawn or, past two
    // fields a frame on this slow driver, skipped)
    // (the frame clock: drawn, skipped, or owed for want of drive — this
    // test refills the queue every 5 ms, a slow driver's frame owes more
    // than its 8 fields)
    let (t1, d1) = pace_from.unwrap();
    let (real, drawn) = ((st.at.unwrap() - t1).as_secs_f64(), st.drawn_s + st.short_s - d1);
    eprintln!("stream {drawn:.2} s in {real:.2} s (of it {:.2} s short of drive)", st.short_s);
    assert!((drawn / real - 1.0).abs() < 0.03, "stream {drawn:.2} s in {real:.2} s");
    if std::env::var("CRTX_TEST_LIT").is_ok() {
        assert!(a > 2.0 * b + 0.01, "screen centre {b} → {a}");
    }
}

/// IEEE half to f32 (the frames' texels).
fn half(h: u16) -> f32 {
    let s = if h & 0x8000 != 0 { -1.0 } else { 1.0 };
    let e = ((h >> 10) & 0x1f) as i32;
    let m = (h & 0x3ff) as f32;
    s * match e {
        0 => m * 2f32.powi(-24),
        31 => f32::INFINITY,
        _ => (1.0 + m / 1024.0) * 2f32.powi(e - 15),
    }
}


/// RTX sound: while the room runs, the speakers' block in the output
/// callback is replaced by the ears' signal (a click comes out later —
/// the convolution block — and different on the two ears' sides); with the
/// sound off (the room dropped) the block passes as it is.
#[test]
fn room_sound_takes_the_speakers_block() {
    sound::DEVICE_RATE.store(48_000, Ordering::Relaxed);
    let mut room = sound::Room::start();
    room.set(true, 1.0);
    // (a head 1.5 m in front of the set, its speakers either side)
    let head = crt_audio::head::Head::new([0.0, 0.0, 1.5], 0.0, 0.0, 0.15);
    let l = crt_audio::ir::Listening { head, set: 0, order: 1, exact: true, traced: true, sparse: false, gpu: false, offset: 0.0, spread: false, blend: false, near: false };
    room.update(l, [[-0.25, -0.1, 0.05], [0.25, -0.1, 0.05]], &[[1.0; 8]; 4], None, None);
    std::thread::sleep(Duration::from_millis(50));
    let mut heard = vec![0.0f32; 2 * 48_000 / 2];
    for (i, b) in heard.chunks_mut(2 * 480).enumerate() {
        if i == 2 {
            b[0] = 0.5;
            b[1] = 0.5;
        }
        sound::process(b, 2, 48_000);
    }
    // (the click at sample 960 of the speakers: nothing at the ears that
    // early, the block's delay first)
    let first = heard.chunks(2).position(|s| s[0].abs() > 1e-4 || s[1].abs() > 1e-4);
    assert!(first.is_some_and(|f| f > 960), "{first:?}");
    // (another rate than the room's: passed as it is)
    let mut b = vec![0.25f32; 64];
    sound::process(&mut b, 2, 44_100);
    assert!(b.iter().all(|&v| v == 0.25));
    drop(room);
    let mut b = vec![0.25f32; 64];
    sound::process(&mut b, 2, 48_000);
    assert!(b.iter().all(|&v| v == 0.25));
}

/// A room made again (another output rate) keeps its ears in the callback
/// when the room before it goes (v0.8.105's bug: the old room's drop took
/// the new ears out, the sound passed dry until switched off and on).
#[test]
fn a_new_room_keeps_its_ears_when_the_old_one_goes() {
    sound::DEVICE_RATE.store(44_100, Ordering::Relaxed);
    let old = sound::Room::start();
    sound::DEVICE_RATE.store(48_000, Ordering::Relaxed);
    assert!(old.stale());
    let new = sound::Room::start();
    new.set(true, 1.0);
    drop(old);
    // (the new room's ears still take a 48 kHz block: with no direct path yet
    // they give silence, not the block as it was)
    let mut b = vec![0.25f32; 2 * 600];
    sound::process(&mut b, 2, 48_000);
    assert!(b.iter().any(|&v| v != 0.25), "the ears were taken out");
    drop(new);
    let mut b = vec![0.25f32; 64];
    sound::process(&mut b, 2, 48_000);
    assert!(b.iter().all(|&v| v == 0.25));
}

/// The tube's frame clock keeps real time: one slot a frame at its rate, the
/// slots a slow frame missed drawn by the next (v0.8.106: before, a frame
/// drew at most 0.1 s and the rest was lost), at most a quarter second of
/// them, the rest skipped; a new rate starts afresh.
/// (v0.8.125, owner: "stop limiting the framerate of CRTX below 60 fps") Auto — the default —
/// draws the fewest whole frames a field that make 59.94 or more a second: NTSC one (59.94), PAL
/// two (100: one a field was 50); a set number stays as set.
#[test]
fn auto_frames_per_field_never_fall_below_59_94() {
    let ntsc = 60_000.0 / 1001.0;
    assert_eq!(Settings::default().per_field, 0);
    assert_eq!(frames_per_field(0, ntsc), 1);
    assert_eq!(frames_per_field(0, 50.0), 2);
    for rate in [ntsc, 50.0, 59.94, 60.0, 48.0, 30.0] {
        let k = frames_per_field(0, rate);
        assert!(k as f64 * rate >= AUTO_MIN_FPS - 1e-3 && (k - 1) as f64 * rate < AUTO_MIN_FPS - 1e-3, "{rate}: {k}");
    }
    assert_eq!((frames_per_field(1, 50.0), frames_per_field(3, ntsc), frames_per_field(9, ntsc)), (1, 3, 4));
}

#[test]
fn frame_clock_keeps_real_time() {
    let t0 = Instant::now();
    let fps = 59.94;
    let mut c = FrameClock::new(t0);
    c.retune(fps, 1, t0);
    let at = |s: f64| t0 + Duration::from_secs_f64(s);
    // (each step a hair after its slot)
    let mut drawn = 0;
    for k in 1..=600u64 {
        let (o, s) = c.step(at(k as f64 / fps + 1e-4));
        assert_eq!((o, s), (1, 0), "slot {k}");
        drawn += o;
    }
    // a 25 ms frame: the next draws the 2 slots it spanned
    let (o, s) = c.step(at(601.0 / fps + 0.025 + 1e-4));
    assert_eq!((o, s), (2, 0));
    drawn += o;
    // a 120 ms frame: 7 slots passed, two fields drawn, the rest skipped
    // (v0.8.107: a frame drawing all of them was slower again)
    let (o, s) = c.step(at(601.0 / fps + 0.145 + 1e-4));
    assert_eq!((o, s), (2, 5));
    drawn += o + s;
    // a 1 s stall: the same
    let now = 601.0 / fps + 0.145 + 1.0;
    let (o, s) = c.step(at(now));
    assert_eq!(o, 2);
    drawn += o + s;
    // (every slot to now drawn or skipped: real time)
    assert_eq!(drawn, (now * fps).floor() as u64);
    assert!(c.next_at() > at(now));
    // another rate: afresh from now; at 2 frames a field, two fields are
    // 4 slots
    c.retune(2.0 * fps, 2, at(now));
    assert_eq!(c.step(at(now + 0.5 / fps + 1e-4)), (1, 0));
    assert_eq!(c.step(at(now + 3.5 / fps + 1e-4)), (4, 2));
}

/// Bench (not a guard; DECISIONS 298): beam entries and `advance` time per field against
/// the picture's level and noise on the drive.
#[test]
#[ignore]
fn bench_bright_cost() {
    let std = Standard::new(System::NtscM);
    let timing = Timing { fs: std.fs, fh: std.fh, field_rate: std.field_rate };
    let (w, h) = (std.width, std.height);
    let mut crt = tube_for(&TubeParams::default(), &Cabinet::default());
    let live = LiveParams::default();
    for level in [0.0f32, 0.25, 0.5, 0.75, 1.0] {
        let v = (level * 255.0) as u8;
        let img = FieldImage::from_rgb8(w, h, &vec![v; w * h * 3]);
        let mut e = Encoder::new(std.clone());
        let mut d = Decoder::new(std.clone());
        d.set_params(&decoder_params());
        d.screen = true;
        d.want_drive = true;
        d.picture = false;
        let ep = encoder_params();
        let mut block = Block::new();
        let mut pk = Vec::new();
        for _ in 0..14 {
            e.encode_block([&img, &img], &mut block, &ep);
            d.feed_block(&block);
            pk.extend(d.drive_out.drain(..));
        }
        for (gain, noise) in [(1.0f32, 0.0f32), (1.0, 0.01), (1.0, 0.03), (1.5, 0.0), (1.5, 0.03)] {
            crt.set_timing(Timing { fs: 1.0, ..timing });
            crt.set_timing(timing);
            let mut seed = 0x9e3779b9u32;
            let mut rnd = || {
                seed ^= seed << 13;
                seed ^= seed >> 17;
                seed ^= seed << 5;
                (seed as f32 / u32::MAX as f32 - 0.5) * 3.46
            };
            for f in &pk {
                for &t in &f.hdrive {
                    crt.push_hdrive(t);
                }
                crt.push_vdrive(f.vdrive);
                for l in &f.lines {
                    let rgb: Vec<[f32; 3]> = l.rgb.iter().map(|p| p.map(|c| c * gain + noise * rnd())).collect();
                    crt.push_line(l.t0, l.pitch, &rgb);
                }
            }
            let mut out = Vec::new();
            let (t0, t1) = (pk[4].vdrive, pk[24].vdrive);
            let span = timing.fs / timing.field_rate;
            let (mut n, mut fields) = (0usize, 0u32);
            crt.advance(pk[2].vdrive, t0, &live, &mut out);
            let start = Instant::now();
            let mut t = t0;
            while t + 1.0 < t1 {
                let st = crt.advance(t, t + span, &live, &mut out);
                n += out.len();
                fields += st.fields;
                t += span;
            }
            let ms = start.elapsed().as_secs_f64() * 1e3 / fields.max(1) as f64;
            eprintln!("level {level:.2} gain {gain} noise {noise:.2}: {:>7} entries a field, advance {ms:.2} ms a field, {:.1} uA", n / fields.max(1) as usize, crt.avg_current() * 1e6);
        }
    }
}

/// Bench (not a guard; DECISIONS 298): the GPU passes for one field of drive, dark and
/// bright, with and without noise on the drive.
#[test]
#[ignore]
fn bench_bright_gpu() {
    let mut tube = TubeParams::default();
    if let Some(p) = std::env::var("CRT_TEST_PITCH").ok().and_then(|v| v.parse().ok()) {
        tube.mask_pitch = p;
        tube.slot_pitch_y = p;
    }
    let gpu = match Gpu::new(&[], &[]) {
        Ok(g) => g,
        Err(e) => {
            eprintln!("skipped: {e}");
            return;
        }
    };
    let std = Standard::new(System::NtscM);
    let timing = Timing { fs: std.fs, fh: std.fh, field_rate: std.field_rate };
    let (w, h) = (std.width, std.height);
    let mut crt = tube_for(&tube, &Cabinet::default());
    crt.set_timing(timing);
    let mut renderer = CrtRenderer::new(&gpu);
    renderer.resize(&gpu, 160, 120);
    renderer.set_tube(&gpu, &crt, &Cabinet::default());
    let cmds = Cmds::new(&gpu);
    let mut live = LiveParams::default();
    live.sound_on = false;
    let camera = orbit::Orbit::default().camera();
    for (level, gain, noise) in [(0.25f32, 1.0f32, 0.03f32), (1.0, 1.0, 0.0), (1.0, 1.0, 0.03), (1.0, 1.5, 0.03)] {
        let v = (level * 255.0) as u8;
        let img = FieldImage::from_rgb8(w, h, &vec![v; w * h * 3]);
        let mut e = Encoder::new(std.clone());
        let mut d = Decoder::new(std.clone());
        d.set_params(&decoder_params());
        d.screen = true;
        d.want_drive = true;
        d.picture = false;
        let ep = encoder_params();
        let mut block = Block::new();
        let mut pk = Vec::new();
        for _ in 0..8 {
            e.encode_block([&img, &img], &mut block, &ep);
            d.feed_block(&block);
            pk.extend(d.drive_out.drain(..));
        }
        crt.set_timing(Timing { fs: 1.0, ..timing });
        crt.set_timing(timing);
        let mut seed = 0x9e3779b9u32;
        let mut rnd = || {
            seed ^= seed << 13;
            seed ^= seed >> 17;
            seed ^= seed << 5;
            (seed as f32 / u32::MAX as f32 - 0.5) * 3.46
        };
        for f in &pk {
            for &t in &f.hdrive {
                crt.push_hdrive(t);
            }
            crt.push_vdrive(f.vdrive);
            for l in &f.lines {
                let rgb: Vec<[f32; 3]> = l.rgb.iter().map(|p| p.map(|c| c * gain + noise * rnd())).collect();
                crt.push_line(l.t0, l.pitch, &rgb);
            }
        }
        let span = timing.fs / timing.field_rate;
        let mut out = Vec::new();
        let mut t = pk[2].vdrive;
        let mut sums: Vec<(&'static str, f32)> = Vec::new();
        let frames = 6;
        for k in 0..frames + 2 {
            let stats = crt.advance(t, t + span, &live, &mut out);
            t += span;
            let input = RenderInput {
                samples: &out,
                stats,
                live: &live,
                camera,
                dt: (span / timing.fs) as f32,
                exposure_time: (1.0 / 59.94f32),
                wall_dt: 1.0 / 59.94,
                speed: 1.0,
                timing,
            };
            let last = record(&gpu, &cmds, &mut renderer, &crt, &input);
            submit(&gpu, &cmds, last);
            unsafe { gpu.device.wait_for_fences(&[cmds.fence], true, u64::MAX).unwrap() };
            renderer.read_timings(&gpu);
            if k >= 2 {
                for p in renderer.frame_profile() {
                    match sums.iter_mut().find(|s| s.0 == p.0) {
                        Some(s) => s.1 += p.1,
                        None => sums.push(*p),
                    }
                }
            }
        }
        let total: f32 = sums.iter().filter(|s| s.0 != crt_gpu::GAP_LABEL).map(|s| s.1).sum::<f32>() / frames as f32;
        let beam: f32 = sums.iter().filter(|s| s.0.starts_with("beam")).map(|s| s.1).sum::<f32>() / frames as f32;
        eprintln!("level {level} gain {gain} noise {noise}: {} entries, beam {beam:.1} ms, all {total:.1} ms", out.len());
        let big: Vec<String> = sums.iter().filter(|s| s.1 / frames as f32 > 1.0).map(|s| format!("{} {:.1}", s.0, s.1 / frames as f32)).collect();
        eprintln!("    {}", big.join(", "));
    }
}

/// The virtual camera (v0.8.108, DECISIONS 299), on a GPU with ray query:
/// put where the view is, its picture is the view's (the same room and
/// tube, the second view's own passes and readback); twisted half a turn,
/// it is the view's turned upside down (roll); and its pictures reach the
/// patch's feed.
#[test]
#[ignore]
fn virtual_camera_matches_the_view_and_twists() {
    let mut tube = TubeParams::default();
    if let Some(p) = std::env::var("CRT_TEST_PITCH").ok().and_then(|v| v.parse().ok()) {
        tube.mask_pitch = p;
        tube.slot_pitch_y = p;
    }
    let (_, pk) = packets(System::NtscM, 150);
    let mut s = Settings { size: (160, 120), tube, ..Settings::default() };
    s.vcam.on = true;
    s.vcam.size = (160, 120);
    let view = s.camera;
    s.vcam.take_from(&view);
    let warm = PowerState { warmth: 1.0, collapse: 1.0, ptc: 1.0, on_for: 100.0, off_for: 0.0 };
    let mut x = Crtx::start(s, warm);
    let sh = x.shared.clone();
    // luminance of RGBA16F texels
    let lum = |t: &[u16]| -> Vec<f32> { t.chunks(4).map(|p| 0.2126 * half(p[0]) + 0.7152 * half(p[1]) + 0.0722 * half(p[2])).collect() };
    // mean |a − b| against the mean level
    let diff = |a: &[f32], b: &[f32]| {
        let d: f32 = a.iter().zip(b).map(|(x, y)| (x - y).abs()).sum();
        let m: f32 = a.iter().chain(b).sum::<f32>() / 2.0;
        d / m.max(1e-12)
    };
    let mut pk = pk.into_iter();
    let t0 = Instant::now();
    let (mut phase, mut since, mut main): (u32, u64, Option<Vec<f32>>) = (0, 0, None);
    let mut results = Vec::new();
    while t0.elapsed() < Duration::from_secs(900) && phase < 2 {
        let st = sh.status.lock().unwrap().clone();
        if let Phase::Failed(e) = st.phase {
            eprintln!("skipped: {e}");
            x.join();
            return;
        }
        if sh.consuming.load(Ordering::Relaxed) {
            let mut q = sh.drive.q.lock().unwrap();
            while q.len() < sh.drive.cap() {
                match pk.next() {
                    Some(p) => q.push_back(p),
                    None => break,
                }
            }
        }
        if let Some(f) = sh.take_frame() {
            main = Some(lum(&f.texels));
            sh.give_back(f);
        }
        let shot = vcam::FEED.lock().unwrap().shots.back().cloned();
        // (24 pictures into a phase: still frames and edge smoothing settled)
        if let (Some(m), Some(shot)) = (main.as_ref(), shot) {
            if since == 0 {
                since = shot.seq;
            } else if shot.seq >= since + 24 {
                assert_eq!((shot.w, shot.h), (160, 120));
                let v = lum(&shot.texels);
                let turned: Vec<f32> = m.iter().rev().copied().collect();
                results.push((diff(&v, m), diff(&v, &turned)));
                let level = |x: &[f32]| x.iter().sum::<f32>() / x.len() as f32;
                eprintln!("phase {phase}: against the view {:.3}, against the view turned {:.3}, level {:.4} (view {:.4})", results.last().unwrap().0, results.last().unwrap().1, level(&v), level(m));
                phase += 1;
                since = 0;
                sh.settings.lock().unwrap().vcam.twist = 180.0;
            }
        }
        std::thread::sleep(Duration::from_millis(5));
    }
    x.join();
    assert_eq!(results.len(), 2, "no virtual camera pictures");
    // the same place: the view's picture; twisted: the view's upside down
    assert!(results[0].0 < 0.1 && results[0].1 > 0.2, "{results:?}");
    assert!(results[1].1 < 0.1 && results[1].0 > 0.2, "{results:?}");
    // (closed: the feed is empty)
    assert!(vcam::FEED.lock().unwrap().shots.is_empty());
}

/// The virtual camera's picture holds the room's own light as it holds the screen's (v0.8.114,
/// DECISIONS 300o): since v0.8.119 both as light per second (the window weighs its frames by
/// the tube time each drew, DECISIONS 325; `second_light_fields` is 1), so the room must come
/// out the same whatever the frames drew; in v0.8.113 a frame that drew a quarter of a field
/// lit the room four times over: the camera's flash. A dark
/// screen, the sun's light: the picture over its fields within 3 % at a field and a quarter
/// field a frame (59.94 frames a second), at 144 frames a second (the eye's window 2.4 frames)
/// and through a frame there that drew nothing. On a software driver: CRT_TEST_PITCH=0.004
/// (--ignored).
#[test]
#[ignore]
fn virtual_camera_room_light_is_per_field() {
    let mut tube = TubeParams::default();
    if let Some(p) = std::env::var("CRT_TEST_PITCH").ok().and_then(|v| v.parse().ok()) {
        tube.mask_pitch = p;
        tube.slot_pitch_y = p;
    }
    let gpu = match Gpu::new(&[], &[]) {
        Ok(g) => g,
        Err(e) => {
            eprintln!("skipped: {e}");
            return;
        }
    };
    let std = Standard::new(System::NtscM);
    let timing = Timing { fs: std.fs, fh: std.fh, field_rate: std.field_rate };
    let mut crt = tube_for(&tube, &Cabinet::default());
    crt.set_timing(timing);
    let mut renderer = CrtRenderer::new(&gpu);
    renderer.resize(&gpu, 96, 72);
    renderer.set_tube(&gpu, &crt, &Cabinet::default());
    renderer.set_second_view(&gpu, Some((96, 72)));
    let camera = orbit::Orbit::default().camera();
    renderer.set_second_camera(Some(camera));
    let cmds = Cmds::new(&gpu);
    let mut live = LiveParams::default();
    live.sound_on = false;
    // (the lamp's ripple averaged over a quarter field is not its average over a field)
    live.room_mode = crt_core::params::RoomLight::Sun;
    let field = timing.fs / timing.field_rate;
    let (mut out, mut t) = (Vec::new(), 0.0);
    let mut seen: Vec<(f64, f32, f32)> = Vec::new();
    // (shares of a field a frame at 59.94 frames a second, then at 144: 0.416, one of none)
    let fast = 59.94 / 144.0;
    for (k, share) in [1.0, 1.0, 1.0, 1.0, 1.0, 0.25, 0.25, 0.25, 1.0, fast, fast, fast, fast, 0.0, fast, fast].into_iter().enumerate() {
        let span = field * share;
        let stats = crt.advance(t, t + span, &live, &mut out);
        t += span;
        let display = if k >= 9 { 1.0 / 144.0 } else { 1.0 / 59.94 };
        let input = RenderInput { samples: &out, stats, live: &live, camera, dt: (span / timing.fs) as f32, exposure_time: display, wall_dt: display, speed: 1.0, timing };
        let last = record(&gpu, &cmds, &mut renderer, &crt, &input);
        renderer.record_second_readback(&gpu, last);
        submit(&gpu, &cmds, last);
        unsafe { gpu.device.wait_for_fences(&[cmds.fence], true, u64::MAX).unwrap() };
        let mut level = f32::NAN;
        renderer.take_second_readback(&gpu, |px, _, _| {
            level = px.chunks(4).map(|p| 0.2126 * half(p[0]) + 0.7152 * half(p[1]) + 0.0722 * half(p[2])).sum::<f32>() / (px.len() / 4) as f32;
        });
        seen.push((share, renderer.second_light_fields(), level));
    }
    eprintln!("(share of a field, fields held, picture level): {seen:?}");
    let per_field: Vec<f32> = seen.iter().map(|s| s.2 / s.1).collect();
    // (the first frames settle the room's passes)
    let whole = per_field[4];
    assert!(whole > 1e-4, "the room is dark: {seen:?}");
    for (s, p) in seen.iter().zip(&per_field).skip(4) {
        assert!((p / whole - 1.0).abs() < 0.03, "{s:?}: {p} per field against {whole}: {seen:?}");
    }
}

/// (v0.8.119) The screen holds steady through uneven frames (owner: "CRTX Virtual camera still
/// has the flashing issue … the tv screen flashing when there is lag/stutter … the same if you
/// zoom in on the screen"). A still picture (colour bars, the receiver's drive), the view and
/// the virtual camera on the screen; frames of one field each, then the drive running short (a
/// quarter field: the patch late), the tube catching up (1.75 fields), halves, a double: the
/// screen's light per frame (the view; the virtual camera's picture per field it holds) within
/// 6 % of a steady frame's. On a software driver: CRT_TEST_PITCH=0.004 (--ignored).
#[test]
#[ignore]
fn screen_holds_steady_through_uneven_frames() {
    let mut tube = TubeParams::default();
    if let Some(p) = std::env::var("CRT_TEST_PITCH").ok().and_then(|v| v.parse().ok()) {
        tube.mask_pitch = p;
        tube.slot_pitch_y = p;
    }
    let gpu = match Gpu::new(&[], &[]) {
        Ok(g) => g,
        Err(e) => {
            eprintln!("skipped: {e}");
            return;
        }
    };
    let (timing, pk) = packets(System::NtscM, 40);
    let mut crt = tube_for(&tube, &Cabinet::default());
    crt.set_timing(timing);
    for p in &pk {
        let f = &p.field;
        for &t in &f.hdrive {
            crt.push_hdrive(t);
        }
        crt.push_vdrive(f.vdrive);
        for l in &f.lines {
            crt.push_line(l.t0, l.pitch, &l.rgb);
        }
    }
    let mut renderer = CrtRenderer::new(&gpu);
    renderer.resize(&gpu, 96, 72);
    renderer.set_tube(&gpu, &crt, &Cabinet::default());
    renderer.set_second_view(&gpu, Some((96, 72)));
    let camera = orbit::Orbit::default().camera();
    renderer.set_second_camera(Some(camera));
    let cmds = Cmds::new(&gpu);
    let mut live = LiveParams::default();
    live.sound_on = false;
    live.room_mode = crt_core::params::RoomLight::Off;
    let field = timing.fs / timing.field_rate;
    let display = 1.0 / timing.field_rate as f32;
    let mut out = Vec::new();
    let mut t = pk[2].field.vdrive;
    let shares = [1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 0.25, 1.75, 1.0, 1.0, 0.5, 0.5, 1.0, 1.0, 2.0, 1.0, 1.0, 1.0];
    let mut seen: Vec<(f64, f32, f32)> = Vec::new();
    let lum = |px: &[u16]| px.chunks(4).map(|p| 0.2126 * half(p[0]) + 0.7152 * half(p[1]) + 0.0722 * half(p[2])).sum::<f32>() / (px.len() / 4) as f32;
    for share in shares {
        let span = field * share;
        let stats = crt.advance(t, t + span, &live, &mut out);
        t += span;
        let dt = (span / timing.fs) as f32;
        let input = RenderInput { samples: &out, stats, live: &live, camera, dt, exposure_time: exposure_time(dt, display, 1.0), wall_dt: display, speed: 1.0, timing };
        let last = record(&gpu, &cmds, &mut renderer, &crt, &input);
        renderer.record_readback(&gpu, last);
        renderer.record_second_readback(&gpu, last);
        submit(&gpu, &cmds, last);
        unsafe { gpu.device.wait_for_fences(&[cmds.fence], true, u64::MAX).unwrap() };
        let (mut view, mut cam) = (f32::NAN, f32::NAN);
        renderer.take_readback(&gpu, |px, _, _| view = lum(px));
        renderer.take_second_readback(&gpu, |px, _, _| cam = lum(px));
        seen.push((share, view, cam / renderer.second_light_fields()));
    }
    eprintln!("(share of a field, view level, camera level per field held): {seen:?}");
    let (v0, c0) = (seen[7].1, seen[7].2);
    if v0 <= 1e-4 || c0 <= 1e-4 {
        // (Mesa's llvmpipe leaves the screen dark, see `tube_thread_draws_frames`: the arithmetic is
        // checked on the CPU, crt_gpu `uneven_frames_do_not_flash`)
        eprintln!("skipped: the screen stays dark on this driver");
        return;
    }
    for s in &seen[8..] {
        assert!((s.1 / v0 - 1.0).abs() < 0.06 && (s.2 / c0 - 1.0).abs() < 0.06, "{s:?} against ({v0}, {c0}): {seen:?}");
    }
}

/// (v0.8.165) Slowing down does not flash the screen (owner: "when we slow down time the entire
/// screen flashes white"): a still picture (colour bars), frames of one field at real time, then
/// the speed down to 1/100 at once (each frame a hundredth of a field, the host's exposure and
/// `RenderInput::speed`): no frame brighter than real time's by more than 5 % (before: the eye
/// held full speed's light and showed it by the slow exposure, crt_gpu's CPU mirror
/// `slowing_down_does_not_flash` 12 times). On a software driver: CRT_TEST_PITCH=0.004
/// (--ignored; llvmpipe leaves the screen dark — then it only runs the passes).
#[test]
#[ignore]
fn slowing_down_does_not_flash() {
    let mut tube = TubeParams::default();
    if let Some(p) = std::env::var("CRT_TEST_PITCH").ok().and_then(|v| v.parse().ok()) {
        tube.mask_pitch = p;
        tube.slot_pitch_y = p;
    }
    let gpu = match Gpu::new(&[], &[]) {
        Ok(g) => g,
        Err(e) => {
            eprintln!("skipped: {e}");
            return;
        }
    };
    let (timing, pk) = packets(System::NtscM, 40);
    let mut crt = tube_for(&tube, &Cabinet::default());
    crt.set_timing(timing);
    for p in &pk {
        let f = &p.field;
        for &t in &f.hdrive {
            crt.push_hdrive(t);
        }
        crt.push_vdrive(f.vdrive);
        for l in &f.lines {
            crt.push_line(l.t0, l.pitch, &l.rgb);
        }
    }
    let mut renderer = CrtRenderer::new(&gpu);
    renderer.resize(&gpu, 96, 72);
    renderer.set_tube(&gpu, &crt, &Cabinet::default());
    let camera = orbit::Orbit::default().camera();
    let cmds = Cmds::new(&gpu);
    let live = LiveParams { sound_on: false, room_mode: crt_core::params::RoomLight::Off, ..LiveParams::default() };
    let field = timing.fs / timing.field_rate;
    let display = 1.0 / timing.field_rate as f32;
    let mut out = Vec::new();
    let mut t = pk[2].field.vdrive;
    let lum = |px: &[u16]| px.chunks(4).map(|p| 0.2126 * half(p[0]) + 0.7152 * half(p[1]) + 0.0722 * half(p[2])).sum::<f32>() / (px.len() / 4) as f32;
    let mut seen: Vec<(f64, f32)> = Vec::new();
    for k in 0..24 {
        let speed = if k < 8 { 1.0 } else { 0.01 };
        let span = field * speed;
        let stats = crt.advance(t, t + span, &live, &mut out);
        t += span;
        let dt = (span / timing.fs) as f32;
        let input = RenderInput { samples: &out, stats, live: &live, camera, dt, exposure_time: exposure_time(dt, display, speed as f32), wall_dt: display, speed: speed as f32, timing };
        let last = record(&gpu, &cmds, &mut renderer, &crt, &input);
        renderer.record_readback(&gpu, last);
        submit(&gpu, &cmds, last);
        unsafe { gpu.device.wait_for_fences(&[cmds.fence], true, u64::MAX).unwrap() };
        let mut view = f32::NAN;
        renderer.take_readback(&gpu, |px, _, _| view = lum(px));
        seen.push((speed, view));
    }
    eprintln!("(speed, view level): {seen:?}");
    let v0 = seen[7].1;
    if v0 <= 1e-4 {
        eprintln!("skipped: the screen stays dark on this driver");
        return;
    }
    for s in &seen[8..] {
        assert!(s.1 <= 1.05 * v0, "{s:?} against real time's {v0}: {seen:?}");
    }
}

/// The virtual camera's aim: pan and tilt from straight at the screen, and
/// back from a camera.
#[test]
fn virtual_camera_aims() {
    let mut v = vcam::VCam { pan: 90.0, ..vcam::VCam::default() };
    assert!((v.forward() - glam::Vec3::X).length() < 1e-5);
    v.pan = 0.0;
    v.tilt = 90.0;
    assert!((v.forward() - glam::Vec3::Y).length() < 1e-5);
    v = vcam::VCam { pos: [0.3, 0.2, 1.0], ..vcam::VCam::default() };
    v.aim_at_screen();
    let c = v.camera();
    assert!(((c.target - c.pos).normalize() + glam::Vec3::new(0.3, 0.2, 1.0).normalize()).length() < 1e-4);
    // (roll: the right vector turned clockwise towards down, as seen from behind)
    let c = crt_gpu::Camera { roll_deg: 90.0, ..crt_gpu::Camera::default() };
    let (_, right, up) = c.basis();
    assert!((right - glam::Vec3::NEG_Y).length() < 1e-5 && (up - glam::Vec3::X).length() < 1e-5, "{right} {up}");
}

/// The tube camera end to end (v0.8.109, DECISIONS 300): with the patch's
/// source asking for a Saticon 2/3" and the virtual camera on, between the
/// view and the screen, the tube is set up, the beams read fields of the TV
/// it sees (signal currents above the dark current, none negative, the rays
/// traced), and the debug view draws the tube into the view's picture (the
/// debug view's colours found in it). On a software driver run it with a
/// coarse mask, a small target window and few rays:
/// CRT_TEST_PITCH=0.004 CRTX_TUBE_TEST_WINDOW=48 CRTX_TUBE_TEST_RAYS=1
/// (--ignored).
#[test]
#[ignore]
fn tube_camera_reads_fields_and_draws_itself() {
    use tubecam::spec::{Kind, Size};
    let mut tube = TubeParams::default();
    if let Some(p) = std::env::var("CRT_TEST_PITCH").ok().and_then(|v| v.parse().ok()) {
        tube.mask_pitch = p;
        tube.slot_pitch_y = p;
    }
    let (_, pk) = packets(System::NtscM, 400);
    // (a software driver takes a second or so a frame: at real time the
    // drive would be skipped far past the queue; a tenth keeps it fed)
    let speed = std::env::var("CRTX_TEST_SPEED").ok().and_then(|v| v.parse().ok()).unwrap_or(0.1);
    let mut s = Settings { size: (160, 120), tube, speed, ..Settings::default() };
    s.vcam = vcam::VCam { on: true, pos: [0.05, 0.0, 0.6], size: (160, 120), ..vcam::VCam::default() };
    s.vcam.aim_at_screen();
    s.tube_debug = tubecam::Debug { on: true, ..tubecam::Debug::default() };
    let warm = PowerState { warmth: 1.0, collapse: 1.0, ptc: 1.0, on_for: 100.0, off_for: 0.0 };
    tubecam::FIELDS.lock().unwrap().clear();
    let req = tubecam::Request { kind: Kind::Saticon, size: Size::TwoThirds, detail: 1, ray_share: 0.05, f_number: 1.4, ..tubecam::Request::default() };
    let mut x = Crtx::start(s, warm);
    let sh = x.shared.clone();
    let mut pk = pk.into_iter();
    let t0 = Instant::now();
    let mut overlay_px = 0usize;
    let mut got: Vec<Arc<tubecam::Scanned>> = Vec::new();
    // the debug view's colours as the picture holds them (half floats; the
    // tube's concentric circles overdraw each other at this size)
    use tubecam::optics::{CAMERA, COPPER, ELECTRON, GLASS, METAL, SCANNED, YOKE};
    let palette = [GLASS, METAL, COPPER, YOKE, SCANNED, ELECTRON, CAMERA];
    // (until the room's light has come into the virtual camera's picture —
    // the bake takes a while on a software driver — and the tube's optics
    // have traced it)
    let lit = || vcam::FEED.lock().unwrap().shots.back().is_some_and(|s| s.texels.chunks(4).any(|p| half(p[1]) > 1e-3));
    let mut traced = 0u64;
    while t0.elapsed() < Duration::from_secs(1500) && (got.len() < 3 || overlay_px == 0 || traced == 0) {
        if lit() {
            traced = traced.max(tubecam::STATUS.lock().unwrap().rays);
        }
        *tubecam::REQUEST.lock().unwrap() = Some((req, Instant::now()));
        let st = sh.status.lock().unwrap().clone();
        if let Phase::Failed(e) = st.phase {
            eprintln!("skipped: {e}");
            x.join();
            return;
        }
        if sh.consuming.load(Ordering::Relaxed) {
            let mut q = sh.drive.q.lock().unwrap();
            while q.len() < sh.drive.cap() {
                match pk.next() {
                    Some(p) => q.push_back(p),
                    None => break,
                }
            }
        }
        if let Some(f) = sh.take_frame() {
            overlay_px = f.texels.chunks(4).filter(|p| palette.iter().any(|c| (0..3).all(|k| (half(p[k]) - c[k]).abs() < 0.01))).count();
            sh.give_back(f);
        }
        for f in tubecam::FIELDS.lock().unwrap().list.iter() {
            if !got.iter().any(|g| g.n == f.n) {
                got.push(f.clone());
            }
        }
        std::thread::sleep(Duration::from_millis(20));
    }
    let ts = tubecam::STATUS.lock().unwrap().clone();
    // what the virtual camera saw (its own readback: the tubes' light)
    if let Some(shot) = vcam::FEED.lock().unwrap().shots.back() {
        let m: f32 = shot.texels.chunks(4).map(|p| half(p[1])).sum::<f32>() / (shot.w * shot.h) as f32;
        let mid = shot.texels.chunks(4).nth((shot.h / 2 * shot.w + shot.w / 2) as usize).map(|p| half(p[1])).unwrap_or(0.0);
        eprintln!("virtual camera: green mean {m:.4}, at the middle {mid:.4} (scRGB)");
    }
    x.join();
    eprintln!("{} fields, {overlay_px} debug-view pixels drawn; {}: focus {:.1} G, spot σ {:.1} µm, rays {} a cell, {:.2} M a frame; {:.0} s", got.len(), ts.tube, ts.focus_gauss, ts.spot_um, ts.rays_per_cell, ts.rays as f64 / 1e6, t0.elapsed().as_secs_f64());
    assert!(got.len() >= 3, "fields read: {}", got.len());
    let f = got.last().unwrap();
    let n = (f.lines * f.samples) as usize;
    let dark_scene = !lit();
    for k in 0..3 {
        // (with CRTX_TUBE_TEST_WINDOW only the middle is read: the samples
        // with charge; the median, the window's edges are half read)
        let c = &f.current[k * n..(k + 1) * n];
        let mut read: Vec<f64> = c.iter().filter(|&&v| v > 0.0).map(|&v| v as f64).collect();
        read.sort_by(|a, b| a.total_cmp(b));
        let median = read.get(read.len() / 2).copied().unwrap_or(0.0);
        let neg = c.iter().filter(|&&v| v < 0.0 || !v.is_finite()).count();
        eprintln!("tube {k}: {} samples read, median {:.4} µA (black: dark + bias {:.4} µA), most {:.4} µA", read.len(), median * 1e6, f.dark[k] * 1e6, c.iter().cloned().fold(0.0f32, f32::max) * 1e6);
        assert!(neg == 0 && read.len() > 100, "tube {k}: {neg} bad, {} read", read.len());
        // the black the electronics take off (the dark current and the bias
        // light, from the layer's model) is what the beam reads of a dark
        // scene (a software driver's picture stays dark); with light, more
        if dark_scene {
            assert!((median / f.dark[k] - 1.0).abs() < 0.3, "tube {k}: dark scene read {median}, black {}", f.dark[k]);
        } else {
            assert!(median > f.dark[k], "tube {k}: {median} under the black {}", f.dark[k]);
        }
    }
    assert!(overlay_px > 20, "the debug view drew {overlay_px} pixels");
    // the optics traced the virtual camera's picture (the same image: rays
    // only leave where it has light)
    assert!(traced > 0, "no rays traced though the virtual camera's picture has light");
}

/// (v0.8.116) A picture in front of the lens (`vcam::PLANE`, the patch's CRTX camera's Video
/// input), the virtual camera off: the tubes film it — their optics trace its light and the
/// beams read well over the dark current. On a software driver:
/// CRT_TEST_PITCH=0.004 CRTX_TUBE_TEST_WINDOW=48 CRTX_TUBE_TEST_RAYS=1 (--ignored).
#[test]
#[ignore]
fn tube_camera_films_the_picture_in_front_of_the_lens() {
    use tubecam::spec::{Kind, Size};
    let mut tube = TubeParams::default();
    if let Some(p) = std::env::var("CRT_TEST_PITCH").ok().and_then(|v| v.parse().ok()) {
        tube.mask_pitch = p;
        tube.slot_pitch_y = p;
    }
    let (_, pk) = packets(System::NtscM, 400);
    let speed = std::env::var("CRTX_TEST_SPEED").ok().and_then(|v| v.parse().ok()).unwrap_or(0.1);
    let s = Settings { size: (160, 120), tube, speed, ..Settings::default() };
    let warm = PowerState { warmth: 1.0, collapse: 1.0, ptc: 1.0, on_for: 100.0, off_for: 0.0 };
    tubecam::FIELDS.lock().unwrap().clear();
    let req = tubecam::Request { kind: Kind::Saticon, size: Size::TwoThirds, detail: 1, ray_share: 0.05, f_number: 2.8, ..tubecam::Request::default() };
    let (pw, ph) = (180u32, 120u32);
    let white = Arc::new(vcam::Plane { w: pw, h: ph, rgb: vec![1.25; (pw * ph * 3) as usize], seq: 1, at: Instant::now() });
    let mut x = Crtx::start(s, warm);
    let sh = x.shared.clone();
    let mut pk = pk.into_iter();
    let t0 = Instant::now();
    let mut got: Vec<Arc<tubecam::Scanned>> = Vec::new();
    let mut traced = 0u64;
    while t0.elapsed() < Duration::from_secs(1500) && (got.len() < 3 || traced == 0) {
        *vcam::PLANE.lock().unwrap() = Some(Arc::new(vcam::Plane { w: pw, h: ph, rgb: white.rgb.clone(), seq: 1, at: Instant::now() }));
        *tubecam::REQUEST.lock().unwrap() = Some((req, Instant::now()));
        traced = traced.max(tubecam::STATUS.lock().unwrap().rays);
        let st = sh.status.lock().unwrap().clone();
        if let Phase::Failed(e) = st.phase {
            eprintln!("skipped: {e}");
            x.join();
            return;
        }
        if sh.consuming.load(Ordering::Relaxed) {
            let mut q = sh.drive.q.lock().unwrap();
            while q.len() < sh.drive.cap() {
                match pk.next() {
                    Some(p) => q.push_back(p),
                    None => break,
                }
            }
        }
        if let Some(f) = sh.take_frame() {
            sh.give_back(f);
        }
        for f in tubecam::FIELDS.lock().unwrap().list.iter() {
            if !got.iter().any(|g| g.n == f.n) {
                got.push(f.clone());
            }
        }
        std::thread::sleep(Duration::from_millis(20));
    }
    *vcam::PLANE.lock().unwrap() = None;
    x.join();
    eprintln!("{} fields, {traced} rays traced; {:.0} s", got.len(), t0.elapsed().as_secs_f64());
    assert!(got.len() >= 3, "fields read: {}", got.len());
    assert!(traced > 0, "no rays traced through the picture in front of the lens");
    let f = got.last().unwrap();
    let n = (f.lines * f.samples) as usize;
    for k in 0..3 {
        let c = &f.current[k * n..(k + 1) * n];
        let mut read: Vec<f64> = c.iter().filter(|&&v| v > 0.0).map(|&v| v as f64).collect();
        read.sort_by(|a, b| a.total_cmp(b));
        let median = read.get(read.len() / 2).copied().unwrap_or(0.0);
        eprintln!("tube {k}: median {:.4} µA, black {:.4} µA", median * 1e6, f.dark[k] * 1e6);
        assert!(median > 3.0 * f.dark[k], "tube {k}: {median} against the black {}", f.dark[k]);
    }
}
