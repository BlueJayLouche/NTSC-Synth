//! Headless test harness: runs a patch and the receiver.
//!
//! simtest [--sys NTSC-M|PAL-B/G|...] [--frames N] [--patch preset.json]
//!         [--enable MODULE]... [--set MODULE.KEY=VALUE]... [--enc KEY=VALUE]...
//!         [--dec KEY=VALUE]... [--file video.mp4] [--status-every N]
//!         [--at FRAME MODULE.KEY=VALUE]... [--out out.ppm] [--wave wave.csv]
//!         [--wave-lines 1,4,40] [--audio-out a.raw] [--list] [--live SECONDS]
//!         [--screen]
//!
//! Without `--patch` the patch is linear: Source → picture devices (camera,
//! telecine) → Encoder → devices (in `--enable` order) → TV. `--set` targets
//! the first node of that module type (`src` = source, `enc` = encoder);
//! `--dec` sets receiver parameters.
//! `--sys` takes a label or a short form ("PAL-N", "pal-bg", "ntsc4");
//! with `--patch` it overrides the preset's system (as switching the
//! system after loading it in the app), otherwise the preset's is used.
//! Prints per-module timing, receiver status and PSNR vs the Source's test
//! pattern (still patterns only, not with a file) of the picture written
//! to `--out` (with `--screen` the screen's).
//! `--out` writes the receiver's decoded frame (`dec.frame`); with
//! `--screen` the main screen's picture instead, as the app's window shows
//! it (rows not redrawn fade with `persist_ms`, gradual field pairing,
//! frames woven as with Weave deinterlace).
//! `--audio-out` writes the audio riding at the TV input as interleaved
//! stereo f32le, 48 kHz (and takes the TV's sound as received, as the app's
//! Audio / record choice: the cable plant makes its sound only then). `--list` prints every module with its parameters.
//! Env: `PROF=1` section profile (`prof`: VCR, encoder, receiver…);
//! `DUMP=file` raw TV composite per frame; `SRC=file.mp4` (as `--file`);
//! with `--live`: `SEEK=<s>@<after s>`, `DEINT=0|1|2` (interlace display),
//! `DISPRAW=dir` (every displayed field as a PPM); `SPEC=0` runs 1-sample
//! feedback loops in sequence (not in parallel pieces; the same samples).

/// mimalloc keeps freed blocks for reuse: the per-frame buffers (several
/// MB each) then don't go back to the OS and come back as fresh zeroed
/// pages every frame (page faults; with the system heap on Windows every
/// large block is a VirtualAlloc / VirtualFree).
#[global_allocator]
static GLOBAL: mimalloc::MiMalloc = mimalloc::MiMalloc;

use ntsc_core::patch::{modules, Patch};
use ntsc_core::pipeline::{Controls, Sim};
use ntsc_core::stage::ParamKind;
use ntsc_core::standard::{Scan, Standard, System};
use std::io::Write;

fn first_of(p: &mut Patch, kind: &str) -> Option<u32> {
    let kind = match kind {
        "src" => "source",
        "enc" => "encoder",
        k => k,
    };
    p.nodes.iter().find(|n| n.kind == kind).map(|n| n.id)
}

fn set_param(ctl: &mut Controls, tgt: &str, key: &str, v: f32) {
    if tgt == "dec" {
        // (the main TV's receiver settings; `dec` without a TV)
        ctl.dec.set(key, v);
        if let Some(&id) = ctl.patch.tv_ids().first() {
            ctl.patch.node_mut(id).unwrap().params.set(key, v);
        }
        return;
    }
    let id = first_of(&mut ctl.patch, tgt).unwrap_or_else(|| panic!("no module {tgt} in the patch"));
    ctl.patch.node_mut(id).unwrap().params.set(key, v);
}

/// CPU time of this process so far (user + system, s; Linux: /proc/self/stat, 100 ticks/s).
fn cpu_s() -> Option<f64> {
    let st = std::fs::read_to_string("/proc/self/stat").ok()?;
    let rest = &st[st.rfind(')')? + 2..];
    let f: Vec<&str> = rest.split_whitespace().collect();
    // (fields 14 / 15 of stat: utime, stime; `rest` starts at field 3)
    Some((f.get(11)?.parse::<f64>().ok()? + f.get(12)?.parse::<f64>().ok()?) / 100.0)
}

fn main() {
    // RF modules trace synchronously here: a scene's channel is in place at the frame it was
    // set (reproducible runs; the app never waits for its worker)
    ntsc_core::rf::worker::set_synchronous(true);
    let args: Vec<String> = std::env::args().skip(1).collect();
    let mut ctl = Controls::new();
    let mut frames = 30usize;
    let mut out = String::from("out.ppm");
    let mut wave: Option<String> = None;
    let mut wave_lines: Vec<usize> = vec![1, 4, 40];
    let mut audio_out: Option<String> = None;
    let mut list = false;
    let mut patch_file: Option<String> = None;
    let mut file: Option<String> = None;
    let mut live: Option<f64> = None;
    let mut i = 0;
    let mut sets: Vec<(String, String, f32)> = Vec::new();
    let mut enables: Vec<String> = Vec::new();
    let mut ats: Vec<(usize, String, String, f32)> = Vec::new();
    let mut status_every = 0usize;
    let mut sys_arg: Option<System> = None;
    let mut screen = false;
    while i < args.len() {
        let a = args[i].as_str();
        let v = args.get(i + 1).cloned().unwrap_or_default();
        match a {
            "--sys" => {
                let s = System::parse(&v).unwrap_or_else(|e| {
                    eprintln!("{e}");
                    std::process::exit(2)
                });
                ctl.system = s;
                sys_arg = Some(s);
                i += 1;
            }
            "--screen" => screen = true,
            "--frames" => {
                frames = v.parse().unwrap();
                i += 1;
            }
            "--enable" => {
                enables.push(v);
                i += 1;
            }
            "--set" | "--enc" | "--dec" => {
                let (k, val) = v.split_once('=').expect("KEY=VALUE");
                let (tgt, key) = if a == "--set" { k.split_once('.').map(|(t, k)| (t.to_string(), k)).unwrap() } else { (a[2..].to_string(), k) };
                sets.push((tgt, key.to_string(), val.parse().unwrap()));
                i += 1;
            }
            "--status-every" => {
                status_every = v.parse().unwrap();
                i += 1;
            }
            "--at" => {
                let kv = args.get(i + 2).cloned().unwrap_or_default();
                let (k, val) = kv.split_once('=').expect("MODULE.KEY=VALUE");
                let (id, key) = k.split_once('.').expect("MODULE.KEY");
                ats.push((v.parse().unwrap(), id.to_string(), key.to_string(), val.parse().unwrap()));
                i += 2;
            }
            "--out" => {
                out = v;
                i += 1;
            }
            "--wave" => {
                wave = Some(v);
                i += 1;
            }
            "--wave-lines" => {
                wave_lines = v.split(',').map(|x| x.parse().unwrap()).collect();
                i += 1;
            }
            "--audio-out" => {
                audio_out = Some(v);
                i += 1;
            }
            "--patch" => {
                patch_file = Some(v);
                i += 1;
            }
            "--file" => {
                file = Some(v);
                i += 1;
            }
            "--list" => list = true,
            "--live" => {
                live = Some(v.parse().unwrap());
                i += 1;
            }
            _ => panic!("unknown arg {a}"),
        }
        i += 1;
    }
    let std = Standard::new(ctl.system);
    if std::env::var_os("BENCHFIR").is_some() {
        // dev: FIR kernel speed (41 taps, one composite line)
        use std::time::Instant;
        let h: Vec<f32> = (0..41).map(|i| (i as f32 * 0.1).sin()).collect();
        let n = 860;
        let x: Vec<f32> = (0..n + 40).map(|i| (i as f32 * 0.37).cos()).collect();
        let x2: Vec<f32> = x.iter().map(|v| v * 0.5).collect();
        let (mut o, mut o2) = (vec![0.0f32; n], vec![0.0f32; n]);
        for name in ["fir", "fir_ref", "fir2"] {
            let t = Instant::now();
            for _ in 0..4000 {
                match name {
                    "fir" => ntsc_core::dsp::fir(&x, &h, &mut o),
                    "fir_ref" => ntsc_core::dsp::fir_ref(&x, &h, &mut o),
                    _ => ntsc_core::dsp::fir2(&x, &x2, &h, &mut o, &mut o2),
                }
                std::hint::black_box(&o);
            }
            let el = t.elapsed().as_secs_f64();
            let macs = 4000.0 * 41.0 * n as f64 * if name == "fir2" { 2.0 } else { 1.0 };
            println!("{name}: {:.3} ns/MAC ({:.1} us per call)", el * 1e9 / macs, el * 1e6 / 4000.0);
        }
        let a: Vec<f32> = (0..860).map(|i| (i as f32 * 0.37).cos()).collect();
        let p: Vec<f64> = (0..720).map(|k| 3.7 + k as f64 * 1.0606).collect();
        let mut o = vec![0.0f32; 720];
        let t = Instant::now();
        for _ in 0..4000 {
            ntsc_core::dsp::lerp_many(&a, &p, &mut o);
            std::hint::black_box(&o);
        }
        println!("lerp_many: {:.2} ns/px", t.elapsed().as_secs_f64() * 1e9 / (4000.0 * 720.0));
        let t = Instant::now();
        for _ in 0..4000 {
            for (o, &q) in o.iter_mut().zip(&p) {
                *o = ntsc_core::dsp::lerp_at(&a, q);
            }
            std::hint::black_box(&o);
        }
        println!("lerp_at: {:.2} ns/px", t.elapsed().as_secs_f64() * 1e9 / (4000.0 * 720.0));
        let t = Instant::now();
        for _ in 0..4000 {
            ntsc_core::dsp::interp_many(&a, &p, &mut o);
            std::hint::black_box(&o);
        }
        println!("interp_many: {:.2} ns/px", t.elapsed().as_secs_f64() * 1e9 / (4000.0 * 720.0));
        let t = Instant::now();
        let sc = ntsc_core::dsp::sinc();
        for _ in 0..4000 {
            sc.line(&a, 3.7, 1.0606, &mut o);
            std::hint::black_box(&o);
        }
        println!("sinc line: {:.2} ns/px", t.elapsed().as_secs_f64() * 1e9 / (4000.0 * 720.0));
        // the Source's rasterisation of a picture (one PAL frame, 3 planes)
        let pstd = Standard::new(System::parse("PAL-B/G").unwrap());
        let r = ntsc_core::patch::raster::Raster::new(&pstd);
        let img = ntsc_core::pattern::test_image(17, pstd.width, pstd.height, false, 0.0);
        let mut planes: [Vec<f32>; 3] = Default::default();
        let t = Instant::now();
        for _ in 0..20 {
            r.rasterize(false, [&img, &img], &mut planes);
            std::hint::black_box(&planes);
        }
        println!("rasterize PAL frame: {:.2} ms", t.elapsed().as_secs_f64() * 1e3 / 20.0);
        return;
    }
    if list {
        for (id, name, cat) in modules::list() {
            let m = modules::make(id, &std).unwrap();
            let d = m.desc();
            // (band ports marked: "band [band]")
            let ks = |ps: &[ntsc_core::patch::Port]| ps.iter().map(|p| if p.kind == ntsc_core::patch::PortKind::Band { format!("{} [band]", p.key) } else { p.key.to_string() }).collect::<Vec<_>>();
            println!("{id}  ({name}) [{}]  in: {:?}  out: {:?}", cat.label(), ks(&d.ins), ks(&d.outs));
            for p in &m.params().0 {
                let k = match &p.kind {
                    ParamKind::Float { min, max, unit, .. } => format!("{min}..{max} {unit}"),
                    ParamKind::Int { min, max } => format!("int {min}..{max}"),
                    ParamKind::Bool => "bool".into(),
                    ParamKind::Choice(o) => format!("{o:?}"),
                };
                println!("    {} = {}   [{}] {}", p.key, p.default, k, p.label);
            }
        }
        return;
    }
    // ---- the patch
    if let Some(pf) = &patch_file {
        let text = std::fs::read_to_string(pf).expect("read patch");
        let mut disp = ntsc_core::stage::ParamSet::default();
        for w in ntsc_core::preset::apply_json(&mut ctl, &mut disp, &text).expect("parse patch") {
            println!("  warning: {w}");
        }
        // an explicit --sys wins over the preset's "system" (the patch's
        // modules follow it as when the system is switched in the app)
        if let Some(s) = sys_arg.filter(|&s| s != ctl.system) {
            println!("  (--sys {} overrides the preset's system {})", s.label(), ctl.system.label());
            ctl.system = s;
        }
    } else {
        let pics: Vec<&str> = enables.iter().map(|s| s.as_str()).filter(|k| ["camera", "telecine"].contains(k)).collect();
        let devs: Vec<&str> = enables.iter().map(|s| s.as_str()).filter(|k| !["camera", "telecine"].contains(k)).collect();
        ctl.patch = ntsc_core::patch::linear(&std, &pics, &devs).0;
    }
    if let Some(f) = file.clone().or_else(|| std::env::var("SRC").ok()) {
        if let Some(id) = first_of(&mut ctl.patch, "source") {
            ctl.patch.node_mut(id).unwrap().data = f;
        }
    }
    for (t, k, v) in &sets {
        set_param(&mut ctl, t, k, *v);
    }
    // (v0.8.115) `--audio-out` takes the TV's sound as received: devices that make their sound
    // only when something takes it (the cable plant) make it
    if audio_out.is_some() {
        ctl.audio_src = 1;
    }
    // linear patch with the encoder straight into the TV: the encoder's
    // outputs for the TV's selected input (`--dec input=1|2|3`) are cabled
    // to its matching jacks too (the receiver never falls back to
    // composite; after a device only composite arrives, as in the app)
    if patch_file.is_none() && enables.iter().all(|k| ["camera", "telecine"].contains(&k.as_str())) {
        let enc = first_of(&mut ctl.patch, "encoder");
        let tv = ctl.patch.tv_ids().first().copied();
        if let (Some(enc), Some(tv)) = (enc, tv) {
            let ports: &[u16] = match ctl.patch.node(tv).map_or(0, |n| n.params.idx("input")) {
                1 => &[1, 2],
                2 => &[3, 4, 5],
                3 => &[6, 7, 8],
                _ => &[],
            };
            for &k in ports {
                ctl.patch.connect((enc, k), (tv, ntsc_core::patch::Jack::In(k)));
            }
        }
    }
    // (the preset may have set the system)
    let std = Standard::new(ctl.system);

    if let Some(secs) = live {
        // the real-time two-thread pipeline for N seconds
        // CAPRATE=i[,blend]: capture card rate (pipeline::CAPTURE_RATES)
        if let Ok(c) = std::env::var("CAPRATE") {
            let mut it = c.split(',');
            ctl.cap_rate = it.next().unwrap().parse().unwrap();
            ctl.cap_blend = it.next().is_some();
        }
        // DEINT=0|1|2: the Display tab's interlace display (default 2)
        if let Some(d) = std::env::var("DEINT").ok().and_then(|v| v.parse().ok()) {
            ctl.deint = d;
        }
        let sh = ntsc_core::pipeline::Shared::new();
        // (the picture is written out below)
        sh.want_frame.store(true, std::sync::atomic::Ordering::Relaxed);
        *sh.controls.lock().unwrap() = ctl.clone();
        if let Ok(sk) = std::env::var("SEEK") {
            let (t, at) = sk.split_once('@').unwrap();
            let (t, at): (f64, f64) = (t.parse().unwrap(), at.parse().unwrap());
            let shs = sh.clone();
            let src = first_of(&mut ctl.patch, "source").unwrap();
            std::thread::spawn(move || {
                std::thread::sleep(std::time::Duration::from_secs_f64(at));
                shs.seeks.lock().unwrap().push((src, t));
            });
        }
        // (v0.8.123) SWITCH=secs:SYS[,secs:SYS…]: the app's Start standard changed mid-run, as
        // the top bar's selector does (a new simulation on the patch thread)
        if let Ok(sw) = std::env::var("SWITCH") {
            let shs = sh.clone();
            let plan: Vec<(f64, String)> = sw.split(',').map(|x| x.split_once(':').unwrap()).map(|(t, s)| (t.parse().unwrap(), s.to_string())).collect();
            std::thread::spawn(move || {
                let t0 = std::time::Instant::now();
                for (t, sys) in plan {
                    while t0.elapsed().as_secs_f64() < t {
                        std::thread::sleep(std::time::Duration::from_millis(20));
                    }
                    let to = ntsc_core::standard::System::ALL.iter().copied().find(|s| format!("{s:?}") == sys).expect("SWITCH: a System name");
                    eprintln!("switch: {sys}");
                    shs.controls.lock().unwrap().system = to;
                }
            });
        }
        if let Ok(p) = std::env::var("RECORD") {
            // RECQ / RECKBPS / RECHEVC=1 / RECSIZE / REC444=1 / RECAKBPS: settings
            let env = |k: &str| std::env::var(k).ok().and_then(|v| v.parse::<u32>().ok());
            let mut set = ntsc_core::record::RecSettings { enc: ntsc_core::record::Encoder::X264, ..Default::default() };
            if let Some(q) = env("RECQ") {
                set.quality = q;
            }
            if let Some(k) = env("RECKBPS") {
                set.by_quality = false;
                set.kbps = k;
            }
            set.hevc = env("RECHEVC") == Some(1);
            set.size = env("RECSIZE").unwrap_or(0) as usize;
            set.chroma444 = env("REC444") == Some(1);
            set.audio_kbps = env("RECAKBPS").unwrap_or(192);
            *sh.record.lock().unwrap() = Some(ntsc_core::pipeline::RecordCmd::Start(p.into(), set));
        }
        let h = ntsc_core::pipeline::spawn(sh.clone(), Box::new(|| {}));
        // stand-in display: consume fields at the field rate
        let shc = sh.clone();
        let fr = std.field_rate;
        // (--screen: the last field the stand-in display took, as shown)
        let shown: std::sync::Arc<std::sync::Mutex<Vec<u8>>> = Default::default();
        let shown2 = shown.clone();
        std::thread::spawn(move || {
            let t0 = std::time::Instant::now();
            let mut n = 0u64;
            let mut late = 0u64;
            let mut scr_n: std::collections::HashMap<u32, usize> = Default::default();
            while shc.running.load(std::sync::atomic::Ordering::Relaxed) {
                n += 1;
                let due = t0 + std::time::Duration::from_secs_f64(n as f64 / fr + 0.1);
                while std::time::Instant::now() < due {
                    std::thread::sleep(std::time::Duration::from_micros(200));
                }
                let mut q = shc.display.q.lock().unwrap();
                match q.pop_front() {
                    None if n > 6 => late += 1,
                    // DISPDUMP=file: one line per displayed field (hash, parity)
                    Some(f) => {
                        if screen {
                            shown2.lock().unwrap().clone_from(&f.rgba);
                        }
                        // DISPRAW=dir: every displayed field as dir/NNNNN.ppm (RGB)
                        if let Ok(dir) = std::env::var("DISPRAW") {
                            let mut b = format!("P6\n{} {}\n255\n", f.width, f.height).into_bytes();
                            b.extend(f.rgba.chunks_exact(4).flat_map(|p| [p[0], p[1], p[2]]));
                            let _ = std::fs::write(format!("{dir}/{n:05}.ppm"), b);
                        }
                        if let Ok(path) = std::env::var("DISPDUMP") {
                            use std::hash::{Hash, Hasher};
                            let mut h = std::collections::hash_map::DefaultHasher::new();
                            f.rgba.hash(&mut h);
                            if let Ok(mut fh) = std::fs::OpenOptions::new().create(true).append(true).open(&path) {
                                let _ = writeln!(fh, "{:016x} {}", h.finish(), f.row_parity);
                            }
                        }
                    }
                    _ => {}
                }
                shc.display.cv.notify_all();
                drop(q);
                // the TV windows: one field each per display field, counted
                let mut scr: Vec<(u32, usize, usize)> = Vec::new();
                for (id, sc) in shc.screens.lock().unwrap().iter() {
                    let mut q = sc.display.q.lock().unwrap();
                    let got = q.pop_front().is_some() as usize;
                    let e = scr_n.entry(*id).or_insert(0);
                    *e += got;
                    scr.push((*id, *e, q.len()));
                }
                if n.is_multiple_of(fr as u64 * 2) {
                    println!("display: {n} fields, late {late}; TV windows (id, fields, queue) {scr:?}");
                }
            }
        });
        std::thread::sleep(std::time::Duration::from_secs_f64(secs));
        {
            let o = sh.output.lock().unwrap();
            let shown = shown.lock().unwrap();
            let pic = if screen && shown.len() == o.width * o.height * 4 { &*shown } else { &o.frame };
            if !pic.is_empty() {
                let mut f = std::fs::File::create(&out).unwrap();
                write!(f, "P6\n{} {}\n255\n", o.width, o.height).unwrap();
                let rgb: Vec<u8> = pic.chunks(4).flat_map(|p| [p[0], p[1], p[2]]).collect();
                f.write_all(&rgb).unwrap();
            }
            println!(
                "live: fps {:.2} seq {} chain {:.2} dec {:.2} (TV windows {:?}) load {:.0}% late {} sources {:?} status {:?}",
                o.stats.fps, o.seq, o.stats.chain_ms, o.stats.decode_ms, o.stats.screen_ms, o.stats.load_avg, o.stats.late_frames, o.stats.sources, o.stats.status
            );
        }
        sh.running.store(false, std::sync::atomic::Ordering::Relaxed);
        h.join().unwrap();
        return;
    }

    let mut sim = Sim::new(ctl.system);
    sim.want_screen = screen;
    // (v0.8.123) SPEC=0: 1-sample loops in sequence (the parallel run must
    // give the same samples)
    sim.engine.speculate = std::env::var("SPEC").map_or(true, |v| v != "0");
    let (w, h) = (std.width, std.height);
    // PSNR reference: the Source's own still test pattern (none for a file
    // or a moving pattern), 8-bit R'G'B' as the receiver's frame
    let src_node = ctl.patch.nodes.iter().find(|n| n.kind == "source");
    let pat = src_node.filter(|n| n.data.is_empty()).map(|n| n.params.idx("pattern")).filter(|&k| !ntsc_core::pattern::moving(k));
    let img: Option<Vec<u8>> = pat.map(|k| {
        let fi = ntsc_core::pattern::test_image(k, w, h, std.scan == Scan::L525, 0.0);
        fi.rgb.iter().map(|&v| (v.clamp(0.0, 1.0) * 255.0).round() as u8).collect()
    });
    let mut td = 0.0;
    let mut node_t: Vec<(String, f32)> = Vec::new();
    let mut outs = 0;
    let mut audio_all: Vec<f32> = Vec::new();
    let warm = 5.min(frames - 1);
    let mut vhash: u64 = 0xcbf29ce484222325;
    let prof = std::env::var_os("PROF").is_some();
    let mut dump = std::env::var("DUMP").ok().map(|p| std::fs::File::create(p).unwrap());
    let t_all = std::time::Instant::now();
    let mut cpu0: Option<(f64, std::time::Instant)> = None;
    for f in 0..frames {
        if f == warm {
            cpu0 = cpu_s().map(|c| (c, std::time::Instant::now()));
        }
        for (af, id, k, v) in &ats {
            if *af == f {
                set_param(&mut ctl, id, k, *v);
            }
        }
        ntsc_core::prof::ON.store(prof && f >= warm, std::sync::atomic::Ordering::Relaxed);
        let st = sim.run_patch(&ctl);
        let blk = sim.block();
        for v in blk.video.iter().chain(blk.audio.iter()) {
            vhash = (vhash ^ v.to_bits() as u64).wrapping_mul(0x100000001b3);
        }
        if let Some(df) = dump.as_mut() {
            df.write_all(&blk.video.iter().flat_map(|v| v.to_le_bytes()).collect::<Vec<u8>>()).unwrap();
        }
        // PROGAUDIO=1: the programme audio (speakers / recorder) instead of
        // the audio riding with the TV's input
        // TVAUDIO=1: what the TV's Audio input gives the speakers
        let tva = sim.engine.tv_audio_in.clone().unwrap_or_default();
        let (al, ar) = if std::env::var_os("TVAUDIO").is_some() {
            (&tva.0, &tva.1)
        } else if std::env::var_os("PROGAUDIO").is_some() {
            (&sim.engine.audio.0, &sim.engine.audio.1)
        } else {
            (&blk.audio, &blk.audio_r)
        };
        let ar = if ar.len() == al.len() { ar } else { al };
        for (l, r) in al.iter().zip(ar.iter()) {
            audio_all.push(*l);
            audio_all.push(*r);
        }
        let t = std::time::Instant::now();
        if sim.decode(&sim.main_rx(&ctl)) {
            outs += 1;
        }
        let d = t.elapsed().as_secs_f32() * 1e3;
        if status_every > 0 && f % status_every == 0 {
            let s = &sim.dec.status;
            println!(
                "  f{f}: h_lock {:.3} v_locked {} burst {:.3} color {} {}",
                s.h_lock_ratio,
                s.v_locked,
                s.burst_amp,
                s.color_on,
                s.vbi.summary().unwrap_or_default()
            );
        }
        if f >= warm {
            td += d;
            for (id, ms) in st {
                match node_t.iter_mut().find(|x| x.0 == id) {
                    Some(x) => x.1 += ms,
                    None => node_t.push((id, ms)),
                }
            }
        }
    }
    let n = (frames - warm) as f32;
    let total = node_t.iter().map(|x| x.1).sum::<f32>() / n;
    println!(
        "{} | {} frames, {} completed | patch {:.2} ms | decode {:.2} ms | wall {:.1} ms/frame",
        std.name,
        frames,
        outs,
        total,
        td / n,
        t_all.elapsed().as_secs_f32() * 1e3 / frames as f32
    );
    for (id, ms) in &node_t {
        println!("  stage {id}: {:.2} ms/frame", ms / n);
    }
    // the machine's share this patch needs at real time (CPU s per s of signal / threads)
    if let (Some((c0, t0)), Some(c1)) = (cpu0, cpu_s()) {
        let sig = (frames - warm) as f64 / std.frame_rate;
        let th = std::thread::available_parallelism().map_or(1, |n| n.get());
        println!("  cpu {:.2} s for {:.2} s of signal ({:.2} s wall): {:.0} % of the machine ({th} threads) at real time", c1 - c0, sig, t0.elapsed().as_secs_f64(), (c1 - c0) / sig / th as f64 * 100.0);
    }
    println!("  chain hash {vhash:016x}");
    if sim.engine.spec_pieces.1 > 0 {
        println!("  1-sample loops in parallel: {} of {} pieces caught up", sim.engine.spec_pieces.0, sim.engine.spec_pieces.1);
    }
    if std::env::var_os("NODESYS").is_some() {
        println!("  node standards {:?}", sim.engine.node_sys);
    }
    if prof {
        ntsc_core::prof::report(frames - warm);
    }
    println!("  status {:?}", sim.dec.status);
    if let Some(v) = sim.dec.status.vbi.summary() {
        println!("  {v}");
    }
    let cc = sim.dec.cc_text();
    if !cc.is_empty() {
        println!("  CC: {cc:?}");
    }
    // the picture written to `--out` (the screen with `--screen`), and the
    // PSNR of that same picture
    let (w, h) = (sim.tv_std.width, sim.tv_std.height);
    let pic = if screen && sim.screen.len() == w * h * 4 { &sim.screen } else { &sim.dec.frame };
    if let Some(img) = img.as_ref().filter(|_| sim.tv_std.system == std.system && pic.len() >= w * h * 4) {
        let mut se = 0.0f64;
        let mut cnt = 0usize;
        for y in 4..h - 4 {
            for x in 24..w - 24 {
                for c in 0..3 {
                    let a = img[(y * w + x) * 3 + c] as f64;
                    let b = pic[(y * w + x) * 4 + c] as f64;
                    se += (a - b) * (a - b);
                    cnt += 1;
                }
            }
        }
        println!("  PSNR vs source: {:.2} dB", 10.0 * (255.0f64 * 255.0 / (se / cnt as f64)).log10());
    }
    let mut f = std::fs::File::create(&out).unwrap();
    write!(f, "P6\n{w} {h}\n255\n").unwrap();
    let rgb: Vec<u8> = pic.chunks(4).flat_map(|p| [p[0], p[1], p[2]]).collect();
    f.write_all(&rgb).unwrap();
    if let Some(wp) = wave {
        let mut f = std::fs::File::create(wp).unwrap();
        for l in &wave_lines {
            let spl = sim.tv_std.spl;
            let s = &sim.block().video[(l - 1) * spl..*l * spl];
            writeln!(f, "{}", s.iter().map(|v| format!("{v:.4}")).collect::<Vec<_>>().join(",")).unwrap();
        }
    }
    if let Some(ap) = audio_out {
        let bytes: Vec<u8> = audio_all.iter().flat_map(|v| v.to_le_bytes()).collect();
        std::fs::write(ap, bytes).unwrap();
    }
}
