//! Performance log: on request (Status tab), ~10 s of timings are gathered
//! and written as a text file in the `logs` folder beside the program (`perf_log_<date>.txt`):
//! the machine (threads, free memory), the CPU budget (average / worst),
//! the patch and receiver times, every module's time (average / worst, share
//! of the patch), every Source (how it plays — RAM or ffmpeg —, time waiting
//! for pictures, framer renders and their time, rasterising time), the
//! TVs in their own windows, and the engine's internal sections.

use crate::patch::engine::SourceInfo;
use std::collections::BTreeMap;
use std::fmt::Write as _;
use std::time::Instant;

#[derive(Clone, Copy, Default)]
struct Acc {
    sum: f64,
    max: f64,
    n: u64,
}

impl Acc {
    fn add(&mut self, v: f64) {
        self.sum += v;
        self.max = self.max.max(v);
        self.n += 1;
    }
    fn avg(&self) -> f64 {
        self.sum / self.n.max(1) as f64
    }
}

/// One recording in progress.
pub struct PerfLog {
    start: Instant,
    secs: f64,
    frames: u64,
    period_ms: f64,
    gen: Acc,
    dec: Acc,
    load: Acc,
    nodes: BTreeMap<u32, Acc>,
    looped: BTreeMap<u32, bool>,
    screens: BTreeMap<u32, Acc>,
    titles: BTreeMap<u32, String>,
    src0: Vec<SourceInfo>,
    src1: Vec<SourceInfo>,
    prof0: Vec<(usize, &'static str, u64)>,
    system: String,
}

impl PerfLog {
    pub fn new(secs: f64) -> Self {
        crate::prof::ON.store(true, std::sync::atomic::Ordering::Relaxed);
        PerfLog {
            start: Instant::now(),
            secs,
            frames: 0,
            period_ms: 0.0,
            gen: Acc::default(),
            dec: Acc::default(),
            load: Acc::default(),
            nodes: BTreeMap::new(),
            looped: BTreeMap::new(),
            screens: BTreeMap::new(),
            titles: BTreeMap::new(),
            src0: Vec::new(),
            src1: Vec::new(),
            prof0: crate::prof::snapshot(),
            system: String::new(),
        }
    }

    /// One frame's numbers.
    #[allow(clippy::too_many_arguments)]
    pub fn add(&mut self, system: &str, period_ms: f32, gen_ms: f32, dec_ms: f32, load: f32, node_ms: &[(u32, f32, bool)], screen_ms: &[(u32, f32)], titles: &[(u32, String)], sources: &[SourceInfo]) {
        self.frames += 1;
        self.system = system.to_string();
        self.period_ms = period_ms as f64;
        self.gen.add(gen_ms as f64);
        self.dec.add(dec_ms as f64);
        self.load.add(load as f64);
        for &(id, ms, lp) in node_ms {
            self.nodes.entry(id).or_default().add(ms as f64);
            self.looped.insert(id, lp);
        }
        for &(id, ms) in screen_ms {
            self.screens.entry(id).or_default().add(ms as f64);
        }
        for (id, t) in titles {
            self.titles.insert(*id, t.clone());
        }
        if self.src0.is_empty() {
            self.src0 = sources.to_vec();
        }
        self.src1 = sources.to_vec();
    }

    pub fn done(&self) -> bool {
        self.start.elapsed().as_secs_f64() >= self.secs && self.frames > 0
    }

    /// Writes the report into the logs folder (`hiccup::log_dir`); returns its path (or the
    /// error).
    pub fn write(self) -> Result<String, String> {
        crate::prof::ON.store(false, std::sync::atomic::Ordering::Relaxed);
        let text = self.report();
        let dir = crate::hiccup::log_dir();
        let name = format!("perf_log_{}.txt", stamp());
        let path = dir.join(name);
        std::fs::write(&path, text).map_err(|e| format!("{}: {e}", path.display()))?;
        Ok(path.display().to_string())
    }

    fn report(&self) -> String {
        let mut o = String::new();
        let wall = self.start.elapsed().as_secs_f64();
        let f = self.frames.max(1) as f64;
        let _ = writeln!(o, "NTSC Synth performance log — {}", stamp());
        let _ = writeln!(o, "version: {}", option_env!("NTSC_SYNTH_VERSION").unwrap_or("dev build"));
        if let Ok(exe) = std::env::current_exe() {
            let modified = std::fs::metadata(&exe).and_then(|m| m.modified()).ok().and_then(|t| t.duration_since(std::time::UNIX_EPOCH).ok()).map(|d| d.as_secs()).unwrap_or(0);
            let _ = writeln!(o, "program: {} (modified {} s after 1970, UTC)", exe.display(), modified);
        }
        let cores = std::thread::available_parallelism().map(|n| n.get()).unwrap_or(0);
        let _ = writeln!(o, "machine: {cores} hardware threads, {} worker threads, free memory {}", rayon::current_num_threads(), crate::media::available_ram().map(|b| format!("{:.1} GB", b as f64 / 1e9)).unwrap_or_else(|| "?".into()));
        let _ = writeln!(o, "standard: {}, frame period {:.2} ms", self.system, self.period_ms);
        let _ = writeln!(o, "recorded: {} frames in {:.1} s ({:.2} frames/s; real time = {:.2})", self.frames, wall, self.frames as f64 / wall.max(1e-9), 1000.0 / self.period_ms.max(1e-9));
        let _ = writeln!(o);
        let _ = writeln!(o, "CPU budget (the slower of patch / receiver per frame ÷ frame period; they run at the same time): avg {:.0} %, worst {:.0} %", self.load.avg(), self.load.max);
        let _ = writeln!(o, "patch (all modules): avg {:.2} ms, worst {:.2} ms", self.gen.avg(), self.gen.max);
        let _ = writeln!(o, "receiver (main TV, display, audio): avg {:.2} ms, worst {:.2} ms", self.dec.avg(), self.dec.max);
        let _ = writeln!(o);
        let _ = writeln!(o, "Modules (avg ms / worst ms / share of the patch time):");
        let mut nodes: Vec<(&u32, &Acc)> = self.nodes.iter().collect();
        nodes.sort_by(|a, b| b.1.sum.total_cmp(&a.1.sum));
        for (id, a) in nodes {
            let t = self.titles.get(id).cloned().unwrap_or_else(|| "?".into());
            let lp = if self.looped.get(id).copied().unwrap_or(false) { " (feedback loop: the loop's time shared)" } else { "" };
            let _ = writeln!(o, "  #{id:<4} {t:<44} {:8.2} {:8.2} {:5.1} %{lp}", a.sum / f, a.max, 100.0 * a.sum / self.gen.sum.max(1e-9));
        }
        if !self.screens.is_empty() {
            let _ = writeln!(o);
            let _ = writeln!(o, "TVs in their own windows (decode, avg / worst ms):");
            for (id, a) in &self.screens {
                let _ = writeln!(o, "  #{id:<4} {:8.2} {:8.2}", a.avg(), a.max);
            }
        }
        if !self.src1.is_empty() {
            let _ = writeln!(o);
            let _ = writeln!(o, "Sources (per frame over the recording):");
            for s1 in &self.src1 {
                let s0 = self.src0.iter().find(|s| s.node == s1.node).unwrap_or(s1);
                let d = |a: f64, b: f64| (a - b) / f;
                let _ = writeln!(o, "  #{} {}", s1.node, s1.name);
                let _ = writeln!(o, "      plays: {}", s1.mode);
                let _ = writeln!(
                    o,
                    "      waiting for pictures {:.2} ms · pictures {:.2} · framer renders {:.2} ({:.2} ms) · rasterising {:.2} ms · late pictures {}",
                    d(s1.feed.wait_ms, s0.feed.wait_ms),
                    d(s1.feed.pictures as f64, s0.feed.pictures as f64),
                    d(s1.feed.renders as f64, s0.feed.renders as f64),
                    d(s1.feed.render_ms, s0.feed.render_ms),
                    d(s1.raster_ms, s0.raster_ms),
                    s1.late.saturating_sub(s0.late)
                );
                if let Some(e) = &s1.error {
                    let _ = writeln!(o, "      error: {e}");
                }
            }
        }
        // (P7) the RF field module's budget and GPU profile (only when an RF module ran)
        if crate::rf::budget::pool_cpu_ns().is_some() || crate::rf::budget::gov().gpu_total_ns() > 0 {
            let _ = writeln!(o);
            let _ = write!(o, "{}", crate::rf::budget::gov().report());
            // (P8) the newest RF job events (stages, backends, times, errors; rf_log.txt has 200)
            let ev = crate::rf::diag::tail(30);
            if !ev.is_empty() {
                let _ = writeln!(o, "RF job events (newest last):");
                for l in ev {
                    let _ = writeln!(o, "  {l}");
                }
            }
        }
        let p1 = crate::prof::snapshot();
        let secs: Vec<String> = p1
            .iter()
            .filter_map(|&(i, name, v)| {
                let v0 = self.prof0.iter().find(|p| p.0 == i).map_or(0, |p| p.2);
                let ms = (v.saturating_sub(v0)) as f64 * 1e-6 / f;
                (ms >= 0.01).then(|| format!("  {i:>2} {name:<26} {ms:8.3} ms"))
            })
            .collect();
        if !secs.is_empty() {
            let _ = writeln!(o);
            let _ = writeln!(o, "Engine sections (ms per frame):");
            for l in secs {
                let _ = writeln!(o, "{l}");
            }
        }
        // hiccup recorder: the worst cases over the log's own window
        if crate::hiccup::on() {
            let _ = writeln!(o);
            let _ = writeln!(o, "{}", crate::hiccup::summary_line(crate::hiccup::global(), wall));
        }
        o
    }
}

/// Date-time stamp for the file name and the header (UTC: no time-zone
/// crate).
pub(crate) fn stamp() -> String {
    let t = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map(|d| d.as_secs()).unwrap_or(0);
    let (days, rem) = (t / 86_400, t % 86_400);
    // civil date from days since 1970-01-01 (Howard Hinnant's algorithm)
    let z = days as i64 + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z - era * 146_097;
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let y = yoe + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = doy - (153 * mp + 2) / 5 + 1;
    let m = if mp < 10 { mp + 3 } else { mp - 9 };
    let y = if m <= 2 { y + 1 } else { y };
    format!("{y:04}-{m:02}-{d:02}_{:02}-{:02}-{:02}UTC", rem / 3600, rem / 60 % 60, rem % 60)
}
