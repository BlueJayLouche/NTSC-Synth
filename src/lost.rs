//! (v0.8.126) Lost and repeated pictures: every place a picture of the programme can be dropped
//! or shown twice on its way from the source to the screen counts it here, and each event goes
//! to a log in the `logs` folder beside the program (`frame_log.txt`). Owner: "I noticed dropped video frames or
//! skipped frames sometimes on the output while testing with a 60fps clock hand. I want a debug
//! value that shows the number of such skipped frames and I want it recorded to a log. This
//! software needs to be frame perfect, not a single frame can be lost."
//!
//! A picture here is what a place passes on: a field on the screen, the receiver's queues and the
//! CRTX tube; a source picture at the Source (one a field or one a frame, as its timing sends
//! them); a frame in the recorder.

use std::io::Write;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::Mutex;
use std::time::{Duration, Instant};

/// Where a picture was lost (or shown twice), in the order of the chain.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Place {
    /// The Source's rate conversion: a file whose frame rate is not the signal's (nor its
    /// 1000/1001 or 24/25 neighbour, which play every frame, slowed or sped up) loses pictures
    /// or repeats them as the rates beat.
    SourceRate = 0,
    /// The Source's decoder (ffmpeg) was late: the picture was repeated, and skipped once it came
    /// (to stay with the sound).
    SourceLate = 1,
    /// The receiver's display pacing (two pictures a frame of signal): a field period with no
    /// picture made (the last repeated), or more made than there are field periods (the oldest
    /// dropped) — its safety net, not used while the receiver keeps time.
    Pacing = 2,
    /// The capture card at a rate other than the signal's (Display → Capture rate), by drop /
    /// repeat: the rates beat (a blend loses none as such).
    Capture = 3,
    /// The receiver gave up waiting for a stalled window (or the speakers would have run dry):
    /// the window's oldest field dropped.
    Receiver = 4,
    /// The same for the CRTX tube's drive (the tube stalled).
    Drive = 5,
    /// The screen: a field taken from the queue but never shown (more than one due at a refresh
    /// after the window stalled, with no refresh to spare), or one due and not there (repeated).
    Screen = 6,
    /// The CRTX tube: fields it jumped over undrawn (a tube frame later than two fields: the
    /// stream keeps real time), or the picture held for want of drive (repeated).
    Tube = 7,
    /// The recorder: a frame not taken by the encoder in time (made up by repeating the one
    /// before).
    Recorder = 8,
}

pub const PLACES: usize = 9;

/// The places' names, as the Status tab and the log write them.
pub const NAMES: [&str; PLACES] = [
    "source: rate conversion",
    "source: decoder late",
    "receiver: pacing",
    "capture card: rate conversion",
    "receiver: window stalled",
    "receiver: CRTX tube stalled",
    "screen",
    "CRTX tube",
    "recorder",
];

static LOST: [AtomicU64; PLACES] = [const { AtomicU64::new(0) }; PLACES];
static REPEATED: [AtomicU64; PLACES] = [const { AtomicU64::new(0) }; PLACES];
/// (v0.8.157) The log's lines go to a writer thread (`start`): the UI, receiver and patch
/// threads that count an event no longer wait for the file (an unbuffered write, under this
/// lock). Sent under the lock, in the order they were written before.
static LOG: Mutex<Option<std::sync::mpsc::Sender<String>>> = Mutex::new(None);

/// An episode of the same event at the same place (lost or repeated): its first event goes to
/// the log at once, the ones after it — each within `EPISODE_GAP` of the last — into one line
/// when the episode ends, or every `EPISODE_LINE` while it lasts (a 30 fps file into 25
/// pictures a second loses one every 200 ms: a line each would bury the rest).
struct Episode {
    from: Instant,
    last: Instant,
    /// pictures and events after the first, not yet written
    more: u64,
    events: u64,
}

const EPISODE_GAP: Duration = Duration::from_secs(1);
const EPISODE_LINE: Duration = Duration::from_secs(10);
static EPISODES: Mutex<[Option<Episode>; 2 * PLACES]> = Mutex::new([const { None }; 2 * PLACES]);

/// `n` pictures lost at `place`; `what` says how (written to the log with the time).
pub fn lost(place: Place, n: u64, what: &str) {
    if n == 0 {
        return;
    }
    LOST[place as usize].fetch_add(n, Ordering::Relaxed);
    event(place, false, n, what);
}

/// `n` pictures shown twice (a repeat in place of a missing one) at `place`.
pub fn repeated(place: Place, n: u64, what: &str) {
    if n == 0 {
        return;
    }
    REPEATED[place as usize].fetch_add(n, Ordering::Relaxed);
    event(place, true, n, what);
}

fn kind(repeat: bool) -> &'static str {
    if repeat {
        "repeated"
    } else {
        "lost"
    }
}

fn event(place: Place, repeat: bool, n: u64, what: &str) {
    let now = Instant::now();
    let mut eps = EPISODES.lock().unwrap_or_else(|e| e.into_inner());
    close(&mut eps, now);
    match &mut eps[2 * place as usize + repeat as usize] {
        Some(e) => {
            e.more += n;
            e.events += 1;
            e.last = now;
        }
        slot => {
            *slot = Some(Episode { from: now, last: now, more: 0, events: 0 });
            drop(eps);
            log(place, kind(repeat), n, what);
        }
    }
}

/// Writes the episodes that have ended (none for `EPISODE_GAP`), and the ones running for
/// `EPISODE_LINE` so far.
fn close(eps: &mut [Option<Episode>; 2 * PLACES], now: Instant) {
    for (i, slot) in eps.iter_mut().enumerate() {
        let Some(e) = slot else { continue };
        let ended = now.duration_since(e.last) > EPISODE_GAP;
        if e.more > 0 && (ended || now.duration_since(e.from) >= EPISODE_LINE) {
            let s = format!("… then {} more {} at the {} ({} times in {:.1} s)", e.more, kind(i % 2 == 1), NAMES[i / 2], e.events, e.last.duration_since(e.from).as_secs_f64());
            (e.more, e.events, e.from) = (0, 0, now);
            line(&s);
        }
        if ended {
            *slot = None;
        }
    }
}

/// Writes the episodes that have ended: called every UI frame (cheap).
pub fn tick() {
    close(&mut EPISODES.lock().unwrap_or_else(|e| e.into_inner()), Instant::now());
}

/// Totals by place: (lost, repeated).
pub fn counts() -> [(u64, u64); PLACES] {
    std::array::from_fn(|i| (LOST[i].load(Ordering::Relaxed), REPEATED[i].load(Ordering::Relaxed)))
}

/// All places: (lost, repeated).
pub fn totals() -> (u64, u64) {
    counts().iter().fold((0, 0), |a, c| (a.0 + c.0, a.1 + c.1))
}

/// Back to zero (the Status tab's Reset); the log notes it.
pub fn reset() {
    {
        // (the episodes so far written first)
        let mut eps = EPISODES.lock().unwrap_or_else(|e| e.into_inner());
        close(&mut eps, Instant::now() + 2 * EPISODE_GAP);
    }
    for i in 0..PLACES {
        LOST[i].store(0, Ordering::Relaxed);
        REPEATED[i].store(0, Ordering::Relaxed);
    }
    line("counters reset");
}

/// The log's path: in the logs folder (`hiccup::log_dir`), as the hiccup logs.
pub fn log_path() -> std::path::PathBuf {
    crate::hiccup::log_dir().join("frame_log.txt")
}

/// Starts the log (once, at start-up): a line with the version; later lines are appended.
pub fn start(version: &str) {
    if let Ok(mut f) = std::fs::OpenOptions::new().create(true).append(true).open(log_path()) {
        // (v0.8.157) the file written by its own thread, line by line as they come
        let (tx, rx) = std::sync::mpsc::channel::<String>();
        let spawned = std::thread::Builder::new()
            .name("frame-log".into())
            .spawn(move || {
                for s in rx {
                    let _ = f.write_all(s.as_bytes());
                }
            })
            .is_ok();
        if spawned {
            *LOG.lock().unwrap_or_else(|e| e.into_inner()) = Some(tx);
        }
    }
    line(&format!("NTSC Synth {version} started"));
}

fn log(place: Place, kind: &str, n: u64, what: &str) {
    let (l, r) = totals();
    line(&format!("{kind} {n} at the {}: {what} (so far: lost {l}, repeated {r})", NAMES[place as usize]));
}

/// A line in the log, with the UTC time.
pub fn line(s: &str) {
    let g = LOG.lock().unwrap_or_else(|e| e.into_inner());
    if let Some(tx) = g.as_ref() {
        // ((v0.8.157) the same line as `writeln!` wrote, with the time taken here; to the
        // writer thread)
        let _ = tx.send(format!("{} {s}\n", utc_now()));
    }
}

/// "2026-11-12 17:05:42.123 UTC".
fn utc_now() -> String {
    let d = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).unwrap_or_default();
    let secs = d.as_secs() as i64;
    let (days, rem) = (secs.div_euclid(86_400), secs.rem_euclid(86_400));
    // (civil from days: Howard Hinnant's algorithm)
    let z = days + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z - era * 146_097;
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let day = doy - (153 * mp + 2) / 5 + 1;
    let month = if mp < 10 { mp + 3 } else { mp - 9 };
    let year = yoe + era * 400 + i64::from(month <= 2);
    format!("{year:04}-{month:02}-{day:02} {:02}:{:02}:{:02}.{:03} UTC", rem / 3600, rem / 60 % 60, rem % 60, d.subsec_millis())
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Counted by place, summed; an episode's events after the first gathered into one line
    /// when it ends.
    #[test]
    fn counts_by_place() {
        // (other tests may count meanwhile: differences only)
        let before = counts();
        lost(Place::Screen, 2, "test");
        repeated(Place::SourceLate, 1, "test");
        lost(Place::Tube, 0, "nothing");
        let after = counts();
        assert_eq!(after[Place::Screen as usize].0 - before[Place::Screen as usize].0, 2);
        assert_eq!(after[Place::SourceLate as usize].1 - before[Place::SourceLate as usize].1, 1);
        assert_eq!(after[Place::Tube as usize].0, before[Place::Tube as usize].0);
        assert_eq!(utc_now().len(), "2026-11-12 17:05:42.123 UTC".len());
        // (the recorder's slot: no other test counts there)
        for _ in 0..5 {
            lost(Place::Recorder, 3, "test");
        }
        {
            let eps = EPISODES.lock().unwrap();
            let e = eps[2 * Place::Recorder as usize].as_ref().unwrap();
            assert_eq!((e.more, e.events), (12, 4));
        }
        close(&mut EPISODES.lock().unwrap(), Instant::now() + 2 * EPISODE_GAP);
        assert!(EPISODES.lock().unwrap()[2 * Place::Recorder as usize].is_none());
    }
}
