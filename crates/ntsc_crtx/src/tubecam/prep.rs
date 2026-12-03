//! A tube made ready for the camera (DECISIONS 300): its fields solved, set
//! up as a technician would (the gun's crossover for the datasheet's
//! resolution, the focus current, the yoke's gains), its landing tables and
//! the electrons' paths traced. Seconds of work: done on a thread of its own
//! and kept for the session by what decides it.

use super::fields::Fields;
use super::spec::{Kind, Size, Spec};
use super::trace::{self, Setup, Tables};
use std::collections::HashMap;
use std::sync::{Arc, Mutex, OnceLock};
use std::time::Instant;

/// What decides a tube's electron optics: its type and size, and the focus
/// control (the target's voltage and the beam's current do not: the beam
/// lands on a surface near the cathode's potential, its space charge is
/// left out).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct Key {
    pub kind: Kind,
    pub size: Size,
    /// Focus current against best focus, × 1000.
    pub focus_milli: i32,
}

impl Key {
    pub fn new(kind: Kind, size: Size, focus: f64) -> Key {
        Key { kind, size, focus_milli: (focus.clamp(0.8, 1.2) * 1000.0).round() as i32 }
    }
}

/// A tube ready: its spec (with the gun's fitted crossover), setup, landing
/// tables and the paths for the debug view, and its yoke's wires.
pub struct Prepared {
    pub key: Key,
    pub spec: Spec,
    pub setup: Setup,
    pub tables: Tables,
    /// The yoke's wires (tube coordinates, polylines), as its field was
    /// summed over.
    pub wires: Vec<Vec<[f32; 3]>>,
    pub seconds: f32,
}

/// Electrons a node for the tables; electrons whose paths the debug view
/// shows, of each of the nine shown nodes (centre, corners, edges' middles).
pub const PER_NODE: usize = 256;
pub const SHOWN: usize = 6;

impl Prepared {
    pub fn make(key: Key) -> Prepared {
        let t0 = Instant::now();
        let s0 = Spec::get(key.kind, key.size);
        let mut f = Fields::solve(&s0, trace::TRACE_SURFACE);
        let setup = trace::setup(&s0, &mut f, key.focus_milli as f64 / 1000.0);
        let tables = trace::tables(&s0, &f, &setup, PER_NODE, SHOWN);
        let spec = Spec { crossover_sigma: setup.crossover_sigma, ..s0 };
        Prepared { key, spec, setup, tables, wires: f.yoke.wires.clone(), seconds: t0.elapsed().as_secs_f32() }
    }
}

fn ready() -> &'static Mutex<HashMap<Key, Arc<Prepared>>> {
    static READY: OnceLock<Mutex<HashMap<Key, Arc<Prepared>>>> = OnceLock::new();
    READY.get_or_init(|| Mutex::new(HashMap::new()))
}

/// The tube being made, and since when.
static MAKING: Mutex<Option<(Key, Instant)>> = Mutex::new(None);

/// The tube for `key`: ready, or else started on a thread of its own (one at
/// a time) and None until it is.
pub fn get(key: Key) -> Option<Arc<Prepared>> {
    if let Some(p) = ready().lock().unwrap().get(&key) {
        return Some(p.clone());
    }
    let mut making = MAKING.lock().unwrap();
    if making.is_none() {
        *making = Some((key, Instant::now()));
        let spawned = std::thread::Builder::new().name("tube camera setup".into()).spawn(move || {
            let p = Arc::new(Prepared::make(key));
            ready().lock().unwrap().insert(key, p);
            *MAKING.lock().unwrap() = None;
        });
        if spawned.is_err() {
            *making = None;
        }
    }
    None
}

/// The tube being set up and for how long (s).
pub fn making() -> Option<(Key, f64)> {
    MAKING.lock().unwrap().map(|(k, t)| (k, t.elapsed().as_secs_f64()))
}
