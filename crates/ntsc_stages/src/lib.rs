//! Signal-chain stages (modules that work on sampled voltages).
//!
//! To add a stage: create the file, implement [`ntsc_base::stage::Stage`], then
//! add it to [`make`] (factory by id) and to `patch::wrap::DEVICES` (the
//! patch bay's device modules).
//!
//! Workspace crate `ntsc_stages` (was `src/stages/mod.rs` of `ntsc_core`,
//! moved unchanged; `ntsc_core` re-exports it as `ntsc_core::stages`).
#![allow(clippy::needless_range_loop, clippy::too_many_arguments, clippy::type_complexity, clippy::doc_lazy_continuation)]

pub mod basic;
pub mod cable;
pub mod catv;
pub mod filt;
pub mod laserdisc;
pub mod rf;
pub mod switcher;
pub mod tbc;
pub mod satellite;
pub mod vcr;

use ntsc_base::stage::Stage;
use ntsc_base::standard::Standard;

/// Create a stage by id (fresh state, default parameters).
pub fn make(id: &str, std: &Standard) -> Option<Box<dyn Stage>> {
    let mut s: Box<dyn Stage> = match id {
        "switcher" => Box::new(switcher::Switcher::new(std)),
        "vcr" => Box::new(vcr::Vcr::new(std)),
        "tbc" => Box::new(tbc::Tbc::new(std)),
        "procamp" => Box::new(tbc::ProcAmp::new(std)),
        "laserdisc" => Box::new(laserdisc::Laserdisc::new(std)),
        "nonlinear" => Box::new(cable::Nonlinear::new(std)),
        "group_delay" => Box::new(cable::GroupDelay::new(std)),
        "ac_coupling" => Box::new(cable::AcCoupling::new(std)),
        "coax" => Box::new(cable::Coax::new(std)),
        "hum" => Box::new(cable::Hum::new(std)),
        "basic" => Box::new(basic::BasicLine::new(std)),
        "catv" => Box::new(catv::Catv::new(std)),
        "satellite" => Box::new(satellite::Satellite::new(std)),
        "rf" => Box::new(rf::RfLink::new(std)),
        _ => return None,
    };
    s.reset(std);
    Some(s)
}
