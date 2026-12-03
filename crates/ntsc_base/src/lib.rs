//! NTSC Synth base layer (workspace crate `ntsc_base`): the modules every
//! other crate builds on — DSP helpers (`dsp`), TV standards (`standard`),
//! the stage / parameter types (`stage`), the per-stage profiler (`prof`) and
//! the test-pattern generators (`pattern`). Moved unchanged out of `ntsc_core`
//! (which re-exports them under their old paths, `ntsc_core::dsp` etc.).
#![allow(clippy::needless_range_loop, clippy::too_many_arguments, clippy::type_complexity, clippy::doc_lazy_continuation)]

pub mod dsp;
pub mod pattern;
pub mod prof;
pub mod stage;
pub mod standard;
