//! NTSC Synth signal layer (workspace crate `ntsc_signal`): the generator
//! (`encoder`: field images → composite + wires), the vertical-interval
//! services (`vbi`) and the receiver (`decoder`). One crate because the three
//! use each other (encoder → vbi; vbi's reception tests → decoder; decoder →
//! encoder). Moved unchanged out of `ntsc_core`, which re-exports them under
//! their old paths (`ntsc_core::decoder` etc.).
#![allow(clippy::needless_range_loop, clippy::too_many_arguments, clippy::type_complexity, clippy::doc_lazy_continuation)]

pub mod decoder;
pub mod encoder;
pub mod vbi;
