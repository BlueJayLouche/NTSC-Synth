//! # crt_core
//!
//! GPU-free half of the CRT simulator. It takes a receiver's deflection drive pulses and
//! cathode drive and turns them into a list of beam states (yoke fields and gun currents) that
//! `crt_gpu` fires through the tube.
//!
//! ```text
//! H drive, V drive -> deflection output stages -> yoke currents  \
//! line drive       -> gun cutoff, gamma, drive  -> beam current   -> BeamSample list
//! ```
//!
//! The receiver's small-signal electronics (sync separator, oscillators, AFC, decoding,
//! contrast, brightness, beam limiter, driver bandwidth) belong to the host.
//!
//! `Crt` is the main entry point. See INTEGRATION.md at the repository root.

pub mod cabinet;
pub mod deflection;
pub mod electron;
pub mod lattice;
mod logo_data;
pub mod mesh;
pub mod params;
pub mod signal;
pub mod spectrum;
pub mod stage;
pub mod winding;

pub use deflection::{BeamSample, Crt, FrameStats, Timing, H_FLYBACK, H_LEAD, V_FLYBACK};
pub use electron::Calibration;
pub use lattice::{Dot, Lattice};
pub use params::{LiveParams, MaskKind, TubeParams};
pub use signal::{cos_turns, sin_turns};
