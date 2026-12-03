//! Sound for the set: two speakers in a room, heard through a measured human head.
//!
//! The ray tracing runs on the GPU (`sound.comp` in `crt_gpu`). It follows sound through the
//! room and records, by speaker, octave band, arrival direction and time, what reaches the
//! listener. This crate has no GPU code. It turns those records into Ambisonic room responses,
//! decodes them through a head, and plays stereo through them:
//!
//! - [`sh`]: spherical harmonics, the language of Ambisonics.
//! - [`hrtf`]: the heads: measured impulse responses and Ambisonic decoders.
//! - [`head`]: where the head is and which way it faces.
//! - [`bands`]: the octave bands and the air's absorption.
//! - [`ir`]: from the rays' records and the exact reflections to room responses.
//! - [`conv`]: real time convolution.
//! - [`binaural`]: the whole path from speaker signals to the two ears.
//! - [`solver_ears`]: the numbers that let the wave solver hear through the head.
//! - [`test_sound`]: signals to listen with.
//!
//! Feed it through [`binaural::Binaural::process`]. Listen on headphones: the two outputs are
//! what reaches the two ears.

pub mod bands;
pub mod bass;
pub mod binaural;
pub mod conv;
pub mod head;
pub mod hrtf;
pub mod ir;
pub mod sh;
pub mod solver_ears;
pub mod speaker;
pub mod test_sound;

/// Sample rate the head data and the records use, whatever the output runs at.
pub const RECORD_RATE: f32 = 48_000.0;
/// Speaker and ear pairs: left speaker to left ear, left to right, right to left, right to right.
pub const PAIRS: usize = 4;
pub const SPEAKERS: usize = 2;
/// Directions arrivals are sorted into. Matches `sound_dirs.glsl`.
pub const DIRECTIONS: usize = 128;
/// Time bins of the records: 60 of 64 samples for the first 80 ms, then 512 samples each.
/// Matches common.glsl and `record` in sound.comp.
pub const TIME_BINS: usize = 285;
pub const EARLY_BINS: usize = 60;
pub const EARLY_STEP: usize = 64;
pub const LATE_STEP: usize = 512;
/// Words in one reading of the records.
pub const FIELD_WORDS: usize = SPEAKERS * bands::BANDS * DIRECTIONS * TIME_BINS;
/// Energy to record units. Matches common.glsl.
pub const SOUND_FIX: f32 = 2.0e9;

/// One of the directions arrivals are sorted into, in the room's frame.
pub fn direction(k: usize) -> [f32; 3] {
    let z = 1.0 - (2.0 * k as f32 + 1.0) / DIRECTIONS as f32;
    let r = (1.0 - z * z).sqrt();
    let (s, c) = (k as f32 * 2.399_963_2).sin_cos();
    [r * c, r * s, z]
}
