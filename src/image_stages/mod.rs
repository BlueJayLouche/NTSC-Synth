//! Picture-domain modules (run on each field image before encoding):
//! camera tube, telecine, ... See [`crate::stage::ImageStage`].
//!
//! To add one: implement `ImageStage`, then add it to `PICTURES` and `make`
//! in `crate::patch::wrap`.

pub mod camera;
pub mod telecine;
