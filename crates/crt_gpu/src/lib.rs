//! # crt_gpu
//!
//! Vulkan ray query renderer for the tube modelled by `crt_core`.
//!
//! Per frame, in order:
//! 1. `beam.comp`: electrons through the yoke, charge collected at the mask slots.
//! 2. `land.comp`: one final ray per slot and gun into the phosphor.
//! 3. `resolve.comp`: phosphor excitation, decay and saturation, and the mask's heat.
//! 4. `emit.comp`: excited volumes fire rays from inside themselves to the camera.
//! 5. `gather.comp`: the blurred screen light map.
//! 6. `stage.comp`, `stage_light.comp`: light on the plane and the set.
//! 7. `camera.comp`: eye persistence and the look of everything but the phosphors.
//!
//! While sound plays, `sound.comp` also follows sound through the room by rays, using a fifth
//! of the ray budget, and `CrtRenderer::take_sound` hands its echograms to `crt_audio`.
//! 8. `glare.comp`: lens and eye glare, and the final linear image.

pub mod governor;
pub mod os;
mod renderer;
pub mod vk_layer {
    pub use crate::vk::*;
}
mod vk;

pub use renderer::{accel_instances, accel_triangles, image_barrier, Accel, READBACK_SLOTS, GAP_LABEL, SPLIT_MAX, SPLIT_MS, sound_head, SoundReading, Camera, CrtRenderer, FrameTimings, RenderInput, RoomUpscaler, Shaders, UpscaleCamera, UpscaleFrame, UpscaleImage, UPSCALE_NEAR, SLOW_EXPOSURE};
pub use governor::{Governor, GovernorReading, GovernorSettings, SPLIT_LEVELS};
pub use vk::{required_device_extensions, Buf, Gpu};
