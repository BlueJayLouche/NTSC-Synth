//! (v0.8.116) The picture in front of the lens (`vcam::PLANE`) as the tubes' lens image: an
//! RGBA16F storage image the size of the picture, the tube camera reading it where it reads the
//! virtual camera's picture otherwise (`TubeCam::bind_images`). Uploaded through a staging
//! buffer when a new picture comes (or the exposure changes), in the frame's command buffer.

use crate::vcam::Plane;
use ash::vk;
use crt_gpu::{image_barrier, Buf, Gpu};

/// Staging buffers in turn: the CPU writes one while the GPU may still copy from another.
const STAGING: usize = 3;

pub struct PlaneImg {
    pub image: vk::Image,
    memory: vk::DeviceMemory,
    pub view: vk::ImageView,
    pub size: (u32, u32),
    staging: Vec<Buf>,
    next: usize,
    /// The picture and the gain last uploaded.
    seq: u64,
    gain: f32,
}

/// f32 to IEEE half (round to nearest; tiny values to 0, large ones to the largest half).
fn half(x: f32) -> u16 {
    let x = x.clamp(-65504.0, 65504.0);
    let b = x.to_bits();
    let sign = ((b >> 16) & 0x8000) as u16;
    let e = ((b >> 23) & 0xFF) as i32 - 127 + 15;
    if e <= 0 {
        return sign;
    }
    let m = b & 0x7F_FFFF;
    let mut h = ((e as u32) << 10) | (m >> 13);
    if m & 0x1000 != 0 {
        h += 1;
    }
    sign | h.min(0x7BFF) as u16
}

impl PlaneImg {
    pub fn new(gpu: &Gpu, w: u32, h: u32) -> Self {
        let d = &gpu.device;
        unsafe {
            let image = d
                .create_image(
                    &vk::ImageCreateInfo::default()
                        .image_type(vk::ImageType::TYPE_2D)
                        .format(vk::Format::R16G16B16A16_SFLOAT)
                        .extent(vk::Extent3D { width: w, height: h, depth: 1 })
                        .mip_levels(1)
                        .array_layers(1)
                        .samples(vk::SampleCountFlags::TYPE_1)
                        .usage(vk::ImageUsageFlags::STORAGE | vk::ImageUsageFlags::TRANSFER_DST),
                    None,
                )
                .unwrap();
            let req = d.get_image_memory_requirements(image);
            let memory = d
                .allocate_memory(
                    &vk::MemoryAllocateInfo::default()
                        .allocation_size(req.size)
                        .memory_type_index(gpu.memory_type(req.memory_type_bits, vk::MemoryPropertyFlags::DEVICE_LOCAL)),
                    None,
                )
                .unwrap();
            d.bind_image_memory(image, memory, 0).unwrap();
            let range = vk::ImageSubresourceRange { aspect_mask: vk::ImageAspectFlags::COLOR, base_mip_level: 0, level_count: 1, base_array_layer: 0, layer_count: 1 };
            let view = d
                .create_image_view(
                    &vk::ImageViewCreateInfo::default().image(image).view_type(vk::ImageViewType::TYPE_2D).format(vk::Format::R16G16B16A16_SFLOAT).subresource_range(range),
                    None,
                )
                .unwrap();
            gpu.one_shot(|cmd| image_barrier(d, cmd, image, vk::ImageLayout::UNDEFINED, vk::ImageLayout::GENERAL));
            let bytes = w as u64 * h as u64 * 8;
            let staging = (0..STAGING).map(|_| Buf::new(gpu, bytes, vk::BufferUsageFlags::empty(), true)).collect();
            PlaneImg { image, memory, view, size: (w, h), staging, next: 0, seq: u64::MAX, gain: f32::NAN }
        }
    }

    /// Records the upload of `p` × `gain` (the exposure) into the image, if either changed since
    /// the last (`cmd`: the frame's command buffer, before the tube camera's work).
    pub fn upload(&mut self, gpu: &Gpu, cmd: vk::CommandBuffer, p: &Plane, gain: f32) {
        if p.seq == self.seq && gain.to_bits() == self.gain.to_bits() {
            return;
        }
        if (p.w, p.h) != self.size || p.rgb.len() < (p.w * p.h * 3) as usize {
            return;
        }
        self.seq = p.seq;
        self.gain = gain;
        let buf = &self.staging[self.next];
        self.next = (self.next + 1) % STAGING;
        let texels: Vec<u16> = p.rgb.chunks_exact(3).flat_map(|c| [half(c[0] * gain), half(c[1] * gain), half(c[2] * gain), half(1.0)]).collect();
        buf.write(bytemuck::cast_slice(&texels));
        let d = &gpu.device;
        unsafe {
            image_barrier(d, cmd, self.image, vk::ImageLayout::GENERAL, vk::ImageLayout::GENERAL);
            let r = vk::BufferImageCopy::default()
                .image_subresource(vk::ImageSubresourceLayers { aspect_mask: vk::ImageAspectFlags::COLOR, mip_level: 0, base_array_layer: 0, layer_count: 1 })
                .image_extent(vk::Extent3D { width: p.w, height: p.h, depth: 1 });
            d.cmd_copy_buffer_to_image(cmd, buf.buffer, self.image, vk::ImageLayout::GENERAL, &[r]);
            image_barrier(d, cmd, self.image, vk::ImageLayout::GENERAL, vk::ImageLayout::GENERAL);
        }
    }

    /// Waits for the GPU (it may still read the image).
    pub fn destroy(self, gpu: &Gpu) {
        unsafe {
            let d = &gpu.device;
            let _ = d.device_wait_idle();
            for b in &self.staging {
                b.destroy(gpu);
            }
            d.destroy_image_view(self.view, None);
            d.destroy_image(self.image, None);
            d.free_memory(self.memory, None);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::half;

    /// The half floats the image takes: exact for these, rounded to nearest, clamped.
    #[test]
    fn halves() {
        assert_eq!(half(0.0), 0);
        assert_eq!(half(1.0), 0x3C00);
        assert_eq!(half(0.5), 0x3800);
        assert_eq!(half(-2.0), 0xC000);
        assert_eq!(half(1.0e9), 0x7BFF);
        assert_eq!(half(1.0e-9), 0);
        assert_eq!(half(1.0 + 1.0 / 1024.0), 0x3C01);
    }
}
