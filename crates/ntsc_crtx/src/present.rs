//! CRTX drawn straight to a window of its own (v0.8.105, DECISIONS 296):
//! the tube's device presents its picture to a swapchain on a child window
//! the UI keeps over the video rectangle — HDR when the display offers it
//! (scRGB, else HDR10), as the CRT Simulator's own app does (its
//! `pick_format`, `create_swapchain`, `present.frag`), and no readback.
//! The child window lets the mouse through to the program's window (the UI
//! handles the camera there).

use ash::{khr, vk};
use crt_gpu::Gpu;

/// How the swapchain's colours are encoded (`present.frag`'s modes).
#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Output {
    Sdr = 0,
    ScRgb = 1,
    Hdr10 = 2,
}

impl Output {
    pub fn name(self) -> &'static str {
        match self {
            Output::Sdr => "SDR",
            Output::ScRgb => "HDR (scRGB, 16-bit float)",
            Output::Hdr10 => "HDR10 (PQ, 10-bit)",
        }
    }
}

/// A window handle from the UI (Windows: the module instance and the HWND).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Window {
    pub hinstance: isize,
    pub hwnd: isize,
    /// Counted up for each new window: the tube moves to it.
    pub gen: u32,
}

/// The CRT app's choice: scRGB first, then HDR10, else SDR (8-bit sRGB).
fn pick_format(formats: &[vk::SurfaceFormatKHR], allow_hdr: bool) -> (vk::SurfaceFormatKHR, Output) {
    let find = |f: vk::Format, c: vk::ColorSpaceKHR| formats.iter().find(|s| s.format == f && s.color_space == c).copied();
    if allow_hdr {
        if let Some(s) = find(vk::Format::R16G16B16A16_SFLOAT, vk::ColorSpaceKHR::EXTENDED_SRGB_LINEAR_EXT) {
            return (s, Output::ScRgb);
        }
        if let Some(s) = find(vk::Format::A2B10G10R10_UNORM_PACK32, vk::ColorSpaceKHR::HDR10_ST2084_EXT) {
            return (s, Output::Hdr10);
        }
    }
    let sdr = formats
        .iter()
        .find(|s| (s.format == vk::Format::B8G8R8A8_UNORM || s.format == vk::Format::R8G8B8A8_UNORM) && s.color_space == vk::ColorSpaceKHR::SRGB_NONLINEAR)
        .copied()
        .unwrap_or(formats[0]);
    (sdr, Output::Sdr)
}

fn range() -> vk::ImageSubresourceRange {
    vk::ImageSubresourceRange { aspect_mask: vk::ImageAspectFlags::COLOR, base_mip_level: 0, level_count: 1, base_array_layer: 0, layer_count: 1 }
}

fn barrier(d: &ash::Device, cmd: vk::CommandBuffer, image: vk::Image, old: vk::ImageLayout, new: vk::ImageLayout) {
    let b = [vk::ImageMemoryBarrier::default()
        .image(image)
        .old_layout(old)
        .new_layout(new)
        .src_access_mask(vk::AccessFlags::MEMORY_WRITE)
        .dst_access_mask(vk::AccessFlags::MEMORY_READ | vk::AccessFlags::MEMORY_WRITE)
        .subresource_range(range())];
    unsafe { d.cmd_pipeline_barrier(cmd, vk::PipelineStageFlags::ALL_COMMANDS, vk::PipelineStageFlags::ALL_COMMANDS, vk::DependencyFlags::empty(), &[], &[], &b) };
}

/// The swapchain, its present pass and the window it is on.
pub struct Presenter {
    pub window: Window,
    surface_loader: khr::surface::Instance,
    surface: vk::SurfaceKHR,
    loader: khr::swapchain::Device,
    swap: vk::SwapchainKHR,
    images: Vec<vk::Image>,
    views: Vec<vk::ImageView>,
    render_done: Vec<vk::Semaphore>,
    acquired: vk::Semaphore,
    pub format: vk::Format,
    pub extent: vk::Extent2D,
    pub output: Output,
    allow_hdr: bool,
    // the present pass: present.vert / present.frag, the scene, a blank UI
    // layer (the program's UI is its own window), the screen-cover image
    layout: vk::PipelineLayout,
    set_layout: vk::DescriptorSetLayout,
    pipeline: vk::Pipeline,
    pool: vk::DescriptorPool,
    set: vk::DescriptorSet,
    sampler: vk::Sampler,
    blank: (vk::Image, vk::DeviceMemory, vk::ImageView),
    frame: u32,
    /// The swapchain must be made again (out of date, suboptimal, resized,
    /// another format offered).
    pub stale: bool,
}

/// The surface of a window (Windows).
#[cfg(windows)]
unsafe fn make_surface(gpu: &Gpu, w: Window) -> Result<vk::SurfaceKHR, String> {
    let l = khr::win32_surface::Instance::new(&gpu.entry, &gpu.instance);
    l.create_win32_surface(&vk::Win32SurfaceCreateInfoKHR::default().hinstance(w.hinstance).hwnd(w.hwnd), None).map_err(|e| format!("window surface: {e}"))
}

#[cfg(not(windows))]
unsafe fn make_surface(_gpu: &Gpu, _w: Window) -> Result<vk::SurfaceKHR, String> {
    Err("drawing to a window of its own is Windows only".into())
}

/// Instance and device extensions the tube's device needs to present.
pub fn extensions() -> (Vec<*const std::ffi::c_char>, Vec<*const std::ffi::c_char>) {
    if cfg!(windows) {
        (vec![khr::surface::NAME.as_ptr(), khr::win32_surface::NAME.as_ptr()], vec![khr::swapchain::NAME.as_ptr()])
    } else {
        (Vec::new(), Vec::new())
    }
}

impl Presenter {
    /// A swapchain on `window`. `scene` / `cover`: the renderer's output and
    /// screen-cover views (GENERAL layout).
    pub fn new(gpu: &Gpu, window: Window, allow_hdr: bool, scene: vk::ImageView, cover: vk::ImageView) -> Result<Presenter, String> {
        unsafe {
            let surface = make_surface(gpu, window)?;
            let surface_loader = khr::surface::Instance::new(&gpu.entry, &gpu.instance);
            if !surface_loader.get_physical_device_surface_support(gpu.physical, gpu.queue_family, surface).unwrap_or(false) {
                surface_loader.destroy_surface(surface, None);
                return Err("the tube's GPU cannot present to this window".into());
            }
            let d = &gpu.device;
            let loader = khr::swapchain::Device::new(&gpu.instance, &gpu.device);
            let sampler = d
                .create_sampler(
                    &vk::SamplerCreateInfo::default()
                        .mag_filter(vk::Filter::LINEAR)
                        .min_filter(vk::Filter::LINEAR)
                        .address_mode_u(vk::SamplerAddressMode::CLAMP_TO_EDGE)
                        .address_mode_v(vk::SamplerAddressMode::CLAMP_TO_EDGE),
                    None,
                )
                .unwrap();
            let binds: Vec<_> = (0..3)
                .map(|b| vk::DescriptorSetLayoutBinding::default().binding(b).descriptor_type(vk::DescriptorType::COMBINED_IMAGE_SAMPLER).descriptor_count(1).stage_flags(vk::ShaderStageFlags::FRAGMENT))
                .collect();
            let set_layout = d.create_descriptor_set_layout(&vk::DescriptorSetLayoutCreateInfo::default().bindings(&binds), None).unwrap();
            let push = [vk::PushConstantRange::default().stage_flags(vk::ShaderStageFlags::FRAGMENT).size(16)];
            let sets = [set_layout];
            let layout = d.create_pipeline_layout(&vk::PipelineLayoutCreateInfo::default().set_layouts(&sets).push_constant_ranges(&push), None).unwrap();
            let sizes = [vk::DescriptorPoolSize::default().ty(vk::DescriptorType::COMBINED_IMAGE_SAMPLER).descriptor_count(3)];
            let pool = d.create_descriptor_pool(&vk::DescriptorPoolCreateInfo::default().max_sets(1).pool_sizes(&sizes), None).unwrap();
            let set = d.allocate_descriptor_sets(&vk::DescriptorSetAllocateInfo::default().descriptor_pool(pool).set_layouts(&sets)).unwrap()[0];
            let blank = blank_image(gpu);
            let acquired = d.create_semaphore(&vk::SemaphoreCreateInfo::default(), None).unwrap();
            let mut p = Presenter {
                window,
                surface_loader,
                surface,
                loader,
                swap: vk::SwapchainKHR::null(),
                images: Vec::new(),
                views: Vec::new(),
                render_done: Vec::new(),
                acquired,
                format: vk::Format::UNDEFINED,
                extent: vk::Extent2D { width: 1, height: 1 },
                output: Output::Sdr,
                allow_hdr,
                layout,
                set_layout,
                pipeline: vk::Pipeline::null(),
                pool,
                set,
                sampler,
                blank,
                frame: 0,
                stale: false,
            };
            p.make_swapchain(gpu)?;
            p.bind_scene(gpu, scene, cover);
            Ok(p)
        }
    }

    /// The window's size now (pixels; None: minimised or gone).
    pub fn window_size(&self, gpu: &Gpu) -> Option<(u32, u32)> {
        let caps = unsafe { self.surface_loader.get_physical_device_surface_capabilities(gpu.physical, self.surface) }.ok()?;
        let e = caps.current_extent;
        (e.width != u32::MAX && e.width > 0 && e.height > 0).then_some((e.width, e.height))
    }

    /// The format the display offers now differs from the swapchain's (HDR
    /// switched, the window moved to another display), or HDR was allowed /
    /// refused.
    pub fn format_changed(&self, gpu: &Gpu, allow_hdr: bool) -> bool {
        let formats = unsafe { self.surface_loader.get_physical_device_surface_formats(gpu.physical, self.surface) }.unwrap_or_default();
        if formats.is_empty() {
            return false;
        }
        let (f, o) = pick_format(&formats, allow_hdr);
        allow_hdr != self.allow_hdr || f.format != self.format || o != self.output
    }

    /// Make the swapchain (again) for the window's size now. Waits for the GPU.
    pub fn make_swapchain(&mut self, gpu: &Gpu) -> Result<(), String> {
        self.make_swapchain_hdr(gpu, self.allow_hdr)
    }

    pub fn make_swapchain_hdr(&mut self, gpu: &Gpu, allow_hdr: bool) -> Result<(), String> {
        unsafe {
            let d = &gpu.device;
            let _ = d.device_wait_idle();
            let caps = self.surface_loader.get_physical_device_surface_capabilities(gpu.physical, self.surface).map_err(|e| e.to_string())?;
            let formats = self.surface_loader.get_physical_device_surface_formats(gpu.physical, self.surface).map_err(|e| e.to_string())?;
            if formats.is_empty() {
                return Err("the window offers no formats".into());
            }
            let (sf, output) = pick_format(&formats, allow_hdr);
            let extent = if caps.current_extent.width != u32::MAX { caps.current_extent } else { self.extent };
            let extent = vk::Extent2D { width: extent.width.max(1), height: extent.height.max(1) };
            let mut count = (caps.min_image_count + 1).max(3);
            if caps.max_image_count != 0 {
                count = count.min(caps.max_image_count);
            }
            // (v-sync: the tube draws at its own rate, at most the display's)
            let info = vk::SwapchainCreateInfoKHR::default()
                .surface(self.surface)
                .min_image_count(count)
                .image_format(sf.format)
                .image_color_space(sf.color_space)
                .image_extent(extent)
                .image_array_layers(1)
                .image_usage(vk::ImageUsageFlags::COLOR_ATTACHMENT)
                .pre_transform(caps.current_transform)
                .composite_alpha(vk::CompositeAlphaFlagsKHR::OPAQUE)
                .present_mode(vk::PresentModeKHR::FIFO)
                .clipped(true)
                .old_swapchain(self.swap);
            let handle = self.loader.create_swapchain(&info, None).map_err(|e| format!("swapchain: {e}"))?;
            self.drop_images(gpu);
            if self.swap != vk::SwapchainKHR::null() {
                self.loader.destroy_swapchain(self.swap, None);
            }
            self.swap = handle;
            self.images = self.loader.get_swapchain_images(handle).unwrap_or_default();
            self.views = self
                .images
                .iter()
                .map(|&image| d.create_image_view(&vk::ImageViewCreateInfo::default().image(image).view_type(vk::ImageViewType::TYPE_2D).format(sf.format).subresource_range(range()), None).unwrap())
                .collect();
            self.render_done = self.images.iter().map(|_| d.create_semaphore(&vk::SemaphoreCreateInfo::default(), None).unwrap()).collect();
            if sf.format != self.format || self.pipeline == vk::Pipeline::null() {
                if self.pipeline != vk::Pipeline::null() {
                    d.destroy_pipeline(self.pipeline, None);
                }
                self.pipeline = pipeline(gpu, self.layout, sf.format);
            }
            self.format = sf.format;
            self.extent = extent;
            self.output = output;
            self.allow_hdr = allow_hdr;
            self.stale = false;
            Ok(())
        }
    }

    /// The renderer's output (and screen cover) after a resize.
    pub fn bind_scene(&self, gpu: &Gpu, scene: vk::ImageView, cover: vk::ImageView) {
        let scene_info = [vk::DescriptorImageInfo::default().sampler(self.sampler).image_view(scene).image_layout(vk::ImageLayout::GENERAL)];
        let ui_info = [vk::DescriptorImageInfo::default().sampler(self.sampler).image_view(self.blank.2).image_layout(vk::ImageLayout::SHADER_READ_ONLY_OPTIMAL)];
        let cover_info = [vk::DescriptorImageInfo::default().sampler(self.sampler).image_view(cover).image_layout(vk::ImageLayout::GENERAL)];
        let writes = [
            vk::WriteDescriptorSet::default().dst_set(self.set).dst_binding(0).descriptor_type(vk::DescriptorType::COMBINED_IMAGE_SAMPLER).image_info(&scene_info),
            vk::WriteDescriptorSet::default().dst_set(self.set).dst_binding(1).descriptor_type(vk::DescriptorType::COMBINED_IMAGE_SAMPLER).image_info(&ui_info),
            vk::WriteDescriptorSet::default().dst_set(self.set).dst_binding(2).descriptor_type(vk::DescriptorType::COMBINED_IMAGE_SAMPLER).image_info(&cover_info),
        ];
        unsafe { gpu.device.update_descriptor_sets(&writes, &[]) };
    }

    /// Take the next swapchain image (asleep, at most ~50 ms; None: none
    /// came, or the swapchain must be made again).
    pub fn acquire(&mut self) -> Option<u32> {
        let t = std::time::Instant::now();
        loop {
            match unsafe { self.loader.acquire_next_image(self.swap, 0, self.acquired, vk::Fence::null()) } {
                Ok((i, sub)) => {
                    self.stale |= sub;
                    return Some(i);
                }
                Err(vk::Result::NOT_READY | vk::Result::TIMEOUT) if t.elapsed() < std::time::Duration::from_millis(50) => std::thread::sleep(std::time::Duration::from_micros(250)),
                Err(vk::Result::NOT_READY | vk::Result::TIMEOUT) => return None,
                Err(_) => {
                    self.stale = true;
                    return None;
                }
            }
        }
    }

    /// Record the present pass into `cmd` (the frame's last command buffer):
    /// the scene encoded for the swapchain, as `present.frag` does.
    pub fn record(&mut self, gpu: &Gpu, cmd: vk::CommandBuffer, index: u32, scene: vk::Image) {
        let d = &gpu.device;
        let image = self.images[index as usize];
        unsafe {
            // (the scene's last writes before it is read; it stays GENERAL)
            barrier(d, cmd, scene, vk::ImageLayout::GENERAL, vk::ImageLayout::GENERAL);
            barrier(d, cmd, image, vk::ImageLayout::UNDEFINED, vk::ImageLayout::COLOR_ATTACHMENT_OPTIMAL);
            let area = vk::Rect2D { offset: vk::Offset2D { x: 0, y: 0 }, extent: self.extent };
            let att = [vk::RenderingAttachmentInfo::default()
                .image_view(self.views[index as usize])
                .image_layout(vk::ImageLayout::COLOR_ATTACHMENT_OPTIMAL)
                .load_op(vk::AttachmentLoadOp::DONT_CARE)
                .store_op(vk::AttachmentStoreOp::STORE)];
            d.cmd_begin_rendering(cmd, &vk::RenderingInfo::default().render_area(area).layer_count(1).color_attachments(&att));
            d.cmd_bind_pipeline(cmd, vk::PipelineBindPoint::GRAPHICS, self.pipeline);
            d.cmd_bind_descriptor_sets(cmd, vk::PipelineBindPoint::GRAPHICS, self.layout, 0, &[self.set], &[]);
            let vp = vk::Viewport { x: 0.0, y: 0.0, width: self.extent.width as f32, height: self.extent.height as f32, min_depth: 0.0, max_depth: 1.0 };
            d.cmd_set_viewport(cmd, 0, &[vp]);
            d.cmd_set_scissor(cmd, 0, &[area]);
            self.frame = self.frame.wrapping_add(1);
            let mut push = [0u8; 16];
            push[..4].copy_from_slice(&(self.output as u32).to_ne_bytes());
            // (paper white: the UI layer's, blank here)
            push[4..8].copy_from_slice(&200f32.to_ne_bytes());
            push[8..12].copy_from_slice(&((self.frame % 64) as f32).to_ne_bytes());
            push[12..].copy_from_slice(&0u32.to_ne_bytes());
            d.cmd_push_constants(cmd, self.layout, vk::ShaderStageFlags::FRAGMENT, 0, &push);
            d.cmd_draw(cmd, 3, 1, 0, 0);
            d.cmd_end_rendering(cmd);
            barrier(d, cmd, image, vk::ImageLayout::COLOR_ATTACHMENT_OPTIMAL, vk::ImageLayout::PRESENT_SRC_KHR);
        }
    }

    /// Submit `cmd` (waiting for the image, signalling `fence`) and present.
    pub fn submit_present(&mut self, gpu: &Gpu, cmd: vk::CommandBuffer, index: u32, fence: vk::Fence) {
        let d = &gpu.device;
        unsafe {
            let waits = [self.acquired];
            let masks = [vk::PipelineStageFlags::ALL_COMMANDS];
            let cmds = [cmd];
            let signals = [self.render_done[index as usize]];
            let submit = vk::SubmitInfo::default().wait_semaphores(&waits).wait_dst_stage_mask(&masks).command_buffers(&cmds).signal_semaphores(&signals);
            d.queue_submit(gpu.queue, &[submit], fence).unwrap();
            let swaps = [self.swap];
            let idx = [index];
            let info = vk::PresentInfoKHR::default().wait_semaphores(&signals).swapchains(&swaps).image_indices(&idx);
            match self.loader.queue_present(gpu.queue, &info) {
                Ok(sub) => self.stale |= sub,
                Err(_) => self.stale = true,
            }
        }
    }

    fn drop_images(&mut self, gpu: &Gpu) {
        unsafe {
            for v in self.views.drain(..) {
                gpu.device.destroy_image_view(v, None);
            }
            for s in self.render_done.drain(..) {
                gpu.device.destroy_semaphore(s, None);
            }
        }
        self.images.clear();
    }

    /// Free everything (the GPU idle first).
    pub fn destroy(mut self, gpu: &Gpu) {
        unsafe {
            let d = &gpu.device;
            let _ = d.device_wait_idle();
            self.drop_images(gpu);
            if self.swap != vk::SwapchainKHR::null() {
                self.loader.destroy_swapchain(self.swap, None);
            }
            self.surface_loader.destroy_surface(self.surface, None);
            d.destroy_semaphore(self.acquired, None);
            d.destroy_pipeline(self.pipeline, None);
            d.destroy_pipeline_layout(self.layout, None);
            d.destroy_descriptor_pool(self.pool, None);
            d.destroy_descriptor_set_layout(self.set_layout, None);
            d.destroy_sampler(self.sampler, None);
            d.destroy_image_view(self.blank.2, None);
            d.destroy_image(self.blank.0, None);
            d.free_memory(self.blank.1, None);
        }
    }
}

/// The present pipeline for one swapchain format (the CRT app's, one output).
fn pipeline(gpu: &Gpu, layout: vk::PipelineLayout, format: vk::Format) -> vk::Pipeline {
    unsafe {
        let d = &gpu.device;
        let module = |b: &[u8]| {
            let w = ash::util::read_spv(&mut std::io::Cursor::new(b)).unwrap();
            d.create_shader_module(&vk::ShaderModuleCreateInfo::default().code(&w), None).unwrap()
        };
        let vs = module(include_bytes!("../../crt_gpu/shaders/spv/present_vert.spv"));
        let fs = module(include_bytes!("../../crt_gpu/shaders/spv/present_frag.spv"));
        let stages = [
            vk::PipelineShaderStageCreateInfo::default().stage(vk::ShaderStageFlags::VERTEX).module(vs).name(c"main"),
            vk::PipelineShaderStageCreateInfo::default().stage(vk::ShaderStageFlags::FRAGMENT).module(fs).name(c"main"),
        ];
        let vi = vk::PipelineVertexInputStateCreateInfo::default();
        let ia = vk::PipelineInputAssemblyStateCreateInfo::default().topology(vk::PrimitiveTopology::TRIANGLE_LIST);
        let vp = vk::PipelineViewportStateCreateInfo::default().viewport_count(1).scissor_count(1);
        let rs = vk::PipelineRasterizationStateCreateInfo::default().line_width(1.0).cull_mode(vk::CullModeFlags::NONE);
        let ms = vk::PipelineMultisampleStateCreateInfo::default().rasterization_samples(vk::SampleCountFlags::TYPE_1);
        let att = [vk::PipelineColorBlendAttachmentState::default().color_write_mask(vk::ColorComponentFlags::RGBA)];
        let cb = vk::PipelineColorBlendStateCreateInfo::default().attachments(&att);
        let dyn_states = [vk::DynamicState::VIEWPORT, vk::DynamicState::SCISSOR];
        let ds = vk::PipelineDynamicStateCreateInfo::default().dynamic_states(&dyn_states);
        let fmts = [format];
        let mut rendering = vk::PipelineRenderingCreateInfo::default().color_attachment_formats(&fmts);
        let info = vk::GraphicsPipelineCreateInfo::default()
            .stages(&stages)
            .vertex_input_state(&vi)
            .input_assembly_state(&ia)
            .viewport_state(&vp)
            .rasterization_state(&rs)
            .multisample_state(&ms)
            .color_blend_state(&cb)
            .dynamic_state(&ds)
            .layout(layout)
            .push_next(&mut rendering);
        let p = d.create_graphics_pipelines(vk::PipelineCache::null(), &[info], None).map_err(|e| e.1).unwrap()[0];
        d.destroy_shader_module(vs, None);
        d.destroy_shader_module(fs, None);
        p
    }
}

/// A 1×1 transparent image for the UI layer (`present.frag` mixes it in).
fn blank_image(gpu: &Gpu) -> (vk::Image, vk::DeviceMemory, vk::ImageView) {
    unsafe {
        let d = &gpu.device;
        let image = d
            .create_image(
                &vk::ImageCreateInfo::default()
                    .image_type(vk::ImageType::TYPE_2D)
                    .format(vk::Format::R8G8B8A8_UNORM)
                    .extent(vk::Extent3D { width: 1, height: 1, depth: 1 })
                    .mip_levels(1)
                    .array_layers(1)
                    .samples(vk::SampleCountFlags::TYPE_1)
                    .usage(vk::ImageUsageFlags::TRANSFER_DST | vk::ImageUsageFlags::SAMPLED),
                None,
            )
            .unwrap();
        let req = d.get_image_memory_requirements(image);
        let mem = d
            .allocate_memory(&vk::MemoryAllocateInfo::default().allocation_size(req.size).memory_type_index(gpu.memory_type(req.memory_type_bits, vk::MemoryPropertyFlags::DEVICE_LOCAL)), None)
            .unwrap();
        d.bind_image_memory(image, mem, 0).unwrap();
        let view = d.create_image_view(&vk::ImageViewCreateInfo::default().image(image).view_type(vk::ImageViewType::TYPE_2D).format(vk::Format::R8G8B8A8_UNORM).subresource_range(range()), None).unwrap();
        gpu.one_shot(|cmd| {
            barrier(d, cmd, image, vk::ImageLayout::UNDEFINED, vk::ImageLayout::TRANSFER_DST_OPTIMAL);
            d.cmd_clear_color_image(cmd, image, vk::ImageLayout::TRANSFER_DST_OPTIMAL, &vk::ClearColorValue { float32: [0.0; 4] }, &[range()]);
            barrier(d, cmd, image, vk::ImageLayout::TRANSFER_DST_OPTIMAL, vk::ImageLayout::SHADER_READ_ONLY_OPTIMAL);
        });
        (image, mem, view)
    }
}
