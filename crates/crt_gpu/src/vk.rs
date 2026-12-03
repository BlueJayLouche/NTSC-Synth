//! Thin Vulkan layer: device with ray query enabled, plus buffers.
//! Pass an existing device to `Gpu::from_existing` to share a host app's device.

use ash::{khr, vk};
use std::ffi::{c_char, CStr};

pub struct Gpu {
    pub entry: ash::Entry,
    pub instance: ash::Instance,
    pub physical: vk::PhysicalDevice,
    pub device: ash::Device,
    pub queue: vk::Queue,
    pub queue_family: u32,
    /// A second queue of the same family, for work that runs beside the frame (the room's
    /// sound). None where the family has one queue, or on a host's device.
    pub async_queue: Option<vk::Queue>,
    pub accel: khr::acceleration_structure::Device,
    pub mem_props: vk::PhysicalDeviceMemoryProperties,
    pub device_name: String,
    /// False when the device came from a host application.
    owned: bool,
    /// VK_EXT_memory_budget is enabled, so `vram_used` can answer.
    memory_budget: bool,
}

/// Device extensions the renderer needs. A host app must enable these.
pub fn required_device_extensions() -> Vec<*const c_char> {
    vec![
        khr::acceleration_structure::NAME.as_ptr(),
        khr::ray_query::NAME.as_ptr(),
        khr::deferred_host_operations::NAME.as_ptr(),
    ]
}

impl Gpu {
    /// Creates a Vulkan 1.3 device. `instance_exts` and `device_exts` add what
    /// the app needs on top, such as surface and swapchain support.
    pub fn new(instance_exts: &[*const c_char], device_exts: &[*const c_char]) -> Result<Self, String> {
        let entry = unsafe { ash::Entry::load() }.map_err(|e| format!("Vulkan loader not found: {e}"))?;
        Self::with_entry(entry, instance_exts, device_exts)
    }

    /// As `new`, through a given loader: Streamline's, for DLSS, puts itself in Vulkan's place.
    pub fn with_entry(entry: ash::Entry, instance_exts: &[*const c_char], device_exts: &[*const c_char]) -> Result<Self, String> {
        unsafe {
            let app = vk::ApplicationInfo::default()
                .application_name(c"CRT Simulator")
                .api_version(vk::API_VERSION_1_3);
            let mut exts = instance_exts.to_vec();
            let names: Vec<_> = entry
                .enumerate_instance_extension_properties(None)
                .map_err(|e| e.to_string())?
                .iter()
                .map(|p| CStr::from_ptr(p.extension_name.as_ptr()).to_owned())
                .collect();
            if !instance_exts.is_empty() && names.iter().any(|n| n.as_c_str() == ash::ext::swapchain_colorspace::NAME) {
                exts.push(ash::ext::swapchain_colorspace::NAME.as_ptr());
            }
            let info = vk::InstanceCreateInfo::default().application_info(&app).enabled_extension_names(&exts);
            let instance = entry.create_instance(&info, None).map_err(|e| e.to_string())?;

            let mut best = None;
            for p in instance.enumerate_physical_devices().map_err(|e| e.to_string())? {
                let ext: Vec<_> = instance
                    .enumerate_device_extension_properties(p)
                    .unwrap_or_default()
                    .iter()
                    .map(|e| CStr::from_ptr(e.extension_name.as_ptr()).to_owned())
                    .collect();
                if !ext.iter().any(|n| n.as_c_str() == khr::ray_query::NAME) {
                    continue;
                }
                let props = instance.get_physical_device_properties(p);
                let score = if props.device_type == vk::PhysicalDeviceType::DISCRETE_GPU { 2 } else { 1 };
                if best.map(|(s, _)| score > s).unwrap_or(true) {
                    best = Some((score, p));
                }
            }
            let physical = best.ok_or("No GPU with ray query support was found.")?.1;
            let memory_budget = instance
                .enumerate_device_extension_properties(physical)
                .unwrap_or_default()
                .iter()
                .any(|e| CStr::from_ptr(e.extension_name.as_ptr()) == ash::ext::memory_budget::NAME);
            let props = instance.get_physical_device_properties(physical);
            let device_name = CStr::from_ptr(props.device_name.as_ptr()).to_string_lossy().into_owned();
            let families = instance.get_physical_device_queue_family_properties(physical);
            let queue_family = families
                .iter()
                .position(|q| q.queue_flags.contains(vk::QueueFlags::GRAPHICS | vk::QueueFlags::COMPUTE))
                .ok_or("No graphics and compute queue.")? as u32;
            let two = families[queue_family as usize].queue_count >= 2;
            let prio: &[f32] = if two { &[1.0, 1.0] } else { &[1.0] };
            let queues = [vk::DeviceQueueCreateInfo::default().queue_family_index(queue_family).queue_priorities(prio)];
            let mut dexts = required_device_extensions();
            dexts.extend_from_slice(device_exts);
            if memory_budget {
                dexts.push(ash::ext::memory_budget::NAME.as_ptr());
            }
            let mut f12 = vk::PhysicalDeviceVulkan12Features::default().buffer_device_address(true);
            let mut f13 = vk::PhysicalDeviceVulkan13Features::default().dynamic_rendering(true).synchronization2(true);
            let mut fa = vk::PhysicalDeviceAccelerationStructureFeaturesKHR::default().acceleration_structure(true);
            let mut fr = vk::PhysicalDeviceRayQueryFeaturesKHR::default().ray_query(true);
            let info = vk::DeviceCreateInfo::default()
                .queue_create_infos(&queues)
                .enabled_extension_names(&dexts)
                .push_next(&mut f12)
                .push_next(&mut f13)
                .push_next(&mut fa)
                .push_next(&mut fr);
            let device = instance.create_device(physical, &info, None).map_err(|e| format!("Device: {e}"))?;
            let queue = device.get_device_queue(queue_family, 0);
            let async_queue = two.then(|| device.get_device_queue(queue_family, 1));
            let accel = khr::acceleration_structure::Device::new(&instance, &device);
            let mem_props = instance.get_physical_device_memory_properties(physical);
            Ok(Self { entry, instance, physical, device, queue, queue_family, async_queue, accel, mem_props, device_name, owned: true, memory_budget })
        }
    }

    /// Wraps a device owned by a host application. It must have
    /// [`required_device_extensions`], buffer device address, acceleration
    /// structure and ray query features, and Vulkan 1.3 synchronization2.
    pub fn from_existing(
        entry: ash::Entry,
        instance: ash::Instance,
        physical: vk::PhysicalDevice,
        device: ash::Device,
        queue: vk::Queue,
        queue_family: u32,
    ) -> Self {
        unsafe {
            let accel = khr::acceleration_structure::Device::new(&instance, &device);
            let mem_props = instance.get_physical_device_memory_properties(physical);
            let props = instance.get_physical_device_properties(physical);
            let device_name = CStr::from_ptr(props.device_name.as_ptr()).to_string_lossy().into_owned();
            Self { entry, instance, physical, device, queue, queue_family, async_queue: None, accel, mem_props, device_name, owned: false, memory_budget: false }
        }
    }

    /// Video memory this process uses now, in bytes, from VK_EXT_memory_budget: all device-local
    /// heaps. None when the extension isn't enabled (always so on a host's device).
    pub fn vram_used(&self) -> Option<u64> {
        if !self.memory_budget {
            return None;
        }
        let mut budget = vk::PhysicalDeviceMemoryBudgetPropertiesEXT::default();
        let mut props = vk::PhysicalDeviceMemoryProperties2::default().push_next(&mut budget);
        unsafe { self.instance.get_physical_device_memory_properties2(self.physical, &mut props) };
        let heaps = props.memory_properties.memory_heap_count as usize;
        let local = |i: usize| props.memory_properties.memory_heaps[i].flags.contains(vk::MemoryHeapFlags::DEVICE_LOCAL);
        Some((0..heaps).filter(|&i| local(i)).map(|i| budget.heap_usage[i]).sum())
    }

    pub fn has_memory_type(&self, bits: u32, flags: vk::MemoryPropertyFlags) -> bool {
        (0..self.mem_props.memory_type_count).any(|i| bits & (1 << i) != 0 && self.mem_props.memory_types[i as usize].property_flags.contains(flags))
    }

    pub fn memory_type(&self, bits: u32, flags: vk::MemoryPropertyFlags) -> u32 {
        (0..self.mem_props.memory_type_count)
            .find(|&i| bits & (1 << i) != 0 && self.mem_props.memory_types[i as usize].property_flags.contains(flags))
            .expect("no suitable memory type")
    }

    /// Runs one command buffer to completion. For setup work only.
    pub fn one_shot(&self, f: impl FnOnce(vk::CommandBuffer)) {
        unsafe {
            let d = &self.device;
            let pool = d
                .create_command_pool(&vk::CommandPoolCreateInfo::default().queue_family_index(self.queue_family), None)
                .unwrap();
            let cmd = d
                .allocate_command_buffers(
                    &vk::CommandBufferAllocateInfo::default().command_pool(pool).command_buffer_count(1),
                )
                .unwrap()[0];
            d.begin_command_buffer(cmd, &vk::CommandBufferBeginInfo::default()).unwrap();
            f(cmd);
            d.end_command_buffer(cmd).unwrap();
            let cmds = [cmd];
            let fence = d.create_fence(&vk::FenceCreateInfo::default(), None).unwrap();
            d.queue_submit(self.queue, &[vk::SubmitInfo::default().command_buffers(&cmds)], fence).unwrap();
            d.wait_for_fences(&[fence], true, u64::MAX).unwrap();
            d.destroy_fence(fence, None);
            d.destroy_command_pool(pool, None);
        }
    }
}

impl Drop for Gpu {
    fn drop(&mut self) {
        if self.owned {
            unsafe {
                let _ = self.device.device_wait_idle();
                self.device.destroy_device(None);
                self.instance.destroy_instance(None);
            }
        }
    }
}

pub struct Buf {
    pub buffer: vk::Buffer,
    pub memory: vk::DeviceMemory,
    pub size: u64,
    pub addr: u64,
    pub mapped: *mut u8,
}

// The mapped pointer is only touched between GPU frames.
unsafe impl Send for Buf {}

impl Buf {
    pub fn new(gpu: &Gpu, size: u64, usage: vk::BufferUsageFlags, host: bool) -> Self {
        Self::make(gpu, size, usage, host, false)
    }

    /// A buffer the CPU reads from. Ordinary shared memory is uncached, so reading much of it
    /// stalls the thread for many milliseconds. This asks for cached memory where there is any.
    pub fn readback(gpu: &Gpu, size: u64, usage: vk::BufferUsageFlags) -> Self {
        Self::make(gpu, size, usage, true, true)
    }

    fn make(gpu: &Gpu, size: u64, usage: vk::BufferUsageFlags, host: bool, cached: bool) -> Self {
        unsafe {
            let d = &gpu.device;
            let usage = usage | vk::BufferUsageFlags::SHADER_DEVICE_ADDRESS | vk::BufferUsageFlags::TRANSFER_DST | vk::BufferUsageFlags::TRANSFER_SRC;
            let buffer = d.create_buffer(&vk::BufferCreateInfo::default().size(size.max(16)).usage(usage), None).unwrap();
            let req = d.get_buffer_memory_requirements(buffer);
            let flags = if host {
                vk::MemoryPropertyFlags::HOST_VISIBLE | vk::MemoryPropertyFlags::HOST_COHERENT
            } else {
                vk::MemoryPropertyFlags::DEVICE_LOCAL
            };
            let mut af = vk::MemoryAllocateFlagsInfo::default().flags(vk::MemoryAllocateFlags::DEVICE_ADDRESS);
            let with_cache = flags | vk::MemoryPropertyFlags::HOST_CACHED;
            let kind = if cached && gpu.has_memory_type(req.memory_type_bits, with_cache) { with_cache } else { flags };
            let info = vk::MemoryAllocateInfo::default()
                .allocation_size(req.size)
                .memory_type_index(gpu.memory_type(req.memory_type_bits, kind))
                .push_next(&mut af);
            let memory = d.allocate_memory(&info, None).expect("out of GPU memory");
            d.bind_buffer_memory(buffer, memory, 0).unwrap();
            let addr = d.get_buffer_device_address(&vk::BufferDeviceAddressInfo::default().buffer(buffer));
            let mapped = if host {
                d.map_memory(memory, 0, vk::WHOLE_SIZE, vk::MemoryMapFlags::empty()).unwrap() as *mut u8
            } else {
                std::ptr::null_mut()
            };
            Self { buffer, memory, size, addr, mapped }
        }
    }

    /// Device-local buffer filled through a staging copy.
    pub fn with_data(gpu: &Gpu, data: &[u8], usage: vk::BufferUsageFlags) -> Self {
        let staging = Buf::new(gpu, data.len() as u64, vk::BufferUsageFlags::empty(), true);
        staging.write(data);
        let b = Buf::new(gpu, data.len() as u64, usage, false);
        gpu.one_shot(|cmd| unsafe {
            gpu.device.cmd_copy_buffer(cmd, staging.buffer, b.buffer, &[vk::BufferCopy::default().size(data.len() as u64)]);
        });
        staging.destroy(gpu);
        b
    }

    pub fn write(&self, data: &[u8]) {
        assert!(data.len() as u64 <= self.size && !self.mapped.is_null());
        unsafe { std::ptr::copy_nonoverlapping(data.as_ptr(), self.mapped, data.len()) }
    }

    pub fn destroy(&self, gpu: &Gpu) {
        unsafe {
            gpu.device.destroy_buffer(self.buffer, None);
            gpu.device.free_memory(self.memory, None);
        }
    }
}
