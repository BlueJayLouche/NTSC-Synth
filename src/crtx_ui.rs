//! CRTX in the receiver window (v0.8.104, DECISIONS 295): the switch above
//! the video, the view — the tube's newest frame (RGBA16F scRGB, read back
//! from its own Vulkan device: `ntsc_crtx`) drawn by a wgpu paint callback
//! into egui's pass, tone mapped for the SDR surface as the CRT Simulator's
//! `present.frag` does (highlight roll-off, sRGB, a step of dither) — the
//! camera and the set's power key by mouse, and the CRTX tab: the CRT
//! Simulator's own settings (its app's panel, less what the receiver owns:
//! test signal, sync holds, contrast / brightness, beam limiter, video
//! bandwidth; and less its room sound, DLSS and subpixel drawing).

use eframe::egui::{self, Color32, Rect, Sense};
use eframe::{egui_wgpu, wgpu};
use ntsc_core::pipeline;
use ntsc_crtx::crt_core::params::{RoomLight, CASE_CLEAR};
use ntsc_crtx::crt_core::MaskKind;
use ntsc_crtx::orbit::Orbit;
use ntsc_crtx::{Crtx, Frame, Phase, PowerState, Settings};
use std::sync::{Arc, Mutex};
use std::time::Instant;

/// The view's GPU objects (in egui-wgpu's callback resources).
struct ViewGpu {
    pipeline: wgpu::RenderPipeline,
    layout: wgpu::BindGroupLayout,
    sampler: wgpu::Sampler,
    uniform: wgpu::Buffer,
    /// The texture of the last frame, its bind group and size.
    tex: Option<(wgpu::Texture, wgpu::BindGroup, (u32, u32))>,
    frame: u32,
}

const SHADER: &str = r#"
struct U { frame: f32, srgb_target: f32, p0: f32, p1: f32 };
@group(0) @binding(0) var tex: texture_2d<f32>;
@group(0) @binding(1) var smp: sampler;
@group(0) @binding(2) var<uniform> u: U;
struct VO { @builtin(position) pos: vec4<f32>, @location(0) uv: vec2<f32> };
@vertex fn vs(@builtin(vertex_index) i: u32) -> VO {
    var p = array<vec2<f32>, 3>(vec2<f32>(-1.0, -1.0), vec2<f32>(3.0, -1.0), vec2<f32>(-1.0, 3.0));
    var o: VO;
    o.pos = vec4<f32>(p[i], 0.0, 1.0);
    o.uv = vec2<f32>((p[i].x + 1.0) * 0.5, 1.0 - (p[i].y + 1.0) * 0.5);
    return o;
}
fn oetf(c: vec3<f32>) -> vec3<f32> {
    return select(1.055 * pow(max(c, vec3<f32>(1e-6)), vec3<f32>(1.0 / 2.4)) - 0.055, c * 12.92, c <= vec3<f32>(0.0031308));
}
fn eotf(c: vec3<f32>) -> vec3<f32> {
    return select(pow((c + 0.055) / 1.055, vec3<f32>(2.4)), c / 12.92, c <= vec3<f32>(0.04045));
}
fn grain(p: vec2<f32>) -> f32 { return fract(52.9829189 * fract(dot(p, vec2<f32>(0.06711056, 0.00583715)))); }
@fragment fn fs(i: VO) -> @location(0) vec4<f32> {
    // present.frag, SDR: gentle highlight roll-off (a CRT's hot spots do not
    // clip harshly), sRGB, about one display step of changing noise
    var s = max(textureSample(tex, smp, i.uv).rgb, vec3<f32>(0.0));
    s = s / (1.0 + s / 6.0) * 1.1;
    let p = i.pos.xy + 5.588238 * u.frame;
    let d = vec3<f32>(grain(p) + grain(p + 37.0), grain(p + 71.0) + grain(p + 113.0), grain(p + 151.0) + grain(p + 199.0)) - 1.0;
    var o = oetf(clamp(s, vec3<f32>(0.0), vec3<f32>(1.0))) + d / 255.0;
    if (u.srgb_target > 0.5) {
        o = eotf(clamp(o, vec3<f32>(0.0), vec3<f32>(1.0)));
    }
    return vec4<f32>(o, 1.0);
}
"#;

/// Make the view's GPU objects (once, at start-up).
pub fn install(rs: &egui_wgpu::RenderState) {
    let d = &rs.device;
    let module = d.create_shader_module(wgpu::ShaderModuleDescriptor { label: Some("crtx view"), source: wgpu::ShaderSource::Wgsl(SHADER.into()) });
    let layout = d.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
        label: Some("crtx view"),
        entries: &[
            wgpu::BindGroupLayoutEntry {
                binding: 0,
                visibility: wgpu::ShaderStages::FRAGMENT,
                ty: wgpu::BindingType::Texture { sample_type: wgpu::TextureSampleType::Float { filterable: true }, view_dimension: wgpu::TextureViewDimension::D2, multisampled: false },
                count: None,
            },
            wgpu::BindGroupLayoutEntry { binding: 1, visibility: wgpu::ShaderStages::FRAGMENT, ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Filtering), count: None },
            wgpu::BindGroupLayoutEntry {
                binding: 2,
                visibility: wgpu::ShaderStages::FRAGMENT,
                ty: wgpu::BindingType::Buffer { ty: wgpu::BufferBindingType::Uniform, has_dynamic_offset: false, min_binding_size: None },
                count: None,
            },
        ],
    });
    let pl = d.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor { label: Some("crtx view"), bind_group_layouts: &[Some(&layout)], immediate_size: 0 });
    let pipeline = d.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
        label: Some("crtx view"),
        layout: Some(&pl),
        vertex: wgpu::VertexState { module: &module, entry_point: Some("vs"), compilation_options: Default::default(), buffers: &[] },
        fragment: Some(wgpu::FragmentState {
            module: &module,
            entry_point: Some("fs"),
            compilation_options: Default::default(),
            targets: &[Some(wgpu::ColorTargetState { format: rs.target_format, blend: None, write_mask: wgpu::ColorWrites::ALL })],
        }),
        primitive: wgpu::PrimitiveState::default(),
        depth_stencil: None,
        multisample: wgpu::MultisampleState::default(),
        multiview_mask: None,
        cache: None,
    });
    let sampler = d.create_sampler(&wgpu::SamplerDescriptor { mag_filter: wgpu::FilterMode::Linear, min_filter: wgpu::FilterMode::Linear, ..Default::default() });
    let uniform = d.create_buffer(&wgpu::BufferDescriptor { label: Some("crtx view"), size: 16, usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST, mapped_at_creation: false });
    rs.renderer.write().callback_resources.insert(ViewGpu { pipeline, layout, sampler, uniform, tex: None, frame: 0 });
}

/// One paint of the view: a new frame to upload (if any), then the draw.
struct ViewCallback {
    frame: Mutex<Option<Frame>>,
    give_back: Arc<ntsc_crtx::Shared>,
}

impl egui_wgpu::CallbackTrait for ViewCallback {
    fn prepare(&self, device: &wgpu::Device, queue: &wgpu::Queue, sd: &egui_wgpu::ScreenDescriptor, _enc: &mut wgpu::CommandEncoder, res: &mut egui_wgpu::CallbackResources) -> Vec<wgpu::CommandBuffer> {
        let _ = sd;
        let Some(g) = res.get_mut::<ViewGpu>() else { return Vec::new() };
        if let Some(f) = self.frame.lock().unwrap().take() {
            if g.tex.as_ref().map(|t| t.2) != Some((f.w, f.h)) {
                let tex = device.create_texture(&wgpu::TextureDescriptor {
                    label: Some("crtx frame"),
                    size: wgpu::Extent3d { width: f.w, height: f.h, depth_or_array_layers: 1 },
                    mip_level_count: 1,
                    sample_count: 1,
                    dimension: wgpu::TextureDimension::D2,
                    format: wgpu::TextureFormat::Rgba16Float,
                    usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
                    view_formats: &[],
                });
                let view = tex.create_view(&Default::default());
                let bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
                    label: Some("crtx frame"),
                    layout: &g.layout,
                    entries: &[
                        wgpu::BindGroupEntry { binding: 0, resource: wgpu::BindingResource::TextureView(&view) },
                        wgpu::BindGroupEntry { binding: 1, resource: wgpu::BindingResource::Sampler(&g.sampler) },
                        wgpu::BindGroupEntry { binding: 2, resource: g.uniform.as_entire_binding() },
                    ],
                });
                g.tex = Some((tex, bg, (f.w, f.h)));
            }
            let (tex, _, _) = g.tex.as_ref().unwrap();
            queue.write_texture(
                wgpu::TexelCopyTextureInfo { texture: tex, mip_level: 0, origin: wgpu::Origin3d::ZERO, aspect: wgpu::TextureAspect::All },
                bytemuck_u16(&f.texels),
                wgpu::TexelCopyBufferLayout { offset: 0, bytes_per_row: Some(f.w * 8), rows_per_image: Some(f.h) },
                wgpu::Extent3d { width: f.w, height: f.h, depth_or_array_layers: 1 },
            );
            self.give_back.give_back(f);
        }
        g.frame = g.frame.wrapping_add(1);
        let srgb = if g.pipeline_target_srgb() { 1.0f32 } else { 0.0 };
        let u = [(g.frame % 64) as f32, srgb, 0.0, 0.0];
        let mut b = [0u8; 16];
        for (i, v) in u.iter().enumerate() {
            b[i * 4..i * 4 + 4].copy_from_slice(&v.to_ne_bytes());
        }
        queue.write_buffer(&g.uniform, 0, &b);
        Vec::new()
    }

    fn paint(&self, _info: egui::PaintCallbackInfo, rp: &mut wgpu::RenderPass<'static>, res: &egui_wgpu::CallbackResources) {
        let Some(g) = res.get::<ViewGpu>() else { return };
        let Some((_, bg, _)) = g.tex.as_ref() else { return };
        rp.set_pipeline(&g.pipeline);
        rp.set_bind_group(0, bg, &[]);
        rp.draw(0..3, 0..1);
    }
}

impl ViewGpu {
    /// The surface takes linear values (an sRGB format encodes them).
    fn pipeline_target_srgb(&self) -> bool {
        SRGB_TARGET.load(std::sync::atomic::Ordering::Relaxed)
    }
}

static SRGB_TARGET: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);

/// The texels as bytes (u16 → its native-endian bytes: what the GPU reads).
fn bytemuck_u16(v: &[u16]) -> &[u8] {
    // SAFETY: u16 has no padding; the byte view covers exactly the same memory
    unsafe { std::slice::from_raw_parts(v.as_ptr() as *const u8, v.len() * 2) }
}

/// The CRTX state of the app.
pub struct CrtxUi {
    /// The switch above the video.
    pub on: bool,
    host: Option<Crtx>,
    /// What the tube thread gets (camera, size, speed and power are set
    /// every frame).
    pub set: Settings,
    orbit: Orbit,
    /// Construction being edited ("Apply and rebuild" takes it).
    draft: (ntsc_crtx::crt_core::TubeParams, ntsc_crtx::crt_core::mesh::Cabinet),
    /// Wheel steps not yet played out (a step takes a moment), the last UI
    /// frame's time, the left press (to tell a click on the power key from
    /// a turn of the camera).
    zoom_left: f32,
    last_t: Option<Instant>,
    /// The set's state when CRTX was closed, and when (it cools meanwhile).
    parked: Option<(PowerState, Instant)>,
    /// The newest frame taken from the tube, not yet drawn.
    pending: Option<Frame>,
    /// The view's GPU objects are installed (a wgpu surface).
    gpu: bool,
    /// RTX sound: the wave solver changes the tube thread asked for, applied.
    wave_applied: u32,
    /// HDR (Windows): the tube draws straight to a child window over the
    /// video (`native`), on the view's window (by title); counted windows;
    /// the view was drawn this frame; windows left behind (detach, close)
    /// with the tube that may still present to them, destroyed once it has
    /// moved on.
    pub direct: bool,
    child: Option<Child>,
    gen: u32,
    drawn: bool,
    retired: Vec<(Child, Arc<ntsc_crtx::Shared>)>,
    /// (v0.8.156) Where the view was drawn this frame (its window's viewport, its rectangle), and
    /// the holes cut in the child window for what egui draws over it (the child's number, its
    /// size, the holes): `uncover`.
    view_at: Option<(egui::ViewportId, Rect)>,
    cut: (u32, (i32, i32), Vec<[i32; 5]>),
}

/// The child window the tube presents to: its handle, its parent's, its
/// number, its place (physical pixels) and whether it shows.
#[derive(Clone, Copy)]
struct Child {
    hwnd: isize,
    parent: isize,
    gen: u32,
    rect: (i32, i32, i32, i32),
    shown: bool,
}

impl CrtxUi {
    pub fn new(rs: Option<&egui_wgpu::RenderState>) -> Self {
        if let Some(rs) = rs {
            install(rs);
            SRGB_TARGET.store(rs.target_format.is_srgb(), std::sync::atomic::Ordering::Relaxed);
        }
        let set = Settings::default();
        let draft = (set.tube.clone(), set.cabinet);
        CrtxUi { on: false, host: None, set, orbit: Orbit::default(), draft, zoom_left: 0.0, last_t: None, parked: None, pending: None, gpu: rs.is_some(), wave_applied: 0, direct: cfg!(windows), child: None, gen: 0, drawn: false, retired: Vec::new(), view_at: None, cut: (0, (0, 0), Vec::new()) }
    }

    /// Open or close CRTX: the tube thread starts (the set switched on from
    /// how warm it still is) or stops; the receiver's drive goes to it.
    pub fn set_on(&mut self, on: bool, shared: &pipeline::Shared) {
        if on == self.host.is_some() {
            self.on = on;
            return;
        }
        self.on = on;
        if on {
            let power = self.parked.take().map_or(PowerState::default(), |(p, t)| p.cooled(t.elapsed().as_secs_f32()));
            self.set.power = true;
            let host = Crtx::start(self.set.clone(), power);
            *shared.crtx.lock().unwrap() = Some(host.shared.clone());
            self.host = Some(host);
        } else {
            *shared.crtx.lock().unwrap() = None;
            if let Some(mut h) = self.host.take() {
                let p = h.shared.status.lock().unwrap().power;
                self.parked = Some((p, Instant::now()));
                self.retire(&h.shared);
                h.stop();
            }
            self.pending = None;
        }
    }

    /// The child window goes out of use: hidden now, destroyed once the
    /// tube (`sh`) presents elsewhere or has ended.
    fn retire(&mut self, sh: &Arc<ntsc_crtx::Shared>) {
        if let Some(mut c) = self.child.take() {
            native::show(c.hwnd, false);
            c.shown = false;
            self.retired.push((c, sh.clone()));
        }
        self.set.window = None;
    }

    /// At exit: the tube thread stops and is waited for (it lets the GPU
    /// finish and frees its device).
    pub fn shutdown(&mut self, shared: &pipeline::Shared) {
        *shared.crtx.lock().unwrap() = None;
        if let Some(mut h) = self.host.take() {
            self.retire(&h.shared);
            h.stop_wait(std::time::Duration::from_secs(2));
        }
        // (the windows go with the process)
        for (c, _) in self.retired.drain(..) {
            native::destroy(c.hwnd);
        }
        self.on = false;
    }

    /// Every UI frame: the camera's smooth zoom, the settings to the tube
    /// (with the speed slider), the newest frame taken.
    pub fn tick(&mut self, speed: f64) {
        let now = Instant::now();
        let dt = self.last_t.map_or(0.0, |t| (now - t).as_secs_f32()).min(0.25);
        self.last_t = Some(now);
        let tube = self.tube_now();
        if self.zoom_left != 0.0 {
            let share = 1.0 - (-dt / 0.08).exp();
            let step = if self.zoom_left.abs() < 1e-4 { self.zoom_left } else { self.zoom_left * share };
            self.orbit.zoom(&tube, step);
            self.zoom_left -= step;
        }
        self.set.camera = self.orbit.camera();
        self.set.speed = speed;
        self.view_at = None;
        // the child window: hidden when the view was not drawn last frame
        // (closed tab layout, video moved); windows left behind destroyed
        // once their tube presents elsewhere or has ended
        if !std::mem::take(&mut self.drawn) {
            if let Some(c) = self.child.as_mut().filter(|c| c.shown) {
                native::show(c.hwnd, false);
                c.shown = false;
            }
        }
        self.retired.retain(|(c, sh)| {
            let gone = sh.finished.load(std::sync::atomic::Ordering::Relaxed) || sh.status.lock().unwrap().window_seen > c.gen;
            if gone {
                native::destroy(c.hwnd);
            }
            !gone
        });
        if !self.direct {
            if let Some(h) = &self.host {
                let sh = h.shared.clone();
                self.retire(&sh);
            }
        }
        // RTX sound: the wave solver was too slow on this GPU — a coarser
        // grid, then off (the CRT app changes its own settings the same way)
        if let Some(h) = &self.host {
            let (n, grid, off) = h.shared.status.lock().unwrap().sound.wave_change;
            if n > self.wave_applied {
                self.wave_applied = n;
                if off {
                    self.set.live.sound_wave = false;
                } else {
                    self.set.live.sound_wave_grid = grid;
                }
            }
        }
        if let Some(h) = &self.host {
            *h.shared.settings.lock().unwrap() = self.set.clone();
            if let Some(f) = h.shared.take_frame() {
                if let Some(old) = self.pending.replace(f) {
                    h.shared.give_back(old);
                }
            }
        }
    }

    /// The tube as built (calibrated), else as set.
    fn tube_now(&self) -> ntsc_crtx::crt_core::TubeParams {
        self.host.as_ref().and_then(|h| h.shared.status.lock().unwrap().tube.clone()).unwrap_or_else(|| self.set.tube.clone())
    }

    fn status(&self) -> ntsc_crtx::Status {
        self.host.as_ref().map(|h| h.shared.status.lock().unwrap().clone()).unwrap_or_default()
    }

    /// The view in `rect` of the window titled `window` (the whole
    /// rectangle: the camera frames it): the tube's picture, the mouse on
    /// it, the start-up message over it.
    pub fn view(&mut self, ui: &mut egui::Ui, rect: Rect, window: &str) {
        let ppp = ui.ctx().pixels_per_point();
        self.view_at = Some((ui.ctx().viewport_id(), rect));
        self.set.size = (((rect.width() * ppp).round() as u32).max(16), ((rect.height() * ppp).round() as u32).max(16));
        // (the caller laid the rectangle out already: only its input here)
        let resp = ui.interact(rect, ui.scope_id().with("crtx_view"), Sense::click_and_drag());
        ui.painter().rect_filled(rect, 0.0, Color32::BLACK);
        let Some(sh) = self.host.as_ref().map(|h| h.shared.clone()) else { return };
        // HDR, Windows: the tube presents to a child window over the rectangle
        // (made on this window; moved, sized and shown once the tube draws
        // there; the mouse goes through it to this window)
        let mut direct_shown = false;
        if self.direct {
            self.drawn = true;
            if let Some(parent) = native::find_own_window(window) {
                if self.child.is_none_or(|c| c.parent != parent) {
                    self.retire(&sh);
                    if let Some(hwnd) = native::create(parent) {
                        self.gen += 1;
                        self.child = Some(Child { hwnd, parent, gen: self.gen, rect: (0, 0, 0, 0), shown: false });
                        self.set.window = Some(ntsc_crtx::present::Window { hinstance: native::hinstance(), hwnd, gen: self.gen });
                    }
                }
            }
            let st = sh.status.lock().unwrap();
            let live = st.window_gen == self.gen && st.presented > 0 && st.phase == Phase::Running;
            drop(st);
            if let Some(c) = self.child.as_mut() {
                let r = ((rect.left() * ppp).round() as i32, (rect.top() * ppp).round() as i32, (rect.width() * ppp).round() as i32, (rect.height() * ppp).round() as i32);
                if r != c.rect || live != c.shown {
                    native::place(c.hwnd, r, live);
                    c.rect = r;
                    c.shown = live;
                }
                direct_shown = live;
            }
        }
        if self.gpu && !direct_shown {
            let cb = ViewCallback { frame: Mutex::new(self.pending.take()), give_back: sh.clone() };
            ui.painter().add(egui_wgpu::Callback::new_paint_callback(rect, cb));
        }
        // the mouse, as the CRT app: left drag turns round the focus (Ctrl with
        // the magnet on: moves the magnet), middle drag turns where the camera
        // stands, right drag pans, the wheel zooms (Shift: finely); a click on
        // the set's power key switches it
        let tube = self.tube_now();
        let d = resp.drag_delta() * ppp;
        let ctrl = ui.input(|i| i.modifiers.ctrl);
        if resp.dragged_by(egui::PointerButton::Primary) {
            if ctrl && self.set.live.magnet_on {
                self.set.live.magnet_pos = self.orbit.drag_point(self.set.live.magnet_pos, d.x, d.y);
            } else {
                self.orbit.turn(&tube, d.x, d.y);
            }
        } else if resp.dragged_by(egui::PointerButton::Middle) {
            self.orbit.look(d.x, d.y);
        } else if resp.dragged_by(egui::PointerButton::Secondary) {
            self.orbit.pan(d.x, d.y);
        }
        if resp.hovered() {
            // (wheel lines as they come, pixel deltas / 60 as the CRT app; a
            // Shift wheel may arrive as horizontal)
            let (lines, shift) = ui.input(|i| {
                let mut l = 0.0;
                for e in &i.events {
                    if let egui::Event::MouseWheel { unit, delta, .. } = e {
                        let v = delta.y + if i.modifiers.shift { delta.x } else { 0.0 };
                        l += match unit {
                            egui::MouseWheelUnit::Line => v,
                            egui::MouseWheelUnit::Point => v / 60.0,
                            egui::MouseWheelUnit::Page => v * 3.0,
                        };
                    }
                }
                (l, i.modifiers.shift)
            });
            if lines != 0.0 {
                let step = if shift { 0.015 } else { 0.1 };
                self.zoom_left += (lines * step).clamp(-0.5, 0.5);
            }
        }
        if resp.clicked() {
            if let Some(p) = resp.interact_pointer_pos() {
                let at = ((p.x - rect.left()) * ppp, (p.y - rect.top()) * ppp);
                if self.orbit.on_power_key((rect.width() * ppp, rect.height() * ppp), at, &tube, &self.set.cabinet) {
                    self.set.power = !self.set.power;
                }
            }
        }
        // start-up / failure, over the picture
        let st = sh.status.lock().unwrap().phase.clone();
        let msg = match st {
            Phase::Starting => Some("CRTX: starting the GPU…".to_string()),
            Phase::Calibrating => Some("CRTX: factory setup of the tube (calibration)…".to_string()),
            Phase::Compiling => Some("CRTX: compiling shaders (the first start after an update takes about 15 s)…".to_string()),
            Phase::Failed(e) => Some(format!("CRTX cannot run: {e}")),
            Phase::Running => (!self.gpu).then(|| "CRTX needs the wgpu display".to_string()),
        };
        if let Some(m) = msg {
            ui.painter().text(rect.center(), egui::Align2::CENTER_CENTER, m, egui::FontId::proportional(16.0), Color32::from_gray(200));
        }
    }

    /// (v0.8.156, owner: "Display bug where CRTX is being drawn over the settings menu") At the
    /// end of a frame of the window the view is in (`ctx`): where egui draws a menu, a popup, a
    /// tooltip or a window over the view, the child window the tube presents to (HDR, Windows) is
    /// cut away — its region the view less those rectangles, rounded as they are — so the
    /// program's window shows there. A child window is always above its parent's own drawing: they
    /// were hidden behind the picture (DECISIONS 296's known cost). Set again only when the holes
    /// or the child's size change.
    pub fn uncover(&mut self, ctx: &egui::Context) {
        let Some((vp, view)) = self.view_at else { return };
        let Some(c) = self.child else { return };
        if vp != ctx.viewport_id() {
            return;
        }
        let h = holes(&overlays(ctx, view), c.rect, ctx.pixels_per_point());
        let key = (c.gen, (c.rect.2, c.rect.3), h);
        if key != self.cut {
            native::cut(c.hwnd, key.1, &key.2);
            self.cut = key;
        }
    }

    /// The CRTX tab: the tube's state and its settings.
    pub fn tab(&mut self, ui: &mut egui::Ui) {
        if self.host.is_none() {
            ui.weak("CRTX is closed: the CRTX button above the video opens it.");
            return;
        }
        let st = self.status();
        ui.label(format!("{} · {:?}", st.device, st.phase));
        let budget = 1000.0 / st.fps.max(1.0) as f32;
        let tm = st.timings;
        let gpu_ms: f32 = st.profile.iter().filter(|p| p.0 != ntsc_crtx::crt_gpu::GAP_LABEL).map(|p| p.1).sum();
        ui.label(format!(
            "{:.1} ms a frame (slowest recent {:.1}) · budget used: GPU {:.0} %, tube CPU (advance) {:.0} %",
            st.frame_ms,
            st.slowest_ms,
            gpu_ms / budget * 100.0,
            st.advance_ms / budget * 100.0
        ));
        ui.label(format!(
            "H {:.2} kHz, V {:.2} Hz, {:.1} kV, {:.2} mA · drive: {} fields queued, ran out {} ×, jumped {} ×",
            st.stats.h_freq / 1000.0,
            st.stats.v_freq,
            st.stats.anode_kv,
            st.stats.avg_current * 1000.0,
            st.queued,
            st.starved,
            st.jumps
        ));
        if tm.bake < 1.0 && st.phase == Phase::Running {
            ui.colored_label(Color32::from_rgb(120, 200, 255), format!("Baking light: {:.0} %", tm.bake * 100.0));
        }
        ui.horizontal(|ui| {
            if ui.button(if self.set.power { "Power off" } else { "Power on" }).on_hover_text("The set's power switch (also the power key on the set, under the screen's right side)").clicked() {
                self.set.power = !self.set.power;
            }
            if ui.button("Degauss").clicked() {
                self.set.degauss += 1;
            }
            if ui.button("Reset view").clicked() {
                self.orbit = Orbit::default();
                self.zoom_left = 0.0;
            }
        });
        ui.weak("Drag: turn · middle drag: look · right drag: move · wheel: zoom (Shift: finely). Speed: the top bar's slider.");
        let live = &mut self.set.live;

        egui::CollapsingHeader::new("Display").default_open(true).show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.label("Tube frames per field").on_hover_text(
                    "The tube is drawn a whole number of times per field of the TV's system (59.94 or 50 a second), so every frame takes the same share of each field and the frames hold still against the scan. A free rate (60 against 59.94) beats with the fields into slow bands. Auto: the fewest that make 59.94 or more frames a second (NTSC 1, PAL 2: 100 a second).",
                );
                ui.selectable_value(&mut self.set.per_field, 0, "Auto");
                for k in 1..=4u32 {
                    ui.selectable_value(&mut self.set.per_field, k, k.to_string());
                }
                ui.weak(format!("= {:.2} frames a second", st.fps));
            });
            ui.horizontal(|ui| {
                ui.label("Render size");
                for (name, v) in [("100%", 1.0), ("75%", 0.75), ("50%", 0.5)] {
                    if ui.selectable_label(self.set.render_scale == v, name).clicked() {
                        self.set.render_scale = v;
                    }
                }
            });
            crate::ui_kit::toggle(ui, &mut live.show_retrace, "Show retrace lines");
            // HDR: the tube draws straight to the display (Windows)
            ui.add_enabled(cfg!(windows), crate::ui_kit::Toggle::new(&mut self.direct, "Draw straight to the display (HDR)")).on_hover_text(
                "The tube presents its picture itself, in a window of its own over the video (as the CRT Simulator's app does): HDR when Windows has HDR on for the display — scRGB, else HDR10 — and no copy back through this program. Off: the picture is copied back and drawn by this program's window, tone mapped to SDR. Menus and tooltips that open over the picture are hidden behind it while this is on.",
            );
            ui.add_enabled(self.direct, crate::ui_kit::Toggle::new(&mut self.set.hdr, "Allow HDR"));
            let out = match (&st.output, &st.present_error) {
                (_, Some(e)) if self.direct => format!("Output: SDR, copied back ({e})"),
                (Some(o), _) if self.direct && st.window_gen == self.gen => format!("Output: {}, {} × {}", o.name(), st.render.0, st.render.1),
                _ => "Output: SDR, copied back to this program's window".to_string(),
            };
            ui.weak(out);
        });

        // the virtual camera (v0.8.108, DECISIONS 299)
        egui::CollapsingHeader::new("Virtual camera").show(ui, |ui| {
            let v = &mut self.set.vcam;
            crate::ui_kit::toggle(ui, &mut v.on, "On").on_hover_text(
                "A second camera in the room, drawn after the view's: the same room and tube from where it stands. Its picture feeds the patch's CRTX camera source (Io), e.g. CRTX camera → Camera (tube / CCD) → Encoder → TV: video feedback. It costs the GPU a second picture (the emit, camera and glare passes again; \"camera 2\" in the GPU profile).",
            );
            ui.add_enabled_ui(v.on, |ui| {
                // (no smart aim: it rounds a dragged value to "nice" numbers,
                // centimetres and whole degrees, and the camera jumped
                // between them; the camera glides after them, vcam::Follow)
                ui.add(crate::ui_kit::Slider::new(&mut v.pos[0], -2.5..=2.5).text("X (m, right)").fixed_decimals(3).smart_aim(false));
                ui.add(crate::ui_kit::Slider::new(&mut v.pos[1], -1.2..=1.8).text("Y (m, up)").fixed_decimals(3).smart_aim(false));
                ui.add(crate::ui_kit::Slider::new(&mut v.pos[2], -1.0..=4.0).text("Z (m, out of the screen)").fixed_decimals(3).smart_aim(false));
                ui.add(crate::ui_kit::Slider::new(&mut v.pan, -180.0..=180.0).text("Pan (°, + right)").fixed_decimals(2).smart_aim(false));
                ui.add(crate::ui_kit::Slider::new(&mut v.tilt, -89.0..=89.0).text("Tilt (°, + up)").fixed_decimals(2).smart_aim(false));
                ui.add(crate::ui_kit::Slider::new(&mut v.twist, -180.0..=180.0).text("Twist (°, + clockwise)").fixed_decimals(2).smart_aim(false));
                ui.add(crate::ui_kit::Slider::new(&mut v.fov, 2.0..=90.0).logarithmic(true).text("Field of view (°)").fixed_decimals(2).smart_aim(false));
                ui.horizontal(|ui| {
                    ui.label("Picture");
                    for sz in ntsc_crtx::vcam::SIZES {
                        ui.selectable_value(&mut v.size, sz, format!("{} × {}", sz.0, sz.1));
                    }
                });
                ui.horizontal(|ui| {
                    if ui.button("From the view").on_hover_text("Put the camera where the view is, looking where it looks").clicked() {
                        v.take_from(&self.set.camera);
                    }
                    if ui.button("Aim at the screen").clicked() {
                        v.aim_at_screen();
                    }
                    if ui.button("Reset").clicked() {
                        *v = ntsc_crtx::vcam::VCam { on: true, ..Default::default() };
                    }
                });
                ui.weak(format!("{} pictures taken", st.vcam_shots));
            });
        });

        // the tube camera behind the virtual camera's lens (v0.8.109,
        // DECISIONS 300): what it is doing, and its debug view
        egui::CollapsingHeader::new("Tube camera").show(ui, |ui| {
            let ts = ntsc_crtx::tubecam::STATUS.lock().unwrap().clone();
            if ts.running {
                ui.label(format!("{}: three tubes reading, {} fields so far · iris f/{:.1}", ts.tube, ts.fields, ts.f_number));
                ui.weak(format!(
                    "Set up as a technician would: focus {:.1} G, spot σ {:.1} µm at the centre (the gun's crossover σ {:.1} µm fitted for it), {:.0} s of tracing",
                    ts.focus_gauss, ts.spot_um, ts.crossover_um, ts.setup_s
                ));
                ui.weak(format!(
                    "GPU last frame: optics {:.1} ms, target {:.1} ms, debug view {:.1} ms (the optics get what the frame has left, up to the source's share)",
                    ts.gpu_ms[0], ts.gpu_ms[1], ts.gpu_ms[2]
                ));
                ui.weak(format!(
                    "Target: {} × {} elements a tube. Optics: {:.1} M ray queries a frame, {} rays a cell; the layer takes at once / in all: R {:.0} / {:.0} %, G {:.0} / {:.0} %, B {:.0} / {:.0} %",
                    ts.elements.0, ts.elements.1, ts.rays as f64 / 1e6, ts.rays_per_cell,
                    ts.absorbed[0][0] * 100.0, ts.absorbed[0][1] * 100.0, ts.absorbed[1][0] * 100.0, ts.absorbed[1][1] * 100.0, ts.absorbed[2][0] * 100.0, ts.absorbed[2][1] * 100.0
                ));
            } else if !ts.note.is_empty() {
                ui.label(ts.note.clone());
            } else {
                ui.weak("Off: the patch's CRTX camera source picks the pickup (Saticon or vidicon) and its settings; the virtual camera is its lens.");
            }
            let d = &mut self.set.tube_debug;
            crate::ui_kit::toggle(ui, &mut d.on, "Show it in the room").on_hover_text(
                "Draws the tube camera into this picture at true size, where it is: the lens's point and its view's corner rays, the image the lens forms on the target (lines to its corners), the tube's glass, mesh, electrodes, focus coil and yoke wires as the model has them, the electrons' paths traced for the beam's landing tables, where the beam is now, and the light's rays the optics traced this frame (from the brightest cell of the tube chosen). On top of the picture (no depth). Fly the view close to the camera to see it (it is a few centimetres across).",
            );
            ui.add_enabled_ui(d.on, |ui| {
                ui.horizontal(|ui| {
                    crate::ui_kit::toggle(ui, &mut d.camera, "Camera");
                    crate::ui_kit::toggle(ui, &mut d.tube_parts, "Tube");
                    crate::ui_kit::toggle(ui, &mut d.electrons, "Electrons");
                    crate::ui_kit::toggle(ui, &mut d.rays, "Light rays");
                });
                ui.horizontal(|ui| {
                    ui.label("Rays of the tube");
                    for (k, name) in ["R", "G", "B"].iter().enumerate() {
                        ui.selectable_value(&mut d.tube, k, *name);
                    }
                });
            });
        });

        egui::CollapsingHeader::new("Deflection").show(ui, |ui| {
            ui.add(crate::ui_kit::Slider::new(&mut live.h_size, 0.7..=1.2).text("H size"));
            ui.add(crate::ui_kit::Slider::new(&mut live.v_size, 0.7..=1.2).text("V size"));
            ui.add(crate::ui_kit::Slider::new(&mut live.h_shift, -0.2..=0.2).text("H shift"));
            ui.add(crate::ui_kit::Slider::new(&mut live.v_shift, -0.2..=0.2).text("V shift"));
            ui.add(crate::ui_kit::Slider::new(&mut live.s_correction, 0.0..=1.2).text("S-correction"));
            ui.add(crate::ui_kit::Slider::new(&mut live.pincushion, 0.0..=1.5).text("Pincushion correction"));
        });

        egui::CollapsingHeader::new("Electron beam").show(ui, |ui| {
            ui.add(crate::ui_kit::Slider::new(&mut live.gamma, 1.8..=3.0).text("Gun gamma"));
            ui.add(crate::ui_kit::Slider::new(&mut live.peak_current, 0.0002..=0.004).logarithmic(true).text("Peak gun current (A)"));
            ui.add(crate::ui_kit::Slider::new(&mut live.spot_sigma, 0.0001..=0.0015).text("Spot size (m)"));
            ui.add(crate::ui_kit::Slider::new(&mut live.spot_bloom, 0.0..=4.0).text("Blooming"));
            ui.add(crate::ui_kit::Slider::new(&mut live.focus, 0.9..=1.1).text("Focus"));
            ui.add(crate::ui_kit::Slider::new(&mut live.dynamic_focus, 0.0..=1.2).text("Dynamic focus"));
            ui.add(crate::ui_kit::Slider::new(&mut live.dynamic_convergence, 0.0..=1.1).text("Dynamic convergence"));
            ui.add(crate::ui_kit::Slider::new(&mut live.static_convergence[0], -0.004..=0.004).text("Static convergence H"));
            ui.add(crate::ui_kit::Slider::new(&mut live.static_convergence[1], -0.004..=0.004).text("Static convergence V"));
            ui.add(crate::ui_kit::Slider::new(&mut live.eht_impedance, 0.0..=4.0e6).text("EHT impedance"));
            ui.add(crate::ui_kit::Slider::new(&mut live.earth_field[0], -2e-4..=2e-4).text("Stray field X (T)"));
            ui.add(crate::ui_kit::Slider::new(&mut live.earth_field[1], -2e-4..=2e-4).text("Stray field Y (T)"));
            ui.add(crate::ui_kit::Slider::new(&mut live.earth_field[2], -2e-4..=2e-4).text("Stray field Z (T)"));
            ui.add(crate::ui_kit::Slider::new(&mut live.doming, 0.0..=8.0).text("Mask doming"));
            crate::ui_kit::toggle(ui, &mut live.xray, "X-ray view of beams");
            ui.add_enabled(live.xray, crate::ui_kit::Toggle::new(&mut live.xray_stops_on_mask, "X-ray beams stop on the mask"));
            ui.weak("The beam limiter, contrast, brightness and the video bandwidth are the receiver's (Receiver tab).");
        });

        egui::CollapsingHeader::new("Screen").show(ui, |ui| {
            ui.add(crate::ui_kit::Slider::new(&mut live.screen_matte, 0.0..=1.0).text("Matte screen"));
            ui.add(crate::ui_kit::Slider::new(&mut live.slot_glow, 0.0..=1.0).text("Glow round bright slots"));
            crate::ui_kit::toggle(ui, &mut live.screen_exact_coverage, "Exact pixel coverage on the screen");
            ui.add(crate::ui_kit::Slider::new(&mut live.screen_wave_keep, 0.0..=1.0).text("Slow wave contrast"));
            ui.add(crate::ui_kit::Slider::new(&mut live.screen_wave_colour, 0.0..=1.0).text("Slow wave colour"));
            crate::ui_kit::toggle(ui, &mut live.screen_no_wide_waves, "Fine vertical lines only (no rings)");
            crate::ui_kit::toggle(ui, &mut live.even_columns, "Even brightness across columns");
            crate::ui_kit::toggle(ui, &mut live.spot_follows_zoom, "Spot size follows zoom (thin up close)");
            ui.add(crate::ui_kit::Slider::new(&mut live.screen_moire, 0.0..=1.0).text("Moire"));
            ui.add(crate::ui_kit::Slider::new(&mut live.screen_edge_glow, 0.0..=1.0).text("Screen edge glow"));
            crate::ui_kit::toggle(ui, &mut live.halation, "Halation in the glass");
            crate::ui_kit::toggle(ui, &mut live.ray_reflection, "Ray traced screen light on the panel");
            crate::ui_kit::toggle(ui, &mut live.edge_smoothing, "Edge smoothing");
            crate::ui_kit::toggle(ui, &mut live.half_res_room, "Room at half resolution (faster)");
            crate::ui_kit::toggle(ui, &mut live.spectral_table, "Spectral table");
        });

        egui::CollapsingHeader::new("Electrons").show(ui, |ui| {
            crate::ui_kit::toggle(ui, &mut live.electron_scatter, "Electron scatter haze");
            ui.add_enabled(live.electron_scatter, crate::ui_kit::Toggle::new(&mut live.haze_calibrated, "Calibrated black level (135:1)"));
            crate::ui_kit::toggle(ui, &mut live.show_scatter, "Show scatter paths (amber screen, cyan mask)");
        });

        egui::CollapsingHeader::new("RTX sound (made for headphones)").show(ui, |ui| {
            sound_ui(ui, live, &mut self.set.test_sound, &st.sound, &self.orbit);
        });

        egui::CollapsingHeader::new("Yoke and magnet").show(ui, |ui| {
            let mut wound = self.draft.0.yoke_windings;
            if crate::ui_kit::toggle(ui, &mut wound, "Yoke field from real windings (rebuilds the tube)").changed() {
                self.draft.0.yoke_windings = wound;
                self.set.tube = self.draft.0.clone();
                self.set.rebuild += 1;
            }
            ui.add(crate::ui_kit::Slider::new(&mut live.yoke_rotation, -5.0..=5.0).text("Yoke rotation (deg)"));
            ui.add(crate::ui_kit::Slider::new(&mut live.yoke_shift[0], -0.004..=0.004).text("Yoke shift X (m)"));
            ui.add(crate::ui_kit::Slider::new(&mut live.yoke_shift[1], -0.004..=0.004).text("Yoke shift Y (m)"));
            crate::ui_kit::toggle(ui, &mut live.magnet_on, "Magnet near the set");
            ui.add(crate::ui_kit::Slider::new(&mut live.magnet_pos[0], -0.6..=0.6).text("Magnet X (m)"));
            ui.add(crate::ui_kit::Slider::new(&mut live.magnet_pos[1], -0.45..=0.45).text("Magnet Y (m)"));
            ui.add(crate::ui_kit::Slider::new(&mut live.magnet_pos[2], -0.6..=0.4).text("Magnet Z (m), + is in front"));
            ui.add(crate::ui_kit::Slider::new(&mut live.magnet_strength, -20.0..=20.0).text("Magnet strength (A m²)"));
            crate::ui_kit::toggle(ui, &mut live.show_magnet, "Show magnet and shielding rays");
            ui.weak("Hold Ctrl and drag on the picture to move the magnet. Degauss clears the mask.");
        });

        egui::CollapsingHeader::new("Room").show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.selectable_value(&mut live.room_mode, RoomLight::Off, "Dark");
                ui.selectable_value(&mut live.room_mode, RoomLight::Sun, "Sun");
                ui.selectable_value(&mut live.room_mode, RoomLight::Lamp, "Lamp");
            });
            crate::ui_kit::toggle(ui, &mut live.room_walls, "Walls");
            ui.add(crate::ui_kit::Slider::new(&mut live.room_light, 0.1..=4.0).logarithmic(true).text("Light strength"));
            ui.add(crate::ui_kit::Slider::new(&mut live.day_hour, 5.0..=20.5).text("Time of day (h)"));
            ui.add(crate::ui_kit::Slider::new(&mut live.sun_azimuth, -180.0..=180.0).text("Sun direction (deg)"));
            ui.add(crate::ui_kit::Slider::new(&mut live.screen_light, 0.25..=16.0).logarithmic(true).text("Screen light on surfaces"));
            ui.add(crate::ui_kit::Slider::new(&mut live.lamp_hz, 0.5..=120.0).logarithmic(true).text("Lamp pulse (Hz)"));
            ui.add(crate::ui_kit::Slider::new(&mut live.black_glow, 0.0..=0.3).text("Glow at black (cd/m²)"));
        });

        egui::CollapsingHeader::new("Phosphor and light").show(ui, |ui| {
            ui.add(crate::ui_kit::Slider::new(&mut live.persistence, 0.2..=40.0).logarithmic(true).text("Persistence"));
            ui.add(crate::ui_kit::Slider::new(&mut live.saturation, 0.0..=4.0).text("Saturation"));
            ui.add(crate::ui_kit::Slider::new(&mut live.glare, 0.0..=0.4).text("Eye and lens glare"));
            ui.add(crate::ui_kit::Slider::new(&mut live.phosphor_scatter, 0.0..=0.0005).text("Phosphor softness (m)"));
            ui.add(crate::ui_kit::Slider::new(&mut live.eye_fields, 0.0..=4.0).text("Eye persistence (fields)"));
            ui.add(crate::ui_kit::Slider::new(&mut live.glass_tint, 0.0..=2.5).text("Glass tint"));
            ui.add(crate::ui_kit::Slider::new(&mut live.exposure, 0.1..=4.0).logarithmic(true).text("Exposure"));
        });

        egui::CollapsingHeader::new("Cabinet").show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.color_edit_button_rgb(&mut live.bezel_albedo);
                ui.label("Plastic colour");
            });
            ui.add(crate::ui_kit::Slider::new(&mut live.bezel_roughness, 0.1..=0.9).text("Plastic roughness"));
            ui.add(crate::ui_kit::Slider::new(&mut live.reflections, 0.0..=2.0).text("Reflections"));
            ui.add(crate::ui_kit::Slider::new(&mut live.case_frost, 0.0..=1.0).text("Case frosting"));
            ui.horizontal(|ui| {
                ui.color_edit_button_rgb(&mut live.case_colour);
                ui.label("Case colour");
                if ui.button("Clear").clicked() {
                    live.case_colour = CASE_CLEAR;
                }
            });
            crate::ui_kit::toggle(ui, &mut live.front_frosted, "Frosted front panel");
        });

        egui::CollapsingHeader::new("Tube construction (rebuilds the screen)").show(ui, |ui| {
            let (t, c) = (&mut self.draft.0, &mut self.draft.1);
            ui.add(crate::ui_kit::Slider::new(&mut t.diagonal_in, 9.0..=36.0).text("Diagonal (in)"));
            ui.add(crate::ui_kit::Slider::new(&mut t.design_view_distance, 0.5..=4.0).text("Geometry set for distance (m)"));
            ui.add(crate::ui_kit::Slider::new(&mut t.radius_x, 0.6..=6.0).logarithmic(true).text("Curvature radius H (m)"));
            let mut cyl = !t.radius_y.is_finite();
            crate::ui_kit::toggle(ui, &mut cyl, "Cylindrical screen");
            if cyl {
                t.radius_y = f32::INFINITY;
            } else {
                if !t.radius_y.is_finite() {
                    t.radius_y = t.radius_x;
                }
                ui.add(crate::ui_kit::Slider::new(&mut t.radius_y, 0.6..=6.0).logarithmic(true).text("Curvature radius V (m)"));
            }
            ui.add(crate::ui_kit::Slider::new(&mut t.outer_flatness, 1.0..=4.0).text("Outer glass flatness"));
            ui.add(crate::ui_kit::Slider::new(&mut t.glass_thickness, 0.006..=0.02).text("Glass thickness (m)"));
            ui.add(crate::ui_kit::Slider::new(&mut t.deflection_deg, 70.0..=114.0).text("Deflection angle"));
            ui.add(crate::ui_kit::Slider::new(&mut t.anode_kv, 15.0..=33.0).text("Anode (kV)"));
            ui.horizontal(|ui| {
                ui.selectable_value(&mut t.mask, MaskKind::Slot, "Slot mask");
                ui.selectable_value(&mut t.mask, MaskKind::ApertureGrille, "Aperture grille");
            });
            ui.add(crate::ui_kit::Slider::new(&mut t.mask_pitch, 0.0004..=0.0015).text("Mask pitch (m)"));
            ui.add(crate::ui_kit::Slider::new(&mut t.slot_pitch_y, 0.0004..=0.0015).text("Slot pitch V (m)"));
            ui.add(crate::ui_kit::Slider::new(&mut t.slot_width, 0.1..=0.3).text("Slot width"));
            ui.add(crate::ui_kit::Slider::new(&mut t.phosphor_depth, 1.0e-5..=2.0e-4).logarithmic(true).text("Phosphor depth (m)"));
            ui.add(crate::ui_kit::Slider::new(&mut c.lip_depth, 0.005..=0.06).text("Cabinet lip depth (m)"));
            ui.add(crate::ui_kit::Slider::new(&mut c.lip_flare, 0.002..=0.05).text("Cabinet lip flare (m)"));
            ui.add(crate::ui_kit::Slider::new(&mut t.corner_radius, 0.008..=0.08).text("Face corner radius (m)"));
            ui.add(crate::ui_kit::Slider::new(&mut c.chin, 0.03..=0.16).text("Cabinet chin (m)"));
            if ui.button("Apply and rebuild").on_hover_text("Builds the tube again and runs its factory setup (about a second; the picture holds meanwhile)").clicked() {
                self.set.tube = self.draft.0.clone();
                self.set.cabinet = self.draft.1;
                self.set.rebuild += 1;
            }
        });

        egui::CollapsingHeader::new("GPU profile and budget").default_open(false).show(ui, |ui| {
            let g = &mut self.set.governor;
            crate::ui_kit::toggle(ui, &mut g.enabled, "Performance governor (cuts the GPU work finer when over budget; never changes picture or sound)");
            if g.enabled {
                ui.add(crate::ui_kit::Slider::new(&mut g.gpu_cap_ms, 2.0..=16.0).text("GPU budget, mean ms a frame"));
                ui.add(crate::ui_kit::Slider::new(&mut g.gpu_frame_max_ms, 2.0..=33.0).text("GPU budget, most ms in a frame"));
            }
            if let Some(r) = st.reading {
                ui.weak(format!(
                    "Governor: GPU {:.2} ms (most {:.2}), level {} (submissions of {} ms, {}, {:.2} ms between); tube CPU {:.2} ms (most {:.2})",
                    r.gpu_ms, r.gpu_max_ms, r.level, r.split_ms, if r.sharing { "GPU shared" } else { "GPU alone" }, r.gap_ms, r.cpu_ms, r.cpu_max_ms
                ));
            }
            ui.weak(format!(
                "Render {} × {} · {} phosphor volumes · submissions {}, longest {:.2} ms · VRAM {} · shaders compiled in {:.1} s · still shading {}",
                st.render.0,
                st.render.1,
                st.phosphors,
                st.chunks.0,
                st.chunks.1,
                st.vram.map_or("unknown".to_string(), |b| format!("{:.0} MB", b as f64 / 1048576.0)),
                st.shader_seconds,
                if st.still { "kept" } else { "in full" }
            ));
            let per_frame = tm.ray_capacity / st.fps.max(1.0);
            ui.weak(format!("RTX rays: {:.2} M a frame, {:.1} % of the {:.0} M this GPU traces in one", tm.rays as f64 / 1e6, tm.rays as f64 / per_frame.max(1.0) * 100.0, per_frame / 1e6));
            let mut steps = st.profile.clone();
            steps.sort_by(|a, b| b.1.total_cmp(&a.1));
            for (name, ms) in &steps {
                ui.weak(format!("{ms:.2} ms  {name}"));
            }
        });
    }
}

/// The RTX sound's settings (the CRT app's panel; its source here is what
/// the speakers play: the programme, or a test sound).
fn sound_ui(ui: &mut egui::Ui, live: &mut ntsc_crtx::crt_core::LiveParams, test: &mut Option<ntsc_crtx::crt_audio::test_sound::TestSound>, ss: &ntsc_crtx::SoundStatus, orbit: &Orbit) {
    use ntsc_crtx::crt_audio;
    crate::ui_kit::toggle(ui, &mut live.sound_on, "Sound through the room by rays").on_hover_text(
        "The speakers' sound — the programme audio, or the test sound — played on the set's two speakers and carried through its small speaker, its case and the room to the two ears of a head (for headphones). Off: the speakers play the programme as it is. Needs the speakers on (Audio / record tab).",
    );
    if live.sound_on && !ss.playing {
        ui.colored_label(Color32::from_rgb(255, 170, 60), "Silent: the speakers are off (Audio / record tab) or the speed is below real time.");
    }
    let name = test.map_or("Off (the programme)", |t| t.name());
    egui::ComboBox::from_label("Test sound").icon(crate::ui_kit::chevron).selected_text(name).show_ui(ui, |ui| {
        ui.selectable_value(test, None, "Off (the programme)");
        for t in crt_audio::test_sound::TestSound::ALL {
            ui.selectable_value(test, Some(t), t.name());
        }
    });
    let names = &ss.heads;
    if !names.is_empty() {
        let set = live.sound_head_set.min(names.len() - 1);
        egui::ComboBox::from_label("Head").icon(crate::ui_kit::chevron).selected_text(names[set].as_str()).show_ui(ui, |ui| {
            for (i, n) in names.iter().enumerate() {
                ui.selectable_value(&mut live.sound_head_set, i, n.as_str());
            }
        });
        ui.horizontal(|ui| {
            let n = names.len();
            if ui.button("Previous head").clicked() {
                live.sound_head_set = (live.sound_head_set + n - 1) % n;
            }
            if ui.button("Next head").clicked() {
                live.sound_head_set = (live.sound_head_set + 1) % n;
            }
        });
    }
    let order = |o: usize| if o == 0 { "Off: no direction in the room".to_string() } else { format!("Order {o}") };
    egui::ComboBox::from_label("Ambisonics in the room").icon(crate::ui_kit::chevron).selected_text(order(live.sound_order)).show_ui(ui, |ui| {
        for o in [0, 1, 2, 3, 5, 6, 7] {
            ui.selectable_value(&mut live.sound_order, o, order(o));
        }
    });
    ui.horizontal(|ui| {
        ui.selectable_value(&mut live.sound_from_ears, true, "Rays from the ears");
        ui.selectable_value(&mut live.sound_from_ears, false, "Rays from the speakers");
    });
    crate::ui_kit::toggle(ui, &mut live.sound_exact, "Exact reflections");
    ui.add_enabled(live.sound_exact, crate::ui_kit::Slider::new(&mut live.sound_bounces, 1..=12).text("Most bounces of an exact reflection"));
    crate::ui_kit::toggle(ui, &mut live.sound_traced, "Traced echoes");
    ui.add_enabled(live.sound_traced, crate::ui_kit::Slider::new(&mut live.sound_echo_share, 0.1..=0.75).text("Share of rays kept for traced echoes"));
    crate::ui_kit::toggle(ui, &mut live.sound_tv_speaker, "Small TV speaker");
    crate::ui_kit::toggle(ui, &mut live.sound_wave, "Bass by wave solver");
    let grid = |g: usize| crt_audio::bass::GRIDS[g].name;
    ui.add_enabled_ui(live.sound_wave, |ui| {
        ui.add(crate::ui_kit::Slider::new(&mut live.sound_bass_level, 0.0..=4.0).text("Bass level"));
        ui.add(crate::ui_kit::Slider::new(&mut live.sound_deep_db, -24.0..=6.0).text("Very low bass level (dB)"));
        ui.add(crate::ui_kit::Slider::new(&mut live.sound_lowest, 20.0..=120.0).text("Lowest bass (Hz)"));
        egui::ComboBox::from_label("Wave solver grid").icon(crate::ui_kit::chevron).selected_text(grid(live.sound_wave_grid)).show_ui(ui, |ui| {
            for g in 0..crt_audio::bass::GRIDS.len() {
                ui.selectable_value(&mut live.sound_wave_grid, g, grid(g));
            }
        });
    });
    ui.collapsing("Wave effects", |ui| {
        crate::ui_kit::toggle(ui, &mut live.sound_edges, "Sound bends around the set's edges");
        crate::ui_kit::toggle(ui, &mut live.sound_cabinet_pattern, "Cabinet shapes the sound (solved once)");
        crate::ui_kit::toggle(ui, &mut live.sound_vibration, "Plastic case rings");
        crate::ui_kit::toggle(ui, &mut live.sound_wave_walls, "Wave solver's walls absorb by frequency");
        crate::ui_kit::toggle(ui, &mut live.sound_blend_head, "Blended head filters");
        crate::ui_kit::toggle(ui, &mut live.sound_near_head, "Close to the head correction");
        crate::ui_kit::toggle(ui, &mut live.sound_oval, "Oval speaker's treble pattern");
        crate::ui_kit::toggle(ui, &mut live.sound_tail_spread, "Late sound spreads between the ears");
        crate::ui_kit::toggle(ui, &mut live.sound_wave_head, "Wave solver heard through the head");
        crate::ui_kit::toggle(ui, &mut live.sound_reuse, "Scatter paths keep the best they find (ReSTIR)");
        crate::ui_kit::toggle(ui, &mut live.sound_leak, "Sound gets out through the shell");
        ui.add_enabled(live.sound_leak, crate::ui_kit::Slider::new(&mut live.sound_leak_db, -20.0..=12.0).text("Through the shell (dB)"));
    });
    crate::ui_kit::toggle(ui, &mut live.sound_points, "Scatter points");
    crate::ui_kit::toggle(ui, &mut live.sound_gpu_rest, "Trace all scatter on the GPU");
    ui.add_enabled(!live.sound_gpu_rest, crate::ui_kit::Toggle::new(&mut live.sound_sparse, "Sparse early arrivals"));
    ui.add(crate::ui_kit::Slider::new(&mut live.sound_volume, 0.0..=4.0).text("Volume"));
    ui.add(crate::ui_kit::Slider::new(&mut live.sound_softness, 0.0..=1.0).text("Room softness"));
    crate::ui_kit::toggle(ui, &mut live.sound_follow_camera, "Ears follow the camera");
    ui.add_enabled_ui(!live.sound_follow_camera, |ui| {
        ui.add(crate::ui_kit::Slider::new(&mut live.sound_head[0], -4.5..=4.5).text("Ears left and right (m)"));
        ui.add(crate::ui_kit::Slider::new(&mut live.sound_head[1], -0.3..=2.2).text("Ears up and down (m)"));
        ui.add(crate::ui_kit::Slider::new(&mut live.sound_head[2], -4.5..=4.5).text("Ears near and far (m)"));
        ui.add(crate::ui_kit::Slider::new(&mut live.sound_yaw, -180.0..=180.0).text("Head turn"));
        ui.add(crate::ui_kit::Slider::new(&mut live.sound_pitch, -60.0..=60.0).text("Head tilt"));
    });
    ui.add(crate::ui_kit::Slider::new(&mut live.sound_head_width, 0.13..=0.2).text("Head width (m)"));
    ui.add(crate::ui_kit::Slider::new(&mut live.sound_ear_speed, 0.3..=20.0).logarithmic(true).text("Fastest the travel time changes (m/s)"));
    crate::ui_kit::toggle(ui, &mut live.show_ears, "Show the ears");
    let paths = |n: u32| ["Off", "One bounce", "Two bounces", "Three bounces", "Four or more bounces", "All"][n as usize];
    egui::ComboBox::from_label("Show echo paths (amber left, cyan right, brighter is louder)").icon(crate::ui_kit::chevron).selected_text(paths(live.show_echo_paths)).show_ui(ui, |ui| {
        for n in 0..6 {
            ui.selectable_value(&mut live.show_echo_paths, n, paths(n));
        }
    });
    crate::ui_kit::toggle(ui, &mut live.show_arrivals, "Show where sound arrives from (spikes around the ears)");
    crate::ui_kit::toggle(ui, &mut live.show_sound, "Show rays in flight");
    crate::ui_kit::toggle(ui, &mut live.show_sound_graphs, "Arrival graphs");
    if live.show_sound_graphs {
        if let Some(view) = &ss.view {
            let head = ntsc_crtx::crt_gpu::sound_head(live, &orbit.camera());
            arrival_graphs(ui, view, &head);
        }
    }
    if ss.running {
        ui.weak(format!(
            "{:.2} M rays a frame, {} paths in flight, decay {:.2} s at 1 kHz · {:.0} Hz · the sound {:.0} ms behind the speakers, the picture {} fields later to match · ears {} µs a callback at most",
            ss.rays as f64 / 1e6,
            ss.in_flight,
            ss.decay,
            ss.rate,
            ss.delay_ms,
            ss.extra_fields,
            ss.callback_us
        ));
        if live.sound_wave {
            if let Some(note) = &ss.note {
                ui.colored_label(Color32::from_rgb(255, 170, 60), note);
            }
            ui.weak(format!("Wave solver {:.2} ms a frame, sound waits {} ms, {} late", ss.wave_ms, ss.wait_ms, ss.late));
        }
    }
}

/// Two small graphs of what reaches the head in the first 80 ms, with a
/// table of the groups (the CRT app's).
fn arrival_graphs(ui: &mut egui::Ui, view: &ntsc_crtx::crt_audio::ir::SoundView, head: &ntsc_crtx::crt_audio::head::Head) {
    use egui::{Align2, FontId, Pos2, Stroke, Vec2};
    const COLOURS: [Color32; 8] = [
        Color32::from_rgb(255, 225, 90),
        Color32::from_rgb(255, 140, 60),
        Color32::from_rgb(235, 90, 200),
        Color32::from_rgb(150, 110, 255),
        Color32::from_rgb(90, 210, 255),
        Color32::from_rgb(120, 230, 140),
        Color32::from_rgb(70, 170, 110),
        Color32::from_gray(150),
    ];
    let small = FontId::proportional(10.0);
    egui::Grid::new("arrival table").num_columns(3).spacing([12.0, 1.0]).show(ui, |ui| {
        for (k, name) in ntsc_crtx::crt_audio::ir::LAYERS.iter().enumerate() {
            let (count, db) = view.layers[k];
            ui.colored_label(COLOURS[k], *name);
            ui.label(if k == 7 { String::new() } else { count.to_string() });
            ui.label(if count == 0 { "off or none".to_string() } else { format!("{db:.1} dB") });
            ui.end_row();
        }
    });
    // each arrival against time; the direct sound is 0 dB
    ui.label("Level against the direct sound, by time");
    let w = ui.available_width().min(320.0);
    let (rect, _) = ui.allocate_exact_size(Vec2::new(w, 120.0), Sense::hover());
    let p = ui.painter_at(rect);
    p.rect_filled(rect, 2.0, Color32::from_gray(14));
    const RANGE: f32 = 60.0;
    let x = |ms: f32| rect.left() + (ms / 80.0).clamp(0.0, 1.0) * rect.width();
    let y = |db: f32| rect.top() + (-db / RANGE).clamp(0.0, 1.0) * rect.height();
    let faint = Stroke::new(1.0, Color32::from_gray(44));
    for ms in (20..80).step_by(20) {
        let at = x(ms as f32);
        p.line_segment([Pos2::new(at, rect.top()), Pos2::new(at, rect.bottom())], faint);
        p.text(Pos2::new(at + 2.0, rect.bottom() - 1.0), Align2::LEFT_BOTTOM, format!("{ms} ms"), small.clone(), Color32::from_gray(120));
    }
    for db in (20..60).step_by(20) {
        let at = y(-(db as f32));
        p.line_segment([Pos2::new(rect.left(), at), Pos2::new(rect.right(), at)], faint);
        p.text(Pos2::new(rect.left() + 2.0, at), Align2::LEFT_TOP, format!("-{db} dB"), small.clone(), Color32::from_gray(120));
    }
    let rest: Vec<Pos2> = view.rest.iter().map(|(ms, db)| Pos2::new(x(*ms), y(*db))).collect();
    p.add(egui::Shape::line(rest, Stroke::new(1.0, COLOURS[7])));
    for s in &view.stems {
        let at = x(s.ms);
        p.line_segment([Pos2::new(at, rect.bottom()), Pos2::new(at, y(s.db))], Stroke::new(1.0, COLOURS[s.layer]));
    }
    // every direction seen from above the head: nose up, level sound on the
    // rim, straight above or below in the middle; louder is larger
    ui.label("Where it arrives from, seen from above the head");
    let (rect, _) = ui.allocate_exact_size(Vec2::new(w, 170.0), Sense::hover());
    let p = ui.painter_at(rect);
    p.rect_filled(rect, 2.0, Color32::from_gray(14));
    let c = rect.center();
    let r = rect.height() * 0.5 - 14.0;
    p.circle_stroke(c, r, faint);
    p.circle_stroke(c, r * 0.5, faint);
    p.line_segment([c, c + Vec2::new(0.0, -r)], faint);
    p.text(c + Vec2::new(0.0, -r - 1.0), Align2::CENTER_BOTTOM, "front", small.clone(), Color32::from_gray(120));
    p.text(c + Vec2::new(0.0, r + 1.0), Align2::CENTER_TOP, "behind", small.clone(), Color32::from_gray(120));
    p.text(c + Vec2::new(-r - 4.0, 0.0), Align2::RIGHT_CENTER, "left", small.clone(), Color32::from_gray(120));
    p.text(c + Vec2::new(r + 4.0, 0.0), Align2::LEFT_CENTER, "right", small, Color32::from_gray(120));
    let spot = |d: [f32; 3], db: f32, colour: Color32| {
        let v = head.local(d);
        let size = 1.0 + 4.0 * (1.0 + db / RANGE).clamp(0.0, 1.0).powi(2);
        p.circle_filled(c + Vec2::new(-v[1], -v[0]) * r, size, colour);
    };
    for (_, d, db) in &view.rest_dirs {
        spot(*d, *db, COLOURS[7]);
    }
    for s in &view.stems {
        spot(s.direction, s.db, COLOURS[s.layer]);
    }
}

/// (v0.8.156) What egui draws over `view` this frame in `ctx`'s window: every layer above the
/// panels that painted something — a menu, a popup, a drop-down's list, a tooltip, a window —
/// whose rectangle meets the view, with its corners' radius (points; the style's: menus and
/// tooltips, windows).
fn overlays(ctx: &egui::Context, view: Rect) -> Vec<(Rect, f32)> {
    let vis = ctx.global_style().visuals.clone();
    let (menu_r, window_r) = (vis.menu_corner_radius.nw as f32, vis.window_corner_radius.nw as f32);
    let layers: Vec<egui::LayerId> = ctx.memory(|m| m.layer_ids().filter(|l| l.order != egui::Order::Background).collect());
    layers
        .into_iter()
        .filter(|&l| ctx.graphics(|g| g.get(l).is_some_and(|p| !p.is_empty())))
        .filter_map(|l| ctx.memory(|m| m.area_rect(l.id)).map(|r| (r, if l.order == egui::Order::Middle { window_r } else { menu_r })))
        .filter(|(r, _)| r.intersects(view))
        .collect()
}

/// The holes `overlays` make in the child window placed at `at` (x, y, width, height: physical
/// pixels of its parent's client area; `ppp`: pixels per point): (x, y, width, height, corner
/// radius) in the child's pixels — whole, not cut at its edges (a hole's corners where it goes on
/// past the edge are not the child's) — in a set order.
fn holes(overlays: &[(Rect, f32)], at: (i32, i32, i32, i32), ppp: f32) -> Vec<[i32; 5]> {
    let mut v: Vec<[i32; 5]> = overlays
        .iter()
        .filter(|(r, _)| r.is_positive())
        .map(|(r, rad)| {
            let (x0, y0) = ((r.left() * ppp).floor() as i32, (r.top() * ppp).floor() as i32);
            let (x1, y1) = ((r.right() * ppp).ceil() as i32, (r.bottom() * ppp).ceil() as i32);
            [x0 - at.0, y0 - at.1, x1 - x0, y1 - y0, (rad * ppp).round() as i32]
        })
        .collect();
    v.sort_unstable();
    v.dedup();
    v
}

/// The child window the tube presents to (Windows): mouse input passes
/// through it to the program's window (`HTTRANSPARENT`), it never paints
/// itself (the swapchain does).
#[cfg(windows)]
mod native {
    use std::ffi::c_void;
    use windows_sys::Win32::Foundation::{HWND, LPARAM, LRESULT, WPARAM};
    use windows_sys::Win32::System::LibraryLoader::GetModuleHandleW;
    use windows_sys::Win32::System::Threading::GetCurrentProcessId;
    use windows_sys::Win32::UI::WindowsAndMessaging::*;

    fn wide(s: &str) -> Vec<u16> {
        s.encode_utf16().chain(std::iter::once(0)).collect()
    }

    unsafe extern "system" fn proc_(h: HWND, m: u32, w: WPARAM, l: LPARAM) -> LRESULT {
        match m {
            WM_NCHITTEST => HTTRANSPARENT as LRESULT,
            WM_ERASEBKGND => 1,
            _ => DefWindowProcW(h, m, w, l),
        }
    }

    pub fn hinstance() -> isize {
        unsafe { GetModuleHandleW(std::ptr::null()) as isize }
    }

    fn class() -> &'static [u16] {
        static NAME: std::sync::OnceLock<Vec<u16>> = std::sync::OnceLock::new();
        NAME.get_or_init(|| {
            let name = wide("NtscSynthCrtxView");
            unsafe {
                let mut wc: WNDCLASSEXW = std::mem::zeroed();
                wc.cbSize = std::mem::size_of::<WNDCLASSEXW>() as u32;
                wc.lpfnWndProc = Some(proc_);
                wc.hInstance = GetModuleHandleW(std::ptr::null());
                wc.lpszClassName = name.as_ptr();
                RegisterClassExW(&wc);
            }
            name
        })
    }

    /// A hidden child window of `parent`.
    pub fn create(parent: isize) -> Option<isize> {
        let cls = class();
        let title = wide("");
        let h = unsafe {
            CreateWindowExW(
                WS_EX_NOPARENTNOTIFY,
                cls.as_ptr(),
                title.as_ptr(),
                WS_CHILD | WS_CLIPSIBLINGS,
                0,
                0,
                16,
                16,
                parent as HWND,
                std::ptr::null_mut(),
                GetModuleHandleW(std::ptr::null()),
                std::ptr::null(),
            )
        };
        (!h.is_null()).then_some(h as isize)
    }

    /// Place (client pixels of the parent: x, y, width, height) and show / hide.
    pub fn place(h: isize, r: (i32, i32, i32, i32), show: bool) {
        unsafe {
            SetWindowPos(h as HWND, HWND_TOP, r.0, r.1, r.2.max(1), r.3.max(1), SWP_NOACTIVATE | if show { SWP_SHOWWINDOW } else { SWP_HIDEWINDOW });
        }
    }

    pub fn show(h: isize, on: bool) {
        unsafe {
            ShowWindow(h as HWND, if on { SW_SHOWNA } else { SW_HIDE });
        }
    }

    /// (v0.8.156) The window's region: all of it (`size`, its pixels) but `holes` (x, y, width,
    /// height, corner radius: rounded rectangles in its pixels), where its parent shows; no holes:
    /// all of it, as made.
    pub fn cut(h: isize, size: (i32, i32), holes: &[[i32; 5]]) {
        use windows_sys::Win32::Graphics::Gdi::{CombineRgn, CreateRectRgn, CreateRoundRectRgn, DeleteObject, SetWindowRgn, RGN_DIFF};
        unsafe {
            if holes.is_empty() {
                SetWindowRgn(h as HWND, std::ptr::null_mut(), 1);
                return;
            }
            let rgn = CreateRectRgn(0, 0, size.0, size.1);
            for &[x, y, w, hh, r] in holes {
                // (a rounded one's right and bottom edges a pixel further: GDI leaves them out)
                let hole = if r > 0 { CreateRoundRectRgn(x, y, x + w + 1, y + hh + 1, 2 * r, 2 * r) } else { CreateRectRgn(x, y, x + w, y + hh) };
                CombineRgn(rgn, rgn, hole, RGN_DIFF);
                DeleteObject(hole);
            }
            // (the system owns the region once it is set)
            if SetWindowRgn(h as HWND, rgn, 1) == 0 {
                DeleteObject(rgn);
            }
        }
    }

    pub fn destroy(h: isize) {
        unsafe {
            DestroyWindow(h as HWND);
        }
    }

    /// This process's top-level window with this title.
    pub fn find_own_window(title: &str) -> Option<isize> {
        struct Find {
            pid: u32,
            title: Vec<u16>,
            found: Option<isize>,
        }
        unsafe extern "system" fn each(h: HWND, l: LPARAM) -> i32 {
            let f = &mut *(l as *mut Find);
            let mut pid = 0u32;
            GetWindowThreadProcessId(h, &mut pid);
            if pid != f.pid {
                return 1;
            }
            let mut buf = [0u16; 256];
            let n = GetWindowTextW(h, buf.as_mut_ptr(), buf.len() as i32).max(0) as usize;
            if buf[..n] == f.title[..f.title.len() - 1] {
                f.found = Some(h as isize);
                return 0;
            }
            1
        }
        let mut f = Find { pid: unsafe { GetCurrentProcessId() }, title: wide(title), found: None };
        unsafe {
            EnumWindows(Some(each), &mut f as *mut Find as *mut c_void as LPARAM);
        }
        f.found
    }
}

/// Elsewhere there is no child window: the frames come back to the UI.
#[cfg(not(windows))]
mod native {
    pub fn hinstance() -> isize {
        0
    }
    pub fn create(_parent: isize) -> Option<isize> {
        None
    }
    pub fn place(_h: isize, _r: (i32, i32, i32, i32), _show: bool) {}
    pub fn show(_h: isize, _on: bool) {}
    pub fn cut(_h: isize, _size: (i32, i32), _holes: &[[i32; 5]]) {}
    pub fn destroy(_h: isize) {}
    pub fn find_own_window(_title: &str) -> Option<isize> {
        None
    }
}

#[cfg(test)]
mod tests {
    use super::{holes, overlays};
    use eframe::egui::{self, Pos2, Rect, Vec2};

    /// (v0.8.156) A popup over the view, one beside it, a tooltip over it: the two over it are the
    /// holes, the one beside it is not; none once they are gone.
    #[test]
    fn popups_over_the_view_are_holes() {
        let ctx = egui::Context::default();
        let view = Rect::from_min_size(Pos2::new(1000.0, 60.0), Vec2::new(700.0, 520.0));
        let input = || egui::RawInput { screen_rect: Some(Rect::from_min_size(Pos2::ZERO, Vec2::new(1880.0, 1040.0))), ..Default::default() };
        let mut seen = Vec::new();
        for frame in 0..4 {
            let open = frame < 3;
            ctx.run_ui(input(), |ui| {
                egui::CentralPanel::default().show(ui, |ui| {
                    ui.label("panel");
                });
                if open {
                    // a menu dropping from the bar into the view, one over the canvas, a tooltip
                    for (name, at, order) in [("menu", Pos2::new(1400.0, 30.0), egui::Order::Foreground), ("canvas", Pos2::new(200.0, 300.0), egui::Order::Foreground), ("tip", Pos2::new(1100.0, 400.0), egui::Order::Tooltip)] {
                        egui::Area::new(egui::Id::unique(name)).order(order).fixed_pos(at).show(ui.ctx(), |ui| {
                            egui::Frame::menu(ui.style()).show(ui, |ui| {
                                ui.set_min_size(Vec2::new(200.0, 120.0));
                                ui.label(name);
                            });
                        });
                    }
                }
                seen = overlays(ui.ctx(), view);
            })
            .drop_without_applying_deltas();
            if frame == 2 {
                assert_eq!(seen.len(), 2, "{seen:?}");
                assert!(seen.iter().all(|(r, rad)| r.intersects(view) && *rad > 0.0), "{seen:?}");
            }
        }
        assert!(seen.is_empty(), "{seen:?}");
    }

    /// The holes in the child's pixels: placed by the child's corner, scaled, whole past its edges
    /// (the menu goes on above the child), in order.
    #[test]
    fn holes_in_the_childs_pixels() {
        let at = (1500, 90, 1050, 780);
        let menu = Rect::from_min_max(Pos2::new(1400.0, 30.0), Pos2::new(1610.5, 400.0));
        let tip = Rect::from_min_max(Pos2::new(1100.0, 400.0), Pos2::new(1300.0, 430.0));
        let h = holes(&[(menu, 6.0), (tip, 6.0)], at, 1.5);
        assert_eq!(h, vec![[150, 510, 300, 45, 9], [600, -45, 316, 555, 9]]);
        assert!(holes(&[(Rect::from_min_size(Pos2::new(5.0, 5.0), Vec2::ZERO), 6.0)], at, 1.5).is_empty());
    }
}
