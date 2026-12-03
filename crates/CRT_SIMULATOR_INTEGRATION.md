<!-- Copy of the CRT Simulator project's INTEGRATION.md (2026-11-08), kept for reference; the original is in the CRT Simulator project. -->
# Integrating the CRT into another program

Written for the developer fusing this tube into NTSC Synth. NTSC Synth's TV module is the
receiver chassis: it rebuilds the picture from the waveform the way a real set does. This module
is the tube: everything from the deflection output stages and the cathodes onward.

## The boundary

The host owns the chassis' small-signal electronics, up to and including the drive pulses its H
and V oscillators send to the deflection output stages, and the video output stage's cathode drive.

Bypassed in hosted mode (the host does all of it; none of it is in `crt_core` or `crt_gpu`):

1. Sync separator: slicer, sync AGC, pulse classification, noise behaviour.
2. Vertical: sync integrator and V oscillator (V hold, pull-in, rolling).
3. Horizontal: H oscillator (H hold), AFC flywheel with its hold-in range, coincidence detection.
4. φ2, the flyback delay with beam current: it arrives as the H drive's timing.
5. DC restoration, video AGC, clamps.
6. Y/C separation and colour decoding, every system.
7. Peaking, contrast, brightness, colour.
8. The beam limiter (ABL).
9. The video output stage's bandwidth: the drive arrives band-limited and the tube adds no low-pass.
10. Vertical blanking of the picture: the host decides which lines carry picture.

The tube owns, and the host never does:

1. The H and V deflection output stages and the yoke: ramp, flyback shape and length, linearity,
   S-correction, size, centring, pincushion and raster geometry.
2. Gun blanking during its own flybacks.
3. EHT, its regulation and sag (breathing, blooming); focus, convergence, purity.
4. The gun: cutoff, gamma, drive (`gun_gain`, grey-scale tracking), the light it gives at black.
5. Beam, mask, phosphor, persistence, glass, cabinet, room, eye or camera, the output image.
6. Its own beam-current and EHT physics, with no second beam limiter.

The test chassis that drives the tube in the standalone app (`crt_app/src/chassis.rs`: sync
separator, AFC, V oscillator, video bandwidth, contrast, brightness, beam limiter, with
`ChassisParams` for `contrast`, `brightness`, `video_bandwidth_hz`, `h_hold`, `v_hold`,
`sync_enabled`, `abl_limit`) and its RGB-plus-sync test signal (`crt_app/src/test_signal.rs`) exist
only there. It feeds the tube through the same calls a host uses.

## What the tube receives

Per TV, one `Crt`, made for that TV's system:

```rust
pub struct Timing { pub fs: f64, pub fh: f64, pub field_rate: f64 }
// Timing::LINES_525: fs 14.318182 MHz (910 a line), fH 15 734.27 Hz, 59.94 fields
// Timing::LINES_625: fs 17.75 MHz (1136 a line), fH 15 625 Hz, 50 fields
let mut crt = Crt::new(TubeParams::default(), timing);   // the host's fs, nominal fH and field rate
```

Every time stamp is an `f64` position on the TV's stream clock, in samples at `fs`, sub-sample
allowed, in time order:

```rust
crt.push_hdrive(t);                  // a line's 0H, as the host's H oscillator puts it; every line,
                                     // including the vertical interval, unlocked, free-running or tearing
crt.push_vdrive(t);                  // a vertical retrace trigger; every field, rolling and off-rate too
crt.push_line(t0, pitch, &rgb);      // a line that carries picture: rgb[k] at t0 + k * pitch
                                     // (stream samples), [f32; 3] R'G'B' drive
let stats = crt.advance(t_from, t_to, &live, &mut samples);   // draw this stream interval
```

1. `push_line` values are the gamma-encoded cathode drive after the host's contrast, brightness,
   beam limiter and driver bandwidth: 0 is black level, 1 peak white, unclipped (below 0 the gun
   cuts off, above 1 is overdrive, followed up to 1.5). Outside a packet, and on a line with no
   packet, the drive is black. Count and pitch can change from packet to packet; NTSC Synth's Rec.601
   grid is `pitch = fs / 13.5e6` with 720 samples from 122/13.5 MHz (525) or 132/13.5 MHz (625) after 0H.
2. `advance(t_from, t_to)` is called once per display frame with the interval the host wants
   drawn, so the tube keeps in step with the host's pacing, its audio and its slow motion. Drive
   arrives about a field ahead; everything up to `t_to` (and each H drive within `H_LEAD` after it)
   must have been pushed first. Missing drive is a host fault: the ramps run on to their limit
   (1.25 of the half-width) and hold there, and the drive is black. The tube never makes timing of its own.
3. The raster comes from the timing alone. The H flyback starts `H_LEAD` (1.75 us) before each 0H
   and lasts `H_FLYBACK` (11.4 us); the V flyback starts at each V drive and lasts `V_FLYBACK`
   (0.6 ms). A pulse during a flyback does nothing. Each ramp has a constant slope, set by `h_size`
   / `v_size` and the nominal fH and field rate, so an off-rate field keeps its line spacing and
   scans further or shorter, and an early or late H drive flies back earlier or later instead of
   rescaling the line. Interlace, rolling, tearing, picture shifts and VBI lines all follow.
4. No line count, interlace or field rate is assumed: 262.5, 312.5, 262 lines, fractional and
   off-rate fields all draw as their timing says.
5. `crt.set_timing(timing)` switches a TV between 525 and 625 lines; pending drive is dropped.
6. `FrameStats` has the drive rates seen (`h_freq`, `v_freq`, from the last two pulses), fields,
   beam current, anode voltage and charge. Lock indicators are the host's.
7. The host's per-field status (V locked, H lock ratio, colour on) is for its own display.

Run `advance` on its own thread, never the host's render thread. It touches only its `Crt`.

## Several TVs

One `Crt` and one `CrtRenderer` per TV, all on one `Gpu` (tested with a 525 and a 625 instance
on one device). Each renderer has its own buffers, so VRAM grows with each TV and its output size
(`Gpu::vram_used`). Each `CrtRenderer::new` compiles the shaders; the driver's cache makes the
second fast.

## Adding it as a module

Add `crt_core` and `crt_gpu` as path dependencies. `crt_app` is an example, the host does not need it.

```rust
use crt_core::{Crt, LiveParams, Timing, TubeParams, mesh::Cabinet};
use crt_gpu::{Camera, CrtRenderer, Gpu, RenderInput};

// Setup. Crt::new runs the factory calibration, about a second: run it in the background at
// lowest priority, never during playback unless the owner asks.
let timing = Timing { fs, fh, field_rate };                        // from the host's TV
let mut crt = crt_gpu::os::spawn("crt calibration", crt_gpu::os::Priority::Lowest, move || Crt::new(TubeParams::default(), timing)).join().unwrap();
let live = LiveParams::hosted();                                    // room sound off until the owner turns it on
let mut renderer = CrtRenderer::new(&gpu);
renderer.resize(&gpu, width, height);
renderer.set_tube(&gpu, &crt, &Cabinet::default());

// As the TV module produces them.
crt.push_hdrive(t_0h);
crt.push_vdrive(t_retrace);
crt.push_line(t0, fs / 13.5e6, &rgb);

// Every display frame, on the tube's own thread.
let stats = crt.advance(t_from, t_to, &live, &mut samples);
let dt = ((t_to - t_from) / timing.fs) as f32;                     // tube seconds drawn
let input = RenderInput {
    samples: &samples, stats, live: &live, camera, dt,
    exposure_time: dt,                                             // light gathered into this frame (slowed: dt · speed^-SLOW_EXPOSURE)
    wall_dt: real_seconds_per_displayed_frame,                     // the frame slots' own time, for the eye window
    speed: 1.0,                                                    // (NTSC Synth v0.8.165) tube seconds per real second: the slow-motion look
    timing,
};
let last = renderer.record_frame(&gpu, cmd, &crt, &input, None, Some(&mut |c| {
    end_and_submit(c);                                             // no fence, no wait
    next_begun_command_buffer()                                    // keep crt_gpu::SPLIT_MAX of them
}), Some(sound_cmd));                                              // a begun command buffer for a second queue, or None
if renderer.async_used() {
    end_and_submit_on_second_queue(sound_cmd, signal);             // then `last`'s submission waits on `signal`
}
renderer.record_readback(&gpu, last);                              // for a host on another API: see below
// Submit `last`. `renderer.record(&gpu, cmd, &crt, &input)` puts the whole frame in one command buffer instead.
```

The room's sound (its rays, the head filter, the wave solver) reads nothing the rest of the frame
writes, so with a second queue of the same family (`Gpu::async_queue`, which `Gpu::new` makes when
the family has two) it is recorded into its own command buffer and runs beside the frame. The
frame's last submission must wait for it, so one fence covers both. Its time is
`renderer.async_ms()`, outside `chunk_times()`. While a sound debugging view is shown it stays on
the main queue, as the camera pass draws from it.

The camera pass has specialised pipelines: when its switches (the measured part, the debugging
views, exact coverage or subpixels, frost, the light, upscaling) settle on a combination, a
pipeline with them fixed compiles on a lowest-priority thread, and the generic one is used until
it is ready. The pictures are the same either way; up to 8 are kept.

The first start after a shader change compiles for many seconds. A host that must keep its window alive can
run `Shaders::compile(&device)` on another thread, then pass the result to `CrtRenderer::with_shaders`.

`crt_app/src/headless.rs` is a complete working example (with the test chassis in front),
and `crt_core/examples/cpu_bench.rs` feeds the tube as a host does.

## Handing the picture to a wgpu host

The tube keeps its own Vulkan device by default (`Gpu::new`). Two ways to get its RGBA16F scRGB
output into a wgpu 30 host:

1. Readback, implemented, never stalls. `record_readback(&gpu, cmd)` after recording the frame
   copies the output into a cached host buffer and sets an event. `take_readback(&gpu, |texels, w, h| ..)`
   hands over the oldest finished copy (RGBA16F, rows unpadded) once the GPU has set its event, and
   returns false otherwise. `READBACK_SLOTS` (3) copies can be in flight. The host uploads the texels
   with `queue.write_texture` into an `Rgba16Float` texture. Cost: 8 bytes a pixel each way over PCIe,
   16.6 MB a frame at 1920x1080, and one frame of latency.
2. Shared device, not implemented, for later. wgpu-hal's Vulkan backend can wrap the tube's
   `ash` device, or the tube can be given wgpu's device through `Gpu::from_existing`. Either way the
   one device needs Vulkan 1.3; the extensions in `crt_gpu::required_device_extensions()`
   (`VK_KHR_acceleration_structure`, `VK_KHR_ray_query`, `VK_KHR_deferred_host_operations`); and the
   features `bufferDeviceAddress` (1.2), `synchronization2` and `dynamicRendering` (1.3),
   `accelerationStructure` and `rayQuery`. wgpu's ray query feature asks for the same ray
   extensions. The output image (`output_image()`) stays in GENERAL layout; the host transitions it
   itself and waits on the tube's last submission with a semaphore. This works only when wgpu runs
   on its Vulkan backend. On DX12 the readback is the way, or exportable memory
   (`VK_KHR_external_memory_win32` with a shared D3D12 resource and a shared fence), which neither
   side has yet.

## Sharing a Vulkan device

`Gpu::new` makes a private device. A host with its own device uses:

```rust
let gpu = Gpu::from_existing(entry, instance, physical, device, queue, queue_family);
```

The host device must enable `crt_gpu::required_device_extensions()`, Vulkan 1.3, and the
features `bufferDeviceAddress`, `accelerationStructure` and `rayQuery`. `Gpu` will not destroy a
device it did not create. `CrtRenderer::read_output` waits for the GPU and is for tests only.

## Output

`output_image()` / `output_view()`: RGBA16F, linear Rec.709 primaries, scRGB scale: 1.0 is
80 cd/m2, negative values are the part of the phosphor gamut outside Rec.709 (primaries from
`crt_core::spectrum::chromaticity`). `LiveParams::slot_glow` sets the glow round bright slots (0 is off). `screen_exact_coverage` draws the
picture by each slot's exact share of the pixel where triads are 0.7 to 10 pixels wide. `subpixel_layout`
(0 off, 1 RGB, 2 BGR, 3 RWBG, 4 QD-OLED triangle); `screen_wave_keep` and `screen_wave_colour` (0 to 1)
are how much of a slow beat's brightness and colour those two keep, and `screen_no_wide_waves` draws fine
vertical lines only: no row pattern, and stripes under 2.5 pixels a triad replaced by even lines a pixel apart.
Still shading: after 64 still frames the camera pass reshades the room a quarter of the pixels at a time.
Call `CrtRenderer::wake()` when anything the camera pass shades changes in a way the renderer can't see
(not the camera, a setting or the tube), or `wake_region(min, max, frames)` for a moving thing in one part
of the scene. `half_res_room` shades the room at half resolution.
Room upscaling: `set_room_upscale(gpu, Some((w, h)))` runs the camera's room pass at that size, and
`record_upscaled(.., Some(upscaler))` hands each frame's `UpscaleFrame` (room light, depth, motion, the
full-size output and the camera of this frame and the last) to a `RoomUpscaler`, which records into the
command buffer; the renderer binds its own pipeline and descriptors again afterwards. The screen is never
upscaled. `set_screen_cover(gpu, true)` writes the screen's coverage of each pixel (`screen_cover`), for frame
generation. Depth is `UPSCALE_NEAR` over the distance along the view direction; motion is in render pixels,
current plus motion giving last frame's place. `crates/crt_dlss` implements the upscaler with NVIDIA
Streamline (DLSS, frame generation, Reflex); it must be loaded before Vulkan and the device made through
`Streamline::entry` (`Gpu::with_entry`). A host with its own Streamline setup can pass its own upscaler.
`CrtRenderer::measure_part` (0 by default) leaves one part of the camera pass out, numbered as `ON` in
camera.comp, for measuring what each costs; keep it 0 otherwise.
`spot_follows_zoom` (on by default) narrows the beam's spot from `spot_sigma` at 4 pixels a triad to
`spot_sigma` x 0.10/0.42 at 16, judged from the camera passed in `RenderInput`.
`even_columns` gives each mask column the same share of a thin scan line wherever the line falls against its
slots (no column alternation with a thin spot).
`subpixel_layout` draws onto the display's subpixels; the host must set it from the display the
image is shown on, and only when one rendered pixel is one display pixel (`crt_app/src/subpixel.rs` shows how
on Windows). `LiveParams::phosphor_glow` is removed. It is left in `GENERAL` layout.
Encoding for the display belongs to the host. `crates/crt_gpu/shaders/present.frag` shows SDR,
scRGB and HDR10. Do not clamp before tone mapping: a CRT's highlights are the point.

## Sound

`crt_audio` has no GPU code and no audio device code, so a host can use it with its own output.

1. Set `live.sound_playing = true` while there is sound, and the renderer's `sound.comp` runs at
   about 3.3 ms of GPU time. Set `live.sound_on = false` to bypass it. The listener is `live.sound_head`,
   `sound_yaw` and `sound_pitch`. The choices are `sound_head_set`, `sound_order`, `sound_from_ears`
   `sound_exact`, `sound_bounces`, `sound_traced`, `sound_echo_share`, `sound_ear_speed`, `sound_edges`, `sound_cabinet_pattern` (with `renderer.sound_load_cabinet`), `sound_vibration`, `sound_wave_walls`, `sound_blend_head`, `sound_near_head`, `sound_oval`, `screen_matte`, `sound_leak`, `sound_leak_db`, `sound_tail_spread`, `sound_wave_head` (with `renderer.wave_load_ears` after each `wave_feed`), `sound_reuse`, `sound_tv_speaker`, `sound_wave`, `sound_wave_grid`, `sound_bass_level`, `sound_lowest`, `sound_deep_db`, `sound_points`, `sound_gpu_rest` and `sound_sparse`.
2. Make `Heads::load(rate)` and `binaural::Binaural::new(rate, heads)`. Its `process` runs on your audio
   thread: it takes left and right speaker samples and replaces them with left and right ear samples.
3. After each frame, send `head::direct_paths(&head, set, &heads.sets[set], renderer.speakers(), &renderer.sound_open())`
   to `Controls::paths`, with `renderer.sound_listener(&live, &camera)` for the head, and
   add `renderer.sound_offset() / SPEED_OF_SOUND` to each path's delay. `Listening::offset` is that same offset in metres.
4. Call `renderer.sound_load_head` once, and again when the head changes. On a worker thread, give the field and
   echoes of each `renderer.take_sound()` to `ir::IrBuilder::add`. Give each `renderer.take_early()` to `set_early`,
   call `build_early` and send `early_part()` to `Controls::responses`. About twice a second call `build_late` and
   send `late_part()`.

   For the bass, make a `bass::Link` and a `bass::Bass` on your audio thread, and call its `before` on the
   speaker samples and its `after` on the ear samples, either side of `Binaural::process`. Each frame, give
   `Link::take` to `renderer.wave_feed` before `record`, and `renderer.wave_take` to `Link::give` after it.
   Set `Link::running`, `grid`, `gain` (`sound_bass_level`), `lowest` and `deep_db`, and put a `bass::Limiter` last. This delays the sound by `bass::WAIT`, and
   more if frames run slow, up to 270 ms (`Link::wait_ms`), so a framework that keeps picture and sound together must allow for that. `sound_wave = false` removes it.
   `IrBuilder::view` gives the debugging views: arrivals by time and direction, and the spike lengths
   for `renderer.set_sound_spikes`.

`crates/crt_app/src/sound.rs` does exactly this over cpal.

## Settings

`LiveParams` can change every frame, including the viewer settings `eye_fields` (fields of the
TV's own system) and `glare`.
Set both to 0 for the raw tube output. `halation`, `ray_reflection` and `edge_smoothing` are on/off
switches on `LiveParams`. `TubeParams` and `Cabinet` need a new `Crt` plus
`set_tube`, which is slow. `Crt::tube` holds the Q and its grading that the calibration derived, so keep using that
copy afterwards. Each field is documented in `crt_core/src/params.rs`.

`FrameStats` from `advance` gives the drive rates, fields, anode voltage and current.
`renderer.read_timings(&gpu)` gives GPU time by pass.

## Cost

Calibration runs once. In hosted mode `advance` has no per-sample sync processing left: it
steps the drive samples (720 a picture line at 13.5 MHz, and black between them), works out the
two ramps and the gun current, and solves the yoke once per run of up to four samples. Measured
with `crt_core/examples/cpu_bench.rs` (colour bars, 1/60 s a frame) on a 2-core 2.3 GHz cloud
machine: 9.4 ms a frame at 525 lines and 7.0 ms at 625, against 11.3 ms for the old path with
its sync separator and oscillators. Not measured on a Ryzen 7 7800X3D. Run `advance` on its own
thread: it only touches its `Crt`.
Avoid `f32::sin` and `f32::cos` in per-sample code on the Windows GNU target. They use the x87
unit there. `crt_core::signal::sin_turns` and `cos_turns` are fast replacements.

## Budget and governor

The budget for running beside or inside NTSC Synth (RTX 4070, Ryzen 7 7800X3D, 60 Hz):

1. GPU: 8 ms mean per display frame, no frame over 10 ms, no submission or dispatch over 2 ms, no
   CPU thread waiting on the GPU in the host's threads, 3 GB of VRAM at most.
2. CPU: at most 2 hardware threads busy, `advance` 8 ms mean and 12 ms at most, our own small
   threads only, normal or lower priority, no `timeBeginPeriod`, no spinning, no host thread blocked over 1 ms.
3. Memory: small per-frame working set; no large buffer rebuilt every frame.
4. Start-up: calibration and shader compilation in the background at lowest priority.
5. Sound (hosted): the room sound adds no latency to the host's audio and is off unless the owner
   turns it on (`LiveParams::hosted()`).

What the code does about it:

1. `record_frame` cuts the frame into command buffers of about `crt_gpu::SPLIT_MS` (1.5 ms) of
   GPU work each, costed by the previous frame's timings, and draws long passes (the camera
   pass, the room pass, the beam samples) in bands of rows or samples, so another process's GPU
   work and presents run between them. Without the `split` callback the whole frame goes in one
   command buffer, as `record` does. `renderer.chunk_times()` gives the GPU work in each command
   buffer of the last timed frame, `renderer.frame_profile()` each pass unsmoothed, and
   `renderer.gpu_span_ms()` the frame from first to last timestamp. The profile label
   `crt_gpu::GAP_LABEL` is the time between submissions, when other work ran or the GPU idled.
2. Nothing in `crt_gpu` waits on the GPU in `record_frame`. `read_output`, `set_tube`, `resize`
   and the sound and cabinet loaders do, and are for setup or settings changes only.
3. `crt_gpu::os`: `set_thread` and `spawn` (thread priority), `below_normal_process` (for a
   standalone program; never in a host's process; the test app doesn't use it, to keep its sound whole), `thread_cpu`, `process_cpu`, `working_set`, `threads`.
   The renderer's one worker (the wave solver's ear filters) runs below normal.
4. `Gpu::vram_used()` gives this process's video memory from `VK_EXT_memory_budget`, which `Gpu::new`
   enables when the driver has it. On a host's device it answers None; the host can query the same.

`crt_gpu::Governor` never changes what the tube shows or plays: no quality, resolution or sound
setting is ever touched. It measures the simulator's cost against the budget and has one lever,
which the picture can't show: how finely the frame's GPU work is cut into submissions. Windows
shares the GPU between processes at submission boundaries, so finer pieces let the host's work and
presents in sooner; the same passes run in the same order either way.

Call `update(seconds, gpu_ms, sim_ms, busy_threads, gaps_ms, submissions)` once a frame with the
real frame time, the sum of `renderer.chunk_times()` plus `renderer.async_ms()`, the time `advance`
took, the hardware threads the process kept busy over the frame (CPU time over real time,
`crt_gpu::os::process_cpu`), the time between submissions (`GAP_LABEL` in `frame_profile()`) and
how many there were (`chunk_times().len()`). Then pass `governor.split_ms()` to
`renderer.set_split_ms`. Each cut costs a little, so while the gaps show nothing else using the GPU
(under 0.1 ms each for 3 s) the frame goes in pieces of 4 ms (`SPLIT_ALONE_MS`); as soon as another
process' work shows in them (over 0.25 ms each for half a second) it is cut at the levels below. Over the GPU budget (mean over the cap, or more
than one frame in a second over the most) for 2 s it goes a level finer; 5 s under 70% of both
limits, and not within 20 s of the last step, it goes a level back.

| Setting (`GovernorSettings`) | Default | Meaning |
|---|---|---|
| `enabled` | true | Off keeps the 1.5 ms cut. |
| `gpu_cap_ms` | 8 | Mean GPU work per frame. |
| `gpu_frame_max_ms` | 10 | Most GPU work in one frame. |

Levels while sharing (`SPLIT_LEVELS`): 0 cuts at 1.5 ms of GPU work per submission, 1 at 1.0 ms,
2 at 0.5 ms.

CPU: `advance` (budget 8 ms mean, 12 ms most) and the busy threads (budget 2) are measured and
shown only. Nothing is lowered for them.

`governor.reading()` gives what it measured, for the host to show: GPU and `advance` mean ms over
about a second and the most in the last second, busy threads, the level and its cut, whether the
GPU is shared and the mean time between two submissions.

If the simulator stays over the GPU budget at the finest cut, the owner chooses what to give up
(render size, half-resolution room, DLSS); the governor never does it on its own.

The standalone app shows the same under GPU profile, and its "Record performance log (60 s)"
button, or `crt_simulator --perf-log [seconds]`, writes `perf_<time>.csv` (one row a frame: frame
time, `advance`, main-thread and process CPU, busy threads, every wait on the GPU, submissions and
the longest, GPU time per pass, sample bytes, VRAM, working set, threads, the audio callback's
longest run, governor levels) and `perf_<time>_summary.txt` (mean, 99th percentile and most of
each, a table per pass, the budget checked, and every thread with its priority).

## Changing the physics

The yoke's field has two forms. By default it is the `sech^2` curve in `Yoke::field`, mirrored by `fieldB` in
`beam.comp`. With `TubeParams::yoke_windings` it comes from `crt_core/src/winding.rs`, and both read the same 48 slice
table (`Globals::wind`). `LiveParams::yoke_shift` and `yoke_rotation` apply after calibration in `fieldB` only.

`slot_width` is 0.24 and `phosphor_fill` 0.62, so the beamlet is wider than the stripe's window. The black matrix
limits each stripe. Electrons reach cells only through `land.comp`, which takes a cell's share from the overlap of
the beamlet and the cell, so a cell may be fed by several slots.

A magnet (`LiveParams::magnet_*`) is worked out in `magnet.comp` and read by `magnetField` in `common.glsl`. Set
`LiveParams::degaussing` while the set degausses, or the mask keeps what the magnet left.


- The yoke field and Boris integrator exist twice: `crt_core/src/electron.rs` and `beam.comp`.
  Change both, then run `cargo test -p crt_core`.
- `Globals` in `renderer.rs` must match the block in `common.glsl`.
- `BeamSample` and `Dot` must match their copies in `common.glsl`. `BeamSample::run` is how many
  analog samples an entry stands for. Set `Crt::run_limit` to 1 to keep every sample.
- Material numbers in `cabinet.rs` must match the switch in `camera.comp`.
- `cargo test -p crt_core` fails if any part of the set pokes through the casing.
- `GRID`, `SCREEN_NODES`, `GROUP_NODES` and `LIP_NODES` in `stage.rs` must match `common.glsl`.
- The plane and the set must stay still. If either moves, the measuring jobs in `CrtRenderer` must restart.
- The light map sizes in `common.glsl` must match `MAP_CELLS` in `renderer.rs` and the
  `BEZEL_MAP` sizes in `mesh.rs`.
