//! (P7) The convolution on the GPU (`conv` = GPU, or Auto under load; design C6.5, owner I.5):
//! one video frame of every patched probe jack through the channel set, exactly the CPU's
//! overlap-save (`rf::conv`: windows of [history | feed], N-point FFT, Σ H ⊙ X + the noise bins
//! at the CPU's hashed table offsets, inverse FFT, the crossfade from the old set) in `conv.wgsl`.
//! The blocks of a frame go in parts of about `budget::SUBMIT_NS` of GPU time each (measured per
//! block, timestamps), one submission per part; one readback per frame. The engine thread never
//! calls this: `rf::conv::GpuConv` runs it on its own thread one frame behind (the module's
//! output is then one frame later) and the CPU computes any frame the GPU did not finish in time.

use super::ctx::{cpass, scoped, Ctx};
use super::engine::as_bytes;
use crate::rf::worker::{ChannelSet, N_FEEDS, N_OUT};
use eframe::wgpu;
use rustfft::num_complex::Complex32 as C;
use std::sync::Mutex;

const CONV: &str = include_str!("conv.wgsl");

/// The pipelines (built at device creation, `Ctx::conv`).
pub struct ConvPipe {
    pub bgl: wgpu::BindGroupLayout,
    pub k_load: wgpu::ComputePipeline,
    pub k_ab: wgpu::ComputePipeline,
    pub k_ba: wgpu::ComputePipeline,
    pub k_mac: wgpu::ComputePipeline,
    pub k_out: wgpu::ComputePipeline,
}

/// Bytes of one `Cc` uniform (`conv.wgsl`).
const CC_BYTES: usize = 80;

pub fn build(dev: &wgpu::Device) -> Result<ConvPipe, String> {
    scoped(dev, || {
        let sb = |binding: u32, ro: bool| wgpu::BindGroupLayoutEntry { binding, visibility: wgpu::ShaderStages::COMPUTE, ty: wgpu::BindingType::Buffer { ty: wgpu::BufferBindingType::Storage { read_only: ro }, has_dynamic_offset: false, min_binding_size: None }, count: None };
        let ub = wgpu::BindGroupLayoutEntry { binding: 0, visibility: wgpu::ShaderStages::COMPUTE, ty: wgpu::BindingType::Buffer { ty: wgpu::BufferBindingType::Uniform, has_dynamic_offset: true, min_binding_size: wgpu::BufferSize::new(CC_BYTES as u64) }, count: None };
        let bgl = dev.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor { label: Some("rf conv"), entries: &[ub, sb(1, true), sb(2, false), sb(3, false), sb(4, true), sb(5, true), sb(6, true), sb(7, false)] });
        let pl = dev.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor { label: None, bind_group_layouts: &[Some(&bgl)], immediate_size: 0 });
        let m = dev.create_shader_module(wgpu::ShaderModuleDescriptor { label: Some("rf conv"), source: wgpu::ShaderSource::Wgsl(CONV.into()) });
        let p = |e: &str| dev.create_compute_pipeline(&wgpu::ComputePipelineDescriptor { label: Some(e), layout: Some(&pl), module: &m, entry_point: Some(e), compilation_options: Default::default(), cache: None });
        ConvPipe { k_load: p("k_load"), k_ab: p("k_fft_ab"), k_ba: p("k_fft_ba"), k_mac: p("k_mac"), k_out: p("k_out"), bgl }
    })
}

/// One frame for the GPU: per feed slot its samples (None: silent), the history before the
/// frame (L − 1 samples per slot) and the block counter there (noise offsets), the sets.
pub struct FrameIn<'a> {
    pub feeds: &'a [Option<Vec<C>>],
    pub hist: &'a [Vec<C>],
    pub blocks0: u64,
    pub salt: u64,
    pub nb: usize,
    pub set: &'a ChannelSet,
    pub old: Option<&'a ChannelSet>,
    pub want: [bool; N_OUT],
}

/// What the device keeps between frames: twiddles per N, the sets' H with the noise.
#[derive(Default)]
pub struct Cache {
    n: usize,
    tw: Option<wgpu::Buffer>,
    key: Vec<u64>,
    hh: Option<wgpu::Buffer>,
    /// offsets (vec2 units) of the noise amplitudes and table in `hh`
    offs: (u32, u32),
}

/// The feeds the patched jacks need, the jacks' (feed slot, H) pairs — as `Conv::run` builds them.
pub fn plan<'a>(feeds: &[Option<Vec<C>>], set: &'a ChannelSet, old: Option<&'a ChannelSet>, want: &[bool; N_OUT]) -> (Vec<usize>, Vec<usize>, bool) {
    let old = old.filter(|o| o.n == set.n);
    let used = |s: &ChannelSet, f: usize| s.pairs.iter().any(|p| p.feed == f && p.out < N_OUT && want[p.out]);
    let act: Vec<usize> = (0..N_FEEDS).filter(|&f| feeds.get(f).is_some_and(|x| x.is_some()) && (used(set, f) || old.is_some_and(|o| used(o, f)))).collect();
    let jacks: Vec<usize> = (0..N_OUT).filter(|&o| want[o]).collect();
    let quiet = jacks.iter().all(|&o| {
        let has = |s: &ChannelSet| s.pairs.iter().any(|p| p.out == o && act.contains(&p.feed));
        !has(set) && old.is_none_or(|s| !has(s)) && set.noise.get(o).is_none_or(|v| v.is_none())
    });
    (act, jacks, quiet)
}

/// Convolve one frame on the GPU: the patched jacks' samples (an empty vector: silence), in jack
/// order of `want`; and the GPU time it took (ns).
pub fn run(ctx: &Ctx, pipe: &ConvPipe, cache: &Mutex<Cache>, fi: &FrameIn) -> Result<(Vec<Option<Vec<C>>>, f64), String> {
    ctx.check()?;
    let set = fi.set;
    let old = fi.old.filter(|o| o.n == set.n);
    let (n, l) = (set.n, set.l);
    let hl = l - 1;
    let hop = n - hl;
    let nb = fi.nb;
    let (act, jacks, quiet) = plan(fi.feeds, set, old, &fi.want);
    let mut outs: Vec<Option<Vec<C>>> = (0..N_OUT).map(|o| fi.want[o].then(Vec::new)).collect();
    if quiet || nb == 0 {
        return Ok((outs, 0.0));
    }
    let (nf, nj) = (act.len(), jacks.len());
    let nblk = nb.div_ceil(hop);
    let lg = n.trailing_zeros();
    if !n.is_power_of_two() || n < 64 {
        return Err("convolution size not a power of two".into());
    }
    let dev = &ctx.device;
    let st = wgpu::BufferUsages::STORAGE;
    let mut cg = cache.lock().unwrap_or_else(|e| e.into_inner());
    // twiddles (f64 → f32) and the noise table, once per N / device
    if cg.n != n || cg.tw.is_none() {
        let tw: Vec<[f32; 2]> = (0..n / 2).map(|m| {
            let a = -std::f64::consts::TAU * m as f64 / n as f64;
            [a.cos() as f32, a.sin() as f32]
        }).collect();
        cg.tw = Some(ctx.buffer_init("rf conv tw", as_bytes(&tw), st));
        cg.n = n;
        cg.key.clear();
    }
    let tl = crate::rf::conv::noise_table().len();
    // H per (set, jack, feed) and the noise amplitudes, when the sets or the feeds changed
    let key: Vec<u64> = [set.serial, old.map_or(0, |o| o.serial), n as u64].into_iter().chain(act.iter().map(|&f| f as u64)).chain(jacks.iter().map(|&o| 100 + o as u64)).collect();
    if cg.key != key {
        let mut hh = vec![C::new(0.0, 0.0); 2 * nj * nf * n];
        for (si, s) in [Some(set), old].into_iter().enumerate() {
            let Some(s) = s else { continue };
            for (j, &o) in jacks.iter().enumerate() {
                for p in s.pairs.iter().filter(|p| p.out == o) {
                    if let Some(k) = act.iter().position(|&f| f == p.feed) {
                        let at = ((si * nj + j) * nf + k) * n;
                        hh[at..at + n].copy_from_slice(&p.h);
                    }
                }
            }
        }
        // the noise amplitudes (as vec2 (a, 0)) and the Gaussian table after the H
        let o_amp = hh.len();
        hh.resize(o_amp + nj * n, C::new(0.0, 0.0));
        for (j, &o) in jacks.iter().enumerate() {
            if let Some(Some(a)) = set.noise.get(o) {
                for (y, &v) in hh[o_amp + j * n..o_amp + (j + 1) * n].iter_mut().zip(a.iter()) {
                    *y = C::new(v, 0.0);
                }
            }
        }
        let o_tab = hh.len();
        hh.extend_from_slice(crate::rf::conv::noise_table());
        cg.hh = Some(ctx.buffer_init("rf conv h", as_bytes(&hh), st));
        cg.offs = (o_amp as u32, o_tab as u32);
        cg.key = key;
    }
    // [history | frame] per active feed
    let stride = hl + nb;
    let mut fd = vec![C::new(0.0, 0.0); nf * stride];
    for (k, &f) in act.iter().enumerate() {
        let h = &fi.hist[f];
        let o = k * stride;
        fd[o + hl - h.len().min(hl)..o + hl].copy_from_slice(&h[h.len().saturating_sub(hl)..]);
        if let Some(x) = &fi.feeds[f] {
            let m = x.len().min(nb);
            fd[o + hl..o + hl + m].copy_from_slice(&x[..m]);
        }
    }
    let feed_b = ctx.buffer_init("rf conv feed", as_bytes(&fd), st);
    drop(fd);
    // noise offsets per (block, jack): the CPU's hash (`rf::conv::noise_offset`)
    let noff: Vec<u32> = (0..nblk).flat_map(|b| jacks.iter().map(move |&o| crate::rf::conv::noise_offset(fi.salt, fi.blocks0 + b as u64, o, tl) as u32)).collect();
    let noff_b = ctx.buffer_init("rf conv noff", as_bytes(&noff), st);
    let outb = dev.create_buffer(&wgpu::BufferDescriptor { label: Some("rf conv out"), size: (nj * nb * 8) as u64, usage: st | wgpu::BufferUsages::COPY_SRC, mapped_at_creation: false });
    // parts of blocks (≈ 2 ms each; first guess 8 blocks; a software adapter: one part)
    let batches = nf + 2 * nj;
    // (and at most what one storage binding holds)
    let fit = ((ctx.max_binding / (batches * n * 8) as u64) as usize).max(1);
    let per = ctx.units_per_submit("convolution (per block)", 8.0).map_or(nblk, |u| (u as usize).clamp(1, nblk)).min(fit);
    let part_bytes = (batches * per * n * 8) as u64;
    if part_bytes > ctx.max_binding {
        return Err("convolution part too large for the device".into());
    }
    let fa = dev.create_buffer(&wgpu::BufferDescriptor { label: Some("rf conv a"), size: part_bytes, usage: st, mapped_at_creation: false });
    let fbuf = dev.create_buffer(&wgpu::BufferDescriptor { label: Some("rf conv b"), size: part_bytes, usage: st, mapped_at_creation: false });
    let al = dev.limits().min_uniform_buffer_offset_alignment.max(CC_BYTES as u32) as usize;
    let n_parts = nblk.div_ceil(per);
    let ts = ctx.ts(n_parts as u32);
    let xf = old.is_some() as u32;
    let (tw_b, hh_b, (o_amp, o_tab)) = (cg.tw.as_ref().unwrap(), cg.hh.as_ref().unwrap(), cg.offs);
    for pi in 0..n_parts {
        let b0 = pi * per;
        let nbl = per.min(nblk - b0);
        // the part's dispatch uniforms: load, forward passes, mac, inverse passes, out
        let mut us: Vec<[u32; 20]> = Vec::new();
        let base = |ns: u32, inv: u32, p0: u32, p1: u32| [n as u32, (n / 2) as u32, hl as u32, hop as u32, nbl as u32, b0 as u32, nb as u32, nf as u32, nj as u32, xf, ns, inv, stride as u32, (tl - 1) as u32, p0, p1, o_amp, o_tab, 0, 0];
        us.push(base(1, 0, 0, 0));
        let (xb, yb) = (nf * nbl, nj * (1 + xf as usize) * nbl);
        for s in 0..lg {
            us.push(base(1 << s, 0, xb as u32, 0));
        }
        let x_in_b = lg % 2 == 1;
        us.push(base(1, 0, x_in_b as u32, 0));
        for s in 0..lg {
            us.push(base(1 << s, 1, (xb + yb) as u32, xb as u32));
        }
        // Y starts in the buffer the spectra were not in, and moves at every pass
        let y_start_b = !x_in_b;
        let y_end_b = y_start_b ^ (lg % 2 == 1);
        us.push(base(1, 0, y_end_b as u32, 0));
        let mut ubytes = vec![0u8; al * us.len()];
        for (i, u) in us.iter().enumerate() {
            ubytes[i * al..i * al + CC_BYTES].copy_from_slice(as_bytes(u));
        }
        let ub = ctx.buffer_init("rf conv cc", &ubytes, wgpu::BufferUsages::UNIFORM);
        let bg = dev.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("rf conv bg"),
            layout: &pipe.bgl,
            entries: &[
                wgpu::BindGroupEntry { binding: 0, resource: wgpu::BindingResource::Buffer(wgpu::BufferBinding { buffer: &ub, offset: 0, size: wgpu::BufferSize::new(CC_BYTES as u64) }) },
                wgpu::BindGroupEntry { binding: 1, resource: feed_b.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 2, resource: fa.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 3, resource: fbuf.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 4, resource: hh_b.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 5, resource: tw_b.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 6, resource: noff_b.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 7, resource: outb.as_entire_binding() },
            ],
        });
        let mut enc = dev.create_command_encoder(&Default::default());
        {
            let mut p = cpass(&mut enc, Some(&ts), "convolution (per block)", nbl as f64);
            let wx = |len: usize| (len as u32).div_ceil(64);
            let mut ui = 0usize;
            let mut go = |p: &mut wgpu::ComputePass<'_>, k: &wgpu::ComputePipeline, x: u32, y: u32, z: u32| {
                p.set_pipeline(k);
                p.set_bind_group(0, &bg, &[(ui * al) as u32]);
                p.dispatch_workgroups(x, y, z);
                ui += 1;
            };
            go(&mut p, &pipe.k_load, wx(n), nbl as u32, nf as u32);
            // forward: batches 0..nf·nbl, from a
            let fb_batches = xb as u32;
            let (by, bz) = (fb_batches.min(65535), fb_batches.div_ceil(65535));
            let mut in_a = true;
            for _ in 0..lg {
                go(&mut p, if in_a { &pipe.k_ab } else { &pipe.k_ba }, wx(n / 2), by, bz);
                in_a = !in_a;
            }
            go(&mut p, &pipe.k_mac, wx(n), nbl as u32, (nj * (1 + xf as usize)) as u32);
            // inverse on the Y batches ((nf + set·nj + j)·nblk + b: from batch nf·nblk, `p1`)
            let (yy, yz) = ((yb as u32).min(65535), (yb as u32).div_ceil(65535));
            let mut in_a = !y_start_b;
            for _ in 0..lg {
                go(&mut p, if in_a { &pipe.k_ab } else { &pipe.k_ba }, wx(n / 2), yy, yz);
                in_a = !in_a;
            }
            go(&mut p, &pipe.k_out, wx(hop), nbl as u32, nj as u32);
        }
        if pi + 1 == n_parts {
            ts.resolve(&mut enc);
        }
        ctx.submit("conv", enc.finish());
    }
    drop(cg);
    let raw = ctx.read(&outb, 0, (nj * nb * 8) as u64)?;
    let gpu_ns = ctx.collect(&ts);
    ctx.check()?;
    for (j, &o) in jacks.iter().enumerate() {
        let v: Vec<C> = raw[j * nb * 8..(j + 1) * nb * 8].chunks_exact(8).map(|c| C::new(f32::from_le_bytes([c[0], c[1], c[2], c[3]]), f32::from_le_bytes([c[4], c[5], c[6], c[7]]))).collect();
        outs[o] = Some(v);
    }
    Ok((outs, gpu_ns))
}
