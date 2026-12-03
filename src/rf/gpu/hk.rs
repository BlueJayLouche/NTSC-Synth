//! The H kernel's host side (design C6.2): every (TX, probe) pair of a job in one dispatch.
//! C_p comes from the CPU (f64 `channel::coefs`, calibrated), the interval / weight of each bin
//! on the pair's coefficient grid as `synth_h` computes them, the delay phase as 48-bit
//! fixed-point turns reduced in f64 (see `h.wgsl`). Output: H on the N-bin grid, natural order,
//! for `channel::tl_finish`.

use super::ctx::{cpass, Ctx};
use super::engine::{as_bytes, words};
use crate::rf::channel::{synth_h, Band, PathCoef};
use crate::rf::C64;
use eframe::wgpu;

/// One pair: its coefficient grid, kept paths and FFT size.
pub struct HJob<'a> {
    pub grid: &'a [f64],
    pub pcs: &'a [PathCoef],
    pub n: usize,
}

const TWO48: f64 = 281_474_976_710_656.0;

/// x (turns) mod 1 as 48-bit fixed point, split (high 32 bits, low 16 bits).
fn fixed48(x: f64) -> (u32, u32) {
    let v = ((x.rem_euclid(1.0) * TWO48).round() as u64) & ((1u64 << 48) - 1);
    ((v >> 16) as u32, (v & 0xffff) as u32)
}

pub fn synth(ctx: &Ctx, band: &Band, jobs: &[HJob]) -> Result<Vec<Vec<C64>>, String> {
    ctx.h_usable()?;
    ctx.check()?;
    let hp = ctx.hk.as_ref().ok_or("H kernel missing")?;
    if jobs.is_empty() {
        return Ok(Vec::new());
    }
    if jobs.len() > 65535 {
        return Err("too many pairs".into());
    }
    let np = jobs.len();
    let mut hin: Vec<u32> = vec![0; 8 * np];
    let mut coef: Vec<[f32; 2]> = Vec::new();
    let mut paths: Vec<u32> = Vec::new();
    let mut out_off = 0usize;
    let mut n_max = 0usize;
    for (k, j) in jobs.iter().enumerate() {
        let n = j.n;
        let ng = j.grid.len();
        if ng < 2 {
            return Err("coefficient grid too short".into());
        }
        n_max = n_max.max(n);
        let df = band.fs / n as f64;
        // interval and weight per bin, exactly as `synth_h`
        let iw_off = hin.len();
        for b in 0..n {
            let f = band.bin_freq(b, n);
            let i = j.grid.partition_point(|&g| g <= f).clamp(1, ng - 1) - 1;
            let w = ((f - j.grid[i]) / (j.grid[i + 1] - j.grid[i])).clamp(0.0, 1.0);
            hin.push(i as u32);
            hin.push((w as f32).to_bits());
        }
        let p_off = paths.len() / 4;
        let f0 = band.bin_freq(0, n);
        for pc in j.pcs {
            let c_off = coef.len() as u32;
            coef.extend(pc.c.iter().map(|v| [v.re as f32, v.im as f32]));
            // e^{−j2πfτ}: −τ·f_0 and −τ·Δf in turns, mod 1, in f64
            let (p0h, p0l) = fixed48(-(f0 * pc.tau).fract());
            let (dh, dl) = fixed48(-(df * pc.tau).fract());
            paths.extend_from_slice(&[p0h, dh, p0l | dl << 16, c_off]);
        }
        hin[8 * k..8 * k + 8].copy_from_slice(&[p_off as u32, j.pcs.len() as u32, iw_off as u32, n as u32, out_off as u32, ng as u32, 0, 0]);
        out_off += n;
    }
    let paths_at = hin.len() as u32;
    hin.extend_from_slice(&paths);
    if (n_max as u64).div_ceil(64) > 65535 || (hin.len() as u64 * 4).max(coef.len() as u64 * 8).max(out_off as u64 * 8) > ctx.max_binding {
        return Err("H job too large for the device".into());
    }
    let dev = &ctx.device;
    let hin_b = ctx.buffer_init("rf hin", as_bytes(&hin), wgpu::BufferUsages::STORAGE);
    let coef_b = ctx.buffer_init("rf coef", as_bytes(&coef), wgpu::BufferUsages::STORAGE);
    let hout = dev.create_buffer(&wgpu::BufferDescriptor { label: Some("rf hout"), size: (out_off as u64 * 8).max(16), usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_SRC, mapped_at_creation: false });
    // (P7, design D6.5) the pairs in parts of about 2 ms each (measured GPU cost per bin × path;
    // first guess 1e8 terms, ~an RTX's 2 ms), one submission each; one part on a software adapter
    let per_sub = ctx.units_per_submit("H kernel", 1e8).unwrap_or(f64::INFINITY);
    let mut parts: Vec<(usize, usize, f64)> = Vec::new();
    let (mut p0, mut acc) = (0usize, 0.0f64);
    for (k, j) in jobs.iter().enumerate() {
        let u = j.n as f64 * j.pcs.len().max(1) as f64;
        if k > p0 && acc + u > per_sub {
            parts.push((p0, k, acc));
            p0 = k;
            acc = 0.0;
        }
        acc += u;
    }
    parts.push((p0, np, acc));
    let ts = ctx.ts(parts.len() as u32);
    for (pi, &(a, b, units)) in parts.iter().enumerate() {
        let hc = ctx.buffer_init("rf hc", as_bytes(&[np as u32, paths_at, a as u32, 0]), wgpu::BufferUsages::UNIFORM);
        let bg = dev.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("rf h bg"),
            layout: &hp.bgl,
            entries: &[
                wgpu::BindGroupEntry { binding: 0, resource: hc.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 1, resource: hin_b.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 2, resource: coef_b.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 3, resource: hout.as_entire_binding() },
            ],
        });
        let n_part = jobs[a..b].iter().map(|j| j.n).max().unwrap_or(0);
        let mut enc = dev.create_command_encoder(&Default::default());
        {
            let mut p = cpass(&mut enc, Some(&ts), "H kernel", units);
            p.set_pipeline(&hp.k_h);
            p.set_bind_group(0, &bg, &[]);
            p.dispatch_workgroups(n_part.div_ceil(64) as u32, (b - a) as u32, 1);
        }
        if pi + 1 == parts.len() {
            ts.resolve(&mut enc);
        }
        ctx.submit("hk", enc.finish());
    }
    let r = words(&ctx.read(&hout, 0, out_off as u64 * 8)?);
    ctx.collect(&ts);
    let mut out = Vec::with_capacity(np);
    let mut o = 0usize;
    for j in jobs {
        out.push((0..j.n).map(|b| C64::new(f32::from_bits(r[2 * (o + b)]) as f64, f32::from_bits(r[2 * (o + b) + 1]) as f64)).collect());
        o += j.n;
    }
    Ok(out)
}

/// The kernel against `synth_h`: three pairs of pseudo-random paths (delays to 20 µs, two grid
/// sizes), |ΔH| below 1e-5 of each pair's peak (f32 coefficients and sums).
pub fn selftest(ctx: &Ctx) -> Result<(), String> {
    let band = Band::from_start(54e6, 53.2e6);
    let mut s = 0x9E3779B97F4A7C15u64;
    let mut rnd = || {
        s ^= s << 13;
        s ^= s >> 7;
        s ^= s << 17;
        (s >> 11) as f64 / (1u64 << 53) as f64
    };
    let grid1 = band.coarse();
    let mut grid2 = band.coarse();
    grid2.extend([60.1e6, 61.3e6, 75.0e6]);
    grid2.sort_by(|a, b| a.partial_cmp(b).unwrap());
    let mk = |rnd: &mut dyn FnMut() -> f64, ng: usize, n: usize| -> Vec<PathCoef> { (0..n).map(|_| PathCoef { tau: 2e-8 + 2e-5 * rnd(), c: (0..ng).map(|_| C64::new(rnd() - 0.5, rnd() - 0.5)).collect() }).collect() };
    let p1 = mk(&mut rnd, grid1.len(), 70);
    let p2 = mk(&mut rnd, grid2.len(), 3);
    let p3 = mk(&mut rnd, grid1.len(), 1);
    let jobs = [HJob { grid: &grid1, pcs: &p1, n: 4096 }, HJob { grid: &grid2, pcs: &p2, n: 8192 }, HJob { grid: &grid1, pcs: &p3, n: 1024 }];
    let g = synth(ctx, &band, &jobs)?;
    for (k, j) in jobs.iter().enumerate() {
        let c = synth_h(&band, j.grid, j.pcs, j.n);
        let peak = c.iter().map(|v| v.norm()).fold(0.0, f64::max);
        let err = g[k].iter().zip(&c).map(|(a, b)| (a - b).norm()).fold(0.0, f64::max);
        if !(err <= 1e-5 * peak.max(1e-30)) {
            return Err(format!("pair {k}: |ΔH| {err:.2e} of peak {peak:.2e}"));
        }
    }
    Ok(())
}
