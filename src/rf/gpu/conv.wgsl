// ---- (P7) overlap-save convolution on the GPU (`conv` GPU / Auto, design C6.5): the same
// arithmetic as the CPU's `rf::conv` per block of `hop` new samples — window [history | feed]
// zero-padded to N, forward FFT, per probe jack Y = Σ_feeds H ⊙ X + noise bins (the CPU's
// Gaussian table at the CPU's hashed offsets), inverse FFT (unnormalised, as rustfft: H carries
// 1/N), the block's samples, a linear crossfade from the old channel set across the frame.
// FFT: radix-2 Stockham autosort (Govindaraju et al. 2008), one dispatch per pass, twiddles
// from an f64-accurate table, so the result matches rustfft's f32 to rounding.

struct Cc {
    n: u32, half: u32, hl: u32, hop: u32,
    // blocks of this part, the first block's index in the frame, frame samples, feeds
    nblk: u32, b0: u32, nb: u32, nf: u32,
    // probe jacks of this part, crossfade (1: the old set too), the FFT pass's Ns, its sign
    // (0 forward, 1 inverse)
    nj: u32, xf: u32, ns: u32, inv: u32,
    // the feed buffer's per-feed stride (hl + nb), the noise table's mask, spare
    stride: u32, tmask: u32, p0: u32, p1: u32,
    // offsets in `hh` (vec2 units) of the noise amplitudes and the noise table
    namp: u32, ntab: u32, q2: u32, q3: u32,
};
@group(0) @binding(0) var<uniform> cc: Cc;
// [history | frame] per feed (stride `cc.stride`)
@group(0) @binding(1) var<storage, read> feed: array<vec2<f32>>;
// the FFT's ping-pong buffers (batch-major: batch · N + bin)
@group(0) @binding(2) var<storage, read_write> fa: array<vec2<f32>>;
@group(0) @binding(3) var<storage, read_write> fb: array<vec2<f32>>;
// H per (jack, feed) of the new set, then the old set (N bins each, zero where no pair); then
// the noise amplitude per (jack, bin) (x; 0: none) at `cc.namp` and the Gaussian table at
// `cc.ntab` (one buffer: the devices' minimum of 8 storage buffers per stage)
@group(0) @binding(4) var<storage, read> hh: array<vec2<f32>>;
// e^{−j2πm/N}, m < N/2
@group(0) @binding(5) var<storage, read> tw: array<vec2<f32>>;
// the noise table's offset per (block, jack)
@group(0) @binding(6) var<storage, read> noff: array<u32>;
// output: per jack the frame's samples
@group(0) @binding(7) var<storage, read_write> outb: array<vec2<f32>>;

fn cm(a: vec2<f32>, b: vec2<f32>) -> vec2<f32> { return vec2<f32>(a.x * b.x - a.y * b.y, a.x * b.y + a.y * b.x); }

// windows of the feeds: fa[(k · nblk + b) · N + i]
@compute @workgroup_size(64)
fn k_load(@builtin(global_invocation_id) g: vec3<u32>) {
    let i = g.x;
    let b = g.y;
    let k = g.z;
    if (i >= cc.n || b >= cc.nblk || k >= cc.nf) { return; }
    let bb = cc.b0 + b;
    let s0 = bb * cc.hop;
    let m = min(cc.hop, cc.nb - s0);
    var v = vec2<f32>(0.0, 0.0);
    if (i < cc.hl + m) { v = feed[k * cc.stride + s0 + i]; }
    fa[(k * cc.nblk + b) * cc.n + i] = v;
}

// one Stockham pass over every batch (y = batch): butterfly j of N/2, Ns = cc.ns; `fwd_ab`
// reads fa and writes fb, `fwd_ba` the other way
fn fft_pass(j: u32, batch: u32, from_a: bool) {
    let n = cc.n;
    let h = cc.half;
    // (`cc.p0`: the end of the dispatch's batches)
    if (j >= h || batch >= cc.p0) { return; }
    let base = batch * n;
    let ns = cc.ns;
    let t = j % ns;
    var w = tw[t * (h / ns)];
    if (cc.inv == 1u) { w.y = -w.y; }
    var v0: vec2<f32>;
    var v1: vec2<f32>;
    if (from_a) { v0 = fa[base + j]; v1 = fa[base + j + h]; } else { v0 = fb[base + j]; v1 = fb[base + j + h]; }
    v1 = cm(v1, w);
    let d = (j / ns) * 2u * ns + t;
    if (from_a) { fb[base + d] = v0 + v1; fb[base + d + ns] = v0 - v1; } else { fa[base + d] = v0 + v1; fa[base + d + ns] = v0 - v1; }
}
// (`cc.p1`: the first batch of the dispatch: 0 for the feeds' spectra, nf · nblk for the Y's)
@compute @workgroup_size(64)
fn k_fft_ab(@builtin(global_invocation_id) g: vec3<u32>) { fft_pass(g.x, g.y + 65535u * g.z + cc.p1, true); }
@compute @workgroup_size(64)
fn k_fft_ba(@builtin(global_invocation_id) g: vec3<u32>) { fft_pass(g.x, g.y + 65535u * g.z + cc.p1, false); }

// Y (and the old set's Yo) per (jack, block): the spectra are in `fa` or `fb` (`cc.p0`: 0 = fa)
// at [(k · nblk + b) · N]; Y goes to the other buffer at [((nf + set · nj + j) · nblk + b) · N]
// (the buffers hold nf + 2·nj batches)
@compute @workgroup_size(64)
fn k_mac(@builtin(global_invocation_id) g: vec3<u32>) {
    let i = g.x;
    let b = g.y;
    let jz = g.z;
    let j = jz % cc.nj;
    let sv = jz / cc.nj;
    if (i >= cc.n || b >= cc.nblk || sv > cc.xf) { return; }
    var y = vec2<f32>(0.0, 0.0);
    for (var k = 0u; k < cc.nf; k++) {
        let hv = hh[((sv * cc.nj + j) * cc.nf + k) * cc.n + i];
        var x: vec2<f32>;
        if (cc.p0 == 0u) { x = fa[(k * cc.nblk + b) * cc.n + i]; } else { x = fb[(k * cc.nblk + b) * cc.n + i]; }
        y += cm(hv, x);
    }
    // the noise bins: the same in both sets (the crossfade keeps the noise whole)
    let a = hh[cc.namp + j * cc.n + i].x;
    if (a != 0.0) {
        let off = noff[(cc.b0 + b) * cc.nj + j];
        y += hh[cc.ntab + ((off + i) & cc.tmask)] * a;
    }
    let o = ((cc.nf + sv * cc.nj + j) * cc.nblk + b) * cc.n + i;
    if (cc.p0 == 0u) { fb[o] = y; } else { fa[o] = y; }
}

// the block's samples into the frame (`cc.p0`: the inverse FFT's result in 0 = fa, 1 = fb),
// crossfaded old → new across the frame as the CPU does
@compute @workgroup_size(64)
fn k_out(@builtin(global_invocation_id) g: vec3<u32>) {
    let i = g.x;
    let b = g.y;
    let j = g.z;
    if (i >= cc.hop || b >= cc.nblk || j >= cc.nj) { return; }
    let s = (cc.b0 + b) * cc.hop + i;
    if (s >= cc.nb) { return; }
    let o = ((cc.nf + j) * cc.nblk + b) * cc.n + cc.hl + i;
    var y: vec2<f32>;
    if (cc.p0 == 0u) { y = fa[o]; } else { y = fb[o]; }
    if (cc.xf == 1u) {
        let oo = ((cc.nf + cc.nj + j) * cc.nblk + b) * cc.n + cc.hl + i;
        var q: vec2<f32>;
        if (cc.p0 == 0u) { q = fa[oo]; } else { q = fb[oo]; }
        let u = f32(s + 1u) / f32(cc.nb);
        y = q + (y - q) * u;
    }
    outb[j * cc.nb + s] = y;
}
