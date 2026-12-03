// ---- heatmap: which records have a beam quad on their left (P5). A quad's ray edge without a
// neighbour quad of the same beam is the beam's edge (a shadow / reflection boundary, the end of
// a fan): the raster shader expands it a little and tests it exactly per cell (the rasteriser's
// fixed-point vertex snapping, ~1/256 of a cell, would otherwise put cell centres within a few
// mm of a boundary on either side, where the UTD term assumes the exact one).
struct Rec {
    o: vec2<f32>, d: vec2<f32>, xv: vec2<f32>, amp: vec2<f32>,
    t: f32, lvl: f32, lossy: f32, ang: f32,
    hrd: vec2<u32>, hfull: vec2<u32>,
    parent: u32, next: u32, cr: u32, ct: u32,
    hit: u32, frm: u32, tree: u32, bits: u32,
    launch: u32, pad: u32,
};
@group(0) @binding(0) var<storage, read> recs: array<Rec>;
@group(0) @binding(1) var<storage, read_write> flags: array<u32>;
struct FU { n: u32, p0: u32, p1: u32, p2: u32 };
@group(0) @binding(2) var<uniform> fu: FU;

@compute @workgroup_size(64)
fn k_flags(@builtin(global_invocation_id) g: vec3<u32>) {
    let i = g.x;
    if (i >= fu.n) { return; }
    let a = recs[i];
    if (a.tree == 0xffffffffu || a.next == 0xffffffffu) { return; }
    let b = recs[a.next];
    if (b.tree != a.tree || any(a.hfull != b.hfull) || a.hit != b.hit) { return; }
    flags[a.next] = 1u;
}
