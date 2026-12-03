// The tube camera's shaders: what they share (DECISIONS 300; the Rust side
// is tubecam/gpu.rs, whose `Uniforms` mirrors `Cam`). Tube coordinates:
// metres, the layer at z = 0, z towards the gun, x along the camera's right,
// y along its up. Raster coordinates u (right), v (down), ±0.5 over the
// picture: the target's point for (u, v) is (−u W, v H) (the lens's image
// is upside down).

// The landing tables' layout (trace.rs: NU, NV, PROFILE, ACCEPT,
// NODE_FLOATS): per node the spot's centre x, y, its box's half-size, a
// spare, a PROFILE² density (per m², over the box about the centre), then
// the acceptance over ACCEPT steps from beam.z to beam.w volts.
#define NU 17u
#define NV 13u
#define PROFILE 16u
#define ACCEPT 32u
#define NODE_FLOATS 292u
// Rays the debug view records, and points of each.
#define REC_RAYS 24u
#define REC_VERTS 16u
// Fixed point: a ray's light deposited (per unit of the lens picture's
// value).
#define FLARE_ONE 4096.0

// The surfaces (optics.rs).
#define S_FRONT 0u
#define S_LAYER 1u
#define S_RIM 2u
#define S_MESH 3u
#define S_WALL 4u
#define S_G2 5u

layout(std140, binding = 0) uniform Cam {
    vec4 scan;        // W, H (scanned area), faceplate thickness, its index
    vec4 geo;         // mesh z, mesh open share, mesh reflectance, electrodes'
    vec4 geo2;        // wall radius, envelope radius, G2's z, rays a cell
    vec4 grid;        // elements across, down, pitch, an element's area
    vec4 grid0;       // centre x of column 0, y of row 0; the window's first column, row
    vec4 cells;       // optics cells across, down, cell width, height
    vec4 band[3];     // per tube (R, G, B): layer index, optical depth, diffuse share, band share
    vec4 photo;       // 0 blocking / 1 ohmic, s (A/lm) or gamma, m, signal plate V
    vec4 photo_k;     // ohmic K's log-quadratic k0, k1, k2; capacitance per area
    vec4 dark;        // dark current density at the rating (with the temperature), slope 0, slope 1, log10 rated V
    vec4 misc;        // rated V, bias light (lux), (spare), charge units per coulomb
    vec4 traps[3];    // share, capacity (V), release time (s)
    vec4 beam;        // beam current (A), the tables' edge, acceptance from, to (V)
    vec4 tline;       // line period, active line, active start in the line, picture rows of a frame
    vec4 tline2;      // first line's start after the field's start: first field, second; lines a field; samples a line
    vec4 rowpar;      // row parity of the first field, of the second; the slice's length (s); the field period (s)
    vec4 fld[3];      // fields in the slice: start (s, from the slice's), which (0/1), signal slot, used
    vec4 lens;        // the lens picture's width, height; lux on the faceplate per unit of it; the f-number
    vec4 view_pos;    // CRTX view: position, focal length (px)
    vec4 view_right;  // right, width
    vec4 view_up;     // up, height
    vec4 view_fwd;    // forward
    vec4 tube_pos;    // the virtual camera: the lens's point, the target's distance behind it
    vec4 tube_fwd;
    vec4 tube_right;
    vec4 tube_up;
    uvec4 ids;        // frame seed, the debug view's tube, segments, record rays (0/1)
    vec4 extra;       // the lens picture's scale to one field's light; the elements' stored potential's zero (V); (spare) ×2
};

#ifdef TUBE_RAYS
layout(binding = 1) uniform accelerationStructureEXT tlas;
#endif
layout(binding = 2, rgba16f) uniform readonly image2D lens_img;
layout(binding = 3, rgba16f) uniform image2D out_img;
layout(std430, binding = 4) readonly buffer Nodes { float nodes[]; };
layout(std430, binding = 5) buffer State { vec4 state[]; };
layout(std430, binding = 6) buffer Signal { uint signal[]; };
layout(std430, binding = 7) buffer Flare { uint flare[]; };
layout(std430, binding = 8) buffer Parts { vec4 parts[]; };
layout(std430, binding = 9) buffer Glob { vec4 glob[]; };
layout(std430, binding = 10) readonly buffer Segs { vec4 segs[]; };
layout(std430, binding = 11) buffer Rec { vec4 rec[]; };
layout(std430, binding = 12) buffer Stats { uint stats[]; };

uint hash(uint x) {
    x ^= x >> 16; x *= 0x7feb352du;
    x ^= x >> 15; x *= 0x846ca68bu;
    x ^= x >> 16;
    return x;
}

// Uniform in [0, 1).
float rnd(inout uint s) {
    s = s * 747796405u + 2891336453u;
    uint w = ((s >> ((s >> 28u) + 4u)) ^ s) * 277803737u;
    return float((w >> 22u) ^ w) * (1.0 / 4294967296.0);
}

// The lens picture (linear light, scRGB) at raster (u, v), bilinear; the
// edge's beyond it.
vec3 lens_at(float u, float v) {
    vec2 px = vec2((u + 0.5) * lens.x - 0.5, (v + 0.5) * lens.y - 0.5);
    ivec2 lim = ivec2(lens.xy) - 1;
    px = clamp(px, vec2(0.0), vec2(lim));
    ivec2 i0 = ivec2(floor(px));
    ivec2 i1 = min(i0 + 1, lim);
    vec2 f = px - vec2(i0);
    vec3 a = imageLoad(lens_img, i0).rgb, b = imageLoad(lens_img, ivec2(i1.x, i0.y)).rgb;
    vec3 c = imageLoad(lens_img, ivec2(i0.x, i1.y)).rgb, d = imageLoad(lens_img, i1).rgb;
    // (the picture holds the light of the fields the frame drew: a late
    // frame's, two; as one field's)
    return max(mix(mix(a, b, f.x), mix(c, d, f.x), f.y), vec3(0.0)) * extra.x;
}
