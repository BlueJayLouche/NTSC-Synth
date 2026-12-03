// Shared definitions for every CRT pass. The layout of Globals matches
// `Globals` in crt_gpu/src/renderer.rs. The yoke field and Boris integrator
// match crt_core/src/electron.rs.
#extension GL_EXT_ray_query : require
#extension GL_EXT_control_flow_attributes : enable

#define PI 3.14159265358979

// Ray tracing instance masks.
#define M_PHOSPHOR 0x04u
#define M_GLASS_OUT 0x08u
#define M_GLASS_IN 0x10u
#define M_BEZEL 0x20u
#define M_FUNNEL 0x40u
#define M_SHELL 0x80u
#define M_ROOM 0x01u
#define M_SLOT 0x02u

// Fixed point scales for atomic adds.
#define DEP_FIX 1048576.0
const float ELECTRON_QM = -1.75882001e11; // e over rest mass, negative
const float C_LIGHT = 2.99792458e8;
#define FILM_FIX 1.0e11

layout(std140, binding = 0) uniform Globals {
    vec4 cam_pos;    // xyz, focal length in pixels
    vec4 cam_right;  // xyz, film width
    vec4 cam_up;     // xyz, film height
    vec4 cam_fwd;    // xyz, eye persistence ring slot
    vec4 surf;       // inverse radii kx ky, outer kx ky
    vec4 glass;      // thickness, ior, absorption per metre, bezel roughness
    vec4 mask;       // pitch, slot pitch y, slot half-width, slot half-height
    vec4 mask2;      // q, phosphor half depth, cols, rows
    vec4 yoke;       // z centre, half width, k_h, k_v
    vec4 yoke2;      // z start, z end, z lens, steps
    vec4 gunx;       // red x, green x, blue x, static kick scale
    vec4 aim;        // aim z, peak field h, peak field v, stagger (1 or 0)
    vec4 spot;       // sigma, bloom, lens sigma, peak current
    vec4 focus;      // focus, dynamic focus, even brightness across columns, unused
    vec4 motion;     // sample period, horizontal travel per sample, doming, sample count
    vec4 frame;      // tube dt, tube dt for exposure, frame counter, draw over the cabinet (1 on)
    vec4 decay_r;    // tau1, tau2, weight1, weight2
    vec4 decay_g;
    vec4 decay_b;
    vec4 phos;       // saturation energy, body albedo, the eye's held light's brightness (v0.8.165, slow motion), unused
    vec4 lm;         // lumens per deposit unit for r g b, eye decay time in simulated seconds
    vec4 earth;      // stray field xyz, unused
    vec4 room;       // the room's own light × (1; the second view: the fields its screen light holds, the eye window's drawn time × field rate), reflection strength, exposure, full-speed share of the eye
    vec4 bezel;      // albedo rgb, phosphor fill
    vec4 conv;       // static convergence x y, interior triangle offset, shell triangle offset
    vec4 qgrade;     // Q grade terms x2, y2, x2y2, x4
    vec4 misc;       // Q grade y4, phosphor scatter sigma, frames the eye window reaches (eye_w), glare
    vec4 maps;       // coated half x, coated half y, moire strength, contrast kept on the slowest waves
    vec4 cab0;       // panel half width, panel top, panel bottom, seam y
    vec4 cab1;       // grille centre x, centre y, half width, half height
    vec4 cab2;       // button row y, panel front z, shell joint z, shell back z
    vec4 cab3;       // shell step z, shell wall thickness, cathode z, screw well x
    vec4 cab4;       // screw well upper y, lower y, lip opening half x, half y
    vec4 feat0;      // halation on, ray traced panel reflection on, room blend, panel light blend
    vec4 feat2;      // electron scatter, unused, unused, X-ray beams stop on the mask (1 on)
    vec4 feat3;      // show scatter, haze strength, shadow rays on, X-ray view (1 on)
    vec4 yoke3;      // field from windings (1 on), Q grade x^6, y^6, corners
    vec4 yoke4;      // yoke shift x, shift y, cos and sin of its rotation
    vec4 wind[48];   // along the yoke: dipole share, its slope, own sextupole, trim sextupole
    vec4 shape_box;  // part of the screen in view up close: x0 y0 x1 y1
    vec4 mag0;       // magnet position, strength in A m2
    vec4 mag1;       // fly the drift in steps, degaussing, show magnet, gamma while a magnet acts or 0
    vec4 pass5;      // scatter measuring: first cell, cells, total cells, pass number
    vec4 pass6;      // room light on the screen's face: first, count, total, pass number
    vec4 pass7;      // what the lip sees in each direction: first, count, total, pass number
    vec4 pass8;      // the screen's light on the walls: first, count, total, pass number
    vec4 pass9;      // room light on the walls: first, count, total, pass number
    vec4 room2;      // walls on (1), half width of the room, height, unused
    vec4 feat1;      // camera jitter x y in pixels, edge smoothing on, maps needed + panel plane (1 or 2)
    vec4 stage;      // plane height, grid centre x, z, strength of the screen's light on surfaces
    vec4 albedo;     // plane colour
    vec4 pass0;      // plane's screen transport: first, count, total, pass number
    vec4 pass1;      // set's screen transport: first, count, total, pass number
    vec4 pass2;      // plane's sun or lamp samples: first, count, total, pass number
    vec4 pass3;      // set's sun or lamp samples: first, count, total, pass number
    vec4 pass4;      // panel lip's screen transport: first, count, total, pass number
    vec4 light;      // kind (0 off, 1 sun, 2 lamp), level now, shadow rays per pixel, shadow blend
    vec4 lamp_pos;   // lamp position, unused
    vec4 lamp_axis;  // lamp aim, unused
    vec4 sun;        // direction to the sun, strength
    vec4 sun_col;    // sun colour; w: wide screen waves taken out (1 on)
    vec4 sky;        // sky colour; w: colour kept on the slowest screen waves
    vec4 box_min;    // box around the whole set
    vec4 box_max;
    vec4 spec_floor[3];  // columns: what each phosphor's light returns from the floor
    vec4 spec_wall[3];   // the same for the walls
    vec4 own_floor;  // colour of the floor under the lamp or sun
    vec4 own_wall;   // and of the walls
    vec4 case_col;   // what one wall of the case passes in r g b, frost 0 to 1
    vec4 case2;      // front panel frosted, share a wall scatters at normal incidence, frost pass on, how many pixels may reuse what is behind it
    uvec4 frost_off[2];  // where each level of the frost pyramid starts
    uvec4 frost_slot;    // this frame's and last frame's place in frost_hist
    vec4 prev_pos;   // last frame's camera position, focal length in pixels
    vec4 prev_right; // and its axes
    vec4 prev_up;    // w: camera at rest, so frost samples may vary
    vec4 prev_fwd;   // w: share of a new frame in what settles behind frost
    vec4 screen_edge; // half width and height of the opening, its corner radius, strength of the glow around it
    vec4 sound0;     // centre of the listener's head, its radius
    vec4 sound1;     // towards the right ear, metres sound travels this frame
    vec4 sound2;     // towards the left ear, new paths per speaker this frame
    vec4 sound3;     // out of the nose, energy under which a path may stop
    vec4 sound4;     // speaker x either side, y, z, radius of the sphere around the head
    vec4 sound5;     // air's absorption per metre, low four bands
    vec4 sound6;     // and high four
    vec4 sound7;     // paths per speaker, room softness, rays start at the head, exact reflections on
    vec4 sound8;     // low corner of the box around the set, chance an empty place starts a path
    vec4 sound9;     // high corner, real early echoes on
    uvec4 sound_clock; // x: millimetres sound has travelled since it started. y: sound flags. z: echo paths to draw. w: most exact bounces
    vec4 wave[12];    // the wave solver, as `wave_globals` in renderer.rs fills it
    vec4 sound_leak[2]; // what gets out through the shell by band, against the sound from the front
    vec4 matte;      // x: how matte the outer face of the glass is, y: glow round bright slots, z: exact pixel coverage on, w: subpixel layout (0 off, 1 RGB, 2 BGR, 3 RWBG, 4 QD-OLED triangle)
    vec4 reuse;      // x: still shading kept (1 on), y: wake boxes in use, z: room at half resolution, w: the camera meters what it sees (close to the glass)
    vec4 wake_min[4]; // boxes where the scene may change: pixels whose camera ray crosses one
    vec4 wake_max[4]; // are shaded in full every frame
    // Room upscaled (DLSS): the camera's room pass runs at render size, and the picture pass takes
    // the upscaled room. [0].xyz last frame's camera position, w: on. [1].xyz last frame's right,
    // w: render width. [2].xyz last frame's up, w: render height. [3].xyz last frame's forward,
    // w: last frame's focal length in render pixels. [4].xy where the room pass samples in its
    // pixel (render pixels, x right, y down), z: focal length in render pixels, w: write the
    // screen's coverage (frame generation).
    vec4 upscale[5];
    vec4 button;      // the power key: centre x, y, the smaller half size (the symbol's scale), face z (cabinet::power_button)
    mat4 to_srgb;    // film channels to linear Rec.709
    vec4 eye_w[2];   // the eye window's weight of each frame in the ring, newest first (by the tube time each drew; sum 1)
} g;

// The eye window's weight of the frame n back in the ring (v0.8.119).
float eyeW(uint n) { return g.eye_w[n >> 2u][n & 3u]; }

layout(binding = 1) uniform accelerationStructureEXT tlas;

struct Dot { float cx, cy, cz; uint color; float hu, hv, hd, pad; };
layout(std430, binding = 2) readonly buffer Dots { Dot dots[]; };
// Matches BLACK_BORDER in params.rs.
const float BLACK_BORDER = 0.004;
// How far each volume is shown from where the beam meets it. See Lattice::build.
layout(std430, binding = 73) readonly buffer DotShown { vec2 dot_shown[]; };
// Per slot, what exact coverage reads: where it is seen (centre plus `dot_shown`), and its
// half-width and half-height clamped and cut at the black border. Height 0: nothing shows.
layout(std430, binding = 85) readonly buffer SlotSeen { vec4 slot_seen[]; };
// Per slot, its light held by the eye the same way the film is (resolve.comp): what the camera
// pass gathers (the glow, slots drawn close up, exact coverage) reads this.
layout(std430, binding = 50) buffer LightAvg { vec2 light_avg[]; }; // x: held light, y: this frame's light
// Per slot, its light in each of the last 8 frames, the same ring the film's history uses.
layout(std430, binding = 76) buffer LightRing { float light_ring[]; };
// Per slot, four rows, for slots drawn by the camera pass up close (emit.comp writes them):
// centre x y and lit half-extents in metres; bands a; bands b; radiance per unit light,
// the frame it was written in, soft top and bottom edge in metres, unused.
layout(std430, binding = 74) buffer BigSlots { vec4 big_slots[]; };
// Each slot's glow for the camera pass, written by emit.comp: lit part's middle and half-size,
// eight bands' glow (or one, when alike), and the frame it was written in. See slotGlow.
layout(std430, binding = 78) buffer GlowRec { vec4 glow_rec[]; };
// The room's shading per two by two pixels (camera.comp, half pass): room light and depth to the
// first surface, then that surface's normal and what it is.
layout(std430, binding = 79) buffer RoomHalf { vec4 room_half[]; };
// Room upscaled (g.upscale): the room pass's light, depth (near / distance) and motion (to where
// each pixel's surface was last frame, in render pixels); the upscaled light; and how much of
// each pixel the screen covers.
layout(rgba16f, binding = 80) uniform image2D room_in;
layout(r32f, binding = 81) uniform image2D room_depth;
layout(rg16f, binding = 82) uniform image2D room_motion;
layout(rgba16f, binding = 83) uniform image2D room_out;
layout(r32f, binding = 84) uniform image2D screen_cover;
// The distance depth 1 stands for. Matches `UPSCALE_NEAR` in renderer.rs.
#define UPSCALE_NEAR 0.001

// Share of a slot's light that glows, from how bright it is. `bright` is judged against the
// slot's own colour at full drive, where a full white field measures about 250. Taken back
// to a picture level (gamma 2.4), it grows as level^1.5 with no point where it stops: a
// half-bright slot glows about a third as much as a full one, a fifth-bright one a tenth.
float glowShare(float bright) {
    float level = pow(clamp(bright / 250.0, 0.0, 1.0), 1.0 / 2.4);
    return level * sqrt(level);
}
layout(std430, binding = 3) buffer DotState { float dot_state[]; }; // light, s1, s2, eye
layout(std430, binding = 4) buffer Deposit { uint deposit[]; };      // light, s1, s2, eye

struct BeamSample { float bh, bv, ir, ig, ib, kv, t, krx, kry, kbx, kby, fxx, fxy, fyx, fyy, run, sweep; };
layout(std430, binding = 5) readonly buffer Samples { BeamSample samples[]; };
layout(std430, binding = 6) buffer Film { uint film[]; };
layout(std430, binding = 7) buffer MapDep { uint map_dep[]; };
layout(std430, binding = 8) buffer History { float history[]; };
layout(std430, binding = 9) readonly buffer Attrs { vec4 attrs[]; };   // three per triangle
layout(std430, binding = 10) buffer Heat { float heat[]; };
layout(std430, binding = 11) buffer HeatDep { uint heat_dep[]; };
layout(std430, binding = 13) buffer MapVal { float map_val[]; };
layout(std430, binding = 15) buffer Bloom { float bloom[]; };
layout(std430, binding = 16) buffer Landed { uint landed[]; };        // light, s1, s2, eye
layout(std430, binding = 17) buffer SlotErr { float slot_err[]; };    // arrival error, xyz
// Per vertex: position, then normal.
struct BakeVertex { vec4 pos_sky; vec4 normal_key; };
layout(std430, binding = 18) buffer Bake { BakeVertex bake[]; };
// Per triangle corner: vertex index shifted up 6, material in the low bits.
layout(std430, binding = 19) readonly buffer Corners { uint corners[]; };
// Spot shape per gun at every eighth sample, for one unit of lens sigma.
layout(std430, binding = 20) buffer SpotJ { vec4 spot_j[]; };
// Where every SPOT_STRIDE-th sample lands on the mask (xy) and its horizontal drive (z), per gun.
layout(std430, binding = 77) buffer SpotLand { vec4 spot_land[]; };
// Where each slot's last ray landed, kept until the beam's path moves.
// Rays actually cast this frame, by pass, read back for the panel.
layout(std430, binding = 22) buffer Rays { uint rays[]; };
// Light on the plane, on a grid finest around the set. SCREEN_NODES numbers per grid
// point: how much of each point on a 9 x 7 net over the screen reaches it. The net's
// weights overlap smoothly, so a small moving bright area moves its light smoothly.
#define GRID 384u
#define SCREEN_CELLS_X 8u
#define SCREEN_CELLS_Y 6u
#define SCREEN_NODES 63u
#define GROUP_CELLS_X 3u
#define GROUP_CELLS_Y 2u
#define GROUP_NODES 12u
layout(std430, binding = 23) buffer PlaneT { float plane_t[]; };
// Two per grid point: the screen's light now; sky light, with how much the sun or lamp is seen in w.
layout(std430, binding = 24) buffer PlaneNow { vec4 plane_now[]; };
// Per plane grid point, the light it sends towards a rough reflection: lit by the room, the
// sun or lamp and the screen, in the floor's colour. Written in stage_light.comp each frame
// so a blurred reflection reads one grid instead of working the plane's light out again.
layout(std430, binding = 75) buffer PlaneRough { vec4 plane_rough[]; };
// Two per vertex of the set: the screen's light by way of the plane; sky and bounced
// sun or lamp light, with how much the sun or lamp is seen in w.
layout(std430, binding = 25) buffer VertLight { vec4 vert_light[]; };
// Per vertex, for each of its two sides: GROUP_NODES numbers like plane_t, then how open that side is.
#define VERT_STEP ((GROUP_NODES + 1u) * 2u)
layout(std430, binding = 26) buffer VertT { float vert_t[]; };
// How much of the sun or lamp each camera pixel sees, from rays.
layout(std430, binding = 27) buffer Shade { float shade[]; };
// Colour at each point of the plane's net, then the coarse net, then the lip's net.
layout(std430, binding = 28) buffer ScreenCells { vec4 screen_cells[]; };
// The panel's lip sees the screen itself, so it uses a finer net. Each lip point
// holds, per net point, the mean direction in xyz and the amount of light in w.
#define LIP_CELLS_X 16u
#define LIP_CELLS_Y 12u
#define LIP_NODES 221u
#define LIP_FIRST (SCREEN_NODES + GROUP_NODES)
// Close to the glass the net is too coarse, so each lip point also records a small
// patch of screen beside it, which follows the lip point instead of a fixed net.
#define LIP_NEAR_SIDE 6u
#define LIP_NEAR 36u
#define LIP_RECORD (LIP_NODES + LIP_NEAR)
#define NEAR_HALF 0.02

layout(std430, binding = 29) readonly buffer LipIds { uint lip_ids[]; };    // set vertex of each lip point
layout(std430, binding = 30) readonly buffer LipSlot { uint lip_slot[]; };  // lip point of each set vertex, plus 1
layout(std430, binding = 31) buffer LipT { vec4 lip_t[]; };
// Three per lip point, one per colour: direction the light comes from in xyz, amount in w.
layout(std430, binding = 32) buffer LipNow { vec4 lip_now[]; };
// Electron scatter: how much of what lands in each screen cell ends up in each other,
// measured with rays, then this frame's source and resulting haze per cell.
#define SCATTER_W 48u
#define SCATTER_H 36u
#define SCATTER_CELLS 1728u
// Where scattered electrons land is kept on a coarser grid than where they start, which
// lets all of it be worked out every frame. It is then enlarged smoothly for the phosphors.
// Share of the "Screen light on surfaces" level that reaches the panel's lip. The lip is
// beside the picture and would otherwise go far brighter than the room it lights.
#define LIP_SCREEN_SHARE 0.3
// Sound rays. These match crt_audio.
#define SOUND_BINS 285u
#define SOUND_FIX 2.0e9
#define HAZE_W 24u
#define HAZE_H 18u
#define HAZE_CELLS 432u
#define HAZE_FINE_W 72u
#define HAZE_FINE_H 54u
#define HAZE_FINE_OFF (SCATTER_CELLS + HAZE_CELLS)
#define SCATTER_FIX 1.0e5
// What shows through the frosted case: the light behind it with a mask, and how far it spreads.
#define FROST_LEVELS 8
layout(std430, binding = 47) buffer Frost { vec4 frost[]; };
layout(std430, binding = 48) buffer FrostR { float frost_r[]; };
// Two frames of what settled at the frost: behind it with how far away the wall was, then in front.
layout(std430, binding = 49) buffer FrostHist { vec4 frost_hist[]; };
// The picture reduced to a small copy, which the phosphor glow is read from.
// A sound path in flight: where it will next land and how far it will have come, which way it
// flies and how far it has left, its energy in eight bands, and the surface it will meet.
struct SoundPath { vec4 at; vec4 way; vec4 e0; vec4 e1; vec4 n; vec4 first; };
layout(std430, binding = 51) buffer SoundPaths { SoundPath sound_paths[]; };
layout(std430, binding = 52) buffer SoundIr { uint sound_ir[]; };
layout(std430, binding = 53) buffer SoundDirect { uint sound_direct[]; };
// Exact mirror reflections: direction and length, then each band's energy, low and high.
layout(std430, binding = 54) buffer SoundImages { vec4 sound_images[]; };
// When each path next reaches something, on sound_clock. Zero is an empty place. Kept apart from
// the paths so a path in flight costs one small read a frame and no writes.
layout(std430, binding = 55) buffer SoundDue { uint sound_due[]; };
// Mirror paths that reached the listener within 80 ms, one by one: direction, length (plus 1000
// for the right speaker), then each band's energy. crt_audio gathers them into echoes.
struct SoundEcho { vec4 at; vec4 e0; vec4 e1; };
// The wave solver: the room's pressure at this step and the last, turn about.
layout(std430, binding = 58) buffer WaveField { float wave_p[]; };
// The speakers' low signal for each step of this frame, and what the ears heard.
layout(std430, binding = 59) readonly buffer WaveIn { vec2 wave_in[]; };
layout(std430, binding = 60) buffer WaveOut { vec2 wave_out[]; };
// The head's filters, for arrive.comp, the table that finds the nearest one, the early responses
// in fixed point, and the running mean of what the rays bring into each cell of the rest.
layout(std430, binding = 61) readonly buffer HeadTable { float head_table[]; };
layout(std430, binding = 62) readonly buffer HeadLookup { uint head_lookup[]; };
layout(std430, binding = 63) buffer EarlyIr { int early_ir[]; };
layout(std430, binding = 64) buffer RestMean { vec4 rest_mean[]; };
// What the solver's walls held back for low frequencies, the cabinet's solved pattern, and the
// fine grid and its sphere that it comes from.
layout(std430, binding = 65) buffer WaveLow { vec2 wave_low[]; };
layout(std430, binding = 66) readonly buffer CabinetPattern { vec4 cab_pattern[]; };
layout(std430, binding = 67) buffer CabinetField { float cab_field[]; };
layout(std430, binding = 68) buffer CabinetOut { float cab_out[]; };
// The wave solver's ears: the sphere's points now and last frame, the head's centre now and last
// frame, and what each point adds to each harmonic. Then the harmonics of recent steps, and the
// filters from them to the two ears. See crt_audio::solver_ears.
layout(std430, binding = 69) readonly buffer WaveRead { vec4 wave_read[]; };
layout(std430, binding = 70) buffer WaveChan { vec4 wave_chan[]; };
layout(std430, binding = 71) readonly buffer WaveFilter { float wave_filter[]; };
// The path each fixed scatter slot holds on to, when they are resampled.
struct PathKept { uint seed; uint count; float weight; float unused; };
layout(std430, binding = 72) buffer SoundKept { PathKept sound_kept[]; };
// How long each direction's spike is in the arrival view.
layout(std430, binding = 57) buffer SoundSpikes { float sound_spikes[]; };
layout(std430, binding = 56) buffer SoundEchoes { uint echo_count; uint echo_pad[3]; SoundEcho sound_echoes[]; };
#define SOUND_ECHOES 32768u
// Held by landing cell, then source, so gathering a cell reads straight through memory.
layout(std430, binding = 33) buffer ScatterT { uint scatter_t[]; };
layout(std430, binding = 34) buffer ScatterNow { float scatter_now[]; };
// How much of a magnet's field gets through to each point of a grid over the tube,
// from rays, and what the mask has kept, per patch.
#define MAG_W 48u
#define MAG_H 36u
#define MAG_D 16u
#define MAG_CELLS 27648u
#define KEPT_W 96u
#define KEPT_H 72u
#define KEPT_CELLS 6912u
// Four plaster walls around the set, at the plane's centre, far enough for the camera
// never to reach them. They are worked out from their plain shape, like the plane.
// Each wall, and the ceiling as a fifth, holds a grid: the transport from the screen's net, and for this frame the
// screen's light and the room's light, which is measured and bounced like the plane's.
#define WALL_U 96u
#define WALL_V 28u
#define WALL_CELLS 13440u
const vec3 WALL_ALBEDO = vec3(0.74, 0.70, 0.64);
// The screen's light as the floor and walls return it. See crt_core/src/spectrum.rs.
// Share of light a wall of the case scatters on the way through, by the cosine inside it.
float caseHaze(float ct) { return 1.0 - pow(1.0 - g.case2.y, 1.0 / max(ct, 0.2)); }
vec3 onFloor(vec3 s) { return max(g.spec_floor[0].xyz * s.x + g.spec_floor[1].xyz * s.y + g.spec_floor[2].xyz * s.z, vec3(0.0)); }
vec3 onWall(vec3 s) { return max(g.spec_wall[0].xyz * s.x + g.spec_wall[1].xyz * s.y + g.spec_wall[2].xyz * s.z, vec3(0.0)); }
layout(std430, binding = 43) buffer WallT { float wall_t[]; };
layout(std430, binding = 44) buffer WallNow { vec4 wall_now[]; };
layout(std430, binding = 45) buffer WallMean { vec4 wall_mean[]; };
layout(std430, binding = 46) buffer PlaneWalls { vec4 plane_walls[]; };
// What each lip point sees over its hemisphere, on an 8 x 8 map of directions, already
// averaged over the width of the plastic's reflection: share open to the room, share on
// the screen, and that share times the point on the screen. Traced once, so the lip's
// reflection needs no rays while running.
#define LIP_VIEW_SIDE 8u
#define LIP_VIEW 64u
layout(std430, binding = 42) buffer LipView { vec4 lip_view[]; };
vec2 lipViewAt(vec3 N, vec3 d) {
    vec3 U = normalize(cross(abs(N.y) < 0.9 ? vec3(0, 1, 0) : vec3(1, 0, 0), N)), V = cross(N, U);
    vec3 l = vec3(dot(d, U), dot(d, V), max(dot(d, N), 0.0));
    vec2 q = l.xy / max(abs(l.x) + abs(l.y) + l.z, 1e-5);
    return (vec2(q.x + q.y, q.x - q.y) * 0.5 + 0.5) * float(LIP_VIEW_SIDE - 1u);
}
vec3 lipViewDir(vec3 N, uvec2 c) {
    vec3 U = normalize(cross(abs(N.y) < 0.9 ? vec3(0, 1, 0) : vec3(1, 0, 0), N)), V = cross(N, U);
    vec2 q = vec2(c) / float(LIP_VIEW_SIDE - 1u) * 2.0 - 1.0, l = vec2(q.x + q.y, q.x - q.y) * 0.5;
    return normalize(U * l.x + V * l.y + N * max(1.0 - abs(l.x) - abs(l.y), 0.0));
}
// Room light on the screen's face, at each point of the lip's net: light from the room in
// xyz, how much of the sun or lamp is seen in w. The lit face passes it on to everything
// that can see the screen, the same way the picture's own light is passed on.
layout(std430, binding = 41) buffer ScreenOwn { vec4 screen_own[]; };
// The part of each phosphor cell a beamlet lights. Slot bins: charge through eight equal
// bands of the slot's height, gathered up a frame. Dot acc: charge, the first two moments
// of the lit area along u and v, then the charge in eight bands of the lit area's height.
// Dot lit: those carried with the stored light: moments m1 u, m1 v, m2 u, m2 v, each 0 to
// 1 across the cell, then the eight bands, averaging 1.
#define LIT_BANDS 8u
layout(std430, binding = 37) buffer SlotBins { uint slot_bins[]; };
layout(std430, binding = 38) buffer DotAcc { uint dot_acc[]; };
layout(std430, binding = 39) buffer DotLit { vec4 dot_lit[]; };
// How far the magnet turns the beam arriving at each slot, worked out slot by slot.
layout(std430, binding = 40) buffer SlotTurn { vec4 slot_turn[]; };
layout(std430, binding = 35) buffer MagnetShield { float magnet_s[]; };
layout(std430, binding = 36) buffer MagnetMask { vec4 magnet_r[]; };
struct LandCache { vec3 err; float dome; uint hit; uint pad0, pad1, pad2; };
layout(std430, binding = 21) buffer Land { LandCache land_cache[]; };

// Blurred screen light, three bands per cell. It is what every surface's light is
// made from, and what halation reads.
#define EM_W 240u
#define EM_H 180u
#define EM_OFF 0u
#define MAP_CELLS (EM_W * EM_H)
#define MAP_FIX 2.0e8
// Light returned by the glass, in the map_val buffer after the other maps.
#define HAL_W 80u
#define HAL_H 60u
#define HAL_OFF ((MAP_CELLS) * 3u)
// Two smaller copies of the screen light, for the wide rings of halation.
#define LOW1_W 60u
#define LOW1_H 45u
#define LOW2_W 30u
#define LOW2_H 22u
#define LOW1_OFF (HAL_OFF + HAL_W * HAL_H * 3u)
#define LOW2_OFF (LOW1_OFF + LOW1_W * LOW1_H * 3u)

#define HEAT_W 48
#define HEAT_H 36

uint pcg(uint v) {
    uint s = v * 747796405u + 2891336453u;
    uint w = ((s >> ((s >> 28u) + 4u)) ^ s) * 277803737u;
    return (w >> 22u) ^ w;
}
struct Rng { uint s; };
float rnd(inout Rng r) {
    r.s = pcg(r.s);
    return float(r.s) * (1.0 / 4294967296.0);
}

float zIn(vec2 p) { return -0.5 * (g.surf.x * p.x * p.x + g.surf.y * p.y * p.y); }
float zOut(vec2 p) { return g.glass.x - 0.5 * (g.surf.z * p.x * p.x + g.surf.w * p.y * p.y); }
float qFactor(vec2 p) {
    float a = p.x * p.x, b = p.y * p.y;
    return 1.0 + g.qgrade.x * a + g.qgrade.y * b + g.qgrade.z * a * b + g.qgrade.w * a * a + g.misc.x * b * b
         + g.yoke3.y * a * a * a + g.yoke3.z * b * b * b + g.yoke3.w * a * b * (a + b);
}
float zMask(vec2 p) { return zIn(p) - g.mask2.x * qFactor(p); }
vec3 nIn(vec2 p) { return normalize(vec3(p.x * g.surf.x, p.y * g.surf.y, 1.0)); }
vec3 nOut(vec2 p) { return normalize(vec3(p.x * g.surf.z, p.y * g.surf.w, 1.0)); }

// Centre of a mask slot.
vec2 slotPos(int col, int row, float stag) {
    return vec2((float(col) - g.mask2.z * 0.5 + 0.5) * g.mask.x,
                (float(row) - g.mask2.w * 0.5 + 0.5 + stag) * g.mask.y);
}

// Direction from a mask slot to the phosphor volume printed through it for this gun.
vec3 idealDir(int col, int row, uint gun, float stag) {
    Dot d = dots[uint(row) * uint(g.mask2.z) * 3u + uint(col) * 3u + gun];
    vec2 s = slotPos(col, row, stag);
    return normalize(vec3(d.cx, d.cy, d.cz) - vec3(s, zMask(s)));
}

// Height of the mask's thermal dome at a point.
float domeAt(vec2 p) {
    vec2 uv = (p / vec2(g.mask.x * g.mask2.z, g.mask.y * g.mask2.w) + 0.5) * vec2(HEAT_W - 1, HEAT_H - 1);
    ivec2 i = clamp(ivec2(uv), ivec2(0), ivec2(HEAT_W - 2, HEAT_H - 2));
    vec2 a = clamp(uv - vec2(i), 0.0, 1.0);
    float h00 = heat[i.y * HEAT_W + i.x], h10 = heat[i.y * HEAT_W + i.x + 1];
    float h01 = heat[(i.y + 1) * HEAT_W + i.x], h11 = heat[(i.y + 1) * HEAT_W + i.x + 1];
    return mix(mix(h00, h10, a.x), mix(h01, h11, a.x), a.y) * g.motion.z;
}

// Volume frame: local tangents u, v and the normal towards the viewer.
void dotFrame(vec3 c, out vec3 u, out vec3 v, out vec3 n) {
    n = nIn(c.xy);
    u = normalize(cross(vec3(0, 1, 0), n));
    v = cross(n, u);
}

// Ray against the oriented box of one phosphor volume.
bool hitDot(Dot d, vec3 o, vec3 dir, out float t0) {
    t0 = 0.0;
    if (d.hu <= 0.0) return false;
    vec3 c = vec3(d.cx, d.cy, d.cz), u, v, n;
    dotFrame(c, u, v, n);
    vec3 ro = o - c;
    vec3 lo = vec3(dot(ro, u), dot(ro, v), dot(ro, n));
    vec3 ld = vec3(dot(dir, u), dot(dir, v), dot(dir, n));
    vec3 h = vec3(d.hu, d.hv, d.hd);
    vec3 inv = 1.0 / ld;
    vec3 a = (-h - lo) * inv, b = (h - lo) * inv;
    vec3 mn = min(a, b), mx = max(a, b);
    float tn = max(max(mn.x, mn.y), mn.z), tf = min(min(mx.x, mx.y), mx.z);
    t0 = max(tn, 0.0);
    return tf >= t0;
}

// First phosphor volume along a ray. Skips `skip` so a ray can leave its own volume.
int tracePhosphor(vec3 o, vec3 dir, float tmax, int skip, out float t_hit) {
    rayQueryEXT q;
    rayQueryInitializeEXT(q, tlas, gl_RayFlagsNoneEXT, M_PHOSPHOR, o, 1e-7, dir, tmax);
    while (rayQueryProceedEXT(q)) {
        if (rayQueryGetIntersectionTypeEXT(q, false) == gl_RayQueryCandidateIntersectionAABBEXT) {
            int id = rayQueryGetIntersectionPrimitiveIndexEXT(q, false);
            float t;
            if (id != skip && hitDot(dots[id], o, dir, t)) {
                if (t <= tmax) rayQueryGenerateIntersectionEXT(q, t);
            }
        }
    }
    if (rayQueryGetIntersectionTypeEXT(q, true) == gl_RayQueryCommittedIntersectionGeneratedEXT) {
        t_hit = rayQueryGetIntersectionTEXT(q, true);
        return rayQueryGetIntersectionPrimitiveIndexEXT(q, true);
    }
    return -1;
}

vec3 lightFrom(vec3 P, out vec3 L, out float reach);
bool roomWall(vec3 o, vec3 d, out float t, out uint k);
// A grid point's place: over the mask's area, from behind the yoke to in front of the glass.
vec3 magnetNode(uvec3 c) {
    vec3 f = (vec3(c) + 0.5) / vec3(MAG_W, MAG_H, MAG_D);
    return vec3((f.xy * 2.0 - 1.0) * g.maps.xy * 1.15, mix(g.yoke2.y - 0.02, 0.02, f.z));
}

// Share of the magnet's field that reaches a point, read from the grid.
float magnetShield(vec3 p) {
    vec3 f = vec3((p.xy / (g.maps.xy * 1.15) + 1.0) * 0.5, (p.z - (g.yoke2.y - 0.02)) / (0.02 - (g.yoke2.y - 0.02)));
    vec3 u = clamp(f * vec3(MAG_W, MAG_H, MAG_D) - 0.5, vec3(0.0), vec3(MAG_W, MAG_H, MAG_D) - 1.001);
    uvec3 i = uvec3(u);
    vec3 a = u - vec3(i);
    uint o = (i.z * MAG_H + i.y) * MAG_W + i.x, dy = MAG_W, dz = MAG_W * MAG_H;
    float c0 = mix(mix(magnet_s[o], magnet_s[o + 1u], a.x), mix(magnet_s[o + dy], magnet_s[o + dy + 1u], a.x), a.y);
    float c1 = mix(mix(magnet_s[o + dz], magnet_s[o + dz + 1u], a.x), mix(magnet_s[o + dz + dy], magnet_s[o + dz + dy + 1u], a.x), a.y);
    return mix(c0, c1, a.z);
}

// The magnet's own field at a point, as a dipole facing the set, in tesla, before shielding.
vec3 dipole(vec3 p) {
    vec3 r = p - g.mag0.xyz;
    float d2 = max(dot(r, r), 4e-4), d = sqrt(d2);
    vec3 n = r / d, m = vec3(0.0, 0.0, -g.mag0.w);
    return 1e-7 * (3.0 * n * dot(m, n) - m) / (d2 * d);
}

// All the magnet's effect at a point: its field past the shield, and what the mask
// has kept, which only reaches a few centimetres.
vec3 magnetField(vec3 p) {
    vec3 b = dipole(p) * magnetShield(p);
    float reach = 1.0 + (p.z - zMask(p.xy)) / 0.05;
    if (reach <= 0.0) return b;
    vec2 uv = clamp((p.xy / g.maps.xy * 0.5 + 0.5) * vec2(KEPT_W, KEPT_H) - 0.5, vec2(0.0), vec2(KEPT_W, KEPT_H) - 1.001);
    uvec2 i = uvec2(uv);
    vec2 a = uv - vec2(i);
    uint o = i.y * KEPT_W + i.x;
    vec3 kept = mix(mix(magnet_r[o].xyz, magnet_r[o + 1u].xyz, a.x), mix(magnet_r[o + KEPT_W].xyz, magnet_r[o + KEPT_W + 1u].xyz, a.x), a.y);
    return b + kept * min(reach, 1.0);
}

// The drift to the mask in short steps, through a steady field `b0` and, if asked, the
// magnet's field. Used in place of a single chord while a magnet is near, the mask is
// magnetised or a stray field is strong.
void driftTo(inout vec3 p, inout vec3 d, float speed, float gam, vec3 b0, bool magnet) {
    const int STEPS = 8;
    float total = (zMask(p.xy) - p.z) / d.z;
    for (int i = 0; i < STEPS; i++) {
        if (d.z < 0.05) return;  // Curled away: it will never reach the mask.
        // Shorter steps towards the mask, where a magnet in front of the set is strongest.
        float a = float(i) / float(STEPS), c = a + 1.0 / float(STEPS);
        float ds = total * ((c - 0.5 * c * c) - (a - 0.5 * a * a)) * 2.0;
        vec3 b = magnet ? b0 + magnetField(p + d * (0.5 * ds)) : b0;
        d = normalize(d + cross(d, b) * (ELECTRON_QM / gam * ds / speed));
        p += d * ds;
    }
}

// Crosses a line with the mask surface.
vec3 onMask(vec3 o, vec3 d) {
    float t = (zMask(o.xy) - o.z) / d.z;
    for (int i = 0; i < 3; i++) {
        vec3 p = o + d * t;
        t += (zMask(p.xy) - p.z) / d.z;
    }
    return o + d * t;
}

// True where a slot is close enough to the view to show its lit shape.
bool inShapeBox(vec2 p) {
    return g.feat2.y > 0.5 && p.x > g.shape_box.x && p.y > g.shape_box.y && p.x < g.shape_box.z && p.y < g.shape_box.w;
}

// Follows a ray into the mask's real slots. Returns the open slot it passes through,
// or -1 if it strikes the steel. t_hit is where it meets the mask.
int traceSlot(vec3 o, vec3 dir, float tmax, out float t_hit) {
    t_hit = tmax;
    rayQueryEXT q;
    rayQueryInitializeEXT(q, tlas, gl_RayFlagsNoneEXT, M_SLOT, o, 1e-7, dir, tmax);
    while (rayQueryProceedEXT(q)) {
        if (rayQueryGetIntersectionTypeEXT(q, false) == gl_RayQueryCandidateIntersectionAABBEXT) {
            uint id = uint(rayQueryGetIntersectionPrimitiveIndexEXT(q, false));
            uint cols = uint(g.mask2.z);
            int col = int(id % cols), row = int(id / cols);
            vec2 s = slotPos(col, row, (g.aim.w > 0.5 && (col & 1) == 1) ? 0.5 : 0.0);
            float t = (zMask(s) - o.z) / dir.z;
            vec2 r = abs(o.xy + dir.xy * t - s);
            if (t > 0.0 && t <= tmax && r.x < g.mask.z && r.y < g.mask.w) rayQueryGenerateIntersectionEXT(q, t);
        }
    }
    if (rayQueryGetIntersectionTypeEXT(q, true) == gl_RayQueryCommittedIntersectionGeneratedEXT) {
        t_hit = rayQueryGetIntersectionTEXT(q, true);
        return rayQueryGetIntersectionPrimitiveIndexEXT(q, true);
    }
    return -1;
}

// Follows a ray to the tube's inner wall, the graphite-coated funnel. Other parts of the
// set share its ray tracing instance and are passed through. sent counts the rays.
bool wallHit(vec3 o, vec3 dir, float tmax, out float t_hit, inout uint sent) {
    float start = 1e-5;
    t_hit = tmax;
    for (int k = 0; k < 4; k++) {
        sent += 1u;
        rayQueryEXT q;
        rayQueryInitializeEXT(q, tlas, gl_RayFlagsOpaqueEXT, M_FUNNEL, o, start, dir, tmax);
        while (rayQueryProceedEXT(q)) {}
        if (rayQueryGetIntersectionTypeEXT(q, true) == gl_RayQueryCommittedIntersectionNoneEXT) return false;
        float t = rayQueryGetIntersectionTEXT(q, true);
        uint tri = (uint(rayQueryGetIntersectionPrimitiveIndexEXT(q, true)) + uint(g.conv.z)) * 3u;
        if ((corners[tri] & 63u) == 1u) {
            t_hit = t;
            return true;
        }
        start = t + 1e-5;
    }
    return false;
}

bool occluded(vec3 o, vec3 dir, float tmax, uint mask_bits) {
    rayQueryEXT q;
    rayQueryInitializeEXT(q, tlas, gl_RayFlagsOpaqueEXT | gl_RayFlagsTerminateOnFirstHitEXT,
                          mask_bits, o, 1e-6, dir, tmax);
    while (rayQueryProceedEXT(q)) {}
    return rayQueryGetIntersectionTypeEXT(q, true) != gl_RayQueryCommittedIntersectionNoneEXT;
}

float fresnel(float cosi, float cost, float n1, float n2) {
    float rs = (n1 * cosi - n2 * cost) / (n1 * cosi + n2 * cost);
    float rp = (n1 * cost - n2 * cosi) / (n1 * cost + n2 * cosi);
    return 0.5 * (rs * rs + rp * rp);
}

// Camera space projection to pixels. Returns false behind the camera.
bool project(vec3 p, out vec2 px, out float cos_cam) {
    vec3 v = p - g.cam_pos.xyz;
    float z = dot(v, g.cam_fwd.xyz);
    if (z <= 1e-4) return false;
    float f = g.cam_pos.w;
    px = vec2(dot(v, g.cam_right.xyz), -dot(v, g.cam_up.xyz)) * f / z
       + vec2(g.cam_right.w, g.cam_up.w) * 0.5;
    cos_cam = z / length(v);
    return true;
}

// Draws a line on the film for the visualisations. `ink` is cd/m2 per band.
void drawLine(vec3 a, vec3 b, vec3 ink, int dots_n) {
    vec2 fa, fb;
    float cc;
    if (!project(a, fa, cc) || !project(b, fb, cc)) return;
    int n = clamp(int(length(fb - fa)), 1, dots_n);
    vec3 e = ink * FILM_FIX / (g.cam_pos.w * g.cam_pos.w);
    for (int k = 0; k < n; k++) {
        ivec2 ip = ivec2(floor(mix(fa, fb, (float(k) + 0.5) / float(n))));
        if (ip.x < 0 || ip.y < 0 || ip.x >= int(g.cam_right.w) || ip.y >= int(g.cam_up.w)) continue;
        uint o = uint(ip.y * int(g.cam_right.w) + ip.x) * 3u;
        for (uint ch = 0u; ch < 3u; ch++) if (e[ch] >= 1.0) atomicAdd(film[o + ch], uint(e[ch]));
    }
}

// Finds where light going from P inside the glass to the camera crosses the
// outer surface. Each pass treats the surface as locally flat and solves Snell's
// law along it. The function is monotonic, so this stays stable at any view angle.
bool solveExit(vec3 P, out vec3 Q, out float l1, out float l2, out float cos_air, out float trans) {
    vec3 C = g.cam_pos.xyz;
    float ior = g.glass.y;
    Q = vec3(P.xy, zOut(P.xy));
    for (int pass = 0; pass < 3; pass++) {
        vec3 N = nOut(Q.xy);
        float h = dot(Q - P, N);
        float H = dot(C - Q, N);
        if (H <= 1e-5 || h <= 0.0) return false;
        vec3 foot = P + N * h;
        vec3 lat = (C - N * H) - foot;
        float D = length(lat);
        if (D < 1e-7) { Q = foot; Q.z = zOut(Q.xy); continue; }
        float sa = D / sqrt(D * D + H * H);
        float sg = sa / ior;
        float x = min(h * sg / sqrt(1.0 - sg * sg), D);
        for (int i = 0; i < 3; i++) {
            float a = sqrt(x * x + h * h), b = sqrt((D - x) * (D - x) + H * H);
            float f = ior * x / a - (D - x) / b;
            float df = ior * h * h / (a * a * a) + H * H / (b * b * b);
            x = clamp(x - f / df, 0.0, D);
        }
        Q = foot + lat / D * x;
        Q.z = zOut(Q.xy);
    }
    vec3 a = Q - P, b = C - Q;
    l1 = length(a); l2 = length(b);
    vec3 N = nOut(Q.xy);
    cos_air = dot(b, N) / l2;
    float c_glass = dot(a, N) / l1;
    if (cos_air <= 0.005 || c_glass <= 0.005) return false;
    trans = 1.0 - fresnel(c_glass, cos_air, ior, 1.0);
    return true;
}

// Adds energy to the film with a tent filter. Each spot is normalised by its own
// weights, so no energy is gained or lost at any radius or position.
void splat(vec2 px, float r, uint ch, float val) {
    int w = int(g.cam_right.w), h = int(g.cam_up.w);
    vec2 p = px - 0.5;
    int x0 = max(int(ceil(p.x - r)), 0), x1 = min(int(floor(p.x + r)), w - 1);
    int y0 = max(int(ceil(p.y - r)), 0), y1 = min(int(floor(p.y + r)), h - 1);
    float sx = 0.0, sy = 0.0;
    for (int x = x0; x <= x1; x++) sx += max(1.0 - abs(float(x) - p.x) / r, 0.0);
    for (int y = y0; y <= y1; y++) sy += max(1.0 - abs(float(y) - p.y) / r, 0.0);
    if (sx <= 0.0 || sy <= 0.0) return;
    float nrm = 1.0 / (sx * sy);
    for (int y = y0; y <= y1; y++) {
        float wy = max(1.0 - abs(float(y) - p.y) / r, 0.0);
        for (int x = x0; x <= x1; x++) {
            float wx = max(1.0 - abs(float(x) - p.x) / r, 0.0);
            float e = val * wx * wy * nrm * FILM_FIX;
            if (e > 0.5 && e < 4.0e9) atomicAdd(film[uint(y * w + x) * 3u + ch], uint(e));
        }
    }
}

// How much of a phosphor band's stored energy ends up held in the eye: the exact
// solution of light decaying with time constant `tau`, seen through an eye decaying
// with `te`. Multiply by exp(-t/te) - exp(-t/tau).
float eyeShare(float te, float tau) {
    float d = te - tau;
    if (abs(d) < 0.02 * tau) d = d < 0.0 ? -0.02 * tau : 0.02 * tau;
    return te / d;
}

// Smooth noise in the plane, -0.5 to 0.5.
float noise2(vec2 p, uint seed) {
    vec2 i = floor(p), f = p - i;
    uvec2 u = uvec2(ivec2(i) + 32768);
    f = f * f * (3.0 - 2.0 * f);
    float a = float(pcg(u.x + pcg(u.y + seed)) & 0xffffu);
    float b = float(pcg(u.x + 1u + pcg(u.y + seed)) & 0xffffu);
    float c = float(pcg(u.x + pcg(u.y + 1u + seed)) & 0xffffu);
    float d = float(pcg(u.x + 1u + pcg(u.y + 1u + seed)) & 0xffffu);
    return mix(mix(a, b, f.x), mix(c, d, f.x), f.y) / 65535.0 - 0.5;
}

// Phosphor powder at a point on the screen, in metres. The layer is grains a few
// microns across, each glowing by its own amount, a few nearly dead and a few very
// bright. Neighbouring grains blend because light scatters between them. Averages close
// to 1, so at any distance where grains are too small to see the light is unchanged.
float powder(vec2 q, uint ch) {
    const float SIZE = 9.0e-6;
    vec2 p = q / SIZE;
    ivec2 ic = ivec2(floor(p));
    vec2 f = p - vec2(ic);
    float sum = 0.0, weight = 0.0;
    for (int y = -1; y <= 1; y++) {
        for (int x = -1; x <= 1; x++) {
            uint h = pcg(uint(ic.x + x + 1048576) * 2654435761u + uint(ic.y + y + 1048576) + ch * 97u);
            vec2 d = vec2(x, y) + vec2(float(h & 255u), float((h >> 8u) & 255u)) / 255.0 - f;
            float tone = float((h >> 16u) & 1023u) / 1023.0;
            float b = 0.72 + 0.56 * tone;
            if (tone < 0.04) b = 0.2;
            else if (tone > 0.97) b = 1.8;
            float w = exp(-6.0 * dot(d, d));
            sum += b * w;
            weight += w;
        }
    }
    // Clumps in the coating, several grains across.
    return sum / weight * (1.0 + 0.3 * noise2(q / 3.2e-5, ch + 5u));
}

// Error function, to about 1e-4 (Winitzki).
float erfApprox(float x) {
    float x2 = x * x;
    const float a = 0.147;
    return sign(x) * sqrt(1.0 - exp(-x2 * (1.2732395 + a * x2) / (1.0 + a * x2)));
}

// Share of a Gaussian of width `s` that falls inside -1..1, centred at `a`: the slot's
// edge blurred by the scatter. It integrates to 2 over `a`.
float boxBlur(float a, float s) {
    float k = 0.70710678 / s;
    return 0.5 * (erfApprox((1.0 + a) * k) + erfApprox((1.0 - a) * k));
}

// Adds a phosphor volume's light to the film. `du` and `dv` are its half-extents on
// the film in pixels, `soft` is the width of the soft edge.
// `soft_v` is the width of the top and bottom edges up close, the beamlet's own slope.
// `at` is its middle on the screen in metres. Up close it shows the phosphor powder, and
// `band_a`, `band_b` hold how the charge lay along its height, averaging 1.
// Every term grows smoothly with size, so zooming has no steps.
void splatShape(vec2 px, vec2 du, vec2 dv, float soft, float soft_v, uint ch, float val, vec2 metres, vec2 at, vec4 band_a, vec4 band_b) {
    int w = int(g.cam_right.w), h = int(g.cam_up.w);
    vec2 p = px - 0.5;
    float lu = max(length(du), 0.25), lv = max(length(dv), 0.25);
    du = (length(du) > 1e-5 ? normalize(du) : vec2(1, 0)) * lu;
    dv = (length(dv) > 1e-5 ? normalize(dv) : vec2(0, 1)) * lv;
    float det = du.x * dv.y - dv.x * du.y;
    // A volume seen nearly edge-on: keep the axes from collapsing onto each other.
    if (abs(det) < 0.05 * lu * lv) { dv = vec2(-du.y, du.x) / lu * lv * 0.05; det = du.x * dv.y - dv.x * du.y; }
    float near = clamp((min(lu, lv) - 0.9) / 2.5, 0.0, 1.0);
    near = near * near * (3.0 - 2.0 * near);
    // The usual case: a small shape, square to the film. The soft edges multiply
    // along each axis, so the weights need no second pass to normalise.
    if (near <= 0.0 && abs(du.y) < 0.06 * lu && abs(dv.x) < 0.06 * lv) {
        float rx = lu + soft, ry = lv + soft;
        int x0 = max(int(ceil(p.x - rx)), 0), x1 = min(int(floor(p.x + rx)), w - 1);
        int y0 = max(int(ceil(p.y - ry)), 0), y1 = min(int(floor(p.y + ry)), h - 1);
        float sx = 0.0, sy = 0.0;
        for (int x = x0; x <= x1; x++) sx += clamp((rx - abs(float(x) - p.x)) / (2.0 * soft), 0.0, 1.0);
        for (int y = y0; y <= y1; y++) sy += clamp((ry - abs(float(y) - p.y)) / (2.0 * soft), 0.0, 1.0);
        if (sx <= 0.0 || sy <= 0.0) return;
        val *= FILM_FIX / (sx * sy);
        for (int y = y0; y <= y1; y++) {
            float wy = clamp((ry - abs(float(y) - p.y)) / (2.0 * soft), 0.0, 1.0);
            if (wy <= 0.0) continue;
            for (int x = x0; x <= x1; x++) {
                float e = val * wy * clamp((rx - abs(float(x) - p.x)) / (2.0 * soft), 0.0, 1.0);
                if (e > 0.5 && e < 4.0e9) atomicAdd(film[uint(y * w + x) * 3u + ch], uint(e));
            }
        }
        return;
    }
    // How well grains show, from their size on the film.
    float grain = clamp(9.0e-6 * lu / max(metres.x, 1e-6) - 0.3, 0.0, 1.0);
    float strength = ch == 2u ? 1.0 : 0.62;
    vec2 ext = abs(du) + abs(dv) + vec2(max(soft, soft_v));
    int x0 = max(int(ceil(p.x - ext.x)), 0), x1 = min(int(floor(p.x + ext.x)), w - 1);
    int y0 = max(int(ceil(p.y - ext.y)), 0), y1 = min(int(floor(p.y + ext.y)), h - 1);
    float sa = soft / lu, sb = mix(soft, max(soft_v, soft), near) / lv;
    // Weights are normalised over the whole shape, not just the part on the film, so a
    // shape cut by the frame's edge does not squeeze all its light into what is left.
    float sum = 4.0 * abs(det);
    bool large = lu > 8.0 && lv > 8.0;
    int fx0 = int(ceil(p.x - ext.x)), fx1 = int(floor(p.x + ext.x));
    int fy0 = int(ceil(p.y - ext.y)), fy1 = int(floor(p.y + ext.y));
    for (int pass = large ? 1 : 0; pass < 2; pass++) {
        if (pass == 1) {
            if (sum <= 0.0) return;
            val *= FILM_FIX / sum;
        } else {
            sum = 0.0;
        }
        int ya = pass == 0 ? fy0 : y0, yb = pass == 0 ? fy1 : y1;
        int xa = pass == 0 ? fx0 : x0, xb = pass == 0 ? fx1 : x1;
        for (int y = ya; y <= yb; y++) {
            for (int x = xa; x <= xb; x++) {
                vec2 d = vec2(x, y) - p;
                float a0 = (d.x * dv.y - d.y * dv.x) / det;
                float b0 = (d.y * du.x - d.x * du.y) / det;
                float a = abs(a0), b = abs(b0);
                // Powder edges are not ruled lines.
                if (grain > 0.0) a += grain * 0.05 * noise2((at + vec2(a0 * metres.x, b0 * metres.y)) / 1.8e-5, ch);
                // Corners of the lit patch are round, as the mask's slots are.
                float ra = near * 0.55, rb = min(ra * metres.x / max(metres.y, 1e-6), 0.5);
                float ca = a - 1.0 + ra, cb = b - 1.0 + rb;
                if (ra > 0.0 && ca > 0.0 && cb > 0.0) b = 1.0 - rb + rb * length(vec2(ca / ra, cb / rb));
                float k = clamp((1.0 + sa - a) / (2.0 * sa), 0.0, 1.0) * clamp((1.0 + sb - b) / (2.0 * sb), 0.0, 1.0);
                if (k <= 0.0) continue;
                if (near > 0.0) {
                    float f = clamp((b0 + 1.0) * 0.5, 0.0, 1.0) * 8.0 - 0.5;
                    int bi = clamp(int(floor(f)), 0, 6);
                    float v0 = bi < 4 ? band_a[bi] : band_b[bi - 4];
                    float v1 = bi + 1 < 4 ? band_a[bi + 1] : band_b[bi - 3];
                    k *= 1.0 + near * (mix(v0, v1, clamp(f - float(bi), 0.0, 1.0)) - 1.0);
                }
                if (pass == 0) { sum += k; continue; }
                if (grain > 0.0) {
                    vec2 q = at + vec2(a0 * metres.x, b0 * metres.y);
                    k *= mix(1.0, powder(q, ch), grain * strength);
                }
                float e = val * k;
                if (e > 0.5 && e < 4.0e9) atomicAdd(film[uint(y * w + x) * 3u + ch], uint(e));
            }
        }
    }
}

vec3 mapRead(uint off, uint w, uint h, vec2 uv, bool wrap) {
    vec2 f = uv * vec2(w, h) - 0.5;
    ivec2 i = ivec2(floor(f));
    vec2 a = f - vec2(i);
    vec3 s = vec3(0.0);
    for (int y = 0; y < 2; y++) {
        for (int x = 0; x < 2; x++) {
            int xx = wrap ? (i.x + x + int(w)) % int(w) : clamp(i.x + x, 0, int(w) - 1);
            int yy = clamp(i.y + y, 0, int(h) - 1);
            uint c = (uint(yy) * w + uint(xx)) * 3u + off;
            float k = (x == 0 ? 1.0 - a.x : a.x) * (y == 0 ? 1.0 - a.y : a.y);
            s += k * vec3(map_val[c], map_val[c + 1u], map_val[c + 2u]);
        }
    }
    return s;
}


// Screen light seen through the glass from a point on its outer surface.
vec3 throughGlass(vec3 hit, vec3 dir, vec3 N, uint off, uint w, uint h, float ci, float ct) {
    float ior = g.glass.y;
    vec3 td = normalize(dir / ior + (ci / ior - ct) * N);
    vec3 inner = hit + td * ((zIn(hit.xy) - hit.z) / td.z);
    float path = length(inner - hit);
    vec2 uv = inner.xy / g.maps.xy * 0.5 + 0.5;
    if (uv.x < 0.0 || uv.y < 0.0 || uv.x > 1.0 || uv.y > 1.0) return vec3(0.0);
    float F = fresnel(ci, ct, 1.0, ior);
    return mapRead(off, w, h, uv, false) / PI * (1.0 - F) / (ior * ior) * exp(-g.glass.z * path);
}


// Display units: 1.0 is 80 cd/m2.
vec3 bandsToLight(vec3 b) { return (g.to_srgb * vec4(b, 0.0)).xyz / 80.0; }

vec3 unpackAlbedo(float f) { return unpackUnorm4x8(floatBitsToUint(f)).xyz; }

// Where a plane position falls on the light grid, and back.
vec2 gridUV(vec2 xz) {
    vec2 p = (xz - g.stage.yz) / 0.25;
    return (log(p + sqrt(p * p + 1.0)) / 3.7 * 0.5 + 0.5) * float(GRID) - 0.5;
}
vec2 gridPos(uvec2 c) {
    vec2 t = (vec2(c) + 0.5) / float(GRID) * 2.0 - 1.0;
    return 0.25 * sinh(t * 3.7) + g.stage.yz;
}

// Sky light from direction d, before the light level.
vec3 skyRadiance(vec3 d) {
    return g.light.x == 1.0 ? g.sky.xyz * (0.35 + 0.25 * max(d.y, 0.0)) : vec3(0.0);
}

// Light of the lamp or the sun arriving along L from point P, in display units over
// pi, before the light level. reach is how far to test for shadow.
vec3 lightFrom(vec3 P, out vec3 L, out float reach) {
    L = vec3(0.0, 1.0, 0.0);
    reach = 0.0;
    if (g.light.x == 2.0) {
        vec3 v = g.lamp_pos.xyz - P;
        reach = length(v);
        L = v / reach;
        // The shade gives a wide cone with a soft edge, and a little spill through its neck.
        float cone = smoothstep(0.30, 0.72, dot(-L, g.lamp_axis.xyz));
        return vec3(1.0, 0.72, 0.42) * (0.03 + cone) * 1.1 / (reach * reach);
    }
    if (g.light.x == 1.0 && g.sun.w > 0.0) {
        L = g.sun.xyz;
        reach = 12.0;
        // There is no ceiling, but a low sun is cut off by the walls.
        float t; uint k;
        if (roomWall(P + L * 0.01, L, t, k)) return vec3(0.0);
        return g.sun_col.xyz * g.sun.w;
    }
    return vec3(0.0);
}

// Where a ray going out from inside the room meets a wall, and which wall.
bool roomWall(vec3 o, vec3 d, out float t, out uint k) {
    t = 1e9;
    k = 0u;
    if (g.room2.x < 0.5) return false;
    // The ceiling closes the room, so nothing leaves it. By sunlight the top stays open, or
    // no sun could reach in.
    float top = g.light.x != 1.0 && d.y > 0.0 ? (g.stage.x + g.room2.z - o.y) / d.y : 1e9;
    if (top < 0.0) top = 1e9;
    vec2 rel = vec2(o.x - g.stage.y, o.z - g.stage.z), dir = d.xz;
    float R = g.room2.y;
    if (abs(dir.x) > 1e-6) {
        float a = (sign(dir.x) * R - rel.x) / dir.x;
        if (a > 0.0) { t = a; k = dir.x > 0.0 ? 0u : 1u; }
    }
    if (abs(dir.y) > 1e-6) {
        float a = (sign(dir.y) * R - rel.y) / dir.y;
        if (a > 0.0 && a < t) { t = a; k = dir.y > 0.0 ? 2u : 3u; }
    }
    if (top < t) {
        t = top;
        k = 4u;
        return true;
    }
    if (t >= 1e9) return false;
    float y = o.y + d.y * t - g.stage.x;
    return y >= 0.0 && y <= g.room2.z;
}
vec3 wallNormal(uint k) { return k == 4u ? vec3(0, -1, 0) : k == 0u ? vec3(-1, 0, 0) : k == 1u ? vec3(1, 0, 0) : k == 2u ? vec3(0, 0, -1) : vec3(0, 0, 1); }
// Position of a grid point, and the grid coordinates of a point on wall k.
vec3 wallPoint(uint id, out uint k) {
    k = id / (WALL_U * WALL_V);
    uint rest = id % (WALL_U * WALL_V);
    float a = (float(rest % WALL_U) + 0.5) / float(WALL_U) * 2.0 - 1.0, h = (float(rest / WALL_U) + 0.5) / float(WALL_V);
    float R = g.room2.y;
    if (k == 4u) return vec3(a * R + g.stage.y, g.stage.x + g.room2.z, (h * 2.0 - 1.0) * R + g.stage.z);
    vec2 at = k < 2u ? vec2(k == 0u ? R : -R, a * R) : vec2(a * R, k == 2u ? R : -R);
    return vec3(at.x + g.stage.y, g.stage.x + h * g.room2.z, at.y + g.stage.z);
}
vec2 wallGrid(vec3 p, uint k) {
    if (k == 4u) return clamp(((p.xz - g.stage.yz) / g.room2.y * 0.5 + 0.5) * vec2(WALL_U, WALL_V) - 0.5, vec2(0.0), vec2(WALL_U, WALL_V) - 1.001);
    float along = k < 2u ? p.z - g.stage.z : p.x - g.stage.y;
    return clamp(vec2((along / g.room2.y * 0.5 + 0.5) * float(WALL_U), (p.y - g.stage.x) / g.room2.z * float(WALL_V)) - 0.5,
                 vec2(0.0), vec2(WALL_U, WALL_V) - 1.001);
}
// The light on a wall at a point: the room's, before the light level, and the screen's.
vec3 wallLight(vec3 p, uint k, out vec3 scr) {
    vec2 f = wallGrid(p, k);
    uvec2 c = uvec2(f);
    vec2 a = f - vec2(c);
    uint o = k * WALL_U * WALL_V + c.y * WALL_U + c.x;
    uint b[4] = uint[4](o, o + 1u, o + WALL_U, o + WALL_U + 1u);
    vec4 s = mix(mix(wall_now[b[0] * 2u], wall_now[b[1] * 2u], a.x), mix(wall_now[b[2] * 2u], wall_now[b[3] * 2u], a.x), a.y);
    vec4 r = mix(mix(wall_now[b[0] * 2u + 1u], wall_now[b[1] * 2u + 1u], a.x), mix(wall_now[b[2] * 2u + 1u], wall_now[b[3] * 2u + 1u], a.x), a.y);
    scr = s.xyz;
    vec3 L; float reach;
    vec3 power = lightFrom(p, L, reach);
    return r.xyz + power * max(dot(wallNormal(k), L), 0.0) * r.w;
}
// Light reaching a point of the plane, read from its grid: sky light returned, the
// screen's light in `scr`.
vec3 planeE(vec2 xz, out float seen, out vec3 scr_) {
    vec2 f = gridUV(xz);
    vec2 c = clamp(f, vec2(0.0), vec2(float(GRID) - 1.001));
    ivec2 i = ivec2(c);
    vec2 a = c - vec2(i);
    uint o = uint(i.y) * GRID + uint(i.x);
    vec4 scr = mix(mix(plane_now[o * 2u], plane_now[(o + 1u) * 2u], a.x), mix(plane_now[(o + GRID) * 2u], plane_now[(o + GRID + 1u) * 2u], a.x), a.y);
    vec4 own = mix(mix(plane_now[o * 2u + 1u], plane_now[(o + 1u) * 2u + 1u], a.x), mix(plane_now[(o + GRID) * 2u + 1u], plane_now[(o + GRID + 1u) * 2u + 1u], a.x), a.y);
    seen = own.w;
    scr_ = scr.xyz;
    return own.xyz * g.light.y;
}

// What shows along a ray from p, with no ray cast: the plane below the horizon, the
// sky's light above it. This is the one reflection that isn't traced.
vec3 envLook(vec3 p, vec3 d, bool whole) {
    float wall_at; uint wall_k;
    if (roomWall(p, d, wall_at, wall_k)) {
        // In front of the plane it would otherwise reach.
        if (d.y >= -1e-4 || (g.stage.x - p.y) / d.y > wall_at) {
            if (whole) return wall_mean[wall_k].xyz * g.light.y + wall_mean[wall_k + 5u].xyz;
            vec3 s_;
            vec3 own_ = wallLight(p + d * wall_at, wall_k, s_);
            return g.own_wall.xyz * own_ * g.light.y + onWall(s_);
        }
    }
    if (d.y >= -1e-4) return skyRadiance(d) * g.light.y;
    vec3 q = p + d * ((g.stage.x - p.y) / d.y);
    if (whole) {
        // A blurred reflection: the plane's light from its grid, worked out once a frame.
        vec2 c = clamp(gridUV(q.xz), vec2(0.0), vec2(float(GRID) - 1.001));
        ivec2 i = ivec2(c);
        vec2 a = c - vec2(i);
        uint o = uint(i.y) * GRID + uint(i.x);
        return mix(mix(plane_rough[o].xyz, plane_rough[o + 1u].xyz, a.x), mix(plane_rough[o + GRID].xyz, plane_rough[o + GRID + 1u].xyz, a.x), a.y);
    }
    float seen;
    vec3 scr_;
    vec3 E = planeE(q.xz, seen, scr_);
    vec3 L; float reach;
    vec3 power = lightFrom(q, L, reach);
    return g.own_floor.xyz * (E + power * g.light.y * max(L.y, 0.0) * seen) + onFloor(scr_);
}

// The broad lobe of the room's light looking straight out of the screen: the light falling on
// the phosphor, and the haze of a matte face. As `envRough` in camera.comp at roughness 0.8.
vec3 roomLobe() {
    vec3 p = vec3(0.0, 0.0, zOut(vec2(0.0))), d = vec3(0.0, 0.0, 1.0);
    vec3 a = normalize(cross(d, vec3(0.31, 0.87, 0.38))), b = cross(d, a);
    float s = 0.8 * 0.9, h_ = s * 0.5;
    return 0.125 * (envLook(p, normalize(d + a * s), true) + envLook(p, normalize(d - a * s), true)
                  + envLook(p, normalize(d + b * s), true) + envLook(p, normalize(d - b * s), true)
                  + envLook(p, normalize(d + (a + b) * h_), true) + envLook(p, normalize(d - (a + b) * h_), true)
                  + envLook(p, normalize(d + (a - b) * h_), true) + envLook(p, normalize(d - (a - b) * h_), true));
}

// What a ray leaving the set shows: a wall if there is one, otherwise the sky. Before
// the light level. A wall reads its own average, which is plenty for a bounce.
vec3 skyOrWall(vec3 p, vec3 d) {
    float t; uint k;
    if (roomWall(p, d, t, k)) return wall_mean[k].xyz;
    return skyRadiance(d);
}

// Radiance of the lit screen face at a point, in the units of the picture's light once
// multiplied by g.stage.w.
vec3 screenGlow(vec2 at, vec4 own) {
    vec3 L; float reach;
    vec3 power = lightFrom(vec3(at, zOut(at)), L, reach) * max(dot(nOut(at), L), 0.0) * own.w;
    return g.bezel.w * vec3(0.646, 0.642, 0.640) * (own.xyz + power) * g.light.y / max(g.stage.w, 1e-6);
}

// A point on the sun's disc or the lamp's bulb, as a direction from P towards the
// light. `at` holds two numbers from 0 to 1.
vec3 towardsLight(vec3 L, float reach, vec2 at) {
    float r = sqrt(at.x), a = at.y * 2.0 * PI;
    vec3 u = normalize(cross(abs(L.y) < 0.9 ? vec3(0, 1, 0) : vec3(1, 0, 0), L)), v = cross(L, u);
    float size = g.light.x == 2.0 ? 0.03 / reach : 0.0047;
    return normalize(L + (u * cos(a) + v * sin(a)) * r * size);
}

// Middle of the patch of screen a lip point keeps beside it.
vec2 nearCentre(vec2 p) {
    vec2 limit = g.maps.xy - NEAR_HALF;
    return clamp(p, -limit, limit);
}

// A low discrepancy sequence, from 0 to 1 on both axes.
vec2 lds(float n) { return fract(0.5 + n * vec2(0.7548776662, 0.5698402910)); }
