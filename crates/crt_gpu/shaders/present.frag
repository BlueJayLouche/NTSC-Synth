#version 460
// Encodes the linear scene for whichever swapchain the display gave us.
layout(location = 0) in vec2 uv;
layout(location = 0) out vec4 out_color;
// Frame generation (pc.fg): the picture without the menus, and where the menus and the CRT's
// screen are. Generated frames keep those as drawn instead of making them up.
layout(location = 1) out vec4 out_hudless;
layout(location = 2) out float out_ui_alpha;
layout(binding = 0) uniform sampler2D scene;
layout(binding = 1) uniform sampler2D ui;
// How much of each pixel the screen covers, at the swapchain's size.
layout(binding = 2) uniform sampler2D cover;
layout(push_constant) uniform Push { uint mode; float paper_white; float frame; uint fg; } pc;

vec3 srgb_oetf(vec3 c) {
    return mix(c * 12.92, 1.055 * pow(max(c, vec3(1e-6)), vec3(1.0 / 2.4)) - 0.055, step(0.0031308, c));
}
vec3 srgb_eotf(vec3 c) {
    return mix(c / 12.92, pow((c + 0.055) / 1.055, vec3(2.4)), step(0.04045, c));
}
vec3 pq(vec3 nits) {
    const float m1 = 0.1593017578125, m2 = 78.84375, c1 = 0.8359375, c2 = 18.8515625, c3 = 18.6875;
    vec3 y = pow(clamp(nits / 10000.0, 0.0, 1.0), vec3(m1));
    return pow((c1 + c2 * y) / (1.0 + c3 * y), vec3(m2));
}
const mat3 REC709_TO_2020 = mat3(
    0.6274, 0.0691, 0.0164,
    0.3293, 0.9195, 0.0880,
    0.0433, 0.0114, 0.8956);

// A fine, changing noise of about one display step. Smooth dark gradients otherwise
// break into bands on a display with too few steps, whatever the image holds.
float grain(vec2 p) { return fract(52.9829189 * fract(dot(p, vec2(0.06711056, 0.00583715)))); }
vec3 dither() {
    vec2 p = gl_FragCoord.xy + 5.588238 * mod(pc.frame, 64.0);
    return vec3(grain(p) + grain(p + 37.0), grain(p + 71.0) + grain(p + 113.0), grain(p + 151.0) + grain(p + 199.0)) - 1.0;
}

void main() {
    vec3 s = texture(scene, uv).rgb;
    vec4 u = texture(ui, uv);
    vec3 ui_lin = srgb_eotf(u.rgb);
    vec3 bare;
    if (pc.mode == 0u) {
        // SDR: gentle highlight rolloff so a CRT's hot spots do not clip harshly.
        s = max(s, vec3(0.0));
        s = s / (1.0 + s / 6.0) * 1.1;
        vec3 o = srgb_oetf(clamp(s, 0.0, 1.0)) + dither() / 255.0;
        bare = o;
        out_color = vec4(mix(o, u.rgb, u.a), 1.0);
    } else if (pc.mode == 1u) {
        // scRGB: the scene is already in these units, 1.0 is 80 nits.
        // The desktop usually ends up at 8 or 10 bits, so the step is one 8 bit level.
        vec3 d = srgb_eotf(max(srgb_oetf(max(s, vec3(0.0))) + dither() / 255.0, vec3(0.0)));
        bare = d;
        out_color = vec4(mix(d, ui_lin * pc.paper_white / 80.0, u.a), 1.0);
    } else {
        // HDR10.
        vec3 nits = mix(REC709_TO_2020 * max(s, vec3(0.0)) * 80.0, REC709_TO_2020 * ui_lin * pc.paper_white, u.a);
        bare = pq(REC709_TO_2020 * max(s, vec3(0.0)) * 80.0) + dither() / 1023.0;
        out_color = vec4(pq(nits) + dither() / 1023.0, 1.0);
    }
    if (pc.fg != 0u) {
        out_hudless = vec4(bare, 1.0);
        out_ui_alpha = max(u.a, texelFetch(cover, ivec2(gl_FragCoord.xy), 0).r);
    }
}
