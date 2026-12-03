//! (v0.8.163) The Spatial and Time help pages: Transform, Mirror / kaleidoscope, Scroll / RGB
//! offset, Displace, Corner pin, 3D shape; Delay, CCD / BBD delay line, Stop motion, Motion
//! blur, Temporal filter, Reverb, Flanger, Chorus, Echo. Written from the modules' code
//! (`spatial.rs`, `cornerpin.rs`, `shape3d.rs`, `process.rs` `Delay`, `ccd.rs`, `time.rs`,
//! `digital.rs` `tfilter`, `reverb.rs`, `fx.rs`) and README *Audio effects*.

use super::gen::hsv;
use super::process::FX_TIME;
use super::{Curve, Fig, Fx, Page, Pic, Pics, Plot, Run, Section, Setting, B};
use ntsc_core::stage::ParamSet;

/// A small test picture for the spatial figures (u across, v down, 0…1): a colour wash, a
/// grid, a red disc at the top left and a white bar at the bottom (so turns and flips show).
pub(super) fn test_pic(u: f32, v: f32) -> [f32; 3] {
    if !(0.0..=1.0).contains(&u) || !(0.0..=1.0).contains(&v) {
        return [0.0; 3];
    }
    let (x, y) = ((u - 0.25) * 4.0 / 3.0, v - 0.28);
    if x * x + y * y < 0.012 {
        return [0.95, 0.15, 0.12];
    }
    if (0.55..0.85).contains(&u) && (0.72..0.8).contains(&v) {
        return [0.95, 0.95, 0.95];
    }
    let gl = (u * 8.0).fract() < 0.05 || (v * 6.0).fract() < 0.06;
    let c = hsv(0.55 + 0.25 * u, 0.55, 0.35 + 0.45 * (1.0 - v));
    if gl {
        [0.85, 0.85, 0.85]
    } else {
        c
    }
}
/// `test_pic` as a picture fed to a module's effect (`Fx`: still, any frame).
pub(super) fn test_pic_t(u: f32, v: f32, _t: u32) -> [f32; 3] {
    test_pic(u, v)
}
/// The test picture read at (u, v) with an edge mode (Wrap, Mirror, Clamp, Black).
fn edged(u: f32, v: f32, edge: usize) -> [f32; 3] {
    let f = |t: f32| -> Option<f32> {
        match edge {
            0 => Some(t - t.floor()),
            1 => {
                let k = t.rem_euclid(2.0);
                Some(if k > 1.0 { 2.0 - k } else { k })
            }
            2 => Some(t.clamp(0.0, 0.9999)),
            _ => (0.0..1.0).contains(&t).then_some(t),
        }
    };
    match (f(u), f(v)) {
        (Some(a), Some(b)) => test_pic(a, b),
        _ => [0.0; 3],
    }
}

static EDGE_CHOICES: &[(&str, &str)] = &[
    ("Wrap", "The picture repeats: what leaves one side comes back on the other (tiles)."),
    ("Mirror", "The picture repeats mirrored, so the tiles join without a seam."),
    ("Clamp", "The edge pixels are stretched outward."),
    ("Black", "Black."),
];

// ---------------------------------------------------------------------------
// Transform
// ---------------------------------------------------------------------------

pub static TRANSFORM: Page = Page {
    tagline: "Rotates, zooms and moves the picture, and spins it continuously, as a digital video effects unit.",
    intro: &[Section {
        id: "overview",
        head: "What it does",
        body: &[
            B::P("Stores each frame and reads it back at transformed positions: turned by Angle (and Spin), scaled by Zoom, moved by X and Y. It treats its three inputs alike (R, G, B, or any three signals), so a colour picture stays aligned. Outside the visible picture the input passes through untouched: sync and blanking stay intact."),
            B::Fig(Fig::Run(&TRANSFORM_RUN), "A test picture through the Transform with the settings now, run by the module itself (Spin at its start)."),
            B::P("Inside a 1-sample feedback loop (its output patched back into its input through a mixer) each pass re-transforms the last one: spirals and tunnels, the classic video-feedback look."),
        ],
    }],
    groups: &[],
    settings: &[
        Setting { key: "angle", does: "Turns the picture about its centre, in degrees (positive: clockwise on the screen).", about: "", choices: &[], figs: &[] },
        Setting { key: "zoom", does: "Scales the picture about its centre: 2 doubles it (you see the middle half), 0.5 halves it (the Edge setting fills the rest).", about: "", choices: &[], figs: &[] },
        Setting { key: "x", does: "Moves the picture sideways: 1 moves it half the picture's width to the right, −1 to the left.", about: "", choices: &[], figs: &[] },
        Setting { key: "y", does: "Moves the picture up or down: 1 moves it half the picture's height down.", about: "", choices: &[], figs: &[] },
        Setting { key: "spin", does: "Keeps turning the picture, in degrees per second (on top of Angle).", about: "", choices: &[], figs: &[] },
        Setting { key: "edge", does: "What shows where the transformed picture does not cover the screen.", about: "", choices: EDGE_CHOICES, figs: &[(Fig::Pics(&EDGE_PICS), "The four Edge modes with the picture at half size.")] },
    ],
    also: &[],
    jacks: &[
        ("in:a", "The first signal to transform (R of a picture, or any signal)."),
        ("in:b", "The second (G)."),
        ("in:c", "The third (B)."),
        ("out:a", "The first signal, transformed."),
        ("out:b", "The second, transformed."),
        ("out:c", "The third, transformed."),
    ],
    outro: &[],
};

fn ed(u: f32, v: f32, k: usize) -> [f32; 3] {
    edged((u - 0.5) * 2.0 + 0.5, (v - 0.5) * 2.0 + 0.5, k)
}
fn ed0(u: f32, v: f32, _: &ParamSet) -> [f32; 3] {
    ed(u, v, 0)
}
fn ed1(u: f32, v: f32, _: &ParamSet) -> [f32; 3] {
    ed(u, v, 1)
}
fn ed2(u: f32, v: f32, _: &ParamSet) -> [f32; 3] {
    ed(u, v, 2)
}
fn ed3(u: f32, v: f32, _: &ParamSet) -> [f32; 3] {
    ed(u, v, 3)
}

static TRANSFORM_RUN: Run = Run { kind: "transform", src: Some(test_pic_t), src2: None, frames: 1, with_in: true, w: 240.0 };
static EDGE_PICS: Pics = Pics {
    pics: &[Pic { name: "Wrap", f: ed0, mark: None }, Pic { name: "Mirror", f: ed1, mark: None }, Pic { name: "Clamp", f: ed2, mark: None }, Pic { name: "Black", f: ed3, mark: None }],
    w: 120.0,
    aspect: 4.0 / 3.0,
};

// ---------------------------------------------------------------------------
// Mirror / kaleidoscope
// ---------------------------------------------------------------------------

pub static MIRROR: Page = Page {
    tagline: "Mirrors one half of the picture onto the other, or a quarter onto all four, or folds it into a kaleidoscope of up to 24 segments.",
    intro: &[Section {
        id: "overview",
        head: "What it does",
        body: &[
            B::P("Reads the picture back mirrored about a line through the centre point (Centre X, Y): one side replaces the other. The kaleidoscope cuts a wedge out of the picture and repeats it, mirrored, all the way round, like the mirrors in a kaleidoscope tube."),
            B::Fig(Fig::Pics(&MIRROR_PICS), "The test picture through each mode, with the centre, segments and angle set now."),
        ],
    }],
    groups: &[],
    settings: &[
        Setting {
            key: "mode",
            does: "Which part is mirrored onto which.",
            about: "",
            choices: &[
                ("Left -> right", "The left side, mirrored, replaces the right side."),
                ("Right -> left", "The right side replaces the left."),
                ("Top -> bottom", "The top replaces the bottom."),
                ("Bottom -> top", "The bottom replaces the top."),
                ("Quad", "The top-left quarter in all four quarters, mirrored."),
                ("Kaleidoscope", "A wedge repeated and mirrored around the centre (Segments, Angle, Spin)."),
            ],
            figs: &[],
        },
        Setting { key: "seg", does: "Kaleidoscope: how many segments around the centre (2 to 24).", about: "", choices: &[], figs: &[] },
        Setting { key: "angle", does: "Kaleidoscope: turns the mirrors around the centre, in degrees. The wedge of the picture between them turns too, so the pattern turns and other parts of the picture come into it.", about: "", choices: &[], figs: &[] },
        Setting { key: "cx", does: "The mirror's centre across the picture (0 left, 1 right).", about: "", choices: &[], figs: &[] },
        Setting { key: "cy", does: "The mirror's centre down the picture (0 top, 1 bottom).", about: "", choices: &[], figs: &[] },
        Setting { key: "spin", does: "Kaleidoscope: keeps turning the wedge, in degrees per second.", about: "", choices: &[], figs: &[] },
    ],
    also: &[],
    jacks: &[
        ("in:a", "The first signal to mirror (R of a picture, or any signal)."),
        ("in:b", "The second (G)."),
        ("in:c", "The third (B)."),
        ("out:a", "The first signal, mirrored."),
        ("out:b", "The second, mirrored."),
        ("out:c", "The third, mirrored."),
    ],
    outro: &[],
};

fn mirror_at(mode: usize, u: f32, v: f32, ps: &ParamSet) -> [f32; 3] {
    const A: f32 = 4.0 / 3.0;
    let (cx, cy) = (ps.get("cx"), ps.get("cy"));
    let (su, sv) = match mode {
        0 => (if u > cx { 2.0 * cx - u } else { u }, v),
        1 => (if u < cx { 2.0 * cx - u } else { u }, v),
        2 => (u, if v > cy { 2.0 * cy - v } else { v }),
        3 => (u, if v < cy { 2.0 * cy - v } else { v }),
        4 => (if u > cx { 2.0 * cx - u } else { u }, if v > cy { 2.0 * cy - v } else { v }),
        _ => {
            let seg = ps.get("seg").round().max(2.0);
            let (x, y) = ((u - cx) * A, v - cy);
            let r = (x * x + y * y).sqrt();
            let a0 = ps.get("angle").to_radians();
            let w = std::f32::consts::TAU / seg;
            let mut a = (y.atan2(x) - a0).rem_euclid(w);
            if a > w * 0.5 {
                a = w - a;
            }
            let a = a + a0;
            (r * a.cos() / A + cx, r * a.sin() + cy)
        }
    };
    edged(su, sv, 2)
}
fn mi0(u: f32, v: f32, ps: &ParamSet) -> [f32; 3] {
    mirror_at(0, u, v, ps)
}
fn mi1(u: f32, v: f32, ps: &ParamSet) -> [f32; 3] {
    mirror_at(1, u, v, ps)
}
fn mi2(u: f32, v: f32, ps: &ParamSet) -> [f32; 3] {
    mirror_at(2, u, v, ps)
}
fn mi3(u: f32, v: f32, ps: &ParamSet) -> [f32; 3] {
    mirror_at(3, u, v, ps)
}
fn mi4(u: f32, v: f32, ps: &ParamSet) -> [f32; 3] {
    mirror_at(4, u, v, ps)
}
fn mi5(u: f32, v: f32, ps: &ParamSet) -> [f32; 3] {
    mirror_at(5, u, v, ps)
}

static MIRROR_PICS: Pics = Pics {
    pics: &[
        Pic { name: "Left -> right", f: mi0, mark: None },
        Pic { name: "Right -> left", f: mi1, mark: None },
        Pic { name: "Top -> bottom", f: mi2, mark: None },
        Pic { name: "Bottom -> top", f: mi3, mark: None },
        Pic { name: "Quad", f: mi4, mark: None },
        Pic { name: "Kaleidoscope", f: mi5, mark: None },
    ],
    w: 120.0,
    aspect: 4.0 / 3.0,
};

// ---------------------------------------------------------------------------
// Scroll / RGB offset
// ---------------------------------------------------------------------------

pub static SCROLL: Page = Page {
    tagline: "Moves each of the three channels by its own amount (colour fringing, misconvergence) and scrolls the whole picture at a steady speed.",
    intro: &[Section {
        id: "overview",
        head: "What it does",
        body: &[
            B::P("Each input is shifted on its own: offsetting R a little left and B a little right of G gives coloured fringes on every edge, like a CRT whose three beams do not meet, or a misregistered print. The Speed settings move all three together continuously: a scrolling picture that wraps round."),
            B::Fig(Fig::Run(&SCROLL_RUN), "A test picture through the module with the settings now, run by the module itself (the scroll at its start)."),
        ],
    }],
    groups: &[],
    settings: &[
        Setting { key: "xr", does: "Moves the first channel (R) sideways, in picture widths (0.02 is 2 % of the width; positive: right).", about: "", choices: &[], figs: &[] },
        Setting { key: "yr", does: "Moves the first channel up or down, in picture heights (positive: down).", about: "", choices: &[], figs: &[] },
        Setting { key: "xg", does: "Moves the second channel (G) sideways.", about: "", choices: &[], figs: &[] },
        Setting { key: "yg", does: "Moves the second channel up or down.", about: "", choices: &[], figs: &[] },
        Setting { key: "xb", does: "Moves the third channel (B) sideways.", about: "", choices: &[], figs: &[] },
        Setting { key: "yb", does: "Moves the third channel up or down.", about: "", choices: &[], figs: &[] },
        Setting { key: "sx", does: "Scrolls all three sideways continuously, in picture widths per second (0.5: across in 2 s).", about: "", choices: &[], figs: &[] },
        Setting { key: "sy", does: "Scrolls all three up or down, in picture heights per second.", about: "", choices: &[], figs: &[] },
        Setting { key: "edge", does: "What fills the space a channel leaves when it moves.", about: "", choices: EDGE_CHOICES, figs: &[] },
    ],
    also: &[],
    jacks: &[
        ("in:a", "The first signal (R): moved by R / 1 X and Y."),
        ("in:b", "The second (G): moved by G / 2 X and Y."),
        ("in:c", "The third (B): moved by B / 3 X and Y."),
        ("out:a", "The first signal, moved."),
        ("out:b", "The second, moved."),
        ("out:c", "The third, moved."),
    ],
    outro: &[],
};

static SCROLL_RUN: Run = Run { kind: "scroll", src: Some(test_pic_t), src2: None, frames: 1, with_in: true, w: 240.0 };

// ---------------------------------------------------------------------------
// Displace
// ---------------------------------------------------------------------------

pub static DISPLACE: Page = Page {
    tagline: "Warps the picture with two other signals: each point is read from a little to the side and up or down by how much those signals say.",
    intro: &[Section {
        id: "overview",
        head: "What it does",
        body: &[
            B::P("Every point of the output takes the picture from (x + Amount X × DX, y + Amount Y × DY). With an oscillator in DX the picture waves sideways like a flag; with noise it shimmers like heat haze; with the picture's own brightness its bright parts bulge (a relief); with a ramp it shears."),
            B::Fig(Fig::Run(&DISPLACE_RUN), "A test picture through the module with a sine wave down the picture in Displace X (three cycles, ±1 V) and its cosine in Displace Y, with the settings now, run by the module itself."),
        ],
    }],
    groups: &[],
    settings: &[
        Setting { key: "ax", does: "How far DX moves the reading point sideways, in picture widths per volt (0.05: a 1 V signal shifts by 5 % of the width).", about: "", choices: &[], figs: &[] },
        Setting { key: "ay", does: "How far DY moves it up or down, in picture heights per volt.", about: "", choices: &[], figs: &[] },
        Setting { key: "edge", does: "What is read where the displaced point falls outside the picture.", about: "", choices: EDGE_CHOICES, figs: &[] },
    ],
    also: &[],
    jacks: &[
        ("in:a", "The first signal to warp (R of a picture, or any signal)."),
        ("in:b", "The second (G)."),
        ("in:c", "The third (B)."),
        ("dx", "Moves the reading point sideways: 1 V moves it Amount X picture widths (positive: the picture is read from further right, so it moves left)."),
        ("dy", "Moves the reading point up or down: 1 V moves it Amount Y picture heights."),
        ("out:a", "The first signal, warped."),
        ("out:b", "The second, warped."),
        ("out:c", "The third, warped."),
    ],
    outro: &[],
};

/// Displace X and Y for the figure: a sine and a cosine of three cycles down the picture.
fn disp_xy(_u: f32, v: f32, _t: u32) -> [f32; 3] {
    let a = std::f32::consts::TAU * 3.0 * v;
    [a.sin(), a.cos(), 0.0]
}
static DISPLACE_RUN: Run = Run { kind: "displace", src: Some(test_pic_t), src2: Some(disp_xy), frames: 1, with_in: true, w: 240.0 };

// ---------------------------------------------------------------------------
// Corner pin
// ---------------------------------------------------------------------------

pub static CORNERPIN: Page = Page {
    tagline: "Places the picture onto any four corners: stick it onto a wall, a TV screen or the side of a box in another picture; or flatten a screen filmed at an angle back to a full frame.",
    intro: &[Section {
        id: "overview",
        head: "What it does",
        body: &[
            B::P("A **corner pin** maps the four corners of the picture to four points you choose, and the picture follows in between. **Perspective** mapping keeps straight lines straight, as a flat surface seen at an angle does (the screen of a TV filmed from the side); **Bilinear** lets each corner pull the picture freely, which bends lines. **Unpin** does the opposite: the area inside the four corners is stretched back to the whole frame."),
            B::Fig(Fig::Fx(&PIN_FX), "A test picture through the Corner pin with every setting as now (nothing patched into BG), drawn by the module itself."),
            B::P("Drag the corners on the module's face (a corner; an edge moves its two corners; inside the shape moves it all; Shift for fine moves; double-click a corner to snap it back to the frame's corner), or turn and modulate the corner knobs. Corner coordinates run from 0 to 1 across and down the frame; beyond, off the screen. It works on whole frames: its settings are read once per frame."),
        ],
    }],
    groups: &[],
    settings: &[
        Setting { key: "tl_x", does: "The top-left corner's position across the frame (0 left edge, 1 right edge).", about: "", choices: &[], figs: &[] },
        Setting { key: "tl_y", does: "The top-left corner's position down the frame (0 top, 1 bottom).", about: "", choices: &[], figs: &[] },
        Setting { key: "tr_x", does: "The top-right corner, across.", about: "", choices: &[], figs: &[] },
        Setting { key: "tr_y", does: "The top-right corner, down.", about: "", choices: &[], figs: &[] },
        Setting { key: "br_x", does: "The bottom-right corner, across.", about: "", choices: &[], figs: &[] },
        Setting { key: "br_y", does: "The bottom-right corner, down.", about: "", choices: &[], figs: &[] },
        Setting { key: "bl_x", does: "The bottom-left corner, across.", about: "", choices: &[], figs: &[] },
        Setting { key: "bl_y", does: "The bottom-left corner, down.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "mapping",
            does: "How the picture fills the four corners.",
            about: "",
            choices: &[("Perspective", "As a flat surface seen in perspective: straight lines stay straight, the far side gets smaller."), ("Bilinear", "Each corner pulls the picture freely: lines through the middle bend.")],
            figs: &[],
        },
        Setting {
            key: "direction",
            does: "Which way the mapping goes.",
            about: "",
            choices: &[("Pin picture onto the corners", "The whole picture is placed into the four corners."), ("Unpin: corners' area to full frame", "What is inside the four corners is stretched to fill the frame: to straighten a screen or a sign filmed at an angle.")],
            figs: &[],
        },
        Setting { key: "crop_l", does: "Cuts this share off the picture's left side before it is pinned.", about: "", choices: &[], figs: &[] },
        Setting { key: "crop_r", does: "Cuts this share off its right side.", about: "", choices: &[], figs: &[] },
        Setting { key: "crop_t", does: "Cuts this share off its top.", about: "", choices: &[], figs: &[] },
        Setting { key: "crop_b", does: "Cuts this share off its bottom.", about: "", choices: &[], figs: &[] },
        Setting { key: "zoom", does: "Zooms the picture's content inside the pinned shape (below 1 it shrinks and Beyond the edges fills the rest).", about: "", choices: &[], figs: &[] },
        Setting { key: "off_x", does: "Moves the content inside the shape, across.", about: "", choices: &[], figs: &[] },
        Setting { key: "off_y", does: "Moves the content inside the shape, down.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "rotate",
            does: "Turns the content inside the shape in quarter turns, clockwise (for a picture lying on its side).",
            about: "",
            choices: &[("0°", "As it is."), ("90°", "A quarter turn clockwise: its top goes to the right."), ("180°", "Upside down."), ("270°", "A quarter turn anticlockwise: its top goes to the left.")],
            figs: &[],
        },
        Setting {
            key: "flip",
            does: "Mirrors the content inside the shape (after the rotation).",
            about: "",
            choices: &[("None", "As it is."), ("Horizontal", "Left and right swapped, as in a mirror: for a picture seen from behind (back projection)."), ("Vertical", "Top and bottom swapped."), ("Both", "Both: the same as a half turn.")],
            figs: &[],
        },
        Setting {
            key: "edge",
            does: "What shows inside the shape beyond the picture's edges (when it is zoomed out or moved).",
            about: "",
            choices: &[("Transparent", "Nothing: the background shows."), ("Repeat (tile)", "The picture repeats."), ("Mirror tile", "The picture repeats mirrored."), ("Edge pixels", "The edge pixels stretched outward.")],
            figs: &[],
        },
        Setting { key: "soft", does: "Softens the shape's edges over this many pixels: 1 smooths their stair-steps (anti-aliasing), more feathers them. Only a convex shape (one with no corner pushed inwards or crossed) is softened; others keep a hard edge.", about: "", choices: &[], figs: &[] },
        Setting { key: "opacity", does: "How solid the pinned picture is over the background (1 solid, 0 invisible).", about: "", choices: &[], figs: &[] },
        Setting {
            key: "blend",
            does: "How the pinned picture combines with the background.",
            about: "",
            choices: &[("Over", "It covers the background."), ("Add", "Their light adds."), ("Multiply", "Each darkens the other."), ("Screen", "Each lightens the other."), ("Difference", "The difference between them.")],
            figs: &[],
        },
        Setting {
            key: "back",
            does: "What is behind the shape.",
            about: "",
            choices: &[("BG inputs (black if unpatched)", "The background picture patched into BG R, G, B."), ("Black", "Black."), ("The picture, unpinned", "The input picture itself, full frame.")],
            figs: &[],
        },
        Setting {
            key: "quality",
            does: "How each output pixel is read from the picture.",
            about: "",
            choices: &[("Bilinear", "One reading per pixel, between the four nearest picture pixels: quick; a picture squeezed small can shimmer."), ("Supersampled 2×2", "Four readings per pixel, averaged: smoother edges and fine detail when the shape is small or steep, four times the work.")],
            figs: &[],
        },
        Setting {
            key: "grid",
            does: "Lines drawn on the shape, for lining it up with a surface or a projection.",
            about: "",
            choices: &[("Off", "None."), ("Grid", "A grid of Grid cells × Grid cells over the shape, following its perspective."), ("Outline", "The shape's four edges."), ("Grid + outline", "Both.")],
            figs: &[],
        },
        Setting { key: "grid_n", does: "How many grid cells across the shape.", about: "", choices: &[], figs: &[] },
        Setting { key: "grid_w", does: "The grid's line width, in pixels.", about: "", choices: &[], figs: &[] },
        Setting { key: "grid_l", does: "The grid's brightness.", about: "", choices: &[], figs: &[] },
    ],
    also: &[],
    jacks: &[
        ("in:r", "The picture to pin, red."),
        ("in:g", "Green."),
        ("in:b", "Blue."),
        ("bgr", "The background, red."),
        ("bgg", "The background, green."),
        ("bgb", "The background, blue."),
        ("out:r", "The result, red."),
        ("out:g", "Green."),
        ("out:b", "Blue."),
        ("k", "The shape's matte: 1 inside the pinned shape, 0 outside (to key other modules)."),
    ],
    outro: &[],
};

static PIN_FX: Fx = Fx { kind: "cornerpin", src: test_pic_t, frames: 1, more: false, with_in: true, w: 300.0 };

// ---------------------------------------------------------------------------
// 3D shape
// ---------------------------------------------------------------------------

pub static SHAPE3D: Page = Page {
    tagline: "Wraps pictures onto a shape in 3D (a plane, a cube, a sphere, a cylinder, a pyramid or a torus) that you can turn, spin, move and light.",
    intro: &[
        Section {
            id: "overview",
            head: "What it does",
            body: &[
                B::P("Each face of the shape shows a picture patched into its inputs: a cube can have six different pictures, one per face; a sphere or a torus wraps face 1 around itself. The shape is drawn as a virtual camera would see it, with a light that shades the sides turned away from it, over a background (the BG inputs, black, or face 1)."),
                B::Fig(Fig::Fx(&SHAPE_FX), "A test picture in Face 1, nothing else patched, drawn by the module with every setting as now."),
                B::P("It works on whole frames, as the Digital FX do: its settings are read once per frame, and Spin turns it smoothly without any modulation."),
            ],
        },
        Section {
            id: "faces",
            head: "Which input goes where",
            body: &[B::Terms(&[
                ("Plane", "Face 1 on the front, face 2 on the back."),
                ("Cube", "1 front, 2 right, 3 back, 4 left, 5 top, 6 bottom."),
                ("Sphere, Torus", "Face 1 wrapped around."),
                ("Cylinder", "1 the side, 2 the top, 3 the bottom."),
                ("Pyramid", "1 to 4 the sides, 5 the base."),
            ])],
        },
    ],
    groups: &[],
    settings: &[
        Setting {
            key: "shape",
            does: "Which shape (see *Which input goes where* for its faces).",
            about: "",
            choices: &[
                ("Plane", "A flat rectangle, the shape of the picture: a screen floating in space, a card that turns over (face 2 on its back)."),
                ("Cube", "Six square faces, a picture on each."),
                ("Sphere", "A ball with face 1 wrapped around it, as a map on a globe."),
                ("Cylinder", "A tube: face 1 around its side, faces 2 and 3 on its ends."),
                ("Pyramid", "Four triangular sides and a square base."),
                ("Torus", "A ring (a doughnut) with face 1 wrapped around it."),
            ],
            figs: &[],
        },
        Setting { key: "thick", does: "Torus: the tube's thickness relative to the ring (small: a thin ring; large: a fat doughnut).", about: "", choices: &[], figs: &[] },
        Setting { key: "cyl_h", does: "Cylinder: its height relative to its width.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "back",
            does: "Whether the sides of the faces turned away from the camera are drawn.",
            about: "",
            choices: &[("Show (face 2 on a plane)", "Drawn: a plane turned around shows face 2 on its back; inside a shape you see its inner walls."), ("Hide", "Not drawn: a plane turned away disappears.")],
            figs: &[],
        },
        Setting { key: "rx", does: "Tilts the shape towards or away from the camera (about the horizontal axis), in degrees.", about: "", choices: &[], figs: &[] },
        Setting { key: "ry", does: "Turns the shape about its own vertical axis, in degrees.", about: "", choices: &[], figs: &[] },
        Setting { key: "rz", does: "Rolls the shape in the picture's plane, in degrees.", about: "", choices: &[], figs: &[] },
        Setting { key: "spin_x", does: "Keeps tilting it, in degrees per second.", about: "", choices: &[], figs: &[] },
        Setting { key: "spin_y", does: "Keeps turning it about its vertical axis, in degrees per second.", about: "", choices: &[], figs: &[] },
        Setting { key: "spin_z", does: "Keeps rolling it, in degrees per second.", about: "", choices: &[], figs: &[] },
        Setting { key: "pos_x", does: "Moves the shape sideways.", about: "", choices: &[], figs: &[] },
        Setting { key: "pos_y", does: "Moves the shape up (positive) or down.", about: "", choices: &[], figs: &[] },
        Setting { key: "pos_z", does: "Moves the shape towards the camera (positive) or away (negative). Brought close enough that the camera is inside it, you see its inner surface.", about: "", choices: &[], figs: &[] },
        Setting { key: "size", does: "The shape's overall size.", about: "", choices: &[], figs: &[] },
        Setting { key: "sx", does: "Stretches the shape sideways.", about: "", choices: &[], figs: &[] },
        Setting { key: "sy", does: "Stretches it up and down.", about: "", choices: &[], figs: &[] },
        Setting { key: "sz", does: "Stretches it in depth.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "proj",
            does: "How the camera sees.",
            about: "",
            choices: &[("Perspective", "As a real camera: far parts are smaller, parallel edges meet towards the distance."), ("Orthographic", "No perspective: sizes do not change with distance and parallel edges stay parallel, as in a technical drawing.")],
            figs: &[],
        },
        Setting { key: "fov", does: "Perspective: the camera's field of view, in degrees: wide angles exaggerate perspective, narrow ones flatten it.", about: "", choices: &[], figs: &[] },
        Setting { key: "dist", does: "How far the camera is from the centre.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "aspect",
            does: "The shape of the screen the picture will be watched on, so the shape comes out with its true proportions there.",
            about: "",
            choices: &[("4:3", "A 4:3 screen: a sphere is round on it."), ("16:9", "An anamorphic widescreen picture (squeezed into the frame, stretched out again by a 16:9 TV): a sphere is round on the 16:9 screen.")],
            figs: &[],
        },
        Setting { key: "tile_u", does: "How many times the picture repeats across each face.", about: "", choices: &[], figs: &[] },
        Setting { key: "tile_v", does: "How many times it repeats down each face.", about: "", choices: &[], figs: &[] },
        Setting { key: "scroll_u", does: "Scrolls the pictures across the faces, in repeats per second.", about: "", choices: &[], figs: &[] },
        Setting { key: "scroll_v", does: "Scrolls them down the faces.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "unpatched",
            does: "What a face with nothing patched into it shows.",
            about: "",
            choices: &[
                ("Face 1's picture", "Face 1's picture: one picture on every face."),
                ("Black", "Black."),
                ("Orientation grid", "A checkerboard in a colour of its own for each face, with a white band along its top edge: which face is which, and which way up."),
            ],
            figs: &[],
        },
        Setting { key: "border", does: "A frame around each face, as a share of the face (not on the sphere and the torus, which have no edges).", about: "", choices: &[], figs: &[] },
        Setting { key: "border_l", does: "The frame's brightness.", about: "", choices: &[], figs: &[] },
        Setting { key: "light", does: "How strongly the light shades the faces (0: flat, every face fully lit).", about: "", choices: &[], figs: &[] },
        Setting { key: "az", does: "Where the light comes from around the shape, in degrees: 0 from the camera's side, 90 from the right, −90 from the left, 180 from behind.", about: "", choices: &[], figs: &[] },
        Setting { key: "el", does: "How high the light is, in degrees: 0 level with the shape, 90 straight above, −90 below.", about: "", choices: &[], figs: &[] },
        Setting { key: "ambient", does: "The light everywhere, even on the faces turned away: higher values soften the shading.", about: "", choices: &[], figs: &[] },
        Setting { key: "shine", does: "A glossy highlight where the light reflects towards the camera.", about: "", choices: &[], figs: &[] },
        Setting { key: "depth", does: "Darkens the parts further from the camera (a fog of black).", about: "", choices: &[], figs: &[] },
        Setting {
            key: "bg",
            does: "What is behind the shape.",
            about: "",
            choices: &[("BG inputs (black if unpatched)", "The picture patched into BG R, G, B."), ("Black", "Black."), ("Face 1's picture", "Face 1's picture itself, flat behind the shape.")],
            figs: &[],
        },
        Setting {
            key: "quality",
            does: "How many rays are traced per pixel.",
            about: "",
            choices: &[("1 sample", "One: quick; edges show stair-steps."), ("Supersampled 2×2", "Four, averaged: smooth edges, four times the work.")],
            figs: &[],
        },
    ],
    also: &[],
    jacks: &[
        ("f1r", "Face 1, red."),
        ("f1g", "Face 1, green."),
        ("f1b", "Face 1, blue."),
        ("f#r", "This face's red (see *Which input goes where*)."),
        ("f#g", "This face's green."),
        ("f#b", "This face's blue."),
        ("bgr", "The background, red."),
        ("bgg", "The background, green."),
        ("bgb", "The background, blue."),
        ("r", "The result, red."),
        ("g", "Green."),
        ("b", "Blue."),
        ("k", "The shape's matte: 1 where the shape is, 0 elsewhere."),
    ],
    outro: &[],
};

static SHAPE_FX: Fx = Fx { kind: "shape3d", src: test_pic_t, frames: 1, more: false, with_in: false, w: 360.0 };

// ---------------------------------------------------------------------------
// Delay
// ---------------------------------------------------------------------------

pub static DELAY: Page = Page {
    tagline: "Delays a signal by samples, lines, fields or frames (up to four frames), with feedback for repeating echoes.",
    intro: &[Section {
        id: "overview",
        head: "What it does",
        body: &[
            B::P("What the delay does to a picture depends on the unit. A few **samples** shift it sideways: mixed with the original, a ghost just to the right (and, with feedback, a comb of them). A few **lines** shift it down: a vertical echo. **Fields** and **frames** delay it in time: mixed with the original, moving things leave a trail of earlier positions."),
            B::P("With **Feedback**, the delayed output goes back into the delay: each pass makes another, fainter copy. Patched into a feedback loop of other modules, it makes the loop that much longer."),
            B::Fig(Fig::Plot(&DELAY_PLOT), "What comes out after one short pulse, with Mix and Feedback set now: the pulse itself (× 1 − Mix), then its copies one Time apart (× Mix, then × Feedback at each pass)."),
        ],
    }],
    groups: &[],
    settings: &[
        Setting { key: "time", does: "How long the delay is, in the Unit (0: none; below one sample it interpolates between samples). The total is held at four frames.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "unit",
            does: "What Time counts.",
            about: "",
            choices: &[
                ("Samples", "The signal's samples: 14.3 million a second on 525 lines (910 to a line), 17.75 million on 625 (1136 to a line). A few move the picture a little to the right."),
                ("Lines", "Whole lines (63.6 µs on 525, 64 µs on 625): the picture moves down, a line of its field at a time."),
                ("Fields", "Half frames: 262.5 lines on 525, 312.5 on 625 (1/60 or 1/50 s). That is not a whole number of lines, so the delayed signal also lands half a line along: a field late, and moved sideways by half a line (its sync and blanking too)."),
                ("Frames", "Whole frames (1/30 or 1/25 s): the picture comes that many frames late, in its place."),
            ],
            figs: &[],
        },
        Setting { key: "mix", does: "How much of the delayed signal is in the output: 1 delayed only, 0.5 half each (ghosts, trails), 0 the input only.", about: "", choices: &[], figs: &[] },
        Setting { key: "fb", does: "How much of the delayed signal goes back in: more gives more repeats; negative values flip every other repeat. Near ±1 the repeats barely fade.", about: "", choices: &[], figs: &[] },
    ],
    also: &[],
    jacks: &[("in", "The signal to delay."), ("out", "The input and the delayed signal, mixed.")],
    outro: &[],
};

/// The Delay's answer to one short pulse at 0 (x in Times): (1 − mix) at 0, then mix × fb^(k−1)
/// at k Times (`Delay::sample`: w = x + fb·y, y = w one Time ago, out = x + mix·(y − x)).
fn delay_ir(t: f32, ps: &ParamSet) -> f32 {
    let k = t.round();
    if (t - k).abs() > 0.03 || k < 0.0 {
        return 0.0;
    }
    let (mix, fb) = (ps.get("mix"), ps.get("fb"));
    if k == 0.0 {
        1.0 - mix
    } else {
        mix * fb.powi(k as i32 - 1)
    }
}
static DELAY_PLOT: Plot = Plot {
    curves: &[Curve { name: "Out", f: delay_ir }],
    x: (-0.3, 6.3),
    y: (-1.1, 1.1),
    log_x: false,
    x_name: "× Time after the pulse",
    y_name: "",
    x_marks: &[(0.0, "0"), (1.0, "1"), (2.0, "2"), (3.0, "3"), (4.0, "4"), (5.0, "5"), (6.0, "6")],
    y_marks: &[(-1.0, "−1"), (0.0, "0"), (1.0, "1")],
    apart: false,
    stack: false,
    h: 100.0,
};

// ---------------------------------------------------------------------------
// CCD / BBD delay line
// ---------------------------------------------------------------------------

pub static CCD: Page = Page {
    tagline: "An analog delay chip as in old video and audio gear: the signal passed along a chain of capacitors by a clock, with all the smear, noise and clock leakage that brings.",
    intro: &[Section {
        id: "overview",
        head: "What it does",
        body: &[
            B::P("A **bucket-brigade device** (BBD) or **charge-coupled device** (CCD) delays an analog signal without digitising it: a clock passes small charges from capacitor to capacitor along a chain of stages, like buckets of water handed down a line. The delay is the number of stages ÷ (2 × the clock). Such chips made the first chorus and flanger pedals (the MN3007, MN3005) and the 1-line delays of comb filters and drop-out compensators in TVs and VCRs (a 512-stage CCD at 4 MHz delays exactly one 625-line line, 64 µs)."),
            B::Fig(Fig::Plot(&CCD_PLOT), "The delay against the clock for each chip size (logarithmic axes)."),
            B::P("Every transfer leaves a little charge behind (CTI), which smears the signal; noise joins the charges; the input clips at ±3 V; the output carries a little of the clock. Modulating the clock moves the delay: wobble, chorus and flanging."),
        ],
    }],
    groups: &[],
    settings: &[
        Setting {
            key: "stages",
            does: "How many stages the chip has: more stages, longer delays at the same clock (and more noise and smear).",
            about: "",
            choices: &[
                ("256", "128 charges in the line: 32 µs at a 4 MHz clock."),
                ("512", "64 µs at 4 MHz: one 625-line TV line (63.6 µs, a 525-line line, at 4.03 MHz), the 1-line delay of comb filters and drop-out compensators."),
                ("1024 (MN3007)", "The chip of chorus and flanger pedals: 5 to 51 ms at its clocks of 10 to 100 kHz."),
                ("2048", "Twice the MN3007's delays."),
                ("4096 (MN3005)", "The chip of analog echo pedals: 20 to 205 ms at 10 to 100 kHz."),
            ],
            figs: &[],
        },
        Setting { key: "clock", does: "The clock frequency: the delay is stages ÷ (2 × clock). The input is band-limited to 0.35 × this clock (the anti-alias filter is fixed by the knob: modulating the clock lower lets frequencies above half the clock alias, as on a real chip).", about: "", choices: &[], figs: &[] },
        Setting { key: "cti", does: "Charge transfer inefficiency: the share of charge left behind at each transfer. Over many stages it smears edges and softens detail.", about: "", choices: &[], figs: &[] },
        Setting { key: "feed", does: "How much of the clock leaks into the output, in volts: a fine buzz or grain.", about: "", choices: &[], figs: &[] },
        Setting { key: "noise", does: "Noise added to the charges, in volts (it grows with the number of stages).", about: "", choices: &[], figs: &[] },
        Setting { key: "fb", does: "The delayed signal fed back into the input: repeating echoes.", about: "", choices: &[], figs: &[] },
        Setting { key: "mix", does: "Dry to delayed: 1 delayed only, 0.5 half each (comb filtering, flanging).", about: "", choices: &[], figs: &[] },
    ],
    also: &[],
    jacks: &[("in", "The signal."), ("out", "The input and the delayed signal, mixed.")],
    outro: &[],
};

fn ccd_d(n: f32, clk: f32) -> f32 {
    n / (2.0 * clk) * 1000.0
}
fn cd256(c: f32, _: &ParamSet) -> f32 {
    ccd_d(256.0, c)
}
fn cd512(c: f32, _: &ParamSet) -> f32 {
    ccd_d(512.0, c)
}
fn cd1024(c: f32, _: &ParamSet) -> f32 {
    ccd_d(1024.0, c)
}
fn cd2048(c: f32, _: &ParamSet) -> f32 {
    ccd_d(2048.0, c)
}
fn cd4096(c: f32, _: &ParamSet) -> f32 {
    ccd_d(4096.0, c)
}
/// (log y: the plot is linear in y, so the curves give log10 of the delay in ms)
fn lg(f: fn(f32, &ParamSet) -> f32, c: f32, ps: &ParamSet) -> f32 {
    f(c, ps).max(1e-9).log10()
}
fn l256(c: f32, ps: &ParamSet) -> f32 {
    lg(cd256, c, ps)
}
fn l512(c: f32, ps: &ParamSet) -> f32 {
    lg(cd512, c, ps)
}
fn l1024(c: f32, ps: &ParamSet) -> f32 {
    lg(cd1024, c, ps)
}
fn l2048(c: f32, ps: &ParamSet) -> f32 {
    lg(cd2048, c, ps)
}
fn l4096(c: f32, ps: &ParamSet) -> f32 {
    lg(cd4096, c, ps)
}

static CCD_PLOT: Plot = Plot {
    curves: &[Curve { name: "256", f: l256 }, Curve { name: "512", f: l512 }, Curve { name: "1024", f: l1024 }, Curve { name: "2048", f: l2048 }, Curve { name: "4096", f: l4096 }],
    x: (1000.0, 17_700_000.0),
    y: (-2.5, 3.5),
    log_x: true,
    x_name: "clock (Hz)",
    y_name: "delay",
    x_marks: &[(10_000.0, "10k"), (100_000.0, "100k"), (1_000_000.0, "1M"), (10_000_000.0, "10M")],
    y_marks: &[(-2.0, "10 µs"), (-1.0, "0.1 ms"), (0.0, "1 ms"), (1.0, "10 ms"), (2.0, "0.1 s"), (3.0, "1 s")],
    apart: false,
    stack: false,
    h: 140.0,
};

// ---------------------------------------------------------------------------
// Stop motion, Motion blur, Temporal filter
// ---------------------------------------------------------------------------

pub static STOPMOTION: Page = Page {
    tagline: "Holds each picture for several frames before taking the next: the stepped motion of animation shot on twos or threes.",
    intro: &[Section {
        id: "overview",
        head: "What it does",
        body: &[
            B::P("Hand-made animation is often filmed \"on twos\": each drawing is held for two frames, so the motion moves in steps. This module grabs a picture and holds it for Hold frames (or fields), then grabs the current one, and so on: smooth video becomes stepped. **Irregular** adds random extra holds for the uneven timing of hand-made work; the **Trigger** input grabs on each rising edge instead (on the beat); **Freeze** holds the picture until you let go."),
            B::Note("On composite", "It stores whatever signal it is given. A composite signal's colour subcarrier does not repeat from one frame to the next (NTSC's turns upside down every frame), so a held composite frame decodes with wrong colours every other frame (on NTSC, the opposite hues): feed it R, G, B (or Y, Pb, Pr) and encode after it."),
        ],
    }],
    groups: &[],
    settings: &[
        Setting { key: "hold", does: "How many frames (or fields) each grabbed picture is held.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "unit",
            does: "What Hold counts, and what a grab takes.",
            about: "",
            choices: &[
                ("Frames", "Hold counts frames; each grab takes a whole frame, both fields."),
                ("Fields", "Hold counts fields (two a frame): finer steps. Each grab takes one field, so the two fields of the held frame can come from different moments (a moving edge combs)."),
            ],
            figs: &[],
        },
        Setting { key: "jitter", does: "A random extra hold for each grab, up to this share of Hold: 0 perfectly regular, 1 up to twice as long.", about: "", choices: &[], figs: &[] },
        Setting { key: "freeze", does: "On: no more grabs; the picture grabbed last stays.", about: "", choices: &[], figs: &[] },
    ],
    also: &[],
    jacks: &[
        ("in:r", "The picture, red."),
        ("in:g", "Green."),
        ("in:b", "Blue."),
        ("trig", "If patched: each rising edge (through 0.5 V) grabs a new picture at the next frame (or field) instead of the Hold count."),
        ("out:r", "The held picture, red."),
        ("out:g", "Green."),
        ("out:b", "Blue."),
    ],
    outro: &[],
};

pub static MOTIONBLUR: Page = Page {
    tagline: "Blurs motion across frames: moving things leave a fading trail, or every frame is averaged with the last few, like a long camera exposure.",
    intro: &[Section {
        id: "overview",
        head: "What it does",
        body: &[
            B::P("A camera with a slow shutter smears whatever moves while it is open. This module does the same with frames: **Trail** keeps a fading memory of the earlier frames at each point (each frame adds itself and the memory fades by Trail amount), **Average** takes the plain mean of the last N frames."),
            B::Fig(Fig::Plot(&MBLUR_PLOT), "How much each earlier frame counts, with the amount and the number of frames set now (the current frame at 0)."),
            B::Fig(Fig::Run(&MBLUR_RUN), "A white disc moving to the right over ten frames (In: the last one) through the module with the settings now, run by the module itself."),
            B::Note("On composite", "It mixes whatever signal it is given. A composite signal's colour subcarrier does not repeat from one frame to the next (NTSC's turns upside down every frame), so mixing composite frames cancels or shifts the colour: feed it R, G, B (or Y, Pb, Pr) and encode after it."),
        ],
    }],
    groups: &[],
    settings: &[
        Setting {
            key: "mode",
            does: "How the frames are combined.",
            about: "",
            choices: &[("Trail", "A fading memory: recent frames count most, older ones less and less (a comet's tail)."), ("Average of N frames", "The last N frames count equally (an even smear, ending abruptly).")],
            figs: &[],
        },
        Setting { key: "amount", does: "Trail: how long the memory lingers (0: none; 0.9: about ten frames; 0.995: seconds).", about: "", choices: &[], figs: &[] },
        Setting { key: "frames", does: "Average: how many frames are averaged.", about: "", choices: &[], figs: &[] },
        Setting { key: "mix", does: "How much of the blurred picture is used (1 all of it, 0 the input unchanged).", about: "", choices: &[], figs: &[] },
    ],
    also: &[],
    jacks: &[("in:r", "The picture, red."), ("in:g", "Green."), ("in:b", "Blue."), ("out:r", "The blurred picture, red."), ("out:g", "Green."), ("out:b", "Blue.")],
    outro: &[],
};

static MBLUR_RUN: Run = Run { kind: "motionblur", src: Some(moving_disc), src2: None, frames: 10, with_in: true, w: 240.0 };

fn mb_trail(n: f32, ps: &ParamSet) -> f32 {
    let a = ps.get("amount").clamp(0.0, 0.995);
    (1.0 - a) * a.powf(n.floor())
}
fn mb_avg(n: f32, ps: &ParamSet) -> f32 {
    let k = ps.get("frames").round().max(2.0);
    if n.floor() < k {
        1.0 / k
    } else {
        0.0
    }
}
static MBLUR_PLOT: Plot = Plot {
    curves: &[Curve { name: "Trail", f: mb_trail }, Curve { name: "Average", f: mb_avg }],
    x: (0.0, 12.0),
    y: (0.0, 0.55),
    log_x: false,
    x_name: "frames back",
    y_name: "weight",
    x_marks: &[(0.0, "0"), (4.0, "4"), (8.0, "8"), (12.0, "12")],
    y_marks: &[(0.0, "0"), (0.25, "0.25"), (0.5, "0.5")],
    apart: false,
    stack: false,
    h: 100.0,
};

pub static TFILTER: Page = Page {
    tagline: "Filters every pixel over time: the low-pass keeps what stays (moving things become trails), the high-pass keeps only what changes (moving edges).",
    intro: &[Section {
        id: "overview",
        head: "What it does",
        body: &[
            B::P("Each point of the picture is treated as a signal in time, one value per frame, and filtered. The **low-pass** outputs smooth it: still parts stay, moving parts fade in and out slowly (trails, smoothed motion, less flicker and noise). The **high-pass** outputs are the difference between the picture and its low-pass: still parts go to zero, only what moves or changes shows."),
            B::Fig(Fig::Plot(&TF_PLOT), "A point that turns from black to white: the low-pass and high-pass outputs frame by frame, with the cutoff set now."),
            B::Fig(Fig::Fx(&TF_LP_FX), "A white disc moving to the right over ten frames (In: the last one) through the module with the settings now: the low-pass outputs (Out)."),
            B::Fig(Fig::Fx(&TF_HP_FX), "The same ten frames: the high-pass outputs."),
        ],
    }],
    groups: &[],
    settings: &[
        Setting { key: "cutoff", does: "How much of each new frame gets in: 1 all of it (no filtering), 0.2 a fifth (a few frames of lag), 0.01 a hundredth (long trails).", about: "", choices: &[], figs: &[] },
        Setting { key: "hp_gain", does: "Amplifies the high-pass outputs (the changes are often faint).", about: "", choices: &[], figs: &[] },
        Setting { key: "hp_off", does: "Added to the high-pass outputs: at 0.5 the changes show around mid grey (brighter-than-before above, darker below) instead of being cut at black.", about: "", choices: &[], figs: &[] },
    ],
    also: &[],
    jacks: &[
        ("r", "The picture, red."),
        ("g", "Green."),
        ("b", "Blue."),
        ("lr", "Low-pass red."),
        ("lg", "Low-pass green."),
        ("lb", "Low-pass blue."),
        ("hr", "High-pass red (× gain + offset)."),
        ("hg", "High-pass green."),
        ("hb", "High-pass blue."),
    ],
    outro: &[],
};

/// A white disc moving right over a dim grid, a twentieth of the width a frame.
pub(super) fn moving_disc(u: f32, v: f32, t: u32) -> [f32; 3] {
    let (x, y) = ((u - 0.18 - 0.05 * t as f32) * 4.0 / 3.0, v - 0.5);
    if x * x + y * y < 0.012 {
        return [1.0; 3];
    }
    let gl = (u * 8.0).fract() < 0.04 || (v * 6.0).fract() < 0.05;
    if gl {
        [0.3; 3]
    } else {
        [0.08, 0.1, 0.16]
    }
}
static TF_LP_FX: Fx = Fx { kind: "tfilter", src: moving_disc, frames: 10, more: false, with_in: true, w: 300.0 };
static TF_HP_FX: Fx = Fx { kind: "tfilter", src: moving_disc, frames: 10, more: true, with_in: false, w: 300.0 };

fn tf_lp(n: f32, ps: &ParamSet) -> f32 {
    if n < 1.0 {
        return 0.0;
    }
    let c = ps.get("cutoff").clamp(0.001, 1.0);
    1.0 - (1.0 - c).powf(n.floor())
}
fn tf_hp(n: f32, ps: &ParamSet) -> f32 {
    if n < 1.0 {
        return ps.get("hp_off");
    }
    let c = ps.get("cutoff").clamp(0.001, 1.0);
    (1.0 - c).powf(n.floor()) * ps.get("hp_gain") + ps.get("hp_off")
}
static TF_PLOT: Plot = Plot {
    curves: &[Curve { name: "Low-pass", f: tf_lp }, Curve { name: "High-pass", f: tf_hp }],
    x: (0.0, 16.0),
    y: (-0.05, 1.2),
    log_x: false,
    x_name: "frames (white from frame 1)",
    y_name: "",
    x_marks: &[(1.0, "1"), (8.0, "8"), (16.0, "16")],
    y_marks: &[(0.0, "0"), (1.0, "1")],
    apart: false,
    stack: false,
    h: 100.0,
};

// ---------------------------------------------------------------------------
// Reverb
// ---------------------------------------------------------------------------

pub static REVERB: Page = Page {
    tagline: "Reverberation: the sound of a hall, a room, a studio plate, a spring tank, or a real room's recorded response, for sound and for video signals.",
    intro: &[
        Section {
            id: "overview",
            head: "What it does",
            body: &[
                B::P("In a room, you hear a sound first directly, then its first reflections off the walls (the **early reflections**), then thousands of later reflections blurring into a smooth tail that dies away (the **reverb tail**). The time that tail takes to fall by 60 dB (to a millionth of its power) is the room's **reverberation time** (RT60, the Decay knob). Reverb units imitate this, each in its own way."),
                B::Fig(Fig::Plot(&RT_PLOT), "The level after a short sound, with the pre-delay and decay set now: early reflections, then the tail falling 60 dB in the decay time."),
                B::P("It takes up to three signals (In 1 to 3): the sound on an audio wire, a composite signal, R / G / B… each through its own copy with the same settings; In 1 and 3 get the left side of their reverb, In 2 the right, so an audio pair comes out wide. The programme sound riding with In 1 is reverberated in stereo too (On sound). On a picture, reverb smears every edge into a long decaying echo."),
            ],
        },
        Section {
            id: "types",
            head: "The types",
            body: &[B::Terms(&[
                ("Hall, Room, Chamber, Cathedral", "A modelled room: early reflections of a box-shaped room heard from two points (left and right), then a tail made by 16 delay lines feeding each other (a feedback delay network), each losing level so the tail decays in the Decay time, the highs faster by Damping. From a small room to a cathedral."),
                ("Plate (EMT 140)", "A large steel plate hung in a frame, set vibrating by a driver like a loudspeaker's and picked up by contact microphones: bright, dense, smooth. Jon Dattorro's published plate reverberator (1997), after the plate program of the Lexicon 224."),
                ("Spring (3 springs, 2 springs)", "The spring tanks of guitar amplifiers and organs: coiled springs carry the sound slowly, low notes slower than high ones, so each echo is a falling chirp (the drip). Accutronics type 9 (three springs) and type 4 (two)."),
                ("Convolution", "A real (here, modelled) room's impulse response, the room's whole reverb recorded from a click, applied to the signal: the most realistic, but only that room. Choose one of five, or open your own WAV."),
            ])],
        },
    ],
    groups: &[],
    settings: &[
        Setting { key: "predelay", does: "A gap before the reverb starts, in ms: in a big hall the first reflections arrive tens of ms after the sound. Keeps the dry sound clear of its reverb.", about: "", choices: &[], figs: &[] },
        Setting { key: "size", does: "Scales the room (or the plate, the springs): larger spaces have reflections further apart.", about: "", choices: &[], figs: &[] },
        Setting { key: "decay", does: "The reverberation time: how long the tail takes to fall 60 dB, from 0.2 s (a small dead room) to 20 s (an endless cave). Convolution uses its response's own decay instead.", about: "", choices: &[], figs: &[] },
        Setting { key: "damping", does: "How much faster the high frequencies die away than the lows (soft furnishings, air): 0 bright, towards 0.95 dark and warm.", about: "", choices: &[], figs: &[] },
        Setting { key: "bandwidth", does: "The highest frequency let into the reverb: lower values darken it from the start (the input's top end: 200 Hz × 100^setting, about 20 kHz at 1).", about: "", choices: &[], figs: &[] },
        Setting { key: "in_diff1", does: "How much the first input diffusers smear the sound before the tail (more: a smoother, less echoey onset).", about: "", choices: &[], figs: &[] },
        Setting { key: "in_diff2", does: "The second input diffusers, the same way.", about: "", choices: &[], figs: &[] },
        Setting { key: "dec_diff1", does: "Plate: the diffusion inside its tank (more: a denser tail).", about: "", choices: &[], figs: &[] },
        Setting { key: "excursion", does: "How far some delay lines drift slowly (in samples), which keeps the tail from ringing on fixed tones.", about: "", choices: &[], figs: &[] },
        Setting { key: "mod_rate", does: "How fast those lines drift, in Hz.", about: "", choices: &[], figs: &[] },
        Setting { key: "mix", does: "Dry to wet: 0 the input only, 0.3 a natural amount, 1 the reverb only.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "type",
            does: "Which kind of reverb (see *The types*).",
            about: "",
            choices: &[
                ("Hall", "A large concert hall."),
                ("Room", "A small to medium room."),
                ("Chamber", "An echo chamber: a hard-walled room built for reverb."),
                ("Cathedral", "A very large stone space."),
                ("Plate (EMT 140)", "The studio plate."),
                ("Spring (3 springs)", "A three-spring tank (Accutronics type 9)."),
                ("Spring (2 springs)", "A two-spring tank (type 4)."),
                ("Convolution", "A room's impulse response (Impulse response, or your own WAV: Open impulse response… in the inspector)."),
            ],
            figs: &[],
        },
        Setting {
            key: "ir",
            does: "With Convolution: which room's response (its reverberation time at 1 kHz in brackets). Opening your own WAV replaces it.",
            about: "An **impulse response** is what a room does to a single click: the click itself, then every reflection, the whole reverb tail. Convolving a sound with it gives that sound as heard in that room. These five are made from a room model (reflections of a box-shaped room, then a tail decaying per octave as the room's surfaces absorb).",
            choices: &[
                ("Concert hall", "A shoebox concert hall, 42 × 26 × 17 m (2.0 s): long, warm."),
                ("Church", "A stone church, 55 × 22 × 20 m (4.4 s): very long, the lows lingering."),
                ("Studio live room", "A studio's live room, 11 × 8 × 4.5 m (0.8 s): short, lively."),
                ("Small room", "A small furnished room, 5.2 × 4.1 × 2.7 m (0.42 s): close and dry."),
                ("Echo chamber", "A concrete echo chamber, 9 × 6 × 4 m (2.4 s): dense, bright, the classic studio chamber."),
            ],
            figs: &[],
        },
        Setting { key: "width", does: "How wide the reverb's stereo is: 0 the same on both sides, 1 fully apart.", about: "", choices: &[], figs: &[] },
        Setting { key: "early", does: "The level of the early reflections: more makes the room's size and walls more audible.", about: "", choices: &[], figs: &[] },
        Setting { key: "lowcut", does: "Removes the reverb's lowest frequencies below this, in Hz (keeps the bass from booming).", about: "", choices: &[], figs: &[] },
    ],
    also: &[FX_TIME],
    jacks: &[
        ("in:ch1", "A signal to reverberate; the programme sound riding with it is reverberated too (On sound)."),
        ("in:ch#", "Another signal to reverberate, through its own reverb with the same settings."),
        ("out:ch2", "In 2 with its reverb (the right side of the stereo reverb)."),
        ("out:ch#", "That input with its reverb (the left side of the stereo reverb)."),
    ],
    outro: &[],
};

/// The level after a short sound (dB), a sketch from the pre-delay and the decay: the sound
/// at 0, early reflections, then the tail building up over 80 ms and falling 60 dB in the
/// decay time.
fn rt_curve(t: f32, ps: &ParamSet) -> f32 {
    let pd = ps.get("predelay") / 1000.0;
    let rt = ps.get("decay").max(0.2);
    if t.abs() < 0.006 {
        return 0.0;
    }
    if t < pd + 0.008 {
        return -90.0;
    }
    let tt = t - pd;
    for (k, &e) in [0.011f32, 0.019, 0.026, 0.034, 0.047, 0.058, 0.071].iter().enumerate() {
        if (tt - e).abs() < 0.003 {
            return -8.0 - 2.5 * k as f32;
        }
    }
    let tail = -10.0 - 60.0 * tt / rt;
    if tt < 0.08 {
        tail - 30.0 * (1.0 - tt / 0.08)
    } else {
        tail
    }
}
static RT_PLOT: Plot = Plot {
    curves: &[Curve { name: "Level", f: rt_curve }],
    x: (0.0, 3.0),
    y: (-70.0, 3.0),
    log_x: false,
    x_name: "s",
    y_name: "dB",
    x_marks: &[(0.0, "0"), (1.0, "1"), (2.0, "2"), (3.0, "3")],
    y_marks: &[(0.0, "0"), (-30.0, "−30"), (-60.0, "−60")],
    apart: false,
    stack: false,
    h: 120.0,
};

// ---------------------------------------------------------------------------
// Flanger, Chorus, Echo
// ---------------------------------------------------------------------------

pub static FLANGER: Page = Page {
    tagline: "The MXR M-117R flanger: a short, swept delay mixed with the signal, for the jet-plane whoosh of 1970s records; on a picture, sweeping ghost combs.",
    intro: &[Section {
        id: "overview",
        head: "What it does",
        body: &[
            B::P("Mixing a signal with a slightly delayed copy cancels the frequencies where the two are half a cycle apart: a **comb** of notches. Sweeping the delay with a slow wave moves the comb up and down: flanging (named after the tape engineers who slowed one of two tape machines by pressing on its reel's flange). Feeding the delayed signal back in (**Regen**) deepens the notches and makes the peaks ring metallically."),
            B::Fig(Fig::Plot(&FLANGE_PLOT), "The comb at the Manual delay (Mix 0.5, no regeneration): notches every 1 ÷ delay."),
            B::P("Built after the MXR M-117R: a bucket-brigade delay (a SAD1024 chip) whose clock a triangle LFO sweeps."),
        ],
    }],
    groups: &[],
    settings: &[
        Setting { key: "manual", does: "The delay at the centre of the sweep, in ms: short delays put the notches high and far apart, long ones low and close together.", about: "", choices: &[], figs: &[] },
        Setting { key: "width", does: "How far the sweep goes around Manual (up to 10 : 1): 0 no sweep (a fixed comb).", about: "", choices: &[], figs: &[] },
        Setting { key: "speed", does: "How fast the sweep goes up and down, in Hz.", about: "", choices: &[], figs: &[] },
        Setting { key: "regen", does: "Regeneration: the delayed signal fed back into the delay (AC coupled). More gives a sharper, ringing, metallic sound.", about: "", choices: &[], figs: &[] },
        Setting { key: "mix", does: "The share of the delayed signal: 0.5 gives the deepest notches.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "character",
            does: "Whether the delayed signal has a bucket-brigade's band limit.",
            about: "",
            choices: &[("Clean (digital)", "The delayed copy as it went in: the full range."), ("BBD band limit (6.6 kHz)", "The copy low-passed at about 6.6 kHz, as by the filters around the pedal's bucket-brigade chip: a darker, softer sweep.")],
            figs: &[],
        },
    ],
    also: &[FX_TIME],
    jacks: &[
        ("in:ch1", "A signal to flange; the programme sound riding with it is flanged too (On sound)."),
        ("in:ch#", "Another signal to flange, through its own copy with the same settings and the same sweep."),
        ("out:ch#", "That input flanged."),
    ],
    outro: &[],
};

fn flange(f: f32, ps: &ParamSet) -> f32 {
    let tau = ps.get("manual") / 1000.0;
    let ph = std::f32::consts::TAU * f * tau;
    let (re, im) = (1.0 + ph.cos(), -ph.sin());
    20.0 * (0.5 * (re * re + im * im).sqrt()).max(1e-4).log10()
}
static FLANGE_PLOT: Plot = Plot {
    curves: &[Curve { name: "Response", f: flange }],
    x: (20.0, 20000.0),
    y: (-30.0, 3.0),
    log_x: true,
    x_name: "Hz (as audio)",
    y_name: "dB",
    x_marks: &[(100.0, "100"), (1000.0, "1k"), (10000.0, "10k")],
    y_marks: &[(0.0, "0"), (-12.0, "−12"), (-24.0, "−24")],
    apart: false,
    stack: false,
    h: 110.0,
};

pub static CHORUS: Page = Page {
    tagline: "The chorus of the Roland Juno-60 synthesizer: a slowly wavering delayed copy mixed in, which makes one sound like several and spreads it wide.",
    intro: &[Section {
        id: "overview",
        head: "What it does",
        body: &[
            B::P("A **chorus** mixes the signal with a copy delayed by a few milliseconds, the delay wavering slowly: the copy drifts slightly in pitch and timing, like a second player who is never quite together with the first. On the sound it is done in stereo (left and right swept in opposite directions), which makes it wide. On a picture, the wavering copy is a soft, swaying double image."),
            B::P("Modes I, II and I + II are the Juno-60's three buttons, measured from the instrument; Custom sets the rate, delay and depth yourself."),
            B::Fig(Fig::Plot(&CHORUS_PLOT), "The delay over four seconds with the mode (and, for Custom, the settings) now: the left side and the right, swept the opposite way."),
        ],
    }],
    groups: &[],
    settings: &[
        Setting {
            key: "mode",
            does: "The chorus setting.",
            about: "",
            choices: &[
                ("I (Juno-60)", "A 0.513 Hz triangle sweeping the delay from 1.66 to 5.35 ms: slow and gentle."),
                ("II (Juno-60)", "The same sweep at 0.863 Hz: deeper motion."),
                ("I + II (Juno-60)", "A 9.75 Hz sine between 3.3 and 3.7 ms: a fast shimmer (vibrato-like)."),
                ("Custom", "Rate, Delay and Depth as set below."),
            ],
            figs: &[],
        },
        Setting { key: "rate", does: "Custom: the sweep's speed, in Hz.", about: "", choices: &[], figs: &[] },
        Setting { key: "delay", does: "Custom: the delay at the sweep's centre, in ms.", about: "", choices: &[], figs: &[] },
        Setting { key: "depth", does: "Custom: how far the delay swings, as a fraction of the delay.", about: "", choices: &[], figs: &[] },
        Setting { key: "mix", does: "The share of the delayed copy (0.454 is the Juno's: dry 1.0 + wet 0.83).", about: "", choices: &[], figs: &[] },
        Setting {
            key: "character",
            does: "Whether the delayed signal has a bucket-brigade's band limit.",
            about: "",
            choices: &[("Clean (digital)", "The delayed copy as it went in: the full range."), ("BBD band limit (6.6 kHz)", "The copy low-passed at about 6.6 kHz, as by the filters around the Juno's bucket-brigade chip: warmer.")],
            figs: &[],
        },
    ],
    also: &[FX_TIME],
    jacks: &[
        ("in:ch1", "A signal to chorus; the programme sound riding with it is chorused too, in stereo (On sound)."),
        ("in:ch#", "Another signal to chorus, through its own copy with the same settings and the same sweep."),
        ("out:ch#", "That input with chorus."),
    ],
    outro: &[],
};

/// The chorus's delay (ms) at t s, side `sg` (±1): `fx::ch_shape` and the LFO (a triangle,
/// or a sine for I + II).
fn chorus_at(t: f32, ps: &ParamSet, sg: f32) -> f32 {
    const JUNO: [(f32, f32, f32, bool); 3] = [(0.513, 1.66, 5.35, false), (0.863, 1.66, 5.35, false), (9.75, 3.3, 3.7, true)];
    let (c, w, rate, sine) = match JUNO.get(ps.idx("mode")) {
        Some(&(r, lo, hi, s)) => (0.5 * (lo + hi), 0.5 * (hi - lo), r, s),
        None => {
            let c = ps.get("delay");
            (c, c * ps.get("depth").clamp(0.0, 1.0) * 0.95, ps.get("rate"), false)
        }
    };
    let ph = t * rate;
    let x = ph - ph.floor();
    let lf = if sine { (std::f32::consts::TAU * ph).sin() } else if x < 0.5 { 4.0 * x - 1.0 } else { 3.0 - 4.0 * x };
    c + w * sg * lf
}
fn ch_l(t: f32, ps: &ParamSet) -> f32 {
    chorus_at(t, ps, 1.0)
}
fn ch_r(t: f32, ps: &ParamSet) -> f32 {
    chorus_at(t, ps, -1.0)
}
static CHORUS_PLOT: Plot = Plot {
    curves: &[Curve { name: "Left", f: ch_l }, Curve { name: "Right", f: ch_r }],
    x: (0.0, 4.0),
    y: (0.0, 10.0),
    log_x: false,
    x_name: "s",
    y_name: "delay (ms)",
    x_marks: &[(0.0, "0"), (1.0, "1"), (2.0, "2"), (3.0, "3"), (4.0, "4")],
    y_marks: &[(0.0, "0"), (2.0, "2"), (4.0, "4"), (6.0, "6"), (8.0, "8"), (10.0, "10")],
    apart: false,
    stack: false,
    h: 110.0,
};

pub static ECHO: Page = Page {
    tagline: "Echoes, from the Roland RE-201 Space Echo tape loop (three playback heads, wow, saturation, hiss) or a clean digital delay.",
    intro: &[Section {
        id: "overview",
        head: "What it does",
        body: &[
            B::P("A **tape echo** records the signal on a loop of tape and plays it back a moment later from one or more playback heads further along; turning some of the echo back into the record head (**Intensity**) makes the echoes repeat, each one darker and dirtier than the last, until near the top the machine feeds back on its own. The RE-201 has three heads; its mode selector picks which ones are heard. The **digital delay** is a clean repeat without the tape's character."),
            B::Fig(Fig::Plot(&ECHO_PLOT), "A short sound and its echoes with the type, delays, heads, Intensity and Echo volume set now (heads 2 and 3 at 1.90 × and 2.75 × Head 1's delay; each repeat × Intensity; the tape's losses, tone controls and saturation left out)."),
            B::P("The echoes are AC coupled (tape records no DC): on a picture, no brightness builds up, only echoes of the edges."),
        ],
    }],
    groups: &[],
    settings: &[
        Setting {
            key: "type",
            does: "Tape or digital.",
            about: "",
            choices: &[("Tape echo (RE-201)", "The tape loop with its heads, wow and flutter, saturation, bandwidth and hiss."), ("Digital delay", "A clean delay of Digital time; Intensity is its feedback.")],
            figs: &[],
        },
        Setting { key: "delay1", does: "The first head's delay, 69 to 177 ms (the Repeat rate knob: the tape's speed). Heads 2 and 3 follow at 1.90 and 2.75 times it.", about: "", choices: &[], figs: &[] },
        Setting {
            key: "heads",
            does: "Which playback heads are heard (Tape echo): the RE-201's mode selector. Several heads give a rhythm of echoes, and each repeat feeds all of them again. (On the unit, the head sets 1 + 2, 1 + 3 and 1 + 2 + 3 come with its spring reverb; here that is the Reverb module's job.)",
            about: "",
            choices: &[
                ("1", "Head 1 alone: the shortest echo, one every Head 1 delay."),
                ("2", "Head 2 alone (1.90 × the delay)."),
                ("3", "Head 3 alone (2.75 ×): the longest."),
                ("2 + 3", "Heads 2 and 3: a galloping pair of echoes."),
                ("1 + 2", "Heads 1 and 2."),
                ("1 + 3", "Heads 1 and 3."),
                ("1 + 2 + 3", "All three: a dense, rhythmic cascade that builds up quickly."),
            ],
            figs: &[],
        },
        Setting { key: "intensity", does: "How much of the echo is fed back to be recorded again: more repeats, each fading slower. Towards the top of the range the loop gains more than it loses and runs away into self-oscillation, held in check by the tape's saturation: the RE-201's famous howl (sooner with several heads on).", about: "", choices: &[], figs: &[] },
        Setting { key: "echo_vol", does: "The echoes' level in the output (the dry signal stays at full).", about: "", choices: &[], figs: &[] },
        Setting { key: "bass", does: "Boosts or cuts the echoes' bass (a shelf around 150 Hz), in dB.", about: "", choices: &[], figs: &[] },
        Setting { key: "treble", does: "Boosts or cuts the echoes' treble (a shelf around 3 kHz), in dB.", about: "", choices: &[], figs: &[] },
        Setting { key: "wow", does: "The tape's speed wobble: wow (0.3 % at 0.5 Hz) and flutter (0.1 % at 7.5 Hz) and a slow drift, scaled by this. The echoes waver in pitch.", about: "", choices: &[], figs: &[] },
        Setting { key: "sat", does: "How hard the tape is recorded: more drives it into soft saturation (warmer, compressed repeats).", about: "", choices: &[], figs: &[] },
        Setting { key: "hiss", does: "The tape's hiss, added to the echoes.", about: "", choices: &[], figs: &[] },
        Setting { key: "dtime", does: "The digital delay's time, 12.5 to 800 ms (the Boss DD-3's range).", about: "", choices: &[], figs: &[] },
    ],
    also: &[FX_TIME],
    jacks: &[
        ("in:ch1", "A signal to echo; the programme sound riding with it is echoed too (On sound)."),
        ("in:ch#", "Another signal to echo: its own track on the same tape, with the same settings."),
        ("out:ch#", "That input with its echoes."),
    ],
    outro: &[],
};

/// The heads a Heads choice plays (head 1, 2, 3).
fn heads_on(ps: &ParamSet) -> [bool; 3] {
    match ps.idx("heads") {
        0 => [true, false, false],
        1 => [false, true, false],
        2 => [false, false, true],
        3 => [false, true, true],
        4 => [true, true, false],
        5 => [true, false, true],
        _ => [true, true, true],
    }
}
/// The echo's answer to a short sound (1 ms steps over 0.9 s): the record head takes the input
/// plus Intensity × the heads heard; the output is the input plus Echo volume × the heads
/// (`fx::run_echo` without the tape's filters, AC coupling and saturation).
fn echo_train(ps: &ParamSet) -> Vec<f32> {
    const N: usize = 900;
    let d: Vec<usize> = if ps.idx("type") == 1 {
        vec![ps.get("dtime").round().max(1.0) as usize]
    } else {
        let d1 = ps.get("delay1");
        [1.0f32, 1.90, 2.75].iter().zip(heads_on(ps)).filter(|(_, on)| *on).map(|(m, _)| (d1 * m).round().max(1.0) as usize).collect()
    };
    let (int, vol) = (ps.get("intensity"), ps.get("echo_vol"));
    let (mut rec, mut out) = (vec![0.0f32; N], vec![0.0f32; N]);
    for n in 0..N {
        let e: f32 = d.iter().filter(|&&dh| n >= dh).map(|&dh| rec[n - dh]).sum();
        let x = if n == 0 { 1.0 } else { 0.0 };
        rec[n] = (x + int * e).clamp(-10.0, 10.0);
        out[n] = x + vol * e;
    }
    out
}
fn echo_spikes(t: f32, ps: &ParamSet) -> f32 {
    thread_local! {
        static C: std::cell::RefCell<(Vec<u32>, Vec<f32>)> = const { std::cell::RefCell::new((Vec::new(), Vec::new())) };
    }
    let key: Vec<u32> = ["type", "delay1", "heads", "intensity", "echo_vol", "dtime"].iter().map(|k| ps.get(k).to_bits()).collect();
    let n = (t * 1000.0).round();
    C.with(|c| {
        let mut c = c.borrow_mut();
        if c.0 != key {
            *c = (key, echo_train(ps));
        }
        if n < 0.0 {
            0.0
        } else {
            c.1.get(n as usize).copied().unwrap_or(0.0)
        }
    })
}
static ECHO_PLOT: Plot = Plot {
    curves: &[Curve { name: "Echoes", f: echo_spikes }],
    x: (-0.02, 0.9),
    y: (-0.05, 1.5),
    log_x: false,
    x_name: "s after the sound",
    y_name: "",
    x_marks: &[(0.0, "0"), (0.2, "0.2"), (0.4, "0.4"), (0.6, "0.6"), (0.8, "0.8")],
    y_marks: &[(0.0, "0"), (1.0, "1")],
    apart: false,
    stack: false,
    h: 90.0,
};
