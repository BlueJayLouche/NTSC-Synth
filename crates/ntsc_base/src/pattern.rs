//! Built-in test patterns (RGB24).

/// 75% colour bars (7 bars over a −I / white / +Q / luma-ramp band; `smpte`
/// adds the SMPTE reverse-bar band between them) with a moving white box
/// along the bottom so motion/interlace can be checked.
/// `frame` is time in frames (fractional for field-accurate motion).
pub fn color_bars(w: usize, h: usize, frame: f64, smpte: bool) -> Vec<u8> {
    const B75: [[u8; 3]; 7] = [
        [191, 191, 191],
        [191, 191, 0],
        [0, 191, 191],
        [0, 191, 0],
        [191, 0, 191],
        [191, 0, 0],
        [0, 0, 191],
    ];
    let mut img = vec![0u8; w * h * 3];
    let top = if smpte { h * 2 / 3 } else { h * 3 / 4 };
    let mid = if smpte { top + h / 12 } else { top };
    for y in 0..h {
        for x in 0..w {
            let bar = x * 7 / w;
            let c: [u8; 3] = if y < top {
                B75[bar]
            } else if y < mid {
                // SMPTE reverse bars
                const REV: [[u8; 3]; 7] =
                    [[0, 0, 191], [19, 19, 19], [191, 0, 191], [19, 19, 19], [0, 191, 191], [19, 19, 19], [191, 191, 191]];
                REV[bar]
            } else {
                // bottom: luma ramp + -I / white / +Q style blocks
                let fx = x as f32 / w as f32;
                if fx < 0.18 {
                    [0, 33, 76]
                } else if fx < 0.36 {
                    [255, 255, 255]
                } else if fx < 0.54 {
                    [50, 0, 106]
                } else {
                    let v = ((fx - 0.54) / 0.46 * 255.0) as u8;
                    [v, v, v]
                }
            };
            let o = (y * w + x) * 3;
            img[o..o + 3].copy_from_slice(&c);
        }
    }
    // moving box
    let bw = w / 12;
    let bh = h / 10;
    let period = 4 * w as u64;
    let pos = ((frame * 6.0).max(0.0) as u64) % period;
    let bx = if pos < period / 2 { pos as usize / 2 } else { (period - pos) as usize / 2 }.min(w - bw);
    let by = h - bh - h / 40;
    for y in by..by + bh {
        for x in bx..bx + bw {
            let o = (y * w + x) * 3;
            img[o..o + 3].copy_from_slice(&[235, 235, 235]);
        }
    }
    img
}

/// Test patterns of the Source module, all rendered by `test_image`.
/// Each is a standard signal (or the picture of one) from broadcast or
/// servicing test generators; the moving ones are listed in `moving`.
pub const PATTERNS: &[&str] = &[
    "SMPTE colour bars (EG 1)",
    "EBU colour bars 100/0/75/0",
    "75 % bars over red",
    "Philips PM5544 circle (clock, moving bar)",
    "ColorChecker (24 patches)",
    "Keyed rainbow (servicing generator)",
    "Modulated 5-step staircase",
    "Red field 75 %",
    "Purity fields: red, green, blue, white (cycling)",
    "PLUGE",
    "5-step grey scale",
    "Multiburst",
    "Line sweep 0–6 MHz",
    "Pulse & bar (2T)",
    "Window",
    "Convergence (crosshatch + dots)",
    "Zone plate",
    "Moving zone plate",
    "APL bounce (10 % / 90 %)",
    "AV sync (flash + beep each second)",
    "Black burst",
    "Flat field 50 %",
];

/// Index of the AV sync pattern (the Source module beeps with its flash).
pub const AV_SYNC: usize = 19;

/// Patterns that change with time (rendered every field).
pub fn moving(kind: usize) -> bool {
    matches!(kind, 3 | 8 | 17 | 18 | AV_SYNC)
}

/// Frames per second of the 525 / 625 clock (the moving patterns' time base).
fn fps(s525: bool) -> f64 {
    if s525 { 30000.0 / 1001.0 } else { 25.0 }
}

/// AV sync: is frame `t` (frames) the flash frame (the first of each second)?
pub fn av_flash(t: f64, s525: bool) -> bool {
    let f = fps(s525);
    let fr = t.max(0.0).floor();
    // frame number within the second (whole frames of the 29.97 / 25 clock)
    let k = fr - (fr / f).floor() * f;
    k < 1.0
}

/// R'G'B' (0…1, white = 1) of luma Y' and colour difference U, V (BT.601
/// scaling: U = 0.492 (B' − Y'), V = 0.877 (R' − Y')). Chroma can take the
/// result outside 0…1, as the real signals do.
fn yuv(y: f32, u: f32, v: f32) -> [f32; 3] {
    [y + 1.140 * v, y - 0.395 * u - 0.581 * v, y + 2.032 * u]
}

/// R'G'B' of Y' and a chroma vector of amplitude `a` at angle `deg`
/// (0° = +U = B − Y, 90° = +V = R − Y; the NTSC / PAL burst sits at 180°).
fn chroma(y: f32, a: f32, deg: f32) -> [f32; 3] {
    let r = deg.to_radians();
    yuv(y, a * r.cos(), a * r.sin())
}

/// Seven-segment digit `d` in the box (x0, y0, w, h) (fractions of the
/// picture) at (fx, fy): is the point on a lit segment?
fn seg7(d: u32, fx: f32, fy: f32, x0: f32, y0: f32, w: f32, h: f32) -> bool {
    // segments a b c d e f g
    const SEG: [u8; 10] = [0x3f, 0x06, 0x5b, 0x4f, 0x66, 0x6d, 0x7d, 0x07, 0x7f, 0x6f];
    let (u, v) = ((fx - x0) / w, (fy - y0) / h);
    if !(0.0..1.0).contains(&u) || !(0.0..1.0).contains(&v) {
        return false;
    }
    let m = SEG[(d % 10) as usize];
    let t = 0.16; // stroke width (of the box width)
    let tv = t * w / h; // the same stroke in box heights
    let hor = |vc: f32| (v - vc).abs() < tv * 0.5 && u > t * 0.5 && u < 1.0 - t * 0.5;
    let ver = |uc: f32, v0: f32, v1: f32| (u - uc).abs() < t * 0.5 && v > v0 && v < v1;
    (m & 1 != 0 && hor(tv * 0.5))
        || (m & 2 != 0 && ver(1.0 - t * 0.5, 0.0, 0.5))
        || (m & 4 != 0 && ver(1.0 - t * 0.5, 0.5, 1.0))
        || (m & 8 != 0 && hor(1.0 - tv * 0.5))
        || (m & 16 != 0 && ver(t * 0.5, 0.5, 1.0))
        || (m & 32 != 0 && ver(t * 0.5, 0.0, 0.5))
        || (m & 64 != 0 && hor(0.5))
}

/// ColorChecker Classic, 24 patches (sRGB, 8-bit; BabelColor averages).
const CHECKER: [[u8; 3]; 24] = [
    [115, 82, 68], [194, 150, 130], [98, 122, 157], [87, 108, 67], [133, 128, 177], [103, 189, 170],
    [214, 126, 44], [80, 91, 166], [193, 90, 99], [94, 60, 108], [157, 188, 64], [224, 163, 46],
    [56, 61, 150], [70, 148, 73], [175, 54, 60], [231, 199, 31], [187, 86, 149], [8, 133, 161],
    [243, 243, 242], [200, 200, 200], [160, 160, 160], [122, 122, 121], [85, 85, 85], [52, 52, 52],
];

/// Test pattern `kind` (see `PATTERNS`) at time `t` (frames, fractional
/// for fields) as a picture (gamma-encoded R'G'B', 0…1; PLUGE, the SMPTE
/// −I / +Q blocks and the modulated signals go outside it as the real
/// signals do). Pixel clock 13.5 MHz (Rec.601): a frequency f is
/// f / 13.5 MHz cycles per pixel. `s525`: 525-line timing (multiburst
/// frequencies, 2T = 250 ns; 625: 200 ns).
pub fn test_image(kind: usize, w: usize, h: usize, s525: bool, t: f64) -> crate::stage::FieldImage {
    let mut img = crate::stage::FieldImage::black(w, h);
    render_rows(kind, &mut img, s525, t, &|_| true);
    img
}

/// Bring `img` (a picture of pattern `kind` at another time, same size) to
/// time `t` in place: no new image (a fresh 4 MB buffer every frame costs
/// page faults), and only the rows that change where that is known —
/// PM5544's clock and moving bar sit in the bottom band of the circle. The
/// result equals `test_image` at `t` (every redrawn pixel is written).
/// Returns false (nothing done) if `img` is not such a picture.
pub fn update_image(kind: usize, img: &mut crate::stage::FieldImage, s525: bool, t: f64) -> bool {
    if img.w == 0 || img.rgb.len() != img.w * img.h * 3 || img.pic != [0, 0, img.w, img.h] {
        return false;
    }
    let hf = img.h as f32;
    if kind == 3 {
        // pm5544's band test (`row` >= 10.5, same arithmetic); castellation
        // rows (gy > 13.5) are static but cheap, so they are simply included
        render_rows(kind, img, s525, t, &|y| (y as f32 / hf) * 14.0 - 1.0 >= 10.5);
    } else {
        render_rows(kind, img, s525, t, &|_| true);
    }
    true
}

/// Draw the rows `y` of `img` for which `rows(y)` holds (the others are
/// left as they are).
fn render_rows(kind: usize, img: &mut crate::stage::FieldImage, s525: bool, t: f64, rows: &(dyn Fn(usize) -> bool + Sync)) {
    use std::f32::consts::PI;
    let (w, h) = (img.w, img.h);
    let (wf, hf) = (w as f32, h as f32);
    const PX_MHZ: f32 = 13.5;
    let secs = (t / fps(s525)) as f32;
    // 8 bars: white, yellow, cyan, green, magenta, red, blue, black
    const BARS: [[f32; 3]; 8] = [[1., 1., 1.], [1., 1., 0.], [0., 1., 1.], [0., 1., 0.], [1., 0., 1.], [1., 0., 0.], [0., 0., 1.], [0., 0., 0.]];
    let bar = |k: usize, a: f32| [BARS[k][0] * a, BARS[k][1] * a, BARS[k][2] * a];
    // picture aspect: a square is (h · 4/3 / w) as wide in pixels as tall in rows
    let px_aspect = hf * 4.0 / 3.0 / wf;
    let had = if s525 { 0.250 } else { 0.200 } * PX_MHZ; // 2T half-amplitude duration, pixels
    // PM5544 / PM5644 state for this picture: clock and moving-bar position
    let clock = secs.max(0.0) as u32;
    let digits = [clock / 36000 % 10, clock / 3600 % 10, clock / 600 % 6, clock / 60 % 10, clock / 10 % 6, clock % 10];
    let mbar = (secs * 0.5).fract(); // moving bar: once across in 2 s
    let flash = kind == AV_SYNC && av_flash(t, s525);
    // rows in parallel (every pixel depends only on its position and t)
    use rayon::prelude::*;
    img.rgb.par_chunks_mut(w * 3).enumerate().filter(|(y, _)| rows(*y)).for_each(|(y, row)| {
        for x in 0..w {
            let (fx, fy) = (x as f32 / wf, y as f32 / hf);
            let c: [f32; 3] = match kind {
                0 => {
                    // SMPTE EG 1-1990: 75 % bars (2/3), reverse blue bars
                    // (1/12), then −I, 100 % white, +Q, black (5/4 bar
                    // each) and PLUGE (−4 / 0 / +4 %) in the 6th bar
                    let b = (x * 7 / w).min(6);
                    if fy < 2.0 / 3.0 {
                        bar(b, 0.75)
                    } else if fy < 0.75 {
                        [[0., 0., 0.75], [0.; 3], [0.75, 0., 0.75], [0.; 3], [0., 0.75, 0.75], [0.; 3], [0.75; 3]][b]
                    } else {
                        let u = fx * 7.0; // in bar widths
                        if u < 1.25 {
                            // −I: 20 % chroma at 303° (I axis +123°, Q +33° re +U)
                            chroma(0.0, 0.2, 303.0)
                        } else if u < 2.5 {
                            [1.0; 3]
                        } else if u < 3.75 {
                            chroma(0.0, 0.2, 33.0)
                        } else if (5.0..6.0).contains(&u) {
                            [[-0.04; 3], [0.0; 3], [0.04; 3]][(((u - 5.0) * 3.0) as usize).min(2)]
                        } else {
                            [0.0; 3]
                        }
                    }
                }
                1 => {
                    let k = (x * 8 / w).min(7);
                    bar(k, if k == 0 { 1.0 } else { 0.75 })
                }
                2 => {
                    // Tektronix: 75 % bars, the lower quarter a 75 % red field
                    if fy < 0.75 { bar((x * 8 / w).min(7), 0.75) } else { [0.75, 0.0, 0.0] }
                }
                3 => pm5544(fx, fy, wf, hf, px_aspect, &digits, mbar),
                4 => {
                    // 6 × 4 patches on a black surround
                    let (gx, gy) = (0.06, 0.08);
                    let (cw, ch) = ((1.0 - 2.0 * gx) / 6.0, (1.0 - 2.0 * gy) / 4.0);
                    let (u, v) = ((fx - gx) / cw, (fy - gy) / ch);
                    if u < 0.0 || v < 0.0 || u >= 6.0 || v >= 4.0 || u.fract() < 0.08 || u.fract() > 0.92 || v.fract() < 0.08 || v.fract() > 0.92 {
                        [0.0; 3]
                    } else {
                        let p = CHECKER[v as usize * 6 + u as usize];
                        [p[0] as f32 / 255.0, p[1] as f32 / 255.0, p[2] as f32 / 255.0]
                    }
                }
                5 => {
                    // keyed rainbow: a subcarrier one line frequency off
                    // (hue turns 360° per line), keyed into 12 pulses of
                    // which 10 show: each bar 30° further from the burst
                    // (bar 3 = R − Y, 6 = B − Y, 9 = −(R − Y)). The
                    // generators' level was set by ear to the set; here 40 %
                    // chroma on a 15 % pedestal so every hue shows
                    let k = (fx * 12.0) as usize;
                    let inner = (fx * 12.0).fract();
                    if (1..=10).contains(&k) && (0.15..0.85).contains(&inner) {
                        chroma(0.15, 0.4, 180.0 - 30.0 * k as f32)
                    } else {
                        [0.0; 3]
                    }
                }
                6 => {
                    // 6 levels 0…100 % with 20 % chroma at burst phase
                    let k = ((fx * 6.0) as usize).min(5);
                    chroma(k as f32 * 0.2, 0.2, 180.0)
                }
                7 => [0.75, 0.0, 0.0],
                8 => [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0], [1.0, 1.0, 1.0]][((secs / 2.0).max(0.0) as usize) % 4],
                9 => {
                    // PLUGE: −4 %, 0, +4 % bars on black, with a white patch
                    let v = if (0.30..0.36).contains(&fx) {
                        -0.04
                    } else if (0.42..0.48).contains(&fx) {
                        0.04
                    } else if (0.62..0.78).contains(&fx) && (0.62..0.85).contains(&fy) {
                        1.0
                    } else {
                        0.0
                    };
                    [v; 3]
                }
                10 => [((x * 6 / w) as f32 * 0.2).min(1.0); 3],
                11 => {
                    // white flag, black flag, then six packets around 50 %
                    let mhz: [f32; 6] = if s525 { [0.5, 1.0, 2.0, 3.0, 3.58, 4.2] } else { [0.5, 1.0, 2.0, 4.0, 4.8, 5.8] };
                    let v = if fx < 0.06 {
                        1.0
                    } else if fx < 0.12 {
                        0.0
                    } else {
                        let k = (((fx - 0.12) / 0.88) * 6.0).floor().min(5.0) as usize;
                        let x0 = (0.12 + k as f32 * 0.88 / 6.0) * wf;
                        let inner = (fx - 0.12) / 0.88 * 6.0 - k as f32;
                        if (0.06..0.94).contains(&inner) { 0.5 + 0.3 * (2.0 * PI * mhz[k] / PX_MHZ * (x as f32 - x0)).sin() } else { 0.5 }
                    };
                    [v; 3]
                }
                12 => {
                    // linear chirp 0 → 6 MHz across the picture
                    let ph = 0.5 * (6.0 / PX_MHZ) * (x as f32) * (x as f32) / wf;
                    [0.5 + 0.4 * (2.0 * PI * ph).sin(); 3]
                }
                13 => {
                    // 2T sin² pulse, then a white bar with 2T edges (middle third of the height)
                    if !(0.33..0.67).contains(&fy) {
                        [0.0; 3]
                    } else {
                        let xf = x as f32;
                        let (xp, b0, b1) = (0.2 * wf, 0.35 * wf, 0.75 * wf);
                        let p = if (xf - xp).abs() < had { (PI * 0.5 * (xf - xp) / had).cos().powi(2) } else { 0.0 };
                        let edge = |t: f32| if t <= 0.0 { 0.0 } else if t >= had { 1.0 } else { (PI * 0.5 * t / had).sin().powi(2) };
                        let bar = edge(xf - b0) * (1.0 - edge(xf - b1));
                        [(p + bar).min(1.0); 3]
                    }
                }
                14 => [if (0.25..0.75).contains(&fx) && (0.25..0.75).contains(&fy) { 1.0 } else { 0.0 }; 3],
                15 => {
                    // 16 × 12 crosshatch (vertical lines 2 px, horizontal 2
                    // rows: both fields) with a dot in every cell
                    let (cw, ch) = (wf / 16.0, hf / 12.0);
                    let (px, py) = ((x as f32 + 0.5) % cw, (y as f32 + 0.5) % ch);
                    let line = px < 1.0 || px > cw - 1.0 || py < 1.0 || py > ch - 1.0;
                    let dot = (px - cw * 0.5).abs() < 1.5 && (py - ch * 0.5).abs() < 1.5;
                    [if line || dot { 1.0 } else { 0.0 }; 3]
                }
                16 | 17 => {
                    // zone plate: frequency rising with the distance from the
                    // centre, 6 MHz at the side edges and ½ cycle per row at
                    // the top and bottom (the phase is ∫ f: quadratic); the
                    // moving one adds a time term (rings flow outwards, 1/8
                    // cycle per field: temporal aliasing, interlace)
                    let (dx, dy) = (x as f32 - wf * 0.5, y as f32 - hf * 0.5);
                    let mut ph = (6.0 / PX_MHZ) * dx * dx / wf + 0.5 * dy * dy / hf;
                    if kind == 17 {
                        ph -= (t * 0.25).fract() as f32;
                    }
                    [0.5 + 0.5 * (2.0 * PI * ph).cos(); 3]
                }
                18 => [if (secs.max(0.0) as u32) % 2 == 0 { 0.1 } else { 0.9 }; 3],
                19 => {
                    // AV sync: a white flash on the first frame of each
                    // second (the Source beeps with it), a yellow marker
                    // stepping across one box per frame towards it
                    let n = fps(s525).round() as usize;
                    let fr = (t.max(0.0).floor() as usize) % n;
                    let box_w = 0.9 / n as f32;
                    let (u, v) = ((fx - 0.05) / box_w, fy);
                    if flash && (0.3..0.7).contains(&fx) && (0.25..0.65).contains(&fy) {
                        [1.0; 3]
                    } else if (0.78..0.86).contains(&v) && u >= 0.0 && (u as usize) < n && u.fract() > 0.12 && u.fract() < 0.88 {
                        if u as usize == fr { [0.9, 0.9, 0.0] } else { [0.25; 3] }
                    } else if (0.70..0.76).contains(&fy) && (fx - 0.05 - box_w * 0.5).abs() < box_w * 0.4 {
                        [0.75, 0.0, 0.0] // mark above box 0: the flash frame
                    } else {
                        [0.0; 3]
                    }
                }
                20 => [0.0; 3],
                _ => [0.5; 3],
            };
            row[x * 3..x * 3 + 3].copy_from_slice(&c);
        }
    });
}

/// Philips PM5544 circle pattern (PM5644 clock in the lower box, a PT8633
/// moving bar under it): grey background with a white 19 × 14 grid and
/// black / white castellations at the edges; ±(R − Y) blocks and a
/// line-alternating R − Y column left of the circle, ±(B − Y) blocks right;
/// inside the circle, top to bottom: square wave, black ID box, 75 %
/// colour bars, white / black step with a needle pulse, centre cross,
/// definition gratings (0.8 – 4.8 MHz), 6-step grey scale, red on yellow
/// colour step, the clock box.
fn pm5544(fx: f32, fy: f32, wf: f32, hf: f32, px_aspect: f32, digits: &[u32; 6], mbar: f32) -> [f32; 3] {
    use std::f32::consts::PI;
    let (cols, rows) = (19.0f32, 14.0f32);
    let (gx, gy) = (fx * cols, fy * rows); // grid units
    let bg = 0.35f32;
    // castellations: outer half cell, alternating per cell
    if gy < 0.5 || gy > rows - 0.5 {
        return [if (gx as i32) % 2 == 0 { 1.0 } else { 0.0 }; 3];
    }
    if gx < 0.5 || gx > cols - 0.5 {
        return [if (gy as i32) % 2 == 0 { 1.0 } else { 0.0 }; 3];
    }
    // circle: radius 6 rows around the centre (in picture heights)
    let (dx, dy) = ((fx - 0.5) * wf * px_aspect / hf, fy - 0.5);
    let r = 6.0 / rows;
    let inside = dx * dx + dy * dy < r * r;
    let lw_x = 1.5 / wf * cols; // grid line half width in grid units (≈1.5 px)
    let lw_y = 1.2 / hf * rows; // (≈1.2 rows: both fields carry it)
    if !inside {
        // colour-difference blocks beside the circle
        let side = |c: f32| (c - gx).abs() < 0.9;
        if (5.0..7.0).contains(&gy) || (7.0..9.0).contains(&gy) {
            let upper = gy < 7.0;
            if side(1.5) {
                return yuv(bg, 0.0, if upper { 0.25 } else { -0.25 });
            }
            if side(cols - 1.5) {
                return yuv(bg, if upper { 0.25 } else { -0.25 }, 0.0);
            }
            if (gx - 3.0).abs() < 0.4 {
                // R − Y alternating line by line (PAL V-switch check)
                let line = (fy * hf) as i32;
                return yuv(bg, 0.0, if line % 2 == 0 { 0.25 } else { -0.25 });
            }
        }
        let on = (gx - gx.round()).abs() < lw_x || (gy - gy.round()).abs() < lw_y;
        return [if on { 1.0 } else { bg }; 3];
    }
    // inside: bands by grid row (the circle spans rows 1…13)
    let row = gy - 1.0; // 0…12 across the circle
    let cu = (fx - 0.5) * wf * px_aspect / hf / r; // −1…1 across the circle (at its widest)
    let x_px = fx * wf;
    match row {
        v if v < 1.0 => [if ((cu + 1.0) * 6.0) as i32 % 2 == 0 { 0.75 } else { 0.0 }; 3],
        v if v < 2.0 => [0.0; 3],
        v if v < 4.5 => {
            const B: [[f32; 3]; 6] = [[0.75, 0.75, 0.0], [0.0, 0.75, 0.75], [0.0, 0.75, 0.0], [0.75, 0.0, 0.75], [0.75, 0.0, 0.0], [0.0, 0.0, 0.75]];
            B[(((cu + 1.0) * 3.0) as usize).min(5)]
        }
        v if v < 5.5 => {
            // white / black step, a needle pulse in the black
            if cu < 0.0 {
                [1.0; 3]
            } else if (cu - 0.5).abs() < px_aspect / hf / r {
                [1.0; 3]
            } else {
                [0.0; 3]
            }
        }
        v if v < 6.5 => {
            // centre: background grid continues, the cross is white
            let cross = (fx - 0.5).abs() < 1.0 / wf || (fy - 0.5).abs() < 1.0 / hf;
            let on = cross || (gx - gx.round()).abs() < lw_x;
            [if on { 1.0 } else { bg }; 3]
        }
        v if v < 8.5 => {
            // definition gratings: 5 packets, 0.8 … 4.8 MHz
            let k = (((cu + 1.0) * 2.5) as usize).min(4);
            let f = 0.8 + k as f32;
            [0.5 + 0.4 * (2.0 * PI * f / 13.5 * x_px).sin(); 3]
        }
        v if v < 9.5 => [(((cu + 1.0) * 3.0) as usize).min(5) as f32 * 0.2; 3],
        v if v < 10.5 => {
            if cu.abs() < 0.3 { [0.75, 0.0, 0.0] } else { [0.75, 0.75, 0.0] }
        }
        _ => {
            // PM5644 clock (HH:MM:SS of the source's time) and the moving bar
            let (bx0, bw) = (0.5 - 0.11, 0.22);
            let dw = bw / 8.0;
            let (y0, dh) = (11.55 / rows, 0.8 / rows);
            let mut lit = false;
            for (i, d) in digits.iter().enumerate() {
                let slot = i + i / 2; // gaps between HH MM SS
                lit |= seg7(*d, fx, fy, bx0 + slot as f32 * dw, y0, dw * 0.8, dh);
            }
            let bar = (12.45..12.65).contains(&gy) && (cu - (mbar * 0.6 - 0.3)).abs() < 0.03;
            [if lit || bar { 1.0 } else { 0.0 }; 3]
        }
    }
}

#[cfg(test)]
mod update_tests {
    #[test]
    fn pm5544_update_equals_full_render() {
        for (s525, w, h) in [(true, 720, 480), (false, 720, 576)] {
            let mut img = super::test_image(3, w, h, s525, 0.0);
            for t in [1.0, 37.5, 900.25, 3600.0 * 30.0 + 7.0] {
                assert!(super::update_image(3, &mut img, s525, t));
                let full = super::test_image(3, w, h, s525, t);
                assert!(img.rgb.iter().zip(&full.rgb).all(|(a, b)| a.to_bits() == b.to_bits()), "t {t}");
            }
        }
        // the other moving patterns: redrawn whole, in place
        for k in [8usize, 17, 18, 19] {
            let mut img = super::test_image(k, 72, 48, true, 0.0);
            assert!(super::update_image(k, &mut img, true, 31.0));
            let full = super::test_image(k, 72, 48, true, 31.0);
            assert!(img.rgb.iter().zip(&full.rgb).all(|(a, b)| a.to_bits() == b.to_bits()), "kind {k}");
        }
    }
}
