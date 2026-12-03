//! The picture on the screen: the decoded frame drawn as a texture
//! (bilinear, scaled into the rectangle the caller fits to the aspect),
//! and the Display tab's settings (interlace display, capture rate, field
//! presentation).

use eframe::egui::{self, Color32, ColorImage, Pos2, Rect, TextureHandle, TextureOptions};
use ntsc_core::stage::{Param, ParamSet};

/// Display tab settings.
pub fn display_params() -> ParamSet {
    ParamSet::new(vec![
        // (0: both fields of a frame together — the picture changes once a
        // frame; 2, the default: every field woven with the one before, the
        // picture changes every field as on a CRT)
        Param::choice("deint", "Interlace display", &["Weave (frame pairs)", "Bob (field by field)", "Weave (every field)"], 2),
        // the capture card: the only place the picture rate is converted
        // for display and recording (the patch keeps its own rates)
        Param::choice("cap_rate", "Capture rate", crate::pipeline::CAPTURE_RATES, 0),
        Param::choice("cap_mode", "Capture rate conversion", &["Drop / repeat frames", "Frame blend"], 0),
        // (v0.8.97, `present::PresMode` by index) how the pictures meet the
        // monitor's refresh: 0 Auto = beam scan when the refresh is not an
        // integer multiple of the field rate, whole fields when it is.
        // (v0.8.138, owner: "Field representation should be Whole Fields by
        // default": 1, before 0 Auto)
        Param::choice("scan_pres", "Field presentation", &["Auto", "Whole fields", "Beam scan"], 1),
    ])
}

/// Hover text of a Display tab setting.
pub fn display_hover(key: &str) -> Option<&'static str> {
    Some(match key {
        "deint" => "How the two fields of a frame are shown: woven in pairs (the picture changes once a frame), bob (each field alone, its lines doubled) or woven every field (as a CRT: the picture changes every field).",
        "cap_rate" => "The capture card's picture rate, for display and recording (the patch keeps its own rates).",
        "cap_mode" => "How the capture card converts to its rate: drop / repeat whole pictures, or blend the two either side.",
        "scan_pres" => "How the fields meet the monitor's refresh.\n\
            Whole fields: a new picture every few refreshes — exact on a monitor at a multiple of the field rate (60 / 120 / 240 Hz; 50 / 100 Hz for PAL), uneven elsewhere (165 Hz: 3,3,3,2 refreshes — fast motion such as a rolling picture judders).\n\
            Beam scan: on every refresh the screen as the beam has drawn it up to that moment — each line goes in at its own time, as on a CRT (a texture upload per refresh: the changed rows).\n\
            Auto: beam scan when the monitor is not at a multiple of the field rate, whole fields when it is. Frame pairs and the capture card's pictures have no line times: always whole.",
        _ => return None,
    })
}

/// One screen (the main video, or a TV in its own window).
pub struct Screen {
    id: u64,
    tex: Option<TextureHandle>,
    /// (v0.8.159) the last whole picture handed to the texture, its buffer reused for the next
    /// one (egui drops its own reference once the frame is painted)
    img: Option<std::sync::Arc<ColorImage>>,
}

/// (v0.8.159) `rgba` into `px` (as many pixels), each texel exactly what
/// `ColorImage::from_rgba_unmultiplied` makes of it: the bytes copied as they are (an opaque
/// pixel, alpha 255, is its own premultiplied colour: `Color32::from_rgba_unmultiplied(r, g, b,
/// 255)` is `from_rgb(r, g, b)`), and only when some pixel is not opaque the whole picture
/// premultiplied again as egui does (the decoders write alpha 255: the copy is the rule).
fn fill_px(px: &mut [Color32], rgba: &[u8]) {
    let mut all = 255u8;
    for (d, s) in px.iter_mut().zip(rgba.chunks_exact(4)) {
        *d = Color32::from_rgba_premultiplied(s[0], s[1], s[2], s[3]);
        all &= s[3];
    }
    if all != 255 {
        for (d, s) in px.iter_mut().zip(rgba.chunks_exact(4)) {
            *d = Color32::from_rgba_unmultiplied(s[0], s[1], s[2], s[3]);
        }
    }
}

impl Screen {
    pub fn new() -> Self {
        static NEXT: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(1);
        Screen { id: NEXT.fetch_add(1, std::sync::atomic::Ordering::Relaxed), tex: None, img: None }
    }

    /// Show a new decoded frame (RGBA, `w`×`h`).
    pub fn upload(&mut self, ctx: &egui::Context, rgba: &[u8], w: usize, h: usize) {
        // (v0.8.123) never a picture whose size does not match (epaint asserts: the whole app
        // went down)
        if rgba.len() != w * h * 4 {
            return;
        }
        // (v0.8.159) the picture's buffer reused (until v0.8.158 a new 1.4 MB one per field,
        // fresh pages each time) when egui no longer holds the last one and the size is the
        // same; else a new one, as before. The texels are the same either way (`fill_px`).
        let img = match self.img.as_mut().and_then(std::sync::Arc::get_mut) {
            Some(ci) if ci.size == [w, h] => {
                fill_px(&mut ci.pixels, rgba);
                self.img.clone().unwrap()
            }
            _ => {
                let mut ci = ColorImage::new([w, h], vec![Color32::TRANSPARENT; w * h]);
                fill_px(&mut ci.pixels, rgba);
                let a = std::sync::Arc::new(ci);
                self.img = Some(a.clone());
                a
            }
        };
        match &mut self.tex {
            // (v0.8.159) the same size: the whole picture written into the texture there is
            // (egui-wgpu writes a delta with a position into the existing texture and keeps its
            // bind group while the options are the same; a whole `set` made a new GPU texture,
            // view and bind group every field). Same texels, format and sampler: the same
            // picture, in the same frame.
            Some(t) if t.size() == [w, h] => t.set_partial([0, 0], img, TextureOptions::LINEAR),
            // another size (NTSC ↔ PAL, a new scale): a new texture, as before
            Some(t) => t.set(img, TextureOptions::LINEAR),
            None => self.tex = Some(ctx.load_texture(format!("video{}", self.id), img, TextureOptions::LINEAR)),
        }
    }

    /// Beam scan: rows `runs` ([start, end)) of the screen `rgba` (w×h)
    /// changed; only those go to the texture (a whole upload when it does
    /// not exist yet or has another size).
    pub fn upload_rows(&mut self, ctx: &egui::Context, rgba: &[u8], w: usize, h: usize, runs: &[(usize, usize)]) {
        match &mut self.tex {
            Some(t) if t.size() == [w, h] && rgba.len() == w * h * 4 => {
                for &(a, b) in runs {
                    let (a, b) = (a.min(h), b.min(h));
                    if a < b {
                        t.set_partial([0, a], ColorImage::from_rgba_unmultiplied([w, b - a], &rgba[a * w * 4..b * w * 4]), TextureOptions::LINEAR);
                    }
                }
            }
            _ => self.upload(ctx, rgba, w, h),
        }
    }

    /// Paint into `rect` (already aspect-fitted by the caller).
    pub fn paint(&self, ui: &mut egui::Ui, rect: Rect) {
        if let Some(t) = &self.tex {
            ui.painter().image(t.id(), rect, Rect::from_min_max(Pos2::ZERO, Pos2::new(1.0, 1.0)), Color32::WHITE);
        }
    }
}
