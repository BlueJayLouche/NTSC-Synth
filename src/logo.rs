//! (v0.8.148) The program's logo, from the owner's logo package (assets/logo, its README there):
//! the lockup — the logo with its lettering — at the left of the top bar, drawn from its vector
//! file at the screen's own pixel size; the windows' icons (the app icon), in every window.

use eframe::egui::{self, Color32, Pos2, Rect, Sense, Vec2};
use std::sync::{Arc, OnceLock};

/// The lockup ("NTSC Synth" in the logo's lettering), vector: outlined paths, no font needed.
const LOCKUP_SVG: &[u8] = include_bytes!("../assets/logo/NTSC_Synth_lockup_transparent.svg");
/// The app icon at 256 px: the windows' icon where the system takes one picture (on Windows the
/// .exe's icon resource, every size of it, takes its place: `win_icons`).
const ICON_PNG: &[u8] = include_bytes!("../assets/logo/NTSC_Synth_icon_256.png");

/// The lockup's width over its height (its vector file's view box, 4025.05 × 648.32).
const LOCKUP_ASPECT: f32 = 4025.05 / 648.32;
/// Where the middle of the lockup's capitals is in its box, from the top (its N spans 8.05 …
/// 508.05 of the box's 648.32): the capitals are centred on the row, as the words beside them.
const CAP_MID: f32 = 258.05 / 648.32;

/// The top bar's lockup: a texture drawn from the vector file at the pixel size it shows at, again
/// when the screen's scale changes (a window moved to a monitor of another scale).
#[derive(Default)]
pub struct Lockup {
    tex: Option<(egui::TextureHandle, [usize; 2])>,
}

impl Lockup {
    /// The lockup in `ui`'s row: its box `h` points tall, the descender of its "y" included (the
    /// top bar's: (v0.8.151) 20 points at the default window size, scaled with the window; 20 in
    /// v0.8.148, 24 in v0.8.150 — the package's smallest lockup is "120 px wide, where 'Synth' is
    /// about 12 px tall"), its capitals' middle on the row's middle, its pixels on the screen's
    /// (no resampling: as sharp as the vector file at that size; drawn again when the size
    /// changes).
    pub fn ui(&mut self, ui: &mut egui::Ui, h: f32) -> egui::Response {
        let ppp = ui.ctx().pixels_per_point();
        let px = [(h * LOCKUP_ASPECT * ppp).round() as usize, (h * ppp).round() as usize];
        if self.tex.as_ref().map(|t| t.1) != Some(px) {
            self.tex = rasterize(px).map(|img| (ui.ctx().load_texture("ntsc_synth_lockup", img, egui::TextureOptions::LINEAR), px));
        }
        let size = Vec2::new(px[0] as f32, px[1] as f32) / ppp;
        // (the capitals sit above the box's middle, the "y" below them: placed by its capitals,
        // the box needs as much room again above its top as its middle is below theirs — so
        // the "y" stays clear of the bar's edge)
        let drop = (0.5 - CAP_MID) * size.y;
        let (rect, resp) = ui.allocate_exact_size(Vec2::new(size.x, size.y + 2.0 * drop), Sense::hover());
        if let Some((tex, _)) = &self.tex {
            let top = rect.center().y - CAP_MID * size.y;
            let min = Pos2::new((rect.min.x * ppp).round() / ppp, (top * ppp).round() / ppp);
            ui.painter().image(tex.id(), Rect::from_min_size(min, size), Rect::from_min_max(Pos2::ZERO, Pos2::new(1.0, 1.0)), Color32::WHITE);
        }
        resp
    }
}

/// The lockup's vector file drawn `px` pixels wide and tall (resvg; its edges anti-aliased).
fn rasterize(px: [usize; 2]) -> Option<egui::ColorImage> {
    let tree = resvg::usvg::Tree::from_data(LOCKUP_SVG, &resvg::usvg::Options::default()).ok()?;
    let mut pix = resvg::tiny_skia::Pixmap::new(px[0] as u32, px[1] as u32)?;
    let s = tree.size();
    resvg::render(&tree, resvg::tiny_skia::Transform::from_scale(px[0] as f32 / s.width(), px[1] as f32 / s.height()), &mut pix.as_mut());
    // (tiny-skia's pixels are premultiplied, as egui's textures)
    Some(egui::ColorImage::from_rgba_premultiplied(px, pix.data()))
}

/// The app icon as eframe takes it, for every window (`ViewportBuilder::with_icon`): in place of
/// egui's own icon.
pub fn icon() -> Arc<egui::IconData> {
    static ICON: OnceLock<Arc<egui::IconData>> = OnceLock::new();
    ICON.get_or_init(|| Arc::new(eframe::icon_data::from_png_bytes(ICON_PNG).unwrap_or_default())).clone()
}

/// (Windows) Each of the program's windows (winit's, on this thread: the main one, the TV
/// windows, the video window …) gets the .exe's icon at its own DPI's sizes: the title bar's small
/// icon and the taskbar's and Alt+Tab's big one, each the package's picture of that size (16, 20,
/// 24, 32, 40, 48 …), not one picture scaled — eframe's icon, scaled from 256 px, before it.
/// Called every frame: a new window gets them at once, one moved to a monitor of another scale
/// gets that scale's sizes; a window that has them is left alone (a few calls per window).
#[cfg(windows)]
pub fn win_icons() {
    use std::collections::HashMap;
    use std::sync::Mutex;
    use windows_sys::core::BOOL;
    use windows_sys::Win32::Foundation::{HWND, LPARAM};
    use windows_sys::Win32::System::LibraryLoader::GetModuleHandleW;
    use windows_sys::Win32::System::Threading::GetCurrentThreadId;
    use windows_sys::Win32::UI::HiDpi::{GetDpiForWindow, GetSystemMetricsForDpi};
    use windows_sys::Win32::UI::WindowsAndMessaging::{
        EnumThreadWindows, GetClassNameW, LoadImageW, SendMessageW, ICON_BIG, ICON_SMALL, IMAGE_ICON, LR_DEFAULTCOLOR, SM_CXICON, SM_CXSMICON, WM_GETICON, WM_SETICON,
    };

    /// The icons loaded so far, by size in pixels (kept for the program's life: windows use them).
    static ICONS: Mutex<Option<HashMap<i32, isize>>> = Mutex::new(None);

    /// The .exe's icon 1 at `size` pixels (Windows picks the .ico's picture of that size); 0 if
    /// there is none (a build without the resource).
    fn load(size: i32) -> isize {
        let mut icons = ICONS.lock().unwrap_or_else(|e| e.into_inner());
        *icons.get_or_insert_with(HashMap::new).entry(size).or_insert_with(|| {
            // SAFETY: plain Win32 calls; the resource id is MAKEINTRESOURCE(1)
            unsafe { LoadImageW(GetModuleHandleW(std::ptr::null()), 1 as windows_sys::core::PCWSTR, IMAGE_ICON, size, size, LR_DEFAULTCOLOR) as isize }
        })
    }

    unsafe extern "system" fn each(hwnd: HWND, _: LPARAM) -> BOOL {
        // only winit's windows (not the IME's or a dialog's)
        let mut name = [0u16; 32];
        // SAFETY: the buffer's length is passed
        let n = unsafe { GetClassNameW(hwnd, name.as_mut_ptr(), name.len() as i32) };
        if String::from_utf16_lossy(&name[..n.max(0) as usize]) != "Window Class" {
            return 1;
        }
        // SAFETY: plain Win32 calls on a window of this thread
        unsafe {
            let dpi = GetDpiForWindow(hwnd);
            let (small, big) = (load(GetSystemMetricsForDpi(SM_CXSMICON, dpi)), load(GetSystemMetricsForDpi(SM_CXICON, dpi)));
            if small == 0 || big == 0 {
                return 1;
            }
            if SendMessageW(hwnd, WM_GETICON, ICON_SMALL as usize, 0) != small {
                SendMessageW(hwnd, WM_SETICON, ICON_BIG as usize, big);
                SendMessageW(hwnd, WM_SETICON, ICON_SMALL as usize, small);
            }
        }
        1
    }

    // SAFETY: enumerates this thread's top-level windows with the callback above
    unsafe {
        EnumThreadWindows(GetCurrentThreadId(), Some(each), 0);
    }
}
