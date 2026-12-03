# NTSC Synth — logo package

- **Logo (50):** `logo_50/`
- **Display logo with lettering (74):** `lockup_74/`
- **App icon, taskbar, shortcuts:** `app_icon/NTSC_Synth.ico`
- **Title-bar / favicon:** `favicon/favicon.ico` and `favicon/favicon_16.png`, `favicon/favicon_32.png`

All shapes are outlined vector paths, so no fonts need to be installed.

## Which file to use

| Need | File |
|---|---|
| Windows .exe icon (taskbar, Start, shortcuts, Explorer) | `app_icon/NTSC_Synth.ico` (16, 20, 24, 32, 40, 48, 64, 96, 128, 256 px) |
| Window title bar, top-left of the app | `favicon/favicon.ico` (16, 32, 48) or `favicon_16.png` / `favicon_32.png` |
| Logo in the UI, scalable | `logo_50/svg/*.svg` |
| Logo with lettering (splash, about screen, banners) | `lockup_74/svg/*.svg` |
| Print or design software | `pdf/*.pdf` or `eps/*.eps` |
| Bitmaps | `png/*_<width>w.png` |
| Larger icon bitmaps | `app_icon/png/NTSC_Synth_icon_<size>.png` (up to 1024) |

The icon sizes are rendered from the vector icon at each size, with no pixel snapping (candidate 81).

## Colours

| Part | Hex |
|---|---|
| Left stem, white step, "TSC" | `#FFFFFF` |
| Yellow step | `#F5DC00` |
| Cyan step | `#00D3E6` |
| Green step | `#19C94A` |
| Magenta step | `#E040E8` |
| Red step | `#FF3B3B` |
| Blue step, right stem | `#2F5CFF` |
| "Synth" | `#8E8E9A` |
| Icon background tile | `#101014` |

## Geometry of logo 50 (proportions of its height H)

- Width 1.15 H. Stems 0.20 H wide.
- The diagonal is the 75 % colour bars as drawn on a waveform monitor (W, Yl, Cy, G, Mg, R, B). Each step's height follows its true luma level: 75, 66.5, 52.6, 44, 31, 22.4 and 8.6 IRE. The band is 0.32 H thick.
- Stem ends are fully rounded (radius = half the stem). The steps' corners are rounded at 0.06 H.

## Lockup 74

- The N is logo 50, unchanged, scaled to Inter Display Black's cap height.
- "TSC": Inter Display Black, white. "Synth": Inter Display Bold, `#8E8E9A`.
- Gap between the N and T: 1.6 × Inter Display Black's own N–T spacing. Gap between "TSC" and "Synth": the font's word space.
- Inter is SIL Open Font License.

## App icon

- Background tile: superellipse (exponent 5) filling the full 256 px canvas, colour `#101014`.
- Logo padding: 20 % of the canvas on each side.

## Backgrounds

- The white stem needs a dark background. On light backgrounds, use the `_black` versions or the app icon, which bring their own dark backdrop.
- The `_transparent` versions are for dark backgrounds only.

## Clear space and minimum size

- Keep empty space around the logo of at least 0.30 H. The `_black` logo already has this margin.
- Minimum logo size is 16 px tall, the favicon size. The lockup's minimum is 120 px wide, where "Synth" is about 12 px tall.

## Do not

- Reorder or recolour the steps, or change their heights (they are the real signal levels).
- Stretch the logo, or add outlines, shadows or glows.
- Re-type the lettering in a live font.
