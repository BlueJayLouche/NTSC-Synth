# NTSC Synth user manual

NTSC Synth works like a modular synthesizer for video. Modules make pictures and analog video
signals, you connect them with cables, and a TV shows the result. This manual shows you around
the program and through your first patch. Every module also explains itself in the program's
**Help** tab.

1. [Start the program](#1-start-the-program)
2. [The window](#2-the-window)
3. [Your first patch](#3-your-first-patch)
4. [Working in the patch bay](#4-working-in-the-patch-bay)
5. [Learn any module: the Help tab](#5-learn-any-module-the-help-tab)
6. [The "Affect everything" selector](#6-the-affect-everything-selector)
7. [The TV and its picture](#7-the-tv-and-its-picture)
8. [Record what you see](#8-record-what-you-see)
9. [CRTX, the simulated picture tube](#9-crtx-the-simulated-picture-tube)
10. [Standards and speed](#10-standards-and-speed)
11. [Presets](#11-presets)
12. [If something doesn't work](#12-if-something-doesnt-work)

## 1. Start the program

1. Download `NTSC-Synth-v0.8.165-windows-x64.zip` from the
   [latest release](https://github.com/StatPow/NTSC-Synth/releases/latest) and unzip it anywhere.
2. Run `ntsc_synth.exe`. Keep `ffmpeg.exe` in the same folder: it reads video files.
3. If Windows says "Windows protected your PC", choose **More info**, then **Run anyway**
   (the program is not code-signed).

The program opens with a small patch, **Source → Encoder → TV**, showing colour bars.

## 2. The window

![The NTSC Synth window](images/screenshot.png)

- **Top bar:**
  - **Save preset**, **Load preset**, **New patch**.
  - **Start:** the TV standard the patch runs in (see [section 10](#10-standards-and-speed)).
  - **Speed:** slows the whole simulation down.
  - **CPU** and **peak:** how much of its time the simulation uses. Above 100 % the picture
    comes late.
  - **Lost** and **repeated:** pictures that were dropped or shown twice. Hover over them for
    details.
  - At the right: show or hide the module browser, and the patch settings.
- **Module browser** (left): every module, by category.
  - The **Digital** tab lists modules with a picture output (R, G, B).
  - The **Analog** tab lists modules with an analog output: video signals, sound, control
    voltages, radio bands.
- **Patch bay** (middle): your modules and the cables between them. The small percentage above
  each module is its share of the processing time.
- **Inspector** (under the patch bay): the selected module's settings and its **Help** tab.
- **Receiver** (right): the picture of the first TV in the patch, its settings in tabs, and a
  waveform monitor at the bottom.

Keys: **F11** full screen, **H** hides or shows the panels.

## 3. Your first patch

This patch plays a video through a VCR, copied three times like an old worn tape.

1. Click **New patch**. You get **Source → Encoder → TV**.
2. Click the **Source** module, then **Open video / image…** in the inspector, or drop a video
   file onto the window. **Test pattern** goes back to the test patterns.
3. In the module browser, open the **Analog** tab, then **Analog devices**, and drag **VCR** onto
   the patch.
4. Drag from the Encoder's **COMPOSITE** output to the VCR's composite video input. Then drag
   from the VCR's composite video output to the TV's **COMPOSITE** input. An input takes one
   cable, so the new cable replaces the old one.
5. Click the VCR. In the inspector, set **Generations (dubs)** to 3 and try its other settings:
   the picture follows as you turn them.
6. Click **Save preset** to keep your patch.

## 4. Working in the patch bay

| To | Do this |
|---|---|
| Add a module | Drag it from the browser, click it in the browser, or right-click empty space |
| Move a module | Drag its title bar |
| Select a module | Click it: its settings appear in the inspector |
| Delete a module | **Delete** key, or **Delete** in the inspector |
| Duplicate a module | **Ctrl+D**, or **Duplicate** in the inspector |
| Connect | Drag from an output (right edge of a module) to an input (left edge) |
| Move or unplug a cable | Drag its end from the input; drop it on empty space to unplug |
| Cable options | Right-click the cable |
| Turn a knob | Drag up or down; hold **Shift** for fine steps; double-click for the default |
| Modulate a setting | Drag a cable to the small jack at the knob's top-left; **Alt**+drag or right-drag the knob sets how much the cable moves it |
| Put a setting on the module | In the inspector, click the pin next to the setting |
| Pass a module through | Click **B** on its title bar, or **Bypass** in the inspector |
| Move around the patch | Drag the empty background, or use the mouse wheel |
| Zoom | **Ctrl** + mouse wheel |

## 5. Learn any module: the Help tab

Select a module and open the **Help** tab in the inspector. Every module has its own page:

- what it does, with drawings;
- **Figures now:** numbers worked out live from your settings;
- the words it uses;
- every setting and every jack.

The **(i)** next to each setting in the **Settings** tab explains that one setting. Hovering over
almost anything in the program shows a short explanation too. In the Help tab you can also give
the module a title of your own.

## 6. The "Affect everything" selector

Modules that process a signal have a selector next to **Bypass** in the inspector. It sets what the
module may do to the timing parts of its signal: the sync pulses that keep the picture steady, and
the blanking intervals around the picture.

- **Affect everything** (the default): the module processes the whole signal, sync included.
  Delays, filters and distortion can make the picture roll, tear or lose its colour. Use it to
  break the picture on purpose.
- **Keep sync pulses:** the output keeps the input's sync pulses untouched, so the picture stays
  locked.
- **Keep sync + blanking:** also keeps the blanking intervals, where the colour burst sits. Only
  the visible picture changes.

## 7. The TV and its picture

- The big picture belongs to the first TV module in the patch. Each other TV opens in its own
  window; **All TVs in one window** shows them side by side.
- **Receiver** tab: the TV's settings. **Random settings** detunes the TV at random (the
  **Damage** slider sets how far); **Reset receiver** puts it back.
- **Display** tab: how the picture is shown on your screen.
- **Status** tab: what the TV locks to, and the pictures lost or repeated.
- **Detach video** puts the picture in its own window, for example on another screen. **F11**
  there makes it full screen.

## 8. Record what you see

Open the **Audio / record** tab. Under **Record output**, choose the encoder (your graphics card or
the CPU), the codec (H.264 plays everywhere, H.265 is smaller), the quality and the size. Click
**⏺ Record…** and choose where to save. The recording is an MP4 file at the full field rate.

## 9. CRTX, the simulated picture tube

Click **CRTX** above the picture: a ray-traced CRT television shows the TV's picture, glass,
glow and reflections included. It needs a graphics card with Vulkan ray tracing (NVIDIA RTX,
AMD Radeon RX 6000 or later, Intel Arc).

- **Drag** on the picture to turn around the set, **middle-drag** to look around, **right-drag** to
  move, and the **mouse wheel** to zoom (**Shift** for fine steps).
- Click the set's power key, under the right side of the screen, to switch it on or off.
- The **CRTX** tab holds the set's settings.
- **Video feedback:** add the **CRTX camera** module (I/O), patch it into an **Encoder** and the
  **TV**. Then in the **CRTX** tab, open **Virtual camera**, turn it **On** and click **Aim at
  the screen**: the camera films the TV showing its own picture.

## 10. Standards and speed

- **Start** (top bar) sets the standard every module runs in: NTSC, PAL or SECAM, in all their
  variants. A **Standards converter** module changes it for the modules after it.
- **Speed** slows everything down. At very low speeds you can watch the beam draw the picture
  line by line, then dot by dot.

## 11. Presets

- **Save preset** stores the whole patch as a `.json` file: modules, settings, cables and their
  places. **Load preset** opens one.
- To start the program with a preset, drop the `.json` file onto `ntsc_synth.exe`.
- **New patch** goes back to **Source → Encoder → TV**.

## 12. If something doesn't work

- **No video plays:** `ffmpeg.exe` must be in the same folder as `ntsc_synth.exe`.
- **CRTX does not start:** your graphics card needs Vulkan ray tracing (see [section 9](#9-crtx-the-simulated-picture-tube)).
- **The picture stutters:** the **CPU** readout is above 100 %. The percentage above each module
  shows which ones cost the most: remove some, or lower their quality settings.
- **Something looks wrong in a module:** open its **Help** tab. Its **Figures now** section shows
  what the module is doing with your settings.
