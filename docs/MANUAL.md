# NTSC Synth — video synthesizer on a real-time composite waveform simulation

Foundation of a video synthesizer. Every picture becomes the **complete
analog waveform** (volts, sampled at 14.318 MHz for 525-line / 17.75 MHz for
625-line), runs through chains of physically-modelled devices, and is decoded
by a TV receiver model that only sees the waveform.
**New here (or a new chat session)? Read `ARCHITECTURE.md` first.**

## Run
`bin\ntsc_synth.exe` (needs `bin\ffmpeg.exe` next to it). Starts on colour
bars with the patch Source -> Encoder -> TV, or with a preset given on the
command line (`ntsc_synth.exe mypatch.json`, or drop a .json on the exe). Drag-drop a video file onto the
window (goes to the selected Source module). F11 fullscreen, H hides panels.
**Save/Load preset** stores the whole patch (modules, parameters, cables,
positions) as JSON (`ntsc-synth-preset/2`; old v1 chain presets are
converted to a linear patch). **New patch** resets to the default patch.
A preset defines the receiver fully: settings it does not name are the
defaults, not the previous preset's. Every TV's settings are in its node
(saves mark this with `"tv_settings_in_nodes": true`; the `"receiver"` set
is then only a copy for older versions); in an older preset the keys
`"receiver"` names override the main TV's node — only those (a
hand-written `"receiver": {}` changes nothing). `"system"` takes any
spelling `--sys` takes (`PAL-BG`, `pal-b/g`, `PAL-N`); an unknown one keeps
the current system and the status line says so (simtest prints a
warning) (v0.8.93). Since v0.8.98 every value read from a preset (and
simtest's `--set` / `--dec`, modulation) is limited to its parameter's
range — whole numbers for counts, toggles and lists — so a module only
sees values its knobs could set (before, `peak_freq` 0 crashed the
receiver; contrast −5, killer delay 1e9, yc 99, input 7 ran); a module of
a kind this version does not know is left out with its cables and named
in the status line (before: silently — e.g. the main TV black, no word
why).

**Logo** (v0.8.148, the owner's logo package, `assets/logo` with its README and spec): the top
bar starts with the logo and its lettering, drawn from its vector file at the screen's own
pixel size (sharp at any Windows scale; the version under the pointer). Every window (the main
one, the TV windows, the video window) has the app icon in its title bar and on the taskbar —
on Windows the package's picture for that size (16, 20, 24, 32, 40, 48 … px, by the window's
monitor scale), not one picture scaled. The icon is built into `ntsc_synth.exe`, so Explorer,
shortcuts and Start show it (a shortcut made before may keep the old icon until Windows
refreshes its icon cache).

**Top bar** (v0.8.150, chosen by the owner from five rounds of mock-ups; v0.8.151 smaller,
scaled with the window, readouts on one line): every group in its own recessed well (rounded,
darker than the bar). Left: the logo (its version under the pointer) and *Save preset*, *Load
preset*, *New patch*. Centred on the bar: *Start* and the starting standard's drop-down (a click
on it again closes its list), then *Speed* and its slider (slowed: *Real time*, *Phosphor
fade*, the beam's place). (v0.8.165) The speed slider runs from real time down to 1/1000000
exponentially at the CRT app's *Tube speed* rate — the speed × 1.104 a point of its track
(145 points long at the default size; 100 before: × 1.158 a point) — and glides after the
hand as the patch bay's knobs do (their *Knob glide* time, Patch settings; the value field's
drag too, a value typed in takes at once). Its value shows the divisor in three figures
(1/1.43×, 1/14.3×, 1/143×). Right end: the message (a preset loaded or saved — its file's name;
an error), cut short with "…" to the room left (whole under the pointer); the readouts on one
line — *CPU* and *peak* (% of the CPU budget; green, amber past 70 % of the peak, red past
90 %), *Lost* (red when any) and *repeated* (amber when any), words dim and numbers coloured,
the places on hover; and the view buttons as icons: the module browser (raised while it shows)
and *Patch settings* (its menu). The words are Inter, the module titles' face: buttons and
what shows a state (the standard, the speed's value, the readouts' numbers) SemiBold, labels
Regular. **Size:** 42 points tall (words 12.5, the logo 20) at the default window size (1880 ×
1040 points); everything in the bar — words, wells, buttons, icons, the slider, the logo —
scales with the window (the smaller of its width's and height's ratios to the default's),
from 60 % to 160 %, in steps of 5 %. The centre group moves off the middle when the groups
beside it would cover it; with no room for it, it follows the presets and the readouts follow
it, cut short before the view buttons, which stay at the right end. (v0.8.155) The centre
group is centred in every frame, also the one in which its controls change; while the speed's
slider (or anything in the centre group) is held, the group keeps the controls it had — the
slow-motion controls appear (or go) once it is released —; the speed's field, the phosphor
fade's time, the beam's place and the readouts' numbers keep their widths as they change.

Window layout:
* Left: **module browser** (toggle with *Modules*; the full height of the
  window) and the **patch bay** canvas; under the canvas the **inspector**
  (every setting of the selected module) and the video-file transport bar.
  Mastered modules (done for the release: the Cable TV plant (v0.8.117), the
  VCR and the LaserDisc (v0.8.129), the satellite FM link (v0.8.130), the
  time-base corrector (v0.8.131), the proc amp (v0.8.132: kept as it was, all
  nine settings on its face), the vision mixer (v0.8.133), the coax cable
  (v0.8.135), the SDR, the RF field and the RF link (v0.8.136)) are no longer
  marked with a green dot in the browser and the add menu (v0.8.156).
* Right: the video, **Detach video** (top right; moves the picture to its own
  window, *Attach* brings it back), tabs *Receiver*, *Display*,
  *Audio / record*, *Status*.
* Bottom: transport / seek bar for every Source module.
* **TV Composite out and Show picture** (v0.8.88+): a TV's Composite out
  is its picture as that receiver decodes it (sync, comb / trap, colour
  demodulator, killer, ABL…; with that TV's own settings) encoded into
  composite again, one frame late (the decoded picture as a signal
  through a frame store, not the CRT screen: no phosphor fading, a row
  the receiver did not redraw holds its last value; the Decoder module's
  R, G, B the same). The store holds whole frames: both fields of one
  frame go out together, in their order, and the passed-on VBI is delayed
  with them (since v0.8.98; before, field 1 of frame n went out with
  field 2 of n − 1 — the field order reversed on motion — and the VBI was
  not delayed) — chain TVs and each adds its own interpretation and a
  frame. Options (the TV's group;
  main TV: its inspector): VBI data on the output (off by default:
  blanked; on: the vertical interval the TV *received* — test lines,
  captions, teletext, WSS, VITC — passed on as a set's CVBS / monitor out
  carries the demodulated video, each line as this receiver's timebase
  found it, clamped and levelled by its AGC; never data of the TV's own:
  before v0.8.93 it inserted the encoder's default captions and test
  lines; the lines' chroma — VIR, ITS / VITS — keeps its phase to the
  burst it came with, under the output's own burst, since v0.8.98: before,
  a frame's delay left NTSC field-2 VIR 180° off, and a VIR-controlled set
  after it pinned its hue 45° wrong), colour. The face's button **Picture
  on / off**: off, the TV shows nothing (main screen black, its window
  closed) and its screen is not decoded — a stage in the chain you do not
  watch. A TV both shown and with its output patched decodes once (since
  v0.8.90): its screen shows the pictures of the receiver that feeds the
  Composite out (+ ~5 ms encoding per frame on a 2-core machine);
  unpatched, the output costs nothing.
* **Every TV has its own receiver settings** (input connector, sync,
  colour…; since v0.8.90 the main TV's too): they belong to the TV module
  (inspector; saved in presets). The Receiver tab shows the main TV's.
* **Random settings** (v0.8.95; Receiver tab, every TV window and the
  all-TVs grid): a button that draws random receiver settings for that TV,
  and under it the *Damage* slider (0–1, default 0.30). Toggles and lists
  are drawn completely at random every time. Sliders move from their
  default by a random step of about 0.35 × damage of their travel (in the
  slider's own scale, log for log sliders) and, with probability damage²,
  jump anywhere in their range: low damage = a slightly mis-set set, 1 =
  every slider anywhere. Slider pairs a set's designer orders stay in
  order (since v0.8.98; a crossed pair is swapped): slow φ1 static gain ≤
  the normal and the fast one, ABL attack ≤ release, ACC peak attack ≤ the
  ACC time constant, input clamp ≤ its noise-slowed time constant. (The V
  hold may still roll the picture: a mis-set hold knob.) Kept: the input
  selector (the patch's wiring) and the TV's picture / Composite out
  switches. *Reset receiver* undoes it.
* **Several TVs**: the oldest TV module in the patch is the main screen
  (its settings also in the Receiver tab). Every TV added after it is a receiver of its own in a
  separate window: its picture, with its receiver settings under it in
  columns (*Hide settings* / *Receiver settings* toggles them; F11
  fullscreen shows the picture alone). Its settings belong to the TV
  module (inspector too; saved in presets). Closing the window hides it
  (it then decodes nothing); the inspector's *Show window* opens it again,
  *Copy the main receiver's settings* copies the main TV's. The windows
  use the Display tab's interlace display. Only the main TV's sound plays.
* **All TVs in one window** (toggle above the video, or the button in a TV
  window): every TV, the main one too, side by side in one window — move
  and monitor them together. The grid takes the column count that gives the
  largest pictures for the window's shape (recomputed as it is resized;
  the last row centred). Each picture has its name and receiver status
  above it; click one to show its receiver settings under the grid (or
  pick it in the list; *Hide settings* gives the grid the whole window,
  F11 fullscreen shows the pictures alone). *Separate windows* (or closing
  the grid) puts the main TV back in the main window and the others in
  their own windows.

## Patch bay
Max/MSP Vsynth-style modular routing. Every module has signal inputs and
outputs; everything is a signal (no data types).

**Signals.** A cable carries a raster-locked voltage stream at the composite
sample rate (4 × fsc, one frame = `spl × lines` samples). Synth / picture
signals use 0…1 V (black…white, hue in turns); composite / S-Video /
component wires carry real volts (blanking 0 V, sync −0.286 / −0.3 V).
Any output can go to any input; mixing domains is allowed (that is the fun).

**Look** (v0.8.144, from the owner's mock-up; `patch_theme.rs`). A plain near-black canvas (no
grid drawn since v0.8.145; modules still snap to it); modules are near-black with a thin outline
and a header in their category's colour (**B** and a cross at its right; a bypassed module keeps
a darkened header). The header's title (v0.8.147, the owner's pick from twenty mock-ups) is in
Inter: the module's name semibold, then the words in its brackets — without them — in regular
weight and a quieter colour ("Encoder RGB → composite"; "->" is drawn as an arrow; a title you
give a module splits the same way). All other text is monospaced, port labels in capitals
(bright when patched). Jacks are rings; a patched one has a white bead (a modulation jack's
pink). Knobs are arcs: the track, the value in the category's colour (two-sided ranges fill from
zero), a white pointer, the modulation depth as a pink arc outside. Choices are outlined fields
with a chevron; on / off settings are fields with the setting's name on the left and a switch on
the right (a pill whose round thumb slides; the category's colour when on). Text sits on the
middle of its capitals, so names are centred in headers, fields and on jacks. Long words end in
"…" (titles, fields, knob captions, port labels where an input's and an output's label meet — a
cut name shows whole on hover). The custom faces (Cable TV, VCR, LaserDisc, …) use the same dark
panels and font. No dots or dotted lines anywhere (owner: "Do not use dots or the dot matrix
thematic here").

**Text** (v0.8.145). Every piece of text keeps one size whatever it says: a knob's value is at one
size for every knob and value (ten characters fit a knob's cell; a longer value drops a decimal,
then its unit — the unit is in the knob's hover text; while fine-adjusting with Shift the long
value shows on a backing). Stepped knobs (the audio codec's bitrate) show whole numbers. The
canvas's text is drawn at the size it shows on the screen at every zoom (sharp zoomed in, not
stretched). *Patch settings → Text → Font* (all of the program's text since v0.8.146): Ubuntu
Mono (default; the narrowest, every value fits at full size), Hack (egui's), JetBrains Mono, IBM
Plex Mono or Inconsolata — all drawn at the same x-height; *Glyph hinting* (default on) and
*Sub-pixel letter positions* (default on) set how letters are rendered. These three settings last
for the session.

**The program's panels** (v0.8.146, the look "Continuation", chosen by the owner from three
mock-ups; `ui_kit.rs`). The top bar, the module browser, the inspector, the right column's tabs
(Receiver, Display, Audio / record, Status, CRTX), the TV windows, the transport bar (a file's
seek bar is drawn as a slider's track), menus and tooltips carry on the patch bay's look: near-black panels with hairline edges, the patch bay's font for all text,
outlined fields, a light pill with dark text for what is selected (a drop-down's chosen option;
the right column's tabs and the inspector's pins since v0.8.153: see *Settings lists*). Settings are rows: the setting's name on the left (on to a second line when long,
then "…", whole on hover), then a track filled to the value with a round white thumb and the
value in a field on the right — drag the track, drag the value, or click it to type; a
double-click resets a receiver / display / module setting. The value keeps one text size: a
long one shows fewer decimals; a list whose values and units need more room widens all its value
fields together, once. On / off settings are fields with the name on the left and a switch on
the right (inline ones a switch before their words); choices are drop-downs with the patch bay's
chevron, in the field where the tracks start; the record settings (encoder, codec, rate, speed,
size, audio) are drop-downs too (radio buttons before). A group of settings starts with its name
in small dim capitals and a hairline. In the inspector a modulated setting has its depth as a
field ("depth 0.30") beside its row. *Patch settings* is a list of the same rows in three groups
(Patch, Knobs, Text) and stays open while it is used (it closed at every click before); a choice
in a menu opens a sub-menu. The *Add module* menu (right-click on the canvas) lists the sections
as a menu does, each opening its modules beside it.

**Settings lists** (v0.8.153, chosen by the owner from three rounds of mock-ups;
`settings_ui.rs`). The inspector, the Receiver tab and every TV window's (and the TV grid's)
receiver settings: words in Inter; each group of settings in its own recessed well, its name in
small capitals on a strip tinted with the accent across the well's top; compact rows — (in the
inspector) a pin, the round i that opens the setting's help (v0.8.161), the name, a number's groove filled to the value with a white thumb and its value
as plain words (a field under the pointer: drag it, or click it to type), a drop-down a field in
the well, an on / off as *Off | On* (click a side to set it, anywhere else on the row to switch
it). The right column's tabs and the inspector's *Settings* / *Help* are a switch in a well, the
chosen tab filled with the accent; buttons sit together in a well (the inspector's *Reset* /
*Duplicate* / *Delete* at the right end of its header, on a line of their own when the panel is
narrow). The accent is the selected module's category colour in the inspector; the receiver's is
pale grey. A double-click still resets a setting; a modulated setting's depth (pink, "depth
0.30") and a colour trio's swatch keep their column beside the row. The Display, Audio / record,
Status and CRTX tabs keep the rows above.

**Cables: metro lines.** Solid lines with 45° corners and a dark casing (a gap where one crosses
another), drawn under the jacks they end in. Cables that share a corridor — through the same gap
between modules, or between the same columns — run side by side as a bundle, 6 units apart, in
an order that keeps them from crossing where they join and leave it (owner: "they should bunch
up together like I showed you in the picture"). R, G, B cables are red, green and blue, Y, Pb,
Pr green, blue and red (component leads' colours); every other cable gets one of yellow, violet,
orange, cyan or white from its source output (all cables from one output share it). Signal
cables are 4 units wide, physical and band cables 5.5, modulation cables 2.5.

**Using it.**
* Add: click a module in the browser (adds at the view centre), drag it onto
  the canvas, or right-click the canvas for the *Add module* menu.
* Move: drag the module header. Modules snap to a grid whose step is the
  jack spacing (so ports line up); hold **Shift** to stick it at the height
  where one of its cables runs straight. *Patch settings* (top bar, the sliders icon): grid
  on / off and size, knob sensitivity, how much finer Shift is and the
  knob glide time. Modules
  placed any other way (startup patch, New patch, loaded presets, added from
  the browser, duplicated) land on the grid too. Pan: drag the background (any button).
  Zoom: mouse wheel / pinch.
* Patch: drag from an output jack (right side) to an input jack (left side)
  or to a knob's small **modulation jack**; or drag from an input back to an
  output. One cable per input; outputs can feed any number of inputs.
  Dragging a patched input picks its cable up (drop it elsewhere or in the
  void to unplug). Hold **Ctrl** when starting a drag on any of a
  module's R, G or B jacks to carry all three cables at once: they land on
  the R, G, B jacks of the module you drop on (R to R, G to G, B to B).
  Works from outputs, from empty inputs, and when picking up patched inputs.
* Cables: signal cables run around modules, keeping 12 units clear of
  them (one clearance for all: cables through the same gap share a corridor and
  are bundled there, v0.8.144); a cable goes over a module only when no path
  around exists. Modulation cables (to knobs) go straight. *Patch settings →
  Route signal cables around modules* turns routing off.
* Right-click a cable: *Patch cable* window — unplug, or make it a
  **physical cable** (the coax module's model: type, length; its sheet's loss through
  the line equations, a 50 Ω cable's echoes, the travel time, 4.0–5.1 ns a metre;
  v0.8.135: several physical cables on one output share it as through a T-piece — two get
  two thirds of the level each —, and inside a feedback loop a physical cable runs sample
  by sample, its travel the loop's delay when longer than a sample). Physical cables are
  drawn thicker with their length.
* Knobs: drag up / down (screen distance, independent of the canvas zoom;
  400 px per full turn by default), Shift = 20× finer with two more decimals
  shown, double-click = default. A knob doesn't jump with every mouse
  report: it glides after the hand (critically damped, no overshoot; *Knob
  glide*, 70 ms by default, 0 = direct), and the value it sends glides with
  it (also after a double-click). **Alt-drag or
  right-drag = modulation depth** (pink arc), used when a signal is patched
  into the knob's jack: linear knobs move by depth × range per volt,
  logarithmic knobs (frequencies, zoom…) exponentially.
  A colour's **hue knob** (0…360°) has a small arrow at its top right: a
  colour picker drops down (hue across, lightness or saturation down, a
  saturation strip when the colour has both), setting the knob and its
  colour's saturation / lightness knobs.
  Whole-frame modules (Source, Encoder, Decoder, TV, analog and picture
  devices) have modulation jacks too (since v0.8.90): they take the
  modulation once per frame — each modulated knob set from the
  modulator's mean over the frame (an LFO slower than the frame rate moves
  them; anything faster averages out). A TV's screen decodes with its
  modulated settings.
* **Modulation rate** (*Patch settings*, saved with the patch): how often
  modulated knobs read their modulation signal — every sample (exact,
  default), every 4 / 16 / 64 samples, or once per line. In between the
  value is held (steps, like a sample-and-hold on the control voltage).
  Coarser rates cost less: modules then process whole held stretches at
  once (their fast block path), and the Graphical EQ recomputes its
  filters only at that rate. Unmodulated knobs cost nothing extra at any
  rate. Digital FX read their modulation once per frame whatever the rate.
  An Oscillator used as a slow modulator needs *Lock: Free* (H lock restarts
  it every line, V every field).
* Choices on a module face open a drop-down list on click, hanging from the
  field (opens upwards near the bottom of the screen), with every option
  shown; a second click on the field closes it (v0.8.145), as do Esc and a
  click elsewhere; a long choice ends in "…" on the face (v0.8.144; clipped
  before).
* Header buttons: **B** = bypass, **×** = delete. Bypassed, each output
  carries the input of the same name when patched (an Encoder's R, G, B
  outs its R, G, B ins), otherwise the module's main input, otherwise
  silence.
  Keys: Delete / Backspace deletes the selected module, Ctrl+D duplicates.
* Inspector: one row with the tabs, the module's name, Bypass, per-module
  **sync protection** (below), Reset, Duplicate, Delete. *Settings*: all
  settings, in two or three columns side by side when the panel is wide
  enough (*pin* puts one on the module face, with its modulation jack; the
  round **i** beside it opens that setting's entry in *Help*), Source file /
  bars. *Help* (v0.8.161; *Module* before): title, caption text (Encoder),
  the module's help page (below). The inspector opens 320 points tall
  (v0.8.161) and keeps the height you drag it to whatever module is shown
  (v0.8.162: it used to shrink to a module with few settings and stay small).
* **The Help tab (v0.8.161)**: a page per module, read in the inspector —
  a contents column at the left when the panel is at least 860 points wide
  (a click scrolls the page to that part), and the article: what the module
  is and does, how it is used, its jacks, then every setting in the order
  of the Settings tab, each with its range, default and value now, what it
  does, its choices (the one in use marked), a *What it is* box for the
  idea behind it (for someone new to analog video), and figures — diagrams
  painted by the program and, for the Source, the real test patterns as the
  pattern generator draws them. The modules with live figures (LaserDisc,
  satellite, TBC, vision mixer, coax, RF link) show them first, under
  *Figures now*. The **i** button in the Settings tab opens the page at the
  setting's entry, scrolled there, lit for a moment, its contents entry
  brought into view. A written page also lists every jack with what it
  carries, and says what a pin does (the setting on the face with a
  modulation jack, per sample or once per frame). Figures (v0.8.162) are
  diagrams of boxes, graphs (wave shapes, envelopes, a line's timing) and
  small pictures computed from the settings now (a Shape's shape, a ramp, a
  colour picked), so they follow the knobs. (v0.8.163) Pictures can also be
  made by the module itself: a test picture (the PM5544 pattern, gradients,
  a moving disc) through a new module of the type with the settings shown —
  its picture effect run on a 720 × 480 frame, or the module run on the
  raster frame by frame as in a patch — so a figure is exactly what the
  module does to that picture (a blur, a corner pin, a 3D cube, a JPEG at
  quality 15, the tunnel generator's tunnel). Every module has its page: the
  **Source** (v0.8.161), the **Generators** (v0.8.162), (v0.8.163) the **Colour**,
  **Mixers**, **Processors**, **Spatial**, **Time**, **Digital FX**,
  **Text**, **Visualisers** and **Motion graphics** modules, the **I/O**
  modules but the TV and the Decoder (Encoder, Standards converter, Sync
  splitter, Audio source, CRTX camera, Chroma demodulator), the **picture
  devices** (Film telecine, Camera), the **Proc amp**, **Line**, **Coax
  cable** and the four archived line devices, the **Time-base corrector** and
  the **Vision mixer** (its wipes and keys drawn by the mixer's own wipe
  generator and key mask), and (v0.8.164) the **VCR**, **LaserDisc**,
  **Satellite**, **CATV** (its operating window by the plant's own figures),
  **RF link** (the transmitter's and the receiver's IF curves by the link's
  own filter functions, the IF coils as set), the **TV** and the **Decoder**
  (one receiver table for both), the **SDR** and the **RF field** — 113
  pages, every setting, every choice by its name and every jack of each
  checked against the module by a test (`help::tests::pages_cover_their_modules`;
  `HELP_TODO=1` would list a module without one). A chain of boxes sizes each
  box to its words (a label wraps only between words; a smaller type, then two
  rows, in a narrow panel) (`src/help/`).

**Load readout.** The small number above each module is its share of the
whole frame's processing time (patch + receiver; the receiver counts for the
TV module), smoothed. Loop members show ≈ an even share of their loop's
time. Physical cables show theirs next to their length.

**Sync protection** (per module, inspector *sync*): *Affect everything*
(the module may break the sync — rolling, tearing, the receiver loses
lock), *Keep sync pulses* (the main input's sync pulses pass through untouched:
runs below −0.1 V at least ~1 µs long, as a sync separator tells them by
width — since v0.8.99 the brief dips of saturated blue / red chroma below
blanking are picture, not sync), *Keep sync + blanking* (the whole blanking interval
passes through: sync, burst and VBI stay intact). (v0.8.139) Each output keeps the sync of the
input with its own port key, else the main input's (as bypass does) — not
the input that happens to share its position (a Sequential switch's Out 1
took In 2's before).

**Knob values** (v0.8.139): short times read in ms / µs / ns, small
voltages in mV, tiny plain numbers in powers of ten (they read 0.00 before),
whole-number knobs without decimals.

**Generators lock to the raster.** Oscillator *Lock*: Free (drifts), H
(restarts every line: vertical bars), V (every field: horizontal bars),
H + V slant / −slant (diagonals). Sync / ramp generator gives H, V, H+V,
radial and diamond ramps plus H/V position, active-picture gate, sync and
field signals, and **Comp. sync**: the composite sync a sync generator gives
for a picture, at video level (0 V blanking, tips at −40 IRE / −300 mV,
equalising pulses and serrations, the standard's edges — the Encoder's own
sync). Blend or add a generated picture with it (e.g. a Shape's circle 50 / 50)
and a TV locks to it. Hardware-style modulation: e.g. an H-locked oscillator into
a Colorizer, its FM input fed by the raw output of a VCR. H ± V uses each
line's position on the screen, so the diagonal runs straight through both
interlaced fields. The oscillator's *Sync* input (hard sync) reacts either
to a gate rising through +0.5 V (the Sync splitter's *Sync gate*) or —
*Sync input reacts to: Video sync* — to sync pulses falling through
−0.1 V (a composite signal, or the Sync splitter's *Sync* output).
**Color generator (subcarrier)** (v0.8.138): the subcarrier one colour has,
locked to the house subcarrier exactly as the Encoder makes it (within
0.1 mV of the Encoder's output for a field of that colour). NTSC and PAL:
the colour is the subcarrier's phase (hue) and amplitude (saturation),
PAL's V axis switching line by line; SECAM: its frequency — Db on one line,
Dr on the next, each moving the line's FM carrier, with the pre-emphasis and
the bell filter. The field on its face picks the colour — hue across,
white → full colour → black down (the Colorizers' field) — by mouse or by
its *X (hue)* and *Y (tone)* knobs, which take modulation (a ramp into X:
a rainbow across the picture). *Phase* (±180°, modulable) shifts the
colour's subcarrier against the burst: in NTSC the hue turns; in PAL the
receiver's delay line cancels a shift both lines share into a loss of
saturation (cos of the shift: what PAL is for); in SECAM a steady shift is
nothing to the FM (a moving one is a frequency: a hue). Outputs: *Chroma*
(the colour's subcarrier in the picture, blanked as the Encoder blanks it),
*Burst* (the reference on the back porch: NTSC 180°, PAL ±135°, SECAM the
carriers at rest), *Luma* (the colour's luminance, black level included).
Chroma + Burst + Luma + the Sync / ramp generator's Comp. sync, mixed, is
what an Encoder makes of a field of that colour; key Chroma and Luma with a
shape (two VCAs with the Shape as CV) for a coloured shape. A colour TV
needs the burst to show colour.

Generators make picture signals without sync: a TV fed one directly cannot
lock (it rolls, tears or stays dark); send it through an Encoder, or mix in
sync — the Sync / ramp generator's *Comp. sync*, or the Sync splitter's *Sync*
output. *H / V sync* (both modules): **Gates (0 / +1 V)** (default; triggers —
as a video synth's sync generator gives them, LZX-style) or **Sync pulses
(below black)**: from 0 V down to the sync level, as a studio sync generator's
pulse outputs. Only the second kind is sync when mixed into a picture — gates
go up toward white, and a TV looks for its sync below black (a real set too):
with Sync pulses, H sync and V sync blended 50 / 50 and that blended with a
picture lock a TV (a simple composite sync, without the equalising pulses and
serrations *Comp. sync* has).

**Sync separation.** The *Sync splitter* works like a sync-separator chip
(an LM1881): its input AC-coupled, the sync tips clamped and the signal sliced
70 mV above them (*Above tips*), whatever its DC level and size (0.5–2 V
p-p: a composite halved by a 50 / 50 blend still splits); or *Slicing: Fixed
level* (a DC comparator at *Fixed level*, the only slicing before v0.8.137).
*Input filter (500 kHz)* (the datasheet's 620 Ω / 510 pF, on by default) keeps
saturated chroma and noise near the tips from being taken for sync; it delays
H sync by ~0.33 µs, as on the chip. Besides *Sync* (the pulses), *No sync*
(the picture) and *Sync gate* (any sync pulse, 0 / 1), it gives *H sync*
(one pulse per line — the equalising
pulses and serrations of the vertical interval are removed), *V sync* (the
vertical sync interval: pulses longer than twice the H-sync width), *Field*
(0 / 1, taken at V sync) and *Burst gate* (the back porch). They come from
the signal's own timing, so they follow an unstable source (a VCR's time
base errors, an unlocked camera). The *Sync / ramp generator* gives the same
H sync, V sync and burst gate from the ideal raster (H sync at 0H: an ideal,
undelayed separator). The Oscillator has an
*H sync* and a *V sync* input: H restarts the line, V restarts the field and
the line count; with *Lock H ± V* the line starts move by the slant per line
counted from V sync, so diagonals lock to an external source. (H sync takes
a gate, or with *Sync input reacts to: Video sync* the sync pulses / a
composite signal; V sync takes a gate.) The separator only runs when one of
its outputs is patched.

**Feedback.** Cycles are allowed. A loop of per-sample modules runs one
sample at a time (the minimum delay of a cable back into an earlier module
is 1 sample — the analog-like case). A loop that contains a frame-based
device (VCR, RF, TBC, Encoder, Decoder, picture devices…) or a physical
cable runs in whole-frame steps (one frame of delay). Longer delays: put a
**Delay** module (samples / lines / fields / frames) in the loop.
(v0.8.123) A 1-sample loop made only of modules that keep nothing from one
sample to the next (the colour modules, Cosine palettes, mixers, blends,
VCA, keyers, Shaper, Math, Shape, the waveform generators, the analog
motion-graphics modules) runs in pieces of the frame on every core, with
the same samples as one sample at a time, bit for bit: each piece starts
from a guess (the frame before) and the true run catches up with it where
the loop's state matches (a damped loop: within a few dozen samples). A
loop that does not settle (chaotic, or with no damping) runs in sequence,
and is tried in pieces again later. The performance view names such a loop
"1-sample, in parallel". (A Cosine palettes module patched into itself took
11 ms a frame in sequence here, 6.8 ms in pieces on 2 threads; more threads,
less.) Modules with a memory (oscillators, LFO, filters, delays, the spatial
modules, S&H…) keep a loop in sequence.

**Modules** (`simtest --list` prints every port and parameter):

| Category | Modules |
|---|---|
| I/O | Source (file or 22 standard test patterns, see *Test patterns*; 1 kHz tone optional, off by default; framing, audio; R, G, B, Luma and the sound as Audio L, Audio R and Audio mono outputs), Audio source (sound file or desktop audio (Windows loopback) → L, R, Mono signals at the video rate for any modulation jack; gain, offset; the sound rides along with the outputs, for an Envelope follower), CRTX camera (the CRTX virtual camera as a camera: its picture is the lens's image on a pickup — three Saticon or vidicon tubes, 2/3" or 1", simulated in CRTX: the light through the faceplates traced with RTX rays (halation, flare), the photoconductive layers storing it (lag, dark current, the vidicon's gamma), the beams reading them line by line with their electrons traced through the tube's fields; then the camera's electronics: head-amplifier noise, bandwidth, black set, white balance, gain, aperture and gamma correction, white clip; iris and auto iris, beam current, focus, target voltage, bias light, temperature, the share of the GPU's rays; R′G′B′ for an Encoder. Or the lens picture itself (two pictures a field apart, Rec.709-encoded). **Video in** (v0.8.116): a composite patched in is decoded (an ideal receiver, one frame late) and stands in front of the lens as a picture lit from within (*Video in: white*, cd/m², default 100; the display's gamma 2.4 undone), filling the view: the tubes film it through their optics (the RTX rays through the faceplates), targets and beams; the lens picture is its light, exposed and encoded. Needs CRTX open; the virtual camera need not be on. For video feedback: CRTX camera → Encoder → the TV CRTX shows; black while CRTX is closed, the virtual camera off (and Video in unpatched) or the tube being set up), Encoder (RGB -> composite, S-Video, component, RGB outputs), TV (receiver + screen; the displayed picture; **Composite out**: its picture re-encoded; **Show picture** button on its face), Decoder (composite -> RGB, for re-processing), Standards converter (any standard to any standard; see *Standards*), Sync splitter (as an LM1881: sync tips clamped, sliced 70 mV above them, 500 kHz input filter; or a fixed level; H / V sync as gates or as sync pulses below black), Chroma demodulator (v0.8.139, see *The v0.8.139 modules*) |
| Generators | Sync / ramp generator (ramps, gates, H / V sync as gates or as sync pulses below black, Comp. sync at video level), Color generator (subcarrier: a colour's chroma, burst and luma, see above), Oscillator (sine / triangle / saws / pulse, FM, PM, hard sync), LFO, Noise (white / blocks / per line / per field, smoothing), Shape (circle, rectangle, …), ADSR envelope (see below), Waveform generator (RGB out, as Vsynth's Waveform Generator 2: V / V+H / H / −H+V, Time, Freq, FM / PM / PWM inputs and knobs, PW; sine, triangle, ramp down / up, square, noise), Polarizer waveform generator (RGB out, as Vsynth's: Freq, Shape, Bias, Angle (spirals), Morph (diamond / circle / square rings), Speed, PM / BM inputs, Polarizer blend bars → rings, centre), Constant (fixed, or random: a new value on each Sync in pulse / at an auto rate; see below), Chemical oscillator (Belousov–Zhabotinsky reaction as video feedback, RGB out: Speed, Disrupt, X / Y / Rot / Zoom of the feedback, Speedlim, RGB / grey, Re to restart), Phase-locked loop (v0.8.139) |
| Colour | Colorizer (one signal -> RGB), RGB colorizer (RGB in, RGB out: gradient from brightness, tint, hue shift; saturation, brightness, mix) — both with a colour field to pick the colour (across: hue; up: white; down: black), HSV -> RGB, RGB -> HSV / luma, RGB levels, Cosine palettes (Iñigo Quílez a + b·cos(2π(c·t + d)): 7 palettes with swatches, ← / →, editable coefficients; colours by brightness, Grad across the picture, or a solid colour) |
| Mixers | Mixer (4 ch), Blend (A/B), VCA / ring mod, Keyer, Keyer (RGB), Picture in picture, Quad square fader (XY: four RGB inputs at a square's corners or a diamond's points, see *Audio reactivity, corner pin, 3D, quad fader*), Sequential switch (v0.8.139) |
| Processors | Envelope follower / beat (levels, bands, gate, onsets, beat clock with BPM detection / tap / manual, ADSR, drive; see *Audio reactivity…*), Spectrum bands (eight log-spaced band levels, loudest band, centroid, flux), Pitch follower (pitch, note in a scale, pitch class, Hz, confidence, voiced gate, note-on pulses, level), Shaper (functions), Math (A op B: + − × ÷, min / max, difference, average, modulo, power, comparisons, hypot, angle, logic; plus an A > B gate output; (v0.8.139) Hysteresis: the comparator a Schmitt trigger — high above B + h/2, low below B − h/2), Filter (LP / BP / HP / edge, resonance), Sample & hold, Graphical EQ (see below), Sampler (line cut / paste: a stretch of µs on a range of frame lines — 1…525 / 1…625, field 2 from 264 / 314 —, times after 0H, pasted elsewhere: replace / mix / add / swap, copies down and across, soft edges, hold with a capture trigger; 2nd output = the pasted pieces alone; works on composite or any signal), Slew limiter, Differentiator / integrator, Divider / logic, Frequency shifter (v0.8.139), Phaser (v0.8.140, see *Audio effects and the audio codec*) |
| Spatial | Transform (rotate / zoom / move, spin), Mirror / kaleidoscope, Scroll / RGB offset, Displace, Corner pin (four draggable corners, perspective / bilinear, unpin), 3D shape (plane, cube with six face inputs, sphere, cylinder, pyramid, torus; rotation, spin, position, camera, light) |
| Digital FX | Blur (Gaussian, box, horizontal, vertical, directional, radial zoom, spin), Mosaic (squares averaged / sampled, hexagons, bricks, LED dots; gap, aspect, offset), JPEG artefacts (quality, chroma subsampling, generation loss with grid shift, corrupted blocks: DC jumps, garbage coefficients, copied blocks), Datamosh (block motion moves the previous output instead of showing the new picture; keyframe interval or Keyframe input, residual, bloom), 3×3 convolution (nine editable coefficients; presets: identity, box / Gaussian blur, edges, outline, Sobel ×4, sharpen, emboss; Width spaces the taps), Edges (spatial high-pass + comparator: Cutoff, Threshold, Smooth, B&W), Degrader (bit depth: bits per colour, RGB or luma), Dithering (ordered Bayer 2×2 / 4×4 / 8×8, clustered-dot halftone, white / blue / interleaved-gradient noise, error diffusion: Floyd–Steinberg, false Floyd–Steinberg, Jarvis–Judice–Ninke, Stucki, Burkes, Sierra, two-row Sierra, Sierra Lite, Atkinson; bits, mono, amount, serpentine), Statistics / sort (pixel sort along rows or columns — runs whose key, luma / R / G / B / hue / saturation, is inside or outside Low…High, or whole lines, ascending / descending, max span —; window median, minimum, maximum, mean, standard deviation, range, percentile over up to 31 × 31 pixels; mix), Audio codec (MP3, AAC…; v0.8.140, see *Audio effects and the audio codec*) |
| Text | Text (any installed font — the inspector lists them with a search box; hovering a font previews it live in the picture —, bold, italic, fill on/off, outline = border, drop shadow with blur, background box, alignment, line and letter spacing, colour pickers; 4th output = the text's matte), ASCII art (character sets from toggles — capitals, small letters, digits, symbols, space — or presets / blocks / binary / your own characters, sorted by their real ink in the chosen font; brightness or shape matching, edge characters, dithering, contrast / brightness / gamma / invert, letter colour from the picture's average colour under each letter (default), the picture showing through the letters, colour knobs or phosphor green / amber; background black / colour / dimmed picture / picture / dimmed cell colour; Inverse swaps letters and background) |
| Time | Delay (time 0 = no delay, below a sample interpolated; before v0.8.98 at least one sample), Stop motion (hold a frame / field for N frames, irregular timing, trigger input, freeze), Motion blur (fading trail, or average of the last N frames), Temporal filter (per pixel over frames: low-pass and high-pass R, G, B outputs; cutoff, HP gain / offset), CCD / BBD delay line (v0.8.139), Reverb (v0.8.160: hall, room, chamber, cathedral, plate, spring, convolution), Flanger, Chorus, Echo (tape / digital) (v0.8.140, see *Audio effects and the audio codec*) |
| Picture devices | Film telecine (the old Camera (tube / CCD) is archived since v0.8.116: not in the browser or the add menu; patches that use it still load and run — the CRTX camera's tubes replace it) |
| Visualisers | Oscilloscope (lines of the signal, first line, line count, range: composite / synth / ±1 V / auto, display size), Waterfall (spectrum over time: FFT size, rows per second, frequency span, dB range, average / peak, Hann / Blackman-Harris window, 6 colour gradients, scrolling top-to-bottom or right-to-left, display size). Both pass their input through to their output. |
| Analog devices | SDR (simulated radio band with waterfall, see *SDR*), RF field (radio waves: a 2D radio world feeding the SDR's Band in, see *Radio-waves module*), VCR, LaserDisc, RF link, CATV, Satellite, TBC, Proc amp, Vision mixer / keyer, Line, Coax (AC coupling, Mains hum, Group delay and Amplifier nonlinearity are archived since v0.8.136: not in the browser or the add menu; patches that use them still load and run). RF link, Satellite, LaserDisc, CATV and the VCR (v0.8.119; their sound shares a simulated channel or tape with the picture) have Audio L / R in jacks (replace the programme audio riding with the video; one alone on both sides) and Audio L / R out jacks (the sound after the device, at the video rate: into the TV's Audio inputs, or as a modulation signal); CATV and the VCR also an Audio mono in (the sides L / R leave unpatched) and out ((L + R) / 2). The VCR also has video interface jacks (v0.8.121): S-Video Y / C, Component Y / Pb / Pr and RGB (sync on G) in and out; *Record input* picks one (Auto: the jack carrying the sync decides — S-Video by its Y, component by its Y, RGB by its G —, else composite; the status strip warns in red when the chosen input is not, or not fully, patched or has no sync); the interface jacks sit in a second column each side, in the same order in and out; S-Video is recorded without Y/C separation, component / RGB through the deck's transcoder, and the outputs come from the playback's luma and colour-under before they are summed (component / RGB through the deck's decoder). CATV, the VCR and the LaserDisc (v0.8.127) make their sound only when something takes it (the TV sound as received, its audio jacks, a device or listener downstream); otherwise the programme audio passes |

**New, unclassified**: modules the owner has not placed in a section yet
(owner, v0.8.139: "put all these modules under a section called "New,
unclassified" and I will then decide which ones we keep later"). A section
with no modules is left out of the browser and of the add menu: empty since
v0.8.156 (owner: "You can classify does unclassified modules."), its last
six placed — the Reverb, Flanger, Chorus and Echo in Time (delay lines,
beside the Delay and the CCD / BBD delay line), the Phaser in Processors
(all-pass filters, beside the Filter), the Audio codec in Digital FX (lossy
coding, beside the JPEG artefacts and the Datamosh).

**The v0.8.139 modules** (placed in v0.8.140 by the owner: "You can classify
all those modules under their respective section. They are okay."): Slew
limiter, Differentiator / integrator, Divider / logic and Frequency shifter in
Processors, Sequential switch in Mixers, Phase-locked loop in Generators,
Chroma demodulator in I/O, CCD / BBD delay line in Time. All under the Analog
tab. Each was reviewed by a general and an optimisation critic and corrected
(DECISIONS 362–371).
* **Slew limiter**: rise and fall set apart (as the Befaco Rampage),
  Linear (seconds per volt) or Exponential (RC); Rising / Falling gates
  from slope comparators (1 mV); ±4 V rails; f64 state (slow settings
  reach their targets).
* **Differentiator / integrator**: op-amp circuits. d/dt: time constant
  and series-resistor bandwidth, the area of an edge's pulse τd × the
  step; an overdriven edge saturates (a flat-topped pulse while the
  capacitor catches up); rectifier. ∫: time constant, leak (exact DC gain),
  bias; windup at the rails; reset each line / field / from an input.
* **Divider / logic**: two 74HC161-type counters (Square ÷ N: N = 2, 4, 8
  are a binary counter's outputs; Pulse: one clock period in N), level
  resets (Reset B and Clock B follow A's unpatched), Schmitt inputs
  (±0.05 V), and a gate (AND … XNOR). Computed only where an input
  crosses; filled between.
* **Sequential switch** (A-151): 2–4 steps, reset over a clock in the
  same sample, Common → Out 1–4 and In 1–4 → Out; beyond the A-151: Down,
  Pendulum, a Step voltage (0, ⅓, ⅔, 1 V).
* **Phase-locked loop** (CD4046-type): PC1 (XOR, type-1 loop through the
  chip's lag-lead network) or PC2 (phase-frequency, type-2), ÷ N, natural
  frequency and damping; edges found between samples and the outputs
  averaged over each sample interval (bars land to a fraction of a pixel:
  on H sync ×8, 8 cycles a line, the divided edge on the input's within
  0.05 sample); Lock from the phase's steadiness at the input's edges.
* **Frequency shifter** (Bode / Moog): input AC-coupled (5 Hz), a 2 × 10
  section all-pass 90° network (±0.77°, the other sideband 43 dB down
  from ~300 Hz to 0.45 of the rate), Up / Down, Shift (0.1 Hz – 8 MHz) +
  Fine (±5 kHz, through zero); the upward output's I / Q low-passed so
  nothing folds past half the rate. The network smears the waveform (sync
  included) at any shift, as a real one.
* **Chroma demodulator**: composite → B − Y, R − Y (volts on the luma's
  scale), Luma (trapped, delayed to line up with the colour — 12.5T pulse
  peaks within half a sample), Subcarrier, Colour, Ident. Burst gate from
  the input's sync (tip clamp + LM1881-type separator) or a Gate input;
  NTSC / PAL: crystal PLL on the burst (natural frequency, crystal error,
  pull range), ACC, killer, hue, PAL switch with ident, PAL-D baseband
  delay line; SECAM: bell, FM discriminator, de-emphasis, line
  identification from the rest carrier, delay line. Bars through the
  Encoder decode within 1.4 mV (NTSC), 0.3 mV (PAL), 21 mV (SECAM: its large
  steps settle slowly, as the standard's clamped pre-emphasis makes them).
* **CCD / BBD delay line**: N stages (256 … 4096), clock 1 kHz – 17.7 MHz
  (delay N / 2·clock), clock edges between samples, fixed anti-alias /
  reconstruction filters from the clock knob (a clock modulated lower
  aliases), charge-transfer loss as a compact smear, noise per instance
  growing with the stages, even-order input distortion and a ±3 V clip,
  the clock's feedthrough (its fundamental), feedback, mix.

The module list (left strip) has two tabs, **Digital** and **Analog**
(v0.8.138; they replace the RGB badges). Its look (v0.8.152, chosen by the
owner from two rounds of mock-ups): 250 points wide to start (resizable);
the tabs as a switch in a recessed well, the tab shown raised; the hint;
each section's heading in its colour after a chevron (a click folds it);
each module on one line — its name in Inter SemiBold, then what its
parenthesis says, dim, arrows typeset ("VCR  record → tape → playback"),
cut short with "…" in a narrow strip (the whole name on hover); a fill
under the pointer ((v0.8.156) the green mastered dot before the name gone). A click adds the
module at the view's centre; a drag carries it onto the patch. A module is under the tab of what
comes out of it, whatever goes in: Digital — the picture side's R, G, B and
the keys and masks made with them (frame stores, picture effects, the
Source, the Decoder, the Colorizers, the picture generators); Analog —
composite, component, sound, control voltages and radio bands (the Encoder,
the TV, the generators, mixers and processors, the devices, the
visualisers). A module with both is under both (the Source: picture and
sound; the Standards converter: picture and composite). Each tab keeps the
sections (I/O, Generators, Colour…), showing those with modules in it. The
right-click *Add module* menu lists every module by section.

Every module can be added several times, in any order. Digital FX work on
the picture (both fields woven into a 720-pixel image, then put back on the
raster) and read their settings once per frame. Analog devices take
composite (and give composite); their latency is padded to whole lines so
the line timing stays intact. Programme audio follows the main input of each
module (the Encoder: its R input's source), and devices that carry sound —
RF, VCR, satellite… — process it.

**Picture side and signal side.** Before the Encoder, signals are picture
values (R, G, B / luma, 0…1 V): any wave there is a brightness pattern, and
colour comes from the R, G, B values. After the Encoder (composite),
frequency itself is colour: around the colour subcarrier the receiver
decodes a wave as hue. The **Oscillator** is a real oscillator in Hz (on the
composite side it makes chroma, beats and rainbows). The **Waveform
generator** works like Vsynth's Waveform Generator 2: it draws the wave on
the picture and outputs RGB (grey), 60 Hz = one cycle across the picture;
Waveform generator → RGB colorizer → Encoder R, G, B → TV gives coloured
bars or diagonals. Another generator into its FM / PM / PWM inputs bends
the wave per pixel.

## Audio effects and the audio codec

(v0.8.140; owner: "make these modules that will take all inputs (so
composite-svideo-audio etc..): Reverb Flanger Chorus Phaser Echo So we can
apply these cool sound effects but to video waveform .. but also audio", and
"an analog module that takes in a composite input then applies lossy audio
encodings such as MP3 and others and outputs back the results, still
composite"). Under the Analog tab: (v0.8.156) the Reverb, Flanger, Chorus and
Echo in *Time*, the Phaser in *Processors*, the Audio codec in *Digital FX*
(in *New, unclassified* before).

**The five effects** take up to three signals — In 1–3: a composite signal,
S-Video Y and C, component Y / Pb / Pr, R / G / B, the Audio source's L / R
wires — each through its own copy of the effect with the same knobs and the
same LFO (Y and C stay aligned), out on Out 1–3 (bypass and sync protection
pair each output with its input). The sound riding with In 1 (48 kHz) goes
through the effect too (*On sound*), in stereo where the unit is.
*Time base* (of the wires): **As audio (databend)** takes the wires' samples as
audio samples at *Audio rate* (8–96 kHz, default 44.1 kHz) — what an audio editor
does to raw picture data: a 5 ms delay at 44.1 kHz is 220 samples, a quarter
of an NTSC line — or **Real time**: the effect in seconds of picture (5 ms =
78 lines). The sound is always in real time. Every knob has a jack.

* **Reverb** (v0.8.160, rebuilt — owner: "I tested it with audio and turns out
  what you did isn't even reverb ... MAKE SURE it's reverb. plate, spring,
  convolution etc ... and REVERB"; until then a plate whose wires defaulted to
  databend: on an audio wire every delay ~325 × too short, a ringing can swept
  like a flanger, DECISIONS 432). Every wire in **real time** by default (the
  wire taken down to 48 kHz, reverberated, brought back up); *As audio
  (databend)* still takes a picture wire's samples as audio at *Audio rate*
  (heavy: a frame of picture is ~11 s of such audio — 0.2–0.9 s a frame). The
  sound in stereo. *Type*:
  * **Hall, Room, Chamber, Cathedral**: early reflections of a shoebox room
    (image sources heard at two points, left and right; *Early refl.*), then
    a 16-line feedback delay network (Jot): an orthogonal Hadamard feedback,
    each line's loss set by the decay time, shorter at high frequencies by
    *Damping* (a high shelf per line), four input all-pass diffusers per side
    (*In diff 1 / 2*), four lines drifting slowly (*Excursion*, *Mod rate*).
  * **Plate (EMT 140)**: J. Dattorro's plate (JAES 1997, the Lexicon 224's
    plate program); its decay coefficient from the decay time; *Decay diff*.
  * **Spring (3 springs, 2 springs)**: each spring a two-way waveguide whose
    dispersion (low notes slower: each echo a falling chirp, the drip) comes
    from cascaded stretched all-passes (Välimäki, Parker, Abel, JAES 2010) up
    to ~4.4 kHz; transit times 33 / 37 / 41 ms (Accutronics type 9; type 4:
    33 / 41 ms), slightly jittered; transducers ~100 Hz – 4.4 kHz.
  * **Convolution**: an impulse response convolved without latency (a direct
    head, then two partitioned FFT stages, Gardner 1995): *Impulse response*
    picks one of five rooms built from a room model (Concert hall 2.0 s,
    Church 4.4 s, Studio live room 0.8 s, Small room 0.4 s, Echo chamber
    2.4 s at 1 kHz: image sources, then a diffuse tail decaying per frequency
    with the room's reverberation time, Eyring), or **Open impulse
    response…** in the inspector loads your own (WAV: 8/16/24/32-bit PCM,
    32/64-bit float, any rate; other sound files through ffmpeg; its silence
    before the onset cut, 10 s at most).
  *Decay* (RT60, 0.2–20 s; convolution: the response's own), *Size* (×
  0.5–2), *Pre-delay* (0–200 ms), *Bandwidth* (the input's top end, 200 Hz ·
  100^b), *Width* (stereo of the wet), *Low cut* (of the wet), *Mix* (dry /
  wet, 0.3). In 1 and 3 take the left side of their reverb, In 2 the right (an
  audio pair L / R comes out wide). A reverb saved before v0.8.160 loads as
  the plate it was, in real time, its decay coefficient turned into the same
  decay time (Dattorro's 0.5: 1.8 s).
* **Flanger**: after the MXR M-117R (Manual, Width, Speed, Regen): a
  bucket-brigade delay (Manual 0.1–10 ms, the sweep up to 10 : 1 around it,
  triangle LFO 0.02–10 Hz), Regen 0–0.95 (the delayed signal back into the
  delay, AC coupled), Mix 0.5. Character: clean, or band-limited as a BBD's
  filters (two poles each side at 6.6 / 6.9 kHz, Boss CE-2 measurements).
* **Chorus**: after the Roland Juno-60: I = 0.513 Hz triangle, II = 0.863 Hz,
  both sweeping the delay 1.66–5.35 ms; I + II = 9.75 Hz sine, 3.3–3.7 ms;
  Custom: Rate, Delay (centre), Depth (the swing, a fraction of the delay). L and R swept in opposite phase on the
  sound. Mix 0.454 (the Juno's dry 1.0 + wet 0.83). Character as the flanger.
* **Phaser**: after the MXR Phase 90: identical first-order all-pass stages
  (4: Phase 90; 2: Phase 45; 6, 8, 12) swept by a triangle LFO (Speed
  0.05–10 Hz) between *Sweep from* (141 Hz: 24 kΩ with 47 nF) and *Sweep to*
  (3.5 kHz), the corner moving linearly with the LFO (a JFET's conductance);
  Feedback from the last stage to the first (the Block logo's R28; 0 = the
  Script logo); Mix 0.5 (two notches with four stages).
* **Echo (tape / digital)**: a Roland RE-201 Space Echo tape loop — three
  playback heads, head 1 at 69–177 ms (*Head 1 delay*: the Repeat rate), head 2
  at 1.90 ×, head 3 at 2.75 × (the measured 131–337 and 189–489 ms); *Heads*:
  the mode selector's echo positions 1, 2, 3, 2 + 3 and the head sets 1 + 2,
  1 + 3, 1 + 2 + 3 (on the unit those three add its spring reverb, not here);
  Intensity (repeats; self-oscillation near 1.2), Echo volume (the dry signal
  stays at unity), Bass / Treble (±12 dB shelves around 150 Hz / 3 kHz on the
  echoes), Wow/flutter (0.3 % at 0.5 Hz, 0.1 % at 7.5 Hz, a slow drift; one
  transport for every wire), Saturation (the record level into a soft clip),
  Tape hiss, the tape's bandwidth (8 kHz at the fastest speed, falling with
  it); or a clean **digital delay** (*Digital time* 12.5–800 ms, the Boss DD-3's range;
  Intensity = feedback). The echoes are AC coupled (tape records no DC: no
  brightness builds up on a picture).

**Audio codec (MP3, AAC…)**: the signal taken as audio through a lossy coder
and its decoder, out again. *Time base* (v0.8.142): **As audio (databend)** —
its samples are the audio samples at *Audio rate* (44.1 / 48 / 32 kHz), 1 V ×
*Level* = full scale (default −6 dB), stored as 16-bit PCM (what an audio
editor does to raw picture data); or **Real time** — the wire heard as sound
(an Audio source's L / R / Mono wires, or a picture heard as sound: averaged to
192 kHz, filtered to 48 kHz), coded at *Audio rate*, and put back at the video
rate (a FIR to 192 kHz, linear between). The coders are written here (no
ffmpeg; a picture is 14–18 million samples a second, so they run in parallel
— see ARCHITECTURE):

* **MP3** (MPEG-1 Layer III): polyphase filterbank and MDCT (long, start,
  3 short, stop windows; the aliasing butterflies), block switching on
  attacks (LAME's detector), the psychoacoustic model (ISO model 2: FFT,
  unpredictability, spreading, pre-echo control, the threshold in quiet;
  with LAME's masking offsets — tonal 17.3 dB, noise-like 8 dB, its
  low-frequency limits — measured against LAME 3.100, DECISIONS 381–382),
  the low-pass by bitrate (LAME's table, × 1.5 mono), quantisation by the standard's two loops with
  the Huffman tables' real code lengths and the scalefactors' lengths, CBR
  frames with padding, the bit reservoir (LAME 3.100's targets and buffer; it
  starts again every 32 frames from a level it can never fall below, so the
  frames code in parallel — DECISIONS 386–387), mid / side for the
  sound. Bitrates 8–320 kbps: as LAME 3.100 codes them by default (v0.8.142,
  DECISIONS 395) — below 64 kbps at a lower rate, the signal resampled there
  and back: mono from 44.1 kHz 8 kbps at 8 kHz (MPEG-2.5), 16 and 24 at 16 kHz,
  32 at 22.05, 40 at 24 kHz (MPEG-2 Layer III: one granule a frame, the
  scalefactors in partitions), 48 and 56 at 32 kHz; the sound (stereo, no
  × 1.5) up to 112 kbps. *Low-pass* off: no low-pass.
* **MP2** (MPEG-1 Layer II): 32 subbands, scalefactors and their selection
  information, the model's signal-to-mask ratios, the iterative bit allocation
  in the standard's tables (B.2a–d by rate and bitrate: subbands past 27 / 30 /
  8 / 12 get nothing). 32–192 kbps mono, 64–384 stereo.
* **AAC-LC**: MDCT 2048 / 8 × 256 (long, start, short, stop), the model (18 / 6
  dB), the bandwidth by bitrate (FFmpeg's native encoder's formula), a
  scalefactor per band, the eleven spectral codebooks with sections by a
  trellis, the scalefactor codebook, CBR with the reservoir. 8–256 kbps mono,
  16–320 stereo (any bitrate, as FFmpeg's encoder: the knob in steps of about
  a sixth of an octave).
* **NICAM-728**: the TV stereo system's coding at 32 kHz: CCITT J.17
  pre-emphasis, 14-bit samples in 1 ms blocks of 32 each sent as 10 bits with
  a scale (0–4 leading bits dropped by the block's peak), de-emphasis. The sound
  is resampled to 32 kHz (15 kHz band) and back.
* **IMA ADPCM** (4-bit, WAV blocks of 2041 samples each starting from a stored
  sample), **G.711 μ-law** and **A-law** (8-bit companding; heard as sound —
  real time, Code sound — at the telephone's 8 kHz, a 3.6 kHz band).

**Cost** (v0.8.141, DECISIONS 390–391; measured on two virtual CPUs of a Ryzen 7
7800X3D, a NTSC frame): MP3 at 32 kbps 24 ms (46 on one thread; ~93 % of it
runs in parallel), AAC at 32 kbps 29 ms, MP2 6–7 ms, NICAM 2.3 ms, IMA ADPCM
3.8 ms, G.711 1.1 ms — on the 7800X3D's 16 threads the MP3 coder needs about
7 ms a frame. (v0.8.142, DECISIONS 398: MP3 below 64 kbps costs less — fewer
samples at the lower rate — and coding the sound adds ~10 %.) Of the effects the reverb is the heaviest: (v0.8.160) in real time
6–11 ms a frame for three wires and the sound on this VM (one wire ~3 ms).

*Bitrate* stops at the codec's bitrates (v0.8.143: the face's knob, the
inspector's slider and a loaded patch always hold one of them, the one the
coder takes — MP3 LAME's 8–320 kbps, MP2 Layer II's 32–192 for one channel,
AAC its steps from 8; the stereo sound takes the nearest stereo bitrate, MP2
64–384, AAC from 16). For NICAM, IMA ADPCM and G.711 the format fixes the rate:
the knob shows it (728 kbit/s, 4 bit, 8 bit) and does nothing. With a jack the
bitrate moves frame by frame — across the picture in databend mode — each frame
at the codec's nearest bitrate. (MP3's rate — LAME's choice — follows the
knob's set position; a jack moves the bitrate within that MPEG version.)
On a picture (databend, 44.1 kHz) the colour subcarrier is at a quarter of
the audio rate (11.025 kHz): MP3 at 8–40 kbps is black and white, ever
sharper (8 kbps: a 3 kHz low-pass, ~1 MHz of picture), 48 kbps fringes the
colour, 56–96 kbps streaks it, from 128 kbps it is near clean.
*Timing*: **Frame-aligned (whole frames late)** — the decoded signal back on
the house raster, as a frame synchroniser puts it: the picture a frame late
(more in real time only for a slow coder: MP3 at 8 kbps ≈ 8 frames), the
sound with it, or as many frames as its coder's delay needs (MP3, MP2, AAC on
48 kHz sound: 2 frames, a frame behind the picture, as a coder's delay that
nothing makes up for) — or **Codec delay** (late by the coder's own delay
and buffering; the TV locks to its moved sync). *Code sound* (on by default
since v0.8.142): the programme audio (48 kHz stereo; NICAM at 32 kHz) coded
too.

## Test patterns (`pattern.rs`)
The Source module's patterns (no file loaded), each a standard signal of
broadcast or servicing test generators. A still pattern is drawn once and
reused every frame (almost no CPU); moving ones are drawn each frame.

| Pattern | What it checks |
|---|---|
| SMPTE colour bars (EG 1) | 75 % bars, reverse blue bars, −I / 100 % white / +Q, PLUGE (−4 / 0 / +4 %) |
| EBU colour bars 100/0/75/0 | PAL / SECAM levels: 100 % white, 75 % colours |
| 75 % bars over red | bars with a 75 % red field below (Tektronix): chroma level, SECAM / chroma noise |
| Philips PM5544 circle | grid, castellations, ±(R − Y) / ±(B − Y) blocks, line-alternating R − Y (PAL V switch), 75 % bars, white / black step with needle, centre cross, 0.8 – 4.8 MHz gratings, grey steps, red-on-yellow colour step; **moving:** PM5644-style clock (time since start) and a PT8633-style moving bar (live / frozen check) |
| ColorChecker (24 patches) | the camera-calibration chart (sRGB averages): skin tones, foliage, sky, primaries, greys |
| Keyed rainbow | servicing generator: subcarrier one line frequency off, keyed into bars 30° apart (bar 3 = R − Y, 6 = B − Y, 9 = −(R − Y)); on a 15 % pedestal |
| Modulated 5-step staircase | 20 % chroma at burst phase on 0 … 100 % steps: differential gain / phase |
| Red field 75 % | chroma noise, SECAM fire |
| Purity fields | **moving:** 100 % red, green, blue, white, 2 s each |
| PLUGE, 5-step grey scale, multiburst, line sweep 0–6 MHz, pulse & bar (2T), window | black level, transfer, frequency response, transients, streaking |
| Convergence | crosshatch + dots |
| Zone plate / moving zone plate | 2-D frequency response; **moving:** rings flow outwards (¼ cycle per frame): temporal aliasing, interlace |
| APL bounce | **moving:** flat field 10 % / 90 % alternating each second: clamps, AGC, AC coupling |
| AV sync | **moving:** white flash on the first frame of each second with a 1 kHz beep (−12 dBFS) for that frame; a marker steps one box per frame |
| Black burst, flat field 50 % | |

Moving patterns follow the source clock field by field (interlaced motion).

## Standards
NTSC-M, NTSC-J, NTSC-4.43, PAL-B/G, PAL-I, PAL-M, PAL-N (Nc), SECAM-B/G,
SECAM-D/K, SECAM-L — exact subcarrier rationals (4-field NTSC, 8-field PAL),
full vertical interval, Bruch blanking, SECAM FM chroma with pre-emphasis and
back-porch identification.

**Several standards in one patch.** The top bar's **Start** standard is the
one modules run in by default. A **Standards converter** module changes it
for everything after it: e.g. Source (NTSC) → effects → converter (PAL) →
more effects (now 625 lines / 50 fields) → converter (SECAM-L) → TV. Each
standard runs on its own clock (sample rate, lines, frame rate); the TV
shows whatever standard reaches it, and the receiver follows. Modules find
their standard by themselves: a module takes its main (or first) signal
input's standard; a module without signal inputs (generators, LFOs,
sources) takes the standard of the modules it feeds when they agree,
otherwise the starting one. When a patch uses several standards each module
shows its standard above its header (blue NTSC, green PAL, pink SECAM). A
module whose standard changes starts over in the new one.

A cable between modules of different standards (no converter) carries the
signal by time: the other standard's samples are interpolated at this
standard's sample times. LFOs, envelopes and other control signals come
across intact; video comes across with its lines and fields wherever the
two clocks put them — like feeding a set the wrong standard.

**Standards converter** settings: *Output standard*; *Frame-rate
conversion* — drop / repeat fields (the latest field at each output field's
moment), nearest field, or field blend (the two source fields either side
mixed by time: soft double images, like a cheap converter); *Output motion*
— **interlaced** (each output field its own moment, 59.94 / 50 Hz motion),
**progressive** (both fields of a frame from one moment: 29.97p / 25p
motion for everything after it) or interlaced with the **field order
reversed** (motion steps back and forth); *Picture from* — field pairs
(woven, paired within the source frame) or a single line-doubled field;
*Line conversion* — drop / repeat lines, linear or cubic; *Input Y/C
separation* — notch or comb; *Delay* (fields); *Colour*. Outputs: composite
and the picture as R, G, B. The output's vertical interval is blanked: the
converter inserts no data of its own (before v0.8.98 its encoder's
generators ran — default captions over the received ones, teletext and
ITS from nothing), and 525-line data has no place in 625 lines. *VBI data
passed (same line and colour standard)* (off by default): between
standards of the same lines and colour system (NTSC-M → NTSC-J, PAL-B/G →
PAL-I…) the received VBI lines go out with the frame they came with, as
a frame synchroniser's VBI pass; otherwise blanked. The converter decodes and re-encodes (about one
field of delay); a converter into its own standard is a frame-store
(e.g. NTSC → NTSC progressive turns 59.94i motion into 29.97p).
Cost: the modules of each standard run one standard after the other; a
converter into another standard decodes its input alongside its source
standard's modules (it reads the frames made before), and signals crossing
standards without a converter (e.g. an SDR's audio into a TV after a
converter) are resampled in parallel (v0.8.55: this made a converter into
another standard cost about three times as much as one into its own).

## Sources and timing (`feeder.rs`)
The signal is always standard interlaced video (525 lines / 59.94 fields or
625 / 50). The Source module's **Timing** decides how the source's motion is
spread over the fields:
* Progressive 29.97p / 25p — both fields from one picture (30/25 Hz motion).
* Interlaced 59.94i / 50i — each field from its own moment (60/50 Hz motion).
* Film — 23.976 fps with 3:2 pulldown (525) / 25 fps 2:2 (625).

**Every frame of a near-rate file** (v0.8.126): a file at the delivery
rate's 1000/1001 neighbour — 60 fps into 59.94 fields, 30 into 29.97, 24
into 23.976, their doubles and halves — or across the film pair (24 fps
into PAL's 25, 25 into 23.976) is played slowed or sped up by that ratio
(0.1 % for 1000/1001, 4 % for 24/25), as a telecine does: every frame is
shown once, the sound goes with it (its pitch too: 1.7 cents for
1000/1001). Before, ffmpeg's frame-rate filter dropped and repeated a 60
fps file's frames to fit 59.94 — 55 dropped and 51 repeated a minute, in
bursts. A file at any other rate is converted (frames dropped or
repeated), and those drops and repeats are counted (*Frame log* below).
The patch's generators (LFOs, oscillators, text…) work at the field rate
like a live camera; a Standards converter set to *progressive* gives
everything after it frame-rate motion. The display and recordings run at
the **capture card** rate (*Display → Capture rate*): by default the TV
signal's field rate (59.94 / 50 pictures per second), or 60, 59.94, 50, 30,
29.97, 25, 24, 23.976 fps, converted by drop / repeat or frame blend — the
only rate conversion at the end of the chain. *Display → Interlace display* chooses how
fields are combined: **Weave (every field)** (the default since v0.8.96)
pairs each new field with the previous one, across frames — the picture
changes every field, as on a CRT; **Weave (frame pairs)** shows the two
fields of each frame together (progressive sources: no combing; the picture
changes once a frame, each frame shown twice); **Bob** shows every field on
its own (line-doubled).
* Source B — second source (bars or file) on wire `b_video`, generated only
  when a module (e.g. the switcher) uses it.
* **Images** (v0.8.62): the Source opens still images and GIFs as well as
  video (*Open video / image…*; the dialog filters video, images, or both;
  dropping a file on the window works too). A still image (PNG, JPEG, BMP,
  TIFF, WebP, TGA, … — any file ffmpeg reads with its image readers) is
  decoded **once** into memory, whatever the RAM setting, and held: the
  framing (Fit / Fill / zoom / pan / crop) applies as for video, the
  picture is converted for the raster only when it changes (so a still costs
  almost nothing per frame), the *Loop* setting does not apply and the
  transport bar shows *still image* (no seek bar). A GIF plays as a clip and
  is also loaded into memory when it fits (otherwise streamed), at its time
  base rate (`tbr`, e.g. 100 Hz delays → 25 or 50 pictures/s), so every
  picture keeps its own delay; *Loop* repeats it. An animated PNG (APNG)
  is streamed (ffmpeg reports no length for it). An animated WebP needs an
  ffmpeg build that decodes those (the one tested on Linux, 6.1, does
  not: the Source then reports "ffmpeg decoded no pictures"); one that does
  plays every picture it decodes, looped. Images have no sound.
* Files: **Load video files into RAM** (*Patch settings*, saved with the
  patch, **off by default**: files are streamed from ffmpeg and framed as
  they play): the
  file is decoded once, in the background, into memory **already in the
  raster's form** (`media.rs`): ffmpeg scales, frames (Fit / Fill /
  Stretch, aspect, zoom, pan, crop, H / V size) and crops each picture straight onto the
  raster's sample grid (the active picture's samples × the picture rows,
  8-bit YUV 4:2:0), at the file's own frame rate; the sound as 48 kHz
  stereo. Playing a frame is then only converting each line's stored row
  (from its field's picture) to R, G, B — no scaling, no framer, no ffmpeg.
  Changing the framing loads the file again in the background from the
  play position (then the start) while the old framing keeps playing;
  the Source switches when the new pictures are there (a moment for a
  short file, longer for a long one). One ffmpeg per file, normal
  priority, decoding on the graphics card when it can (`-hwaccel auto`);
  the Source shows a progress bar and the time left above its face. A seek
  past what is loaded streams from ffmpeg until the memory catches up.
  Memory: about 0.54 MB per picture (NTSC; a 4-minute 30 fps file ≈ 4 GB,
  60 fps twice that). A file is loaded only if it fits in the free memory
  minus 2 GB; otherwise it is streamed and the name says why. Freed when
  no Source uses it. Off (or not fitting): ffmpeg delivers a 1280×720
  canvas live (`source.rs`) and `framing.rs` crops / zooms / pans it into
  the 704-pixel Rec.601 4:3 raster every frame (each field drawn only at
  its own lines).

* **Framing** (Source settings): Framing (Fit / Fill / Stretch), Source
  aspect, Zoom, Position X / Y, **Crop** left / right / top / bottom (the
  source picture's edges cut off first: the rest is what the framing works
  with) and **H size / V size** (the picture squashed or stretched each
  way on the raster, as a monitor's size controls). With the file in RAM
  all of it is done once while loading (no per-frame cost): a squash that
  needed a Zoom / squash / rotate module after the Source can be done here.
  A file opens in the framing set (a preset's or `--set src.mode=…`; before
  v0.8.93 a still image always opened in Fit and kept it), and a still
  image follows a framing change on the next frame (it is one picture:
  loaded again at once, no 0.4 s rest).
* **Auto-crop black bars** (Framing, a toggle, off by default): the black
  bars a file carries in its own picture — letterbox, pillarbox or both
  (a 4:3 show inside a 16:9 frame inside 4:3) — are found and cut off,
  replacing the Crop settings, so the framing works with the picture
  itself: no bars of the file's own, no picture shrunk to fit them. Found
  from a few frames at 8 points over the file, in the background
  (`autocrop.rs`): a column or row is picture if at least 4 % of its
  pixels, over all those frames, are above a tenth of the way from black
  to white, and the picture starts where 2 % of the width / height is
  picture without a break — noise in the bars or a thin bright line at an
  edge (a tape's head switching) does not stop it, a dark scene does not
  cut the picture. A second or two after a file opens the crop applies.
  With **Fit**, the picture left is then sized to fill the 4:3 screen (H
  size for one narrower than 4:3, V size for a wider one, multiplying the
  H / V size settings): no black anywhere and nothing cut off, the picture
  squeezed or stretched a little instead (a 16:9 picture: ×1.33 tall). In a folder list the next file is looked at while
  one plays, so its crop is ready when it starts. The transport bar shows
  what was found and the size used. *Fill* fills the screen by cutting the
  picture's sides (or top / bottom) instead; *Stretch* fills it anyway.
* **Folder (playlist)** (*Open folder (playlist)…*): every video file in
  the folder (by name; not the subfolders) plays once, one after the other;
  **Folder: order** *In order (by name)* or *Shuffle*; **Loop** repeats the
  list (the folder read again, a shuffle shuffled again; off: the last
  file's last picture stays). The transport bar shows ⏮ / ⏭ (previous /
  next), *position / count* and the file's name, beside its seek bar.
  The next file is opened ahead of time in its own thread (its first
  picture and sound decoded), so the change costs the patch nothing
  extra; opening it in the patch's frame (before v0.8.84) stopped the whole
  synth for ¼ s or more at every change (the 800 % peaks). ⏮ and a jump elsewhere still open the file
  on the spot.

## Audio reactivity, corner pin, 3D, quad fader

**Spectrum bands** (`spectrum`, v0.8.88). Listens like the envelope
follower (the sound a cable carries, or its voltage; channel, gain) and
splits it into eight log-spaced bands (*from* / *to*, 2- or 4-pole
band-passes, band width, outer bands open as low-pass / high-pass, tilt per
octave around 1 kHz: +3 dB evens out music's falling spectrum). Each band
has its own follower: peak or RMS, attack, release, linear or dB (range),
auto-gain per band or for all bands together (memory, max), floor, curve,
smoothing across bands, output range. Also **Loudest band** (0 = band 1 …
1 = band 8), **Centroid** (the sound's brightness, in band steps) and
**Flux** (the bands' rises: 1 = together one full scale per 10 ms; hits and
new notes). The face shows the eight meters.

**Pitch follower** (`pitch`, v0.8.88). The fundamental of the sound (YIN on
the sound decimated to 12 kHz; lowest / highest pitch, periodicity
threshold, silence level): **Pitch** (log scale from lowest to highest pitch
onto the output range; glide), **Note** (the same quantised to a scale:
chromatic, major, natural minor, major / minor pentatonic, blues; root, A4
tuning), **Pitch class** (C = 0 … B = 11/12: drive a hue with it),
**Hz ÷1000**, **Confidence**, **Gate** (voiced and above the silence level),
**Note on** (a pulse per new note; notes shorter than *shortest note*
ignored), **Level**. Unvoiced sound holds the last pitch (or drops it). The
face shows the note, a cents meter and the confidence.

**Envelope follower / beat** (`envf`). It listens to the sound a cable
carries — patch an Audio source's output (or a video Source's R) into **In**
— or, with *Listen to: Cable voltage*, to the cable's own signal (an LFO, a
VCR's Audio out…; **In R** for a second channel). Channel: mono, left,
right or side (L − R). Everything is computed at 48 kHz and brought to the
video rate. Outputs:

* **Env**: the level of the chosen **Band** — full, bass (below the bass /
  mids split, 200 Hz), mids, highs (above the mids / highs split, 2.5 kHz)
  or a custom band-pass (centre, Q). Detector peak or RMS (window);
  attack, hold, release; linear or decibels (dB range); **auto-gain**
  (divides by a slowly falling peak: quiet and loud songs both use the
  whole range; memory in s; *Auto-gain max* limits the lift, dB, so quiet
  passages and the noise floor are not pulled up to full scale); floor (subtracted), curve (exponent), invert,
  output min / max (V). **Low / Mid / High**: the three bands, shaped the
  same way, always available.
* **Gate**: Env above the threshold (hysteresis; it always closes on
  silence, even with the threshold at 0); the face draws the threshold on
  the Env meter.
* **Onset**: a pulse (pulse width) on each hit: the rise of the band's
  amplitude over its recent average, relative to the whole sound's level,
  above an adaptive threshold (sensitivity), at most one per minimum
  interval; onset band full / bass / mids / highs / all bands.
* **Beat sync**: the beat clock's pulse — **Clock ×** 1/8 … 8 per beat
  (1/4 = one per bar of four) — with **Beat ramp** (0 → 1 over each clock
  period), **Bar** (a pulse every *beats per bar*) and **BPM ÷100** (volts:
  1.28 V = 128 BPM). Tempo: **Detect** (autocorrelation of the onset
  strength over the last 8 s within *Detect from … up to* BPM, a new tempo
  taken once it persists; *Hold tempo* freezes it), **Tap** (the Tap input
  or the face's TAP button: the average of the last taps) or **Manual**
  (Manual BPM). In Detect mode Beat sync, Beat ramp, Bar and BPM stay at
  0 until a tempo is found. **Beat alignment** pulls the beat onto the music's beats
  (0 = free-running); *Phase offset* shifts it (± ½ beat). A pulse at
  **Tap / reset** in Detect / Manual puts the beat and the bar's first beat
  there; in Tap mode the first tap of a run starts the bar, the next taps
  set the tempo and the beat.
* **ADSR**: attack, decay, sustain, release (linear or exponential),
  triggered by onsets, beats, bars, the gate or the **Trig** input (held
  while high); pulse triggers hold the gate for *Gate time*; velocity
  (the level at the trigger) and retrigger from the current level or zero.
  Changing the trigger lets a held gate go (release).
* **Drive**: a 0 → 1 ramp whose speed is Drive speed × the level (the music
  drives a motion: patch it into a phase, a position, a hue).
* **Pulse timing** (v0.8.63; Onset, Beat sync and Bar): **Whole frames**
  (default) — each pulse is high for whole frames: the pulse width
  rounded to frames, at least one, from the start of the frame its event
  falls in (up to a frame early). Every module sees every pulse, also the
  ones that look at one moment of the frame (an Oscilloscope line, a
  parameter read once per frame, a picture effect's trigger). A new event
  while a pulse is high cuts it: one low frame, then its own pulse (an
  edge per event, at most a frame late; faster than half the frame rate,
  some merge). **Exact** — the pulse starts at the event's audio time and
  lasts the pulse width: a band of lines within a frame. Before v0.8.63
  this was the only form, and a reader looking at the wrong part of the
  frame saw no pulse for that beat (≈ 40 % of beats at 20 ms), although
  the face lit every one.

The face: Env (with the threshold), Low, Mid, High meters; Gate, Onset,
Beat, Bar lights; the tempo, its confidence (Detect), the beat within the
bar, ADSR and ramp bars and the TAP button (the lights follow the
module's pulse counts: none is missed between redraws, none stays lit
while paused). (The face's TAP is read once
per frame: a tap's timing is within a frame; the Tap input is exact.)
Presets that used the Audio source's old Envelope output load with an
Envelope follower in its place (fed from the Mono output, with the old
attack / release, gain and offset).

**ADSR envelope** (`adsr`, v0.8.63). A trigger pulse (rising through the
*Trigger threshold*, 0.5 V) on **Trigger / gate** starts an attack /
decay / sustain / release envelope, computed every video sample: a pulse
of any length triggers it (a beat, onset or bar pulse, an LFO square, a
sync pulse). *Mode* **Trigger**: the gate is held for *Gate time* whatever
the pulse's length; **Gate**: held while the input stays high (release
when it falls). Linear or exponential curves (the Envelope follower's
ADSR core: same shapes), retrigger from the current level or from zero;
**Velocity** (if patched): the peak is that input's level at the trigger
(0…1). **Env** goes Output min → max, **Inverted** max → min.

**Constant** (`const`, random mode v0.8.63). *Mode* **Fixed value**: the
Value (as before). **Random**: a new value on each rising edge of **Sync in
(trigger)** (through 0.5 V) and / or at the *Auto rate* (Hz, 0 = Sync in
only), uniform between *Min* and *Max*; *Steps* ≥ 2: one of that many
evenly spaced levels, never the same one twice running; *Glide* (ms)
slides to the new value; *Seed* picks the sequence (the same seed repeats
it: a draw is a hash of the seed and the draw count).

**Corner pin** (`cornerpin`). The R, G, B picture placed on any four
corners over BG R, G, B. Drag the corners on the face (a corner; an edge:
its two corners; inside: the whole shape — moved as one, stopping at the
view's edge; Shift: fine; double-click a
corner: back to the frame's corner); the orange outline is the live shape
when the corner knobs are modulated. Mapping **Perspective** (a flat
surface seen at an angle: straight lines stay straight) or **Bilinear**
(each corner pulled freely). Direction **Unpin**: the corners' area of the
picture stretched back to the full frame (flatten a screen filmed at an
angle). Source crop; content zoom, X / Y, rotation (90° steps), flip; what
shows beyond the picture's edges (transparent, tiled, mirror-tiled, edge
pixels). Edge softness (px, anti-aliasing / feather), opacity, blend (over,
add, multiply, screen, difference), background (BG inputs, black, the
unpinned picture), quality (bilinear, 2×2 supersampled). **Alignment
grid**: a grid (cells, line width, brightness) and / or outline drawn on
the shape, for lining a picture up with a surface or a projection. Key:
the shape's matte.

**3D shape** (`shape3d`). The input pictures on a shape: plane (front,
back), cube (faces 1 front, 2 right, 3 back, 4 left, 5 top, 6 bottom: six
RGB inputs), sphere, cylinder (side, top, bottom), pyramid (four sides,
base) or torus (thickness); unpatched faces show face 1 (or black, or an
orientation grid). Rotate X / Y / Z (Y turns the shape about its own
vertical axis, X tilts it towards the camera, Z rolls) and Spin X / Y / Z
(°/s), Position X / Y / Z, Size, Stretch X / Y / Z. Camera: perspective or
orthographic, field of view, distance, picture aspect 4:3 / 16:9. Texture
repeats and scroll (/s), face borders. Light: amount, azimuth, elevation,
ambient, shine; depth fade. Background: BG inputs, black or face 1. Key:
the shape's matte. Quality 2×2 smooths the edges (four times the work).
With the camera inside a shape (Position Z / Size) its inner surface
shows.

**Quad square fader** (`quadfade`). Four RGB inputs A, B, C, D at the
corners of the face's square pad (A top left, B top right, C bottom left,
D bottom right) — or at the points of a diamond (A left, B top, C right,
D bottom: vector-synth style). Drag the point (Shift: fine, double-click:
the middle) or turn / modulate **X** and **Y** (video-rate modulation
works: wipes and patterns). Law: linear, equal power (no dip in the
middle), sharp (sharpness: the nearest input dominates) or a cut. Glide
smooths the knob / pad moves; Motion (circle, figure 8, square path,
random walk; speed, size) moves the point by itself. The four weights are
outputs too (a 4-way controller). The pad's ring is the knobs' position,
the dot where the mix is.

## VCR: tape history, snags, picture controls, the panel

* **Sound (v0.8.119):** what the deck records and plays, as the tape does it.
  *Sound out*: Normal (the linear track), Auto (Hi-Fi while its carrier is
  there, else the linear track — as decks fall back: at play start until
  the servo locks, with tracking off, on a worn deck it flips between
  them), Hi-Fi only (muted when the carrier has gone 50 ms: a marginal one
  hisses and buzzes), Mix. *Record level*, *Record ALC* (on: consumer
  decks' automatic level, it pumps). **Linear track** (VHS / Betamax mono,
  U-matic two tracks, Video8 none): tape saturation (treble first), wow &
  flutter as the transport makes it (capstan, pinch roller, drum drag,
  flutter, tension wander; *Wow & flutter* is the DIN-weighted figure at
  SP, × the decks'), the gap / spacing / azimuth losses of the recorded
  wavelength made up by the deck's EQ (EP loses its treble: ~5 kHz), hiss
  through the EQ, modulation noise, drop-outs, wrong-speed playback (an EP
  tape at SP: chipmunks). **Hi-Fi:** FM carriers (VHS 1.3 / 1.7 MHz ±150
  kHz under the video; Betamax four; Video8 1.5 / 1.7) simulated as FM:
  2:1 compander, the carrier off the heads down each field (tracking:
  Hi-Fi goes before the picture does), head-switch phase jumps under the
  deck's bridging pulse, *Hi-Fi switch point* (record vs playback deck:
  buzz), threshold clicks, the old recording's carrier. The panel's RF
  envelope draws the Hi-Fi carrier (amber) and says what plays; the
  recorded spectrum shows the carriers. Audio L / R / mono in and out.
  **The heads (v0.8.123):** *Tracking*, *Linearity*, *Path err.* and the
  decks' interchange move the Hi-Fi heads off their tracks with the video
  heads (the Hi-Fi tracks are narrower: it gives up first — Auto then plays
  the linear track); *Head wear* (and the tape's age) gives less carrier,
  as it gives the picture less RF (Hi-Fi gives up nearer the track) and more
  random clogs. *Clogged head* and *Clogs*: Betamax and Video8 record the
  sound with the video heads, so a clogged head takes the sound off its
  fields (Auto falls back to the linear track; Hi-Fi only, and Video8,
  which has no linear track, chop); VHS / S-VHS have Hi-Fi heads of their
  own — a clogged video head leaves them, the random clogs strike them too
  (while one lasts Auto plays the linear track). The linear track is read
  by a fixed head: the drum's heads and tracking do not reach it.

* **Old recording in** (second composite input): the programme already on
  the tape. *Old recording left (worn erase head)* 0…1: how much of it the
  erase head left. The new FM recording overwrites most of the old FM
  (short wavelengths near the surface), the old colour-under survives
  much better: FM beat moiré, colour interference and the old picture's
  colour under the new one. Its sound (programme audio of that cable)
  stays under the linear track as much, under Hi-Fi less.
* **Print-through** (dB, −80 = off) and *Position on the reel*: the layer
  wound next to this one prints a faint, muffled echo of the sound one
  reel turn later (VHS SP: ~2.5 s near the hub … ~7.5 s on a full reel;
  slower speeds longer). Linear track only (Hi-Fi's FM carriers barely
  print). **Pre-echo** (v0.8.88, off by default): the layer on the other
  side prints the sound one turn *ahead* — heard before the sound. It
  needs the sound one turn early, so with it on the VCR's picture and
  sound leave one reel turn late (memory: ~29 MB per second of turn for
  525 lines, ~35 MB for 625 — 70–220 MB at VHS SP). *Tape stored*:
  rewound (heads out: the pre-echo is the louder one) or tails out (the
  post-echo is), *Louder echo by* (dB). **Picture ghost** (dB, −80 =
  off): the FM luma prints too, very weakly: at playback a weak co-channel
  FM interferer, a faint beat-pattern ghost of the picture one turn away
  (none where both pictures are alike), in a few track fragments per
  field, each misregistered (lines, µs) — the next layer's helical tracks
  do not line up with this one's. Memory: ~7 MB per second of turn (twice
  the turn with the pre-echo); ~4 ms per frame.
* **Tape snags** (per minute, severity): the tape slows, then the capstan
  catches up: noise bars sweep through the picture, which bends; the
  linear track's pitch dips and rises; Hi-Fi keeps its pitch but crackles
  and drops out while the heads are off-track.
* **Linear audio:** head azimuth error (treble loss with nulls), head
  clog (muffled, quieter), track drop-outs (/s; plus a creased top edge
  and shedding tape).
* **Playback picture controls:** *Picture sharpness* −1 (soft) … +1
  (sharp: halos and ringing after edges); its centre (*deck*, v0.8.117)
  is the playback deck's own edge enhancement, as the knob's detent on a
  deck (v0.8.118: standard 0.2 of the sharp half, budget and worn rental
  decks 0.3, the pro deck 0.1), so a default VHS picture has its halos and
  every dub adds its own. Noise reduction as analog decks did it
  (v0.8.121, no frame store): the *Noise canceller* (every deck had one:
  the luma's high band through a limiter at the format's own noise level
  and off the luma — fine noise goes, edges stay; VHS 1 MHz / 20 mV), and
  the *Line NR* (v0.8.122: *deck's own* — HQ on VHS / S-VHS decks, none on
  the other formats —, *off* (the Edit switch) or *manual* with *NR amount*).
  **v0.8.126: the noise reduction starts off** — the noise canceller and
  the Line NR (*off*); the user turns on what they want (owner: "All noise
  suppression off by default, let the user choose"). The Line NR, when on:
  each line pulled toward the NR's own output one line up, only the line
  difference's high band (above 0.5 MHz) and only under the *NR limiter*
  (up to 70 mV); the chroma the same against the line 1 H / 2 H up (none
  on SECAM). Luma S/N of a default VHS SP picture (a flat 50 % field
  through a default TV): 30.7 dB with both off (the default now), 38.3
  with the canceller, 43.5 with the canceller and the deck's own line NR
  (the tape's noise is set so that a deck with both reads as the decks'
  specifications, ~43–45 dB, DECISIONS 331). The *Chroma comb (crosstalk
  cancel)* stays on: it is the colour-under system's own crosstalk
  canceller (the record deck's phase rotation is made for it; every VHS
  deck has one and no switch for it), not a noise reduction — off, the
  neighbouring track's colour shows as line stripes (75 % red, NTSC: SP
  5.8 % of the saturation line to line, EP 25 %; combed 2.5 / 3.7 %).
* **Generations (dubs)** 1–8 (v0.8.126; was 1–4): the recording copied
  deck to deck that many times, each copy a whole record and playback with
  its own deck noise, losses, time base and heads. A chain of more than
  4 runs in as many strips of lines as decks (at least 48 lines each; 160
  up to 4), so on a machine with the threads every deck works at once.
  Measured on the 2-core test machine (NTSC, the module's defaults): 1
  generation 16.0 ms a frame, 8 generations 92.9 ms (with the canceller and
  the deck's line NR on: 19.4 and 119.3; the target machine is about 4×
  faster). (v0.8.126, after a critic's review) The copies before the last
  are played at the speed they were recorded at (a forced playback speed is
  the watched tape's), on tapes and heads without the watched tape's age
  and wear, an auto-tracking deck's servo settled (the tracking setting and
  the head height off, picture and Hi-Fi), each its own Hi-Fi drop-outs;
  every deck's record AGC finds the line syncs wherever the decks before
  put them (the fifth deck of a 625-line chain found none). Known: each
  copy's sound runs 5–13 ms behind its picture (the linear track's wow and
  flutter read; 43 ms over 8 copies at the defaults, up to 107 ms at the
  most wow).
* **Tape colour system "Same as output standard"** (v0.8.93): the record
  deck's own system for the output standard — on SECAM a *SECAM ÷4 deck
  (France)* or the *Multi-standard deck* records ÷4, the other decks
  MESECAM. (Before, it was always MESECAM, so a ÷4 deck pair gave no
  colour.) A ÷4 tape on a MESECAM-only deck still plays in black and
  white, as on the real machines.
* **The decks' TV systems** (v0.8.124, Decks: *Record deck's TV system*,
  *Playback deck's TV system*; DECISIONS 338): the system each deck is built
  for — *Same as the signal* / *Same as the record deck* (default), NTSC,
  PAL, SECAM, PAL-M, PAL-N. A deck of another system than what it gets:
  * a **record deck of the other field rate** (525/60 against 625/50) cannot
    lock its drum to the input's vertical sync and writes tracks at its own
    rate (an NTSC signal on a PAL deck: a track every 314.5 lines): the head
    switch, with its skew, flagging and disturbance, runs through the picture;
    its control track follows the input's frames, so on playback the capstan
    cannot lock to it — the tracking wanders, the noise bars drift, the Hi-Fi
    crackles and drops to the linear track there, the servo light stays off;
    no colour is recorded;
  * a **record deck of another colour system** (same field rate: an NTSC
    signal on a PAL-M deck) records no colour;
  * a **playback deck of the other field rate** plays the tape 1.2× (a
    625-line tape on a 525-line deck) or 0.83× as fast: lines at 18 730 Hz /
    13 125 Hz, fields of 312.5 / 262.5 lines at 60 / 50 Hz (no TV holds that
    horizontally), the contrast × 1.2 / 0.83 (its FM read faster / slower),
    no colour, the linear track's pitch × 1.2 / 0.83, the Hi-Fi's carriers
    landing in the deck's other channel (a 625-line tape's left plays out of
    a 525-line deck's right, its other channel muted; the other way round,
    the tape's right in the deck's left). Live input cannot be played faster
    than it is recorded: the picture and the sound jump back (forward) half a
    second of whole frames every few seconds;
  * a **playback deck of another colour system**: black and white.
  The status strip says which. The TV after the VCR is the signal's
  system (the patch's standards decide it).
* **U-matic low band** luma bandwidth is 3.2 MHz (250 TV lines; was
  3.5 MHz): like VHS and Betamax it does not carry teletext usably
  (S-VHS does).
* **Realism (v0.8.117, after a critic's review of the picture):**
  * *Dropout compensator* as on a deck: a detector with hysteresis (the
    RF envelope under −26 dB for 1 µs starts a dropout, over −20 dB ends
    it, held 1.5 µs more), the line above for at most 3 lines (each pass
    4 % lower), and a line more than 40 % lost left alone. Noise bars,
    pause and search bars and worn tape now show noise and streaks, not a
    mosaic of repeated picture columns; specks under 1 µs (mould) and the
    start of each dropout get through; shallower losses show as sparkling
    streaks. Dropouts go white (the RF noise rises with frequency, so with
    no carrier the demodulator lands above peak white).
  * *Head path vs tracks* (0.25 track, new): the heads never retrace the
    tracks exactly, even on the recording deck (tape tension), a bow down
    the field: a tracking error makes a noise band at a height the
    tracking control moves (the RF envelope on the panel shows it).
  * Time base: *Time-base flutter* (40 Hz – 1 kHz, 10 ns, new), jitter
    12 ns, head A/B skew 0.35 µs and flagging 0.3 µs by default (were 10 ns,
    0.25 µs, 0.15 µs; v0.8.117's 30 ns, 15 ns, 0.5 µs, 0.5 µs were a worn
    deck's): ~20 ns line to line on a vertical edge, a deck without a TBC,
    not a studio one.
  * Colour: Gaussian chroma band-passes (the same first-generation colour
    resolution, but dubs smear the colour further, as analog filters in
    series do), *Chroma delay error* (100 ns, new: colour a pixel right of
    its objects, more with every dub), the colour-under's noise +3 dB
    (VHS's streaky colour noise; +6 dB in v0.8.117).
  * Tape and heads: head wear, tape age and shedding cost 12 / 8 / 5 dB
    of C/N per unit (were 8 / 6 / 3), *Dropout rate* 0.3 /s by default.
* **The panel** (v0.8.116): every setting is on the module, along the
  signal chain (v0.8.117: the tape path and track drawings that sat
  above it are gone). RECORD (format, speeds, deck, AGC, tape
  colour, generations; the format's figures: FM deviation, colour-under,
  writing and tape speed, track pitch, luma and audio bandwidth) → TAPE →
  HEADS & TRACKING → PLAYBACK; under them TAPE HISTORY, SERVOS & TIME BASE,
  **RF ENVELOPE** (the envelope off heads A and B down the field as the
  stage computes it: tracking, skew, interchange bow, azimuth error, worn
  heads, clogs; drag it sideways: the tracking control; the tracking
  level in dB) and TRANSPORT; at the bottom SOUND and the RECORDED
  SPECTRUM (colour-under and the FM band from sync tip to peak white
  against the playback RF channel). Drawn from the stage's own functions
  (`vcr::figures`, `vcr::rf_envelope`).
  * (v0.8.120) A **status strip** above the blocks shows what the deck does
    now, from the stage's live values: the transport, the heads that play,
    servos locked / locking, what is heard (linear track, Hi-Fi, both, none,
    or "no sound made" when nothing takes Audio out), "Old left" without an
    old recording patched in, the moving transport's place in its loop.
    Settings the current state does not use are dimmed (they still work):
    the transport knobs of the other modes, the still bar on a 4-head deck,
    the linear track's (wow & flutter, azimuth, clog, drop-outs, print echo)
    while Hi-Fi plays, the Hi-Fi switch point while it does not, the whole
    sound when none is made, "Old left" with nothing patched in.
  * (v0.8.120) **Speeds**: RECORD has *Rec speed* (the format's own names:
    SP / LP / EP, Beta I / II / III, Video8 SP / LP, U-matic one speed);
    PLAYBACK has *Play speed* (as recorded — a deck follows the control
    track — or SP / LP / EP: wrong-speed playback) and *Heads* (the playback
    deck's own, 4, or 2). Patches saved before 0.8.120 (`speed` = playback,
    `rec_speed` = recorded) are converted on load. "Tape colour", "Play
    deck"; the playback caption follows the decks (SECAM ÷4, built-in TBC);
    the spectrum's names sit in a legend and its RF channel edge is the
    stage's (worn heads of the deck included).
* **Formats** (v0.8.116): the tape speed comes from each format's track
  angle (VHS 33.35 / 23.39 mm/s at SP, Betamax I 40.0, U-matic 95.3,
  Video8 14.345 / 20.051; it was a 5.5° angle for all: VHS 9 % fast,
  U-matic and Video8 10 % slow — print-through's reel turn and the audio
  head's azimuth loss follow it); U-matic's writing speed 10.26 m/s on
  525 lines (110 mm drum at 1800 rpm; was the 625-line 8.54); U-matic PAL
  low band's colour-under 685.5 kHz (was the high band's 923.8);
  Betamax II / III (525) sync tip 3.6 MHz (Beta I 3.5).
* **Search (FF)** is the constant-lag model: the deck records the input
  live, so it cannot read tape ahead of the recording; each field the
  heads cross N−1 tracks of the last N fields. The VITC read at the top of
  the field therefore advances at play speed, consistent with the picture
  (every band of it plays at 1× with its own lag). Reverse search reads
  through the stored tape and shows the VITC running backwards at ×N.
* **v0.8.120, from five critics after the sound** (DECISIONS 327):
  * Still: a 4-head deck reads the frozen track with its matching pair all
    field (no bar, no colour band); a 2-head deck's bar sits at *Still bar*.
    Search starts on a track of the head's own azimuth and the moving
    transport stays on the track grid: ×3 shows one bar, ×5 two, reverse ×3
    two (they fell on the field's edges).
  * Play start: the tape starts from rest and comes up to speed in 0.3 s
    (the bars roll through and slow), then the control-track lock; auto
    tracking always sweeps (at least 0.7 track).
  * The head-switch time-base step shows in the last lines of the field.
  * A crease on the tape's lower edge (control track) damages the start of
    the field — the last lines before vertical sync and the vertical
    interval — and kicks the servo; on the upper edge (sound track) the
    bottom of the picture and the linear track. Full crease: 34–54 dB.
  * Levels: a pass returns sync and picture within 1 % (the record AGC
    lost ~3 % a pass, and read playback noise as amplitude); copy-
    protection AGC pulses still darken the recording.
  * S-VHS and the Pro editing deck comb-filter a composite input at record
    (NTSC 1 H, PAL 2 H): S-VHS keeps 3 MHz (−0.8 dB, was −11).
  * *Y/C delay* to a fraction of a sample: 100 ns is 100 ns (it read 14).

## LaserDisc: the disc, the player, the face

The LaserDisc module (`laserdisc`) cuts the composite signal onto a
LaserVision disc and plays it back. The full composite frequency-modulates
a carrier (NTSC 7.6 MHz sync tip … 9.3 MHz peak white; PAL 6.76 … 7.9 MHz);
the two FM sound carriers (NTSC 2.30 / 2.81 MHz, PAL 0.68 / 1.07 MHz,
±100 kHz, 75 µs) and the EFM digital sound are added and the sum is
hard-limited into the pits. The player reads the tracks through its optics,
equalises, demodulates, conceals dropouts and re-times the picture. The
model and its limits: `crates/ntsc_stages/src/laserdisc/mod.rs`; v0.8.127's
overhaul: DECISIONS 343; what is not modelled: TODO 34.

* **The face (v0.8.127; v0.8.129 controls only)**: all 24 settings, along
  the chain **DISC** (*Format*, *Digital sound (EFM) on the disc*, *CX on
  the analog sound*, *Picture numbers / codes (VBI)*, *True outer
  neighbour*, the *Position* knob) → **CONDITION** (*RF C/N*, *Crosstalk*,
  *Dropouts* and their *Length*, *Laser rot*, *Scratches* and their
  *Width*) → **PICKUP & SERVOS** (*Time base*, *RF equaliser*, *Tracking*,
  *Tilt*, *Jitter*) → **PLAYER** (*Mode*, *Dropout compensator*, *Digital
  frame memory*, *Sound out*, *CX decoder*, *Scan jump*). (v0.8.129,
  owner: the figures and notes in the blocks, the SOUND block and the disc
  seen from above went: "any debug like this has no place on a UI … Leave
  that to the settings or module TAB"; v0.8.130, owner: "Remove this": the
  RF spectrum under the blocks went too.)
  * A **status strip** shows what the player does now, from the stage's
    live values: the mode (PLAY; STILL — a track jump back each turn, or
    from the frame memory with the disc playing on; PAUSED — a CLV disc
    without a frame memory: a black screen; SCAN and its jump), the disc's
    code where the pickup reads (CAV: the picture number; CLV: the time,
    `h:mm:ss.ff`), the sound heard (analog FM, CX or not; digital; muted;
    nothing takes it).
  * Settings the current state does not use are dimmed (they still work):
    *Scan jump* out of scan, *True outer neighbour* out of play, *Jitter*
    with the digital TBC, *Digital frame memory* on CAV or out of still,
    *Sound out* unless the disc has both sounds, *CX decoder* while the
    analog sound is not heard, *CX* on a disc without analog tracks, a
    length or width with no dropouts or scratches.
  * The **inspector's Help tab (*Figures now*)** lists the figures the stage works with:
    the speed (rpm, frames a turn, m/s along the track), the side's
    playing time, the video FM carriers; the C/N at the play position, the
    RF losses a second the dropout compensator sees; the optical cut-off,
    the MTF at the carrier and the chroma sideband, the RF channel; the
    sound carriers and what plays.
* **The disc**: *Format* CAV (one frame a revolution: still and scan by
  track jumps; the neighbours are the previous and next frames) or CLV
  (constant linear velocity: 1 … 2.6 frames a revolution, the neighbours'
  pictures misaligned: beat patterns). *Position* 0 … 1 (55 … 145 mm):
  on CAV the velocity grows 2.6× outward (better MTF and C/N). *RF C/N*
  (*vcnr*, 40 … 75 dB, default 62): the carrier at blanking against the
  noise in 30 kHz at the nominal CLV velocity, as disc figures are given
  (real discs 58–63 dB); the noise is the disc's, white on the disc and
  read through the optics, over the electronics' floor 30 dB under it.
  Measured (a flat 50 IRE field, unweighted, re 100 IRE): NTSC CLV 39.9 dB,
  CAV 43.0 (82 mm) … 45.2 (141 mm); PAL CLV 38.1, CAV 40.9 … 43.3. Presets
  saved with the old `cnr` (15 MHz) load as `vcnr` = `cnr` + 27 dB.
  *Crosstalk* (on track), *True outer neighbour* (the programme delayed a
  whole number of lines, at least a revolution; otherwise the outer
  neighbour is an earlier track, no extra delay). *Tracking* (track
  pitches: crosstalk, the neighbours' sound carriers interfere) and *Tilt*
  (coma: MTF loss, asymmetric crosstalk).
* **Defects** are things on the disc: a layer defect lies across as many
  tracks as its size covers (CAV: the same place in as many frames);
  *Dropouts* (a second at the nominal velocity) and their *Length*.
  *Laser rot*: patches fixed on the disc and its edges, the C/N falling
  there, specks of short dropouts (sparkles) and growing dropouts.
  *Scratches* on the surface are out of focus: an RF dip once a revolution
  at a fixed angle (CAV: a fixed place in the picture), a dropout only
  when wider than ~0.35 mm (a 150 µm one: −3 dB).
* **The disc's codes** (*Picture numbers / codes*; IEC 60857 / 60856): the
  programme status code on line 16 (CX flag, sound mode), CAV picture
  numbers on lines 17 / 18 and the chapter on the second field's; CLV the
  picture number on the first field's 16, the time on 17 / 18, the CLV
  code and the chapter on the second field; the NTSC white flag on line 11
  (CAV). Biphase, 2 µs cells, from 0.188 H (the status code 0.172 H).
* **Player**: *Mode* Play / Still frame / Scan. A CAV still is a track
  jump back each turn (the frame before the one played); a CLV still
  needs the *Digital frame memory* (the last frame played, the disc
  playing on, its sound heard); without it (or with nothing played yet)
  the player pauses: a black screen, synced (the programme's syncs and
  burst on the output's timing; SECAM's rest carrier), the sound muted.
  NTSC colour framing: a frame shown an odd number of frames on has its
  chroma inverted back, as players do. *Scan jump* (tracks a jump). *Time
  base*: "Analog (mirror / CCD servo)" leaves *Jitter* (10 ns by default:
  an H-sync and burst servo's residue); "Digital TBC" re-clocks the
  picture. *RF equaliser*, *Dropout compensator* (the line 2H above; PAL
  with its chroma inverted; losses from 0.3 µs; a loss longer than 2H
  repeats the last good line).
* **Sound**: the analog FM carriers with 75 µs pre-emphasis and **CX**
  (*CX on the analog sound*; 14 dB, Pioneer's figures: the knee 28 dB under
  the 0 dB reference, calibrated on 1 kHz tones ±0.3 dB); *CX decoder*
  Auto (the disc's status code; with no codes, off) / On / Off — a mismatch
  (On for a disc without CX, Off for one with it) expands or compresses the
  sound by up to 14 dB. The digital sound is the CD
  master (20 kHz, 16 bits, triangular dither), error-free. *Sound out*
  Analog / Digital / Auto (digital when on the disc; the default). The
  sound without CX re the 0 dB reference: NTSC 59 dB, PAL 67 dB (CX: 14
  dB more). The module makes its sound only when something takes it (as
  CATV and the VCR).

## Satellite FM link: the link, the face

The satellite FM link (`satellite`) is an analog FM-TV link from the
uplink earth station through a transponder to a TVRO receiver (C or Ku
band: Intelsat, US C-band, Astra, Eutelsat). The whole baseband — the
composite with CCIR 405 pre-emphasis, the energy dispersal triangle and the
FM sound subcarriers — frequency-modulates one carrier, simulated in
complex baseband at 2–4× the sample rate; the FM threshold, sparklies and
streaks come out of the discriminator by themselves. The model and its
limits: `crates/ntsc_stages/src/satellite.rs`; v0.8.130's remaster:
DECISIONS 346; not modelled: TODO 35.

* **The face (v0.8.130)**: all 31 settings, controls only, near-square
  (502 × 450 px; owner: "stop making these … so wide"), the link snaking
  through five blocks: **UPLINK** (*Sound* subcarriers, *CCIR 405*
  pre-emphasis, the sound's *Emph.*; *Deviation*, *Dispersal*, *Injection*,
  *Sound dev.*, *Audio drive*) → **SATELLITE** (*Transponder* filter,
  *TWTA* AM/PM, the *Interferer* and its *Offset*), then right to left
  **DOWNLINK** (*C/N 27 MHz*, *Rain fade*, *Rain time*, *Scintill.*, *Terr.
  intf.* and its *Offset*, *Impulses*, *Imp. level*) → **DISH & LNB** (*LNB*
  band, *Wind sway*, *Sway rate*, *PN @10 kHz*, *LNB offset*, *LNB drift*),
  and across the bottom **RECEIVER** (*IF filter*, *Polarity set for*,
  *Oversampling*, *Clamp*, *Mute below*). Settings with nothing to act on are
  dimmed (they still work; not while a cable modulates their partner): the
  rain's time with no rain, the sway's rate with no sway, an interferer's
  offset with it off, the impulses' level with none. The inspector's
  **Help tab** (*Figures now*) has the figures: the carrier's Carson bandwidth against the
  narrower filter (inside / at the edge / truncated), the C/N in the
  receiver's IF and its margin over the FM threshold (10 dB) — clear sky and
  at the deepest fade the settings allow —, the receiver's own C/N estimate
  while it runs (and its mute), the sound (the driven deviation against the
  receiver's ±70 kHz channel), the LNB and the receiver's polarity, the
  simulated RF rate.
* **C/N** (*C/N 27 MHz*, key `cnr27_db`) is the clear-sky C/N in 27 MHz (the
  EBU / WARC-77 reference; v0.8.130 — before, `cnr_db` was the C/N in the
  receiver's IF, so a narrow IF only truncated; presets migrate to the same
  C/N in their IF, cables and modulation depths kept). The noise in the IF
  goes with its width: an 18 MHz IF has 1.8 dB more C/N than 27 MHz, 36 MHz
  1.2 dB less. Above threshold the picture's noise is the noise density's,
  the same for every IF. Near threshold the 18 MHz IF clicks far less on
  grey and lightly coloured areas, but truncates the carrier's swings on
  saturated colours (more sparklies there than at 27 MHz, torn edges, and
  clicks in a 7.20 MHz sound channel): a real receiver's trade.
* **The discriminator** (v0.8.130) works on the IF signal interpolated 2×:
  at the RF rate (≈ 1.2 × the IF) a carrier swinging near the IF's edge
  wrapped into false clicks from 12–13 dB and clicks inside one sample were
  lost; now none above threshold. *Oversampling* 3× / 4× brings the deepest
  threshold closer still (at its cost).
* **Transponder**: the IMUX's raised-cosine edges and (v0.8.130) a
  self-equalised filter's group delay (rising at the band edges); the
  *TWTA*'s AM/PM turns the envelope ripple the IMUX makes of the carrier's
  swings back into phase — small inside a 36 MHz transponder (as on real
  links), more with a narrow one (26 MHz: Astra's, appended) and a high
  deviation. The **interferer** (cross-pol / adjacent transponder) is another
  FM-TV carrier through its own transponder, up to ±20 MHz off (it was
  clamped to ±14.5 MHz and folded).
* **Rain** (v0.8.130) also raises the system's noise temperature (sky noise
  ≈ 275 K × the absorbed fraction; C band ≈ 75 K, Ku ≈ 150 K by the *LNB*
  setting): a 3 dB Ku fade costs ≈ 5.8 dB of C/N. *LNB drift* wanders over ≈
  2 minutes (thermal; 30 s before). The receiver noise follows an *LNB
  offset* (it stayed centred on the carrier).
* **LNB band and polarity** (v0.8.130): a C-band LNB's local oscillator
  (5.15 GHz) is above the signal, so everything it converts comes out
  mirrored (modelled as the received signal conjugated); a Ku-band LNB's is
  below. The receiver's polarity — on real receivers its C / Ku band switch
  — must be *set for* the LNB's band: a mismatch gives the negative picture,
  its whites read as sync; matched, an *LNB offset* tears the opposite
  polarity in C band. The FM sound is unaffected.
* **Sound**: mono 6.80 MHz (US C band), 6.20 (US), 6.50 (Astra's main
  sound), 6.60 (Eutelsat I / II, Intelsat VA) or 6.65 MHz (the commonest in
  Europe; v0.8.130 appended), or the Wegener stereo pair 7.02 (L) / 7.20 MHz
  (R); pre-emphasis 75 µs, 50 µs (v0.8.130) or CCITT J.17, the receiver's
  de-emphasis the same; ±*Sound dev.* for full scale; the receiver's channel
  ±70 kHz. *Audio drive* over- or under-deviates the subcarriers against
  what the receiver expects. The modulator's treble droop (−1.8 dB at 12 kHz)
  is corrected (v0.8.130: flat within 0.1 dB to 15 kHz). The mute closes
  below *Mute below* (the receiver's C/N estimate in its IF). Changing the
  sound mode or emphasis, or a filter that changes the RF rate, mutes the
  sound two frames and fades it back in; the picture carries on (v0.8.130:
  a click, and four lines of 0 V on a rate change).

## Time-base corrector: the store, the reference, the face

The time-base corrector (`tbc`) is a digital frame-store TBC and frame
synchroniser of the 1990s studio kind (as the DPS-290): it digitises its input against the input's own sync, writes the lines into a
five-frame memory and reads them out on its reference with regenerated sync,
blanking and burst, the colour decoded against the input's burst and put
back on the output's subcarrier. The model: `crates/ntsc_stages/src/tbc.rs`;
v0.8.131's remaster: DECISIONS 347; not modelled: TODO 36.

* **The face (v0.8.131)**: all 30 settings, controls only, square (362 × 362
  px under the jacks; owner: "keep the UI small, tight, square/rectangle, do
  not section this ui"): thirteen lines in pairs — *Input* · *Genlock*,
  *Clock* · *Word length*, *Colour correction* · *ACC*, *Y/C vert.* · *VBI
  lines*, *Dropout comp.* · *DO from*, *DO pulse delay* · *Adv. sync*,
  *Freeze* — and three rows of knobs: *H timing*, *SC phase*, *H position*,
  *Window*, *Extra delay*, *Y/C horiz.*; *Video*, *Black*, *Chroma*, *Hue*,
  *R−Y*, *B−Y*; *NR luma*, *NR chroma*, *NR motion*, *DO level*, *Strobe*.
  Settings with nothing to act on are dimmed (they still work; not while a
  cable modulates the setting that decides): the strobe rate outside the
  strobe, the colour controls with colour correction off and under SECAM, the
  motion threshold with no noise reduction, the dropout settings with the
  compensator off (the level with only the pulse taken, the pulse's delay
  with only the level detector or nothing on *RF dropout in*), the advanced
  sync's lines with nothing on its jack. *Input* on Auto names what it took
  ("auto: S-Video"). The inspector's **Help tab** (*Figures now*): the reference measured on
  the Ref input (lines and µs after the TBC's own timing, its subcarrier) or
  why there is none, the output's timing, the input taken, the delay through
  the store, frames the synchroniser repeated or dropped, lines the dropout
  compensator patched, the colour path, the converter (clock, samples a line,
  one code in IRE and mV, where it clips, the anti-alias filter).
* **Inputs**: composite, S-Video (Y / C) and component (Y / Pb / Pr) jacks;
  *Input* Auto takes the jack carrying the sync (S-Video, then component,
  else composite), as a deck's S jack takes over from VIDEO. Y / C and
  component are stored as luma and chroma apart (no Y/C separation); the
  outputs: composite, S-Video and component, and the **advanced sync** (*Adv.
  sync out*): a 4 V composite sync 32 lines ahead of the output (or on house
  timing), for a VCR's *Ext sync in* — the deck then plays locked to it and
  the TBC's delay drops from a frame to 32 lines, as with the DPS-290 and a
  studio deck. *RF dropout in* takes a VCR's *RF dropout out* (the RF
  envelope's dropout pulse; *DO pulse delay* 1 H for decks whose pulse comes a
  line late).
* **Genlock**: *Genlock* Auto locks to a signal on the *Ref (genlock) in*
  jack (black burst or any video), else runs on its own timing; the
  reference's vertical, H edge and subcarrier are measured every frame (PAL:
  its V-switch too); losing it, the output runs on from its last timing.
  *H timing* (±4 µs) and *SC phase* (±180°) move the output against the
  reference, as a studio unit's system timing; *H position* (±1 µs) moves the
  picture against the regenerated sync.
* **Synchroniser**: each reference frame shows the newest input frame that
  began at least 2 lines before it, kept while it stays usable (a constant
  delay), else the next one (a frame repeated or dropped, counted); *Extra
  delay* adds whole frames; a frame with over 30 % of its picture lines
  without a usable sync (a deck locking up, the input lost) is not shown. *Window* (±0.5…25 µs) is how
  far a line's sync may jump before the line is taken as lost.
* **Converter**: *Clock* 4×fsc (the store's own grid), 3×fsc burst-locked or
  13.5 MHz line-locked (Rec. 601 4:2:2: the composite split into luma and
  colour differences at the converter); *Word length* 8 or 10 bits; the
  composite codes of SMPTE 244M / EBU (4:2:2: Rec. 601), what lies beyond
  the codes clips; an anti-alias filter in front (−6 dB at 0.40 of the clock;
  13.5 MHz: 0.44).
* **Colour**: *Colour correction* on decodes the chroma against each line's
  burst (velocity compensation: the phase ramped between successive bursts),
  through a 3-line adaptive comb (2-line where the colour changes, the
  band-pass alone where it changes both ways), and puts it on the output's
  subcarrier with a regenerated burst; off, the chroma passes as it came with
  its own burst (SECAM always: no burst to lock to). *ACC* sets the chroma
  level from the burst (followed over 12 lines). *Y/C vert.* (+1 … −2 lines)
  and *Y/C horiz.* (−420 … +620 ns) move the colour against the luma (a
  colour-under deck's chroma delay put right, or made).
* **Proc amp**: *Video* (±3 dB), *Black* (±20 IRE), *Chroma* (±3 dB), *Hue*
  (±30°), *R−Y* / *B−Y* balance (±10 %), on the picture only (blanking and
  sync stay the reference's).
* **Noise reduction**: recursive, against the last frame's output of the
  same line, luma and chroma apart (*NR luma*, *NR chroma*: up to 15/16 of
  the last frame kept, random noise −15 dB); the motion detector takes the
  frame difference low-passed (≈ 0.3 µs): full recursion under half of *NR
  motion*, none from it up (moving parts keep their sharpness).
* **Dropouts**: detected by level (*DO level*: below blanking by that much of
  the sync, or far above white) and / or by the deck's RF dropout pulse (*DO
  from*), patched from the line before (*Dropout comp.* line) or the frame
  before (frame; a held picture: the line before); *VBI lines* passes the
  data lines (teletext, VITS, captions) as they came.
* **Freeze**: frame, field 1, field 2 (the other field made from it), strobe
  (a new picture every *Strobe* frames) and film (3:2 for 525 lines, 2:2 for
  625: the DPS-290's film look); a held picture is the newest frame written
  whole.
* **Speed (v0.8.131)**: at its defaults the stage takes 4.5 ms a frame for
  NTSC, 5.8 ms for PAL and 5.5 ms for SECAM (a 2-core Linux test machine,
  baseline x86-64 build; 7.6 / 13.3 / 10.1 ms before the optimisation pass,
  the same output bit for bit); the 3×fsc and 13.5 MHz clocks cost ≈ 2× more
  (their resampling).

## Vision mixer: the reference, the wipe generator, the keys, the face

The vision mixer / keyer (`switcher`) is an analog composite mixer with one
mix/effects bank: A and B, cut, mix, additive and non-additive mix, wipes,
luma and chroma key, on the sampled waveform. The model:
`crates/ntsc_stages/src/switcher.rs`; v0.8.133's remaster: DECISIONS 349; not
modelled: TODO 37.

* **The face (v0.8.133)**: all 41 settings, controls only, 362 × 468 px under
  the jacks, no sections: eleven lines in pairs — *Effect* · *Auto take*,
  *Pattern* · *Direction*, *Key invert* · *Mask*, *Switch* · *Sync*, *VBI
  data* · *B timing*, *Colour framing* — and five rows of six knobs: *T-bar*,
  *Auto time*, *B H timing*, *B V offset*, *B drift*, *B SC phase*; *Soft*,
  *Border*, *Border Y*, *Border hue*, *Border sat*, *Rotation*; *Position H*,
  *Position V*, *Aspect*, *H repeats*, *V repeats*, *Modulation*; *Mod.
  waves*, *Mask left*, *Mask right*, *Mask upper*, *Mask lower*, *Mask
  soft*; *Luma clip*, *Luma gain*, *CK hue*, *CK accept*, *CK clip*, *CK
  gain*. The T-bar's words are the transition's position in effect (after a
  take the lever may sit elsewhere: the hardware's position lamps), "key on" /
  "key off" for a key. Settings with nothing to act on are dimmed (they still
  work; not while a cable modulates the setting that decides): all but
  *Effect* with nothing on B's jack or with *A (bypass)*; the T-bar and the
  take with B selected, the auto time in Cut (a take cuts at once); the
  wipe's outside a wipe — the position of a straight edge, the aspect of a
  straight or barn-door edge, the rotation of a round circle, the repeats
  along an unturned edge's own direction, the waves without modulation, the
  border's colour without a border —; the keys' outside their effect (and the
  chroma key's whole effect under SECAM), the mask's box with no mask; the data
  lines with the sync passed through; B's vertical offset while genlocked, its
  drift unless it runs free; the colour framing and the SC phase under SECAM.
  The inspector's **Help tab** (*Figures now*): what is on air (the effect in use, a cable's
  modulation taken), the take running or held, the lever detached, the key's
  coverage and what it is aimed by (B's luma range against the clip, B's
  strongest hue against the key's), the reference (the mixer's own or passed
  through), each input's burst against the reference, its PAL V-switch and the
  colour framing's turn, B's timing (early or late), the wipe's edge.
* **The reference (v0.8.133)**: in the studio mode the output's sync,
  blanking and burst are the mixer's own — the station sync generator's black
  burst at the standard's nominal timing and subcarrier phase — and both
  inputs' pictures are gated into it (the sources are timed to the mixer). A
  mistimed or jittering A shows its picture moved against the blanking, a
  burstless A decodes against the mixer's burst, and neither takes B's
  programme with it (before, A was the reference: its sync, blanking and burst
  went out). The keys and the border work on the reference's subcarrier.
  SECAM: the mixer's sync and blanking; the back porch's rest carrier (the
  receiver's line ident) comes with the picture of the source on air at the
  line's start. *Composite pass-through* switches the whole waveform, as
  before; *A (bypass)* passes A untouched.
* **Colour framing (v0.8.133)**: each input's bursts are measured against the
  reference. *Colour framing* **genlock** (default): the colour-frame sequence
  put right — NTSC's 180° from frame to frame, PAL's quarter turns and
  V-switch —, a residual SC phase error left on the picture (trimmed at the
  source, as a TBC's *SC phase*); **auto SC match**: the chroma turned exactly
  onto the reference (the old default: it hid the sources' SC trims and let a
  VCR without a TBC mix with true colours); **off**: as they come.
* **Transitions (v0.8.133)**: a mix or wipe at its ends is the bus itself
  (T = 0 A, T = 1 B whole, whatever the wipe's modifiers left on screen); in
  Cut the take cuts at once; a take from part way goes on the way T was
  going, a take while one runs holds it, the next goes on; after a take the
  lever is detached and takes over where it meets T. *Switch* vertical
  interval: cuts and effect changes at SMPTE RP 168's switching point (525
  line 10, 625 line 6, 30 µs in), a moving T taken per field.
* **Wipes (v0.8.133)**: eleven patterns (horizontal, vertical, box, circle,
  diagonal, diamond, the two barn doors, cross, corner, clock) and the
  modifiers of the period's pattern generators (the GV 1200's "position,
  aspect, rotation, and modulation", "H and V multiples"): *Position* H / V,
  *Aspect*, *Rotation*, *H* / *V repeats* (1–8 copies across / down),
  *Modulation* (wavy edges, 0–10 % of the picture height, fixed on the
  screen) and its *waves* (a picture height). A shape's size follows T alone
  (moved or turned, a corner may stay A until the bus flips at the end); the
  circle grows on the analog generator's parabola law (its radius as √T); a
  straight edge crosses the whole tile. *Direction*: normal / reverse (one
  way: back from B, A comes in the way B did) or flip-flop, plain or
  reversed (the pattern runs back: the only way before). The key signal is
  band-limited (no stair-stepped hard edges).
* **Keys (v0.8.133)**: the luma key's *clip* is its threshold (the key starts
  there, full 1 / *gain* above; inverted, on 1 − Y). The **key mask**: a box
  (*Mask left / right / upper / lower*, *Mask soft*) that stops the key inside
  it (*inhibit inside*: a garbage matte) or outside it, or forces the
  foreground on inside or outside it (*force*), on the luma and the chroma key
  (the GV 1200's box and force masks). SECAM's luma key fades and softens the
  luma alone, the chroma switched where the key is over half.
* **Source B's timing (v0.8.133)**: a genlocked B early by its *H timing* is
  read from the same frame (before, a frame late, its first frame black);
  *line-locked* holds B's picture *V offset* lines off (it no longer drifts).
* **Older patches**: a mixer saved before v0.8.133 loads flip-flopping as it
  did (*Direction* flip-flop, plain or reversed), its luma key keying where it
  did (the clip moved to the threshold), its cables' depths on *Pattern*,
  *Direction* and *Colour framing* scaled to the same steps; its *Colour
  framing* stays auto SC match where it was on (the old default).
* **Speed (v0.8.133)**: a 2-core Linux machine, baseline x86-64 build, ms a
  frame NTSC / PAL / SECAM: a cut 0.4 / 0.6 / 0.5 (the reference and the
  picture), a mix 0.35 / 0.75 / 2.2 (SECAM: its luma filtered), a wipe
  0.9–2.3 (the clock the dearest), the luma key 1.2 / 1.7 / 2.4, the chroma
  key 2.1 / 2.9; B's chroma turned (colour framing, SC phase error) adds
  1–2. The optimisation pass took the keys and SECAM's mixes 25–40 % down,
  the output the same bit for bit (SECAM's mixes but in the last bit: two
  6·10⁻²⁰ taps of the luma filter left out).

## Coax cable: the line, the ends, the equaliser, the face

The coax cable (`coax`) is a run of coaxial video cable between a source and its load; a
physical patch cable (right-click a cable) runs the same model. The model:
`crates/ntsc_stages/src/cable.rs` (*Coax cable*); v0.8.135's remaster: DECISIONS 351.

* **The face (v0.8.135)**: all seven settings, controls only, 248 × 146 px: *Cable* on a line
  of its own, *Source* · *Load* (the signal's way), *Mains*, and three knobs — *Length*, *EQ
  set for*, *Ground loop* (the last two logarithmic as *Length*: the same angle is the same
  length; at their bottom "off"). *Mains* is dimmed without a ground loop; its *auto* names
  the frequency it takes. The inspector's **Help tab** (*Figures now*): the cable (its velocity, the travel
  time, its loss at 5 MHz), the response at the load (level at DC, 1 MHz, the colour
  subcarrier, 5 MHz; 0 dB is 1 V as sent), the equaliser (its boost, matched or over / under
  by how many metres and dB at 5 MHz, at its limit, its amplifier clipping), the ends' level,
  the echoes (every so many µs, how strong before the cable's loss and at 1 MHz, inverted, a
  comb), the ground loop's buzz (mV and IRE peak to peak).
* **Cable types**: six, each from its manufacturer's sheet (Belden: attenuation table,
  conductors' DC resistance, impedance, velocity): RG-59 precision video (1505A), RG-6 CATV
  with a copper-clad steel centre (1189A: its sheet's nominal loss from 1 MHz, 1.7 times a
  copper RG-6's there), RG-58 50 Ω (8240), RG-179 thin (83264), RG-59 CCTV with a copper-clad
  steel centre (8241: twice a copper RG-59's loss at 1 MHz), RG-6 precision video (1694A).
* **The line**: each type's table gives its series resistance at every frequency (the one
  whose loss through the line's propagation constant is the sheet's; under the sheet's first
  frequency the skin effect's √f joined to the DC resistance), its inductance and capacitance
  come from its impedance and velocity; the transmission-line equations with the line's own
  impedance give the run between its ends — at low frequencies an RC line: a thin or long run
  settles slowly (300 m of RG-179 in ≈ 3 µs), its level the divider of its loop resistance.
  The response is realised minimum-phase (causal, as a real cable less its travel), its DC
  exact.
* **The travel time**: length / (velocity · c), 4.1 ns a metre for foam, 5.1 for solid PE:
  300 m of RG-59 delays the picture 1.2 µs. The subcarrier's phase through the run is the
  line's at every length (5.2° a metre on foam): two sources mixed through different lengths
  turn smoothly against each other (whole samples before v0.8.135's critics: 90° steps).
* **The ends**: the far end *75 Ω*, *open* (a loop-through left without its terminator: the
  picture and sync twice their size) or *2 × 75* (two terminations: two thirds); the source a
  back-matched *75 Ω studio* output (return loss 35 dB, as Grass Valley's distribution
  amplifiers'), a *75 Ω consumer* one (20 dB) or a *10 Ω* driver without its series
  resistor. The reflections between mismatched ends follow from the line: a 50 Ω cable
  between 75 Ω ends a 4 % ghost a round trip later, an open loop-through on a consumer output
  a 10 % one; a 10 Ω source into an open cable rings at the cable's quarter wave
  (vf·c / 4ℓ: 3.1 MHz on 20 m of RG-59).
* **The equaliser**: *EQ set for* a length of the same cable (a cable-equalising amplifier's
  dial) makes up what that length loses — its level and its highs, to 40 dB —, rolled off
  above as real ones are (a studio equaliser flat to 10 MHz, −3 dB at 30 MHz; at its 40 dB
  limit −3 dB at 5 MHz, as a long-run one): set for the run, 1 V and a flat response come
  back; set short the picture stays soft and low, set long it peaks and rings; its amplifier
  clips at its ±2 V rails (an equaliser set far too long on a thin cable).
* **The ground loop**: *Ground loop* current (RMS, as a clamp meter reads it) through the
  shield's resistance puts the mains' buzz in series with the picture, divided as the signal
  is and through the equaliser's gain (100 mA through 100 m of RG-59: ≈ 0.16 V peak to peak at
  the load). Its waveform is the current through the mains filters' capacitances: the mains'
  odd harmonics, each n times stronger (the 5th at 20 %). *Mains*: by the standard, 60 or
  50 Hz. A differential (floating-shield) input breaks the loop: the current at its bottom
  ("off").
* **In a feedback loop** (v0.8.135): the module, or a physical cable, inside a loop that runs
  in 1-sample steps runs sample by sample, bit for bit as on whole frames; a cable on the
  loop's feedback path takes the loop's one sample off its travel (the loop's delay the
  longer of the two).
* **Older patches**: the equaliser's share becomes the length it is set for (that share of
  the cable's; none: off); a length of 0 the knob's 0.1 m; the length's and the equaliser's
  modulation (linear knobs before) swing as far up at full depth.

## Generator (`encoder.rs`, `vbi/`)
Colour on/off, setup, SC-H phase, subcarrier offset, sync rise time, luma
bandwidth, extra outputs (S-Video Y/C, component Y'PbPr, RGB sync-on-green).
Colour-difference pre-filters (v0.8.93) meet the standards' masks: NTSC I
< 2 dB down at 1.3 MHz, Q −1.1 / −3.8 / −9.1 dB at 0.4 / 0.5 / 0.6 MHz (FCC
73.682(a)(20)(iii)); PAL U/V and SECAM Dr/Db −2 dB at 1.3 MHz (BT.470;
PAL-M −1 dB); before they were 6 dB down at 1.3 MHz (Q at 0.5 MHz).
VBI: NTC-7 / BT.473 test lines, EIA-608 captions, Teletext, WSS, VITC time
code, VIR (vertical interval reference, NTSC lines 19 / 282, off by default:
chroma reference at burst phase on 70 IRE 12–36 µs, 50 IRE luma reference,
7.5 IRE black reference; what a VIR-controlled receiver steers by). Copy
protection (Macrovision-style, off by default): AGC pulses
(pseudo-sync + super-white pulse pairs, optionally cycling), 2/4-line
colorstripe (NTSC), end-of-field back-porch pulses. The status panel shows
VBI reception: CC ok, teletext packets OK %, VITC time code and OK %
(VITC counts as present after a word with a good CRC in the last 2 s:
since v0.8.98 tape-smeared teletext on lines 19 / 21, whose edges the
VITC slicer re-timed into sync pairs, no longer shows "VITC 0 %").
Teletext lines are recognised by their clock run-in (a coherent 3.47 MHz
tone, at any level) and framing code, as a real data slicer does: the
signal level does not matter (since v0.8.92; before, a signal 3.5 dB hot
showed no teletext and one 3–6 dB low counted the ITS test lines as failed
packets); a line that carried teletext in recent frames and loses its
run-in (noise) counts as a lost packet; after a VHS recording (the run-in
is gone) no teletext is shown. Only fields with V locked are counted.
Since v0.8.93 a line counts as teletext only once the framing code has
confirmed a run-in in this and a recent frame: noise on an RF picture
without teletext, which now and then looks like a 3.47 MHz run-in, no
longer shows "Teletext 0 %". The caption decoder likewise qualifies the
line-21 clock run-in before it takes data (a coherent 503 kHz tone — same
phase over both halves — of plausible amplitude on its 25 IRE pedestal,
then the start bits 0 0 1): a 30 dB RF picture without captions no longer
shows noise "characters" or "CC 0 %"; real captions still decode down to
≈ 15 dB CNR (garbled, as on a real set); only valid data (good parity)
holds off the 1.5 s loss-of-data erase.

## Graphical EQ (`eq`)
Five bands of audio-style EQ on the signal (composite or synth volts at the
composite sample rate), drawn on the module face as a response curve over a
log frequency axis with the line rate (fH) and colour subcarrier (fsc)
marked.
* **Bands:** on / off, type (bell, low shelf, high shelf, low cut, high cut,
  notch, band pass, all-pass), frequency (10 Hz – 9 MHz, up to Nyquist),
  gain (±36 dB, bell and shelves), width Q (0.1–40) and, for the cuts, slope
  (6 / 12 / 24 / 48 dB per octave; Q 0.707 = Butterworth, higher = a
  resonant peak). Biquad filters in series like an analog EQ: minimum
  phase, so they also shift the phase (a bell near fsc changes the hue, a
  low cut tilts sync and blanking, resonant cuts ring).
* **On the face:** drag a point = frequency and gain (width for types
  without gain); Alt-drag, right-drag or the mouse wheel over the graph =
  width; Shift = finer; double-click = flat; Ctrl-click = on / off. The strip
  under the graph selects a band (double / right-click = on / off) and
  opens its type and slope lists. Everything is also in the inspector.
* **Where it acts:** *Lines*: everything, picture lines (the vertical
  interval passes untouched), a line range, or a single line; numbered per
  frame (1–525 / 625) or per field (the same lines in both fields). *Part
  of each line*: the whole line (sync, burst and all), the active picture
  only, or the blanking only (sync, porches, burst). The filters run on the
  whole signal all the time (as a real EQ does) and a switch puts their
  output in place of the input where the EQ acts (*Switching edge*: how
  fast the switch moves, 1 ns – 5 µs). Outside that area the input passes
  untouched (bit for bit), as it does everywhere when the EQ is flat.
* **Mix** (dry → EQ) and **output gain** act inside the area too.
  **Display:** size, ±dB range, lowest frequency shown, and an **analyzer**
  (input, output or both: averaged spectrum behind the curve, dB re a 1 V
  sine over −100…0 dB).
* Everything is modulatable. Band settings, mix and output gain follow the
  patch's **modulation rate** (below): a modulated band's filters are
  recomputed at that rate (only that band, only while it is modulated);
  where the EQ acts is read at the start of every line. A modulated band
  runs as a state-variable filter (the same response, but stable however
  fast its settings move, like an analog EQ whose pots are swept); bands
  without modulation keep their biquad filters.
* With *Digital (ideal)* receiver sync, an EQ that removes the sync (e.g. a
  steep low cut on everything) gives no picture at all; *Analog (CRT)*
  sync shows the picture rolling and tearing.
* (v0.8.123) In a 1-sample feedback loop the EQ runs sample by sample (the
  same samples as before, bit for bit): a frame of an EQ fed back into
  itself through a mixer took 0.8 s; now 39 ms (a band modulated at every
  sample: 98 ms; Linux, this machine's figures).

## Device modules
Analog devices (`crates/ntsc_stages/src/`) and picture devices (`src/image_stages/`),
used as patch-bay modules:

Each instance makes its own noise (v0.8.88): the first module of a kind
in the patch (lowest id) keeps the reference noise, every other one of
that kind re-seeds all its random sources (noise, dropouts, snags,
scratches, film grain, fixed-pattern noise, the SDR's noise and
impulses) from its id — two identical VCRs or Basic lines mixed no longer
add the same noise coherently. (Deleting the first one gives the next
one the reference noise.)

| Module | id | Models |
|---|---|---|
| Picture in picture | `pip` | (Mix) a mixer's PinP inset: size, centre X / Y, aspect, crop per edge (the box shrinks, the picture stays put), view zoom / X / Y inside the box, shape (rectangle, rounded, ellipse, diamond), edge softness, border (width, colour), drop shadow (X / Y, softness, opacity, colour), opacity; out 4 = the inset's key |
| Vision mixer / switcher + keyer | `switcher` | (v0.8.133 remaster: see *Vision mixer*) A/B cut (vertical-interval or hot), mix, wipes (eleven patterns, position / aspect / rotation / repeats / modulation), luma/chroma key with a key mask, the mixer's own sync and burst, genlocked, line-locked or unlocked source B (unlocked: *B field-slip rate*, default 0.003 Hz since v0.8.98 — B's clock ~50 ppm off, a free-running consumer source whose colour a receiver still holds; before 0.05 Hz, 830 ppm, its subcarrier 3–3.7 kHz off and B's colour killed on every TV); studio mode: *Vertical-interval data* from the programme source (default: B's captions / teletext once B is on air, A's under a key) or blanked (rebuilt from the reference, as vision mixers usually did) |
| VCR | `vcr` | VHS/S-VHS/Beta/U-matic/Video8, colour-under, FM luma, dropouts, tracking, TBE, generations, linear (mono) / Hi-Fi (stereo) audio; record/playback **deck types** (interchange errors, auto-tracking, built-in TBC, multi-standard), tape colour system (NTSC / PAL / MESECAM / SECAM ÷4) with deck colour killer, servo lock-up / CTL damage, tape condition (wear, crease, crinkle, mould, age), head wear and clogs, editing history (assemble / crash / insert edits, blank tape, leader), record AGC (reacts to copy protection), transport: play, pause, search, reverse, slow, frame advance, shuttle, wrong-speed playback; the record and playback decks' **TV systems** (another than the signal's or the tape's: no colour, an unlocked drum and capstan, a tape played 1.2× / 0.83× fast, v0.8.124); tape history (recorded over a programme at *Old recording in* with a worn erase head, sound print-through), tape snags, linear audio track damage, playback sharpness and HQ noise reduction; its panel holds every setting along the signal chain, with the RF envelope off the heads (v0.8.116) (see *VCR: tape history, snags, picture controls, the panel*) |
| TBC / proc amp | `tbc`, `procamp` | frame-store time-base corrector and frame synchroniser with regenerated sync/burst: genlock to a reference (H timing, SC phase), composite / S-Video / component in and out, the converter (4×fsc, 3×fsc, 13.5 MHz 4:2:2; 8 / 10 bit), colour correction (burst-locked, velocity compensation of any burst step per line — v0.8.93: a colour-under VCR's ≈ 40°/line no longer leaves hue ramps that a comb turns into dots) through a 3-line adaptive comb, ACC, Y/C delays, proc amp, recursive noise reduction, dropout compensation (level detector and / or a VCR's RF dropout pulse), freeze / strobe / film, the advanced sync for a VCR's Ext sync in; its face holds every setting, its figures in the inspector's Help tab (*Figures now*) (v0.8.131) (see *Time-base corrector: the store, the reference, the face*); studio proc amp |
| LaserDisc | `laserdisc` | FM disc, CAV/CLV crosstalk, laser rot, dropouts, scratches, mirror-servo vs digital TBC players, still/scan; the disc's codes (picture number / time, chapter, status, white flag), CX sound, digital (EFM) sound, the frame memory or the pause on CLV; its face holds every setting and the RF spectrum read off it (v0.8.127), its figures in the inspector's Help tab (*Figures now*) (v0.8.129) (see *LaserDisc: the disc, the player, the face*) |
| Amplifier nonlinearity (archived, v0.8.136) | `nonlinear` | DG, DP, clipping, sync/black crush |
| Group delay (archived, v0.8.136) | `group_delay` | chroma–luma delay, all-pass distortion |
| AC coupling (archived, v0.8.136) | `ac_coupling` | tilt, APL shift, clamp bounce |
| Coax cable | `coax` | (v0.8.135 remaster: see *Coax cable*) six cable types from their manufacturers' sheets through the transmission-line equations (skin effect, DC resistance, a thin cable's RC settling), the travel time to a fraction of a sample, the ends (studio / consumer / 10 Ω source; 75 Ω, open or doubled load: level and echoes, a ringing run), the equaliser set in metres (rolled off, its amplifier clipping), the ground loop's buzz through the shield; sample by sample in a feedback loop; its face holds every setting, its figures in the inspector's Help tab (*Figures now*) |
| Mains hum (archived, v0.8.136) | `hum` | hum bars, ground-loop modulation |
| Line | `basic` | gain, DC, noise, RC bandwidth, ghost |
| Satellite FM link | `satellite` | CCIR 405 emphasis, energy dispersal, FM, threshold sparklies, audio subcarriers (programme audio goes through them; *Audio drive* over-deviates them); propagation / interference: rain fade (random depth and duration), scintillation, wind sway of the dish, terrestrial interference (CW carrier at an offset and level), impulse noise (rate, level), LNB frequency offset and drift; (v0.8.130) C/N in 27 MHz, LNB band and the receiver's video polarity, rain's sky noise, the transponder's group delay, the interferer through its own transponder, the discriminator at 2× the RF rate; its face: see *Satellite FM link* |
| Cable TV plant | `catv` | headend modulator and scrambler (gated sync 6 / 10 dB with its tag on the sound carrier, SSAVI, video inversion), trunk / feeder amplifier cascade (thermal C/N, CTB, CSO, XMOD, hum, each from the amplifiers' level, count and the lineup), cable (tilt, two micro-reflections, ingress carriers), set-top converter and the TV's receiver (fine tuning, LO phase noise, envelope or PLL detector — the PLL catches the whole ±500 kHz with a frequency aid —, peak / keyed AGC, descrambler with timing error). The sound goes over the channel's aural carrier through the plant: BTSC stereo on NTSC-M / PAL-M or a mono modulator (mono FM on the other standards, AM on SECAM-L), the plant's tilt, echoes, hum and C/N on it, intercarrier or quasi-split sound IF in the set-top (intercarrier takes the picture's quadrature: a line-rate whine, more of it mistuned and with the envelope detector than the PLL), the BTSC decoder blending to mono as the C/N falls; Audio L / R / mono jacks in and out. CSO lands where the standard's channel raster puts it (6 MHz ±1.25 MHz, 7 MHz ±0.25, 8 MHz ±0.75; HRC on the carrier). Its panel holds every setting along the chain (headend → amplifiers → cable → set-top, the distortion summed into the cascade), the figures at the tap against the FCC limits (V/A 10 to 17 dB, C/N ≥ 43 dB, C/CTB and C/CSO ≥ 51 dB — 47 for the beats that fall on the visual carriers of coherent plans: CTB on IRC / HRC, CSO on HRC —, hum ≤ 3 %), the operating window (C/N and the beats over the output level: click or drag to set it) and the channel as a spectrum analyser shows it, the picture's sidebands drawn for a typical still picture (drag sideways to fine-tune) |
| RF link | `rf` | A transmitter (input clamp, white clipper, the standard's levels, power amplifier, VSB with group-delay pre-correction, ICPM), the air (echoes, an aircraft's flutter, fading, impulse noise, the antenna level against the tuner's noise figure, a co-channel station — its own programme from *Other station in* —, adjacent channels, an interfering carrier, tuner overload) and a TV's receiver (fine tuning, warm-up drift, AFT, the IF and its coils, envelope / PLL / quasi-synchronous detector, noise inverter, peak or keyed AGC, intercarrier or quasi-split sound; mono, BTSC, A2, NICAM, EIAJ); a tired receiver (IF coils, video amplifier, supply ripple). See *RF link* |
| Camera tube / CCD (archived, v0.8.116) | `camera` (picture) | lag and comet tails (soft trails: *Lag / comet softness*; stored charge at full vertical resolution), burn-in (separate build-up and recovery times — recovery 20 min by default, so ghosts linger —, softness; kept when the source loops), registration, shading, noise, CCD smear |
| Film telecine | `telecine` (picture) | film stocks (35 mm / 16 mm / Super 8, colour reversal, B&W: sharpness, contrast curve, saturation, colour balance, grain), gate weave, flicker, dust, scratches, fading, halation; the film runs at film speed (new film frame on the 3:2 cadence in 525 lines, 2:2 in 625) whatever feeds it |

**Timing contract:** every module's outputs stay line-aligned (H sync at
`lead` + k·spl). A module reports its constant processing delay through
`Stage::latency()`; the chain pads it to whole lines, so downstream modules
that gate on line timing (keyed AGC, clamps, TBC, genlock) always see a
correctly timed signal. NTSC-4.43 RF uses a B/G channel (5 MHz video,
5.5 MHz sound), as multi-standard VCRs did.

Line-type modules (cables, hum, …) are applied to every wire of an S-Video /
component / RGB connection. Composite-only devices (VCR, RF, satellite, …)
can only carry composite: after them select the TV's Composite input. The
receiver decodes the selected input connector only, like a real set's input
selector (since v0.8.92; before, a selected input with a cable missing fell
back to the Composite jack): pins with no cable carry nothing — S-Video Y
alone is a monochrome picture, C alone has no sync (no lock; no burst is
keyed without sync, so with the killer on — the default — the screen is
black, and the status hint says so since v0.8.98); component Y
alone black and white, Pb / Pr alone no sync; RGB G alone a locked green
picture, R / B without G no sync (the deflection free-runs: a torn,
rolling picture of whatever those pins carry, in colour). The status panel
names the selected input's unpatched pins and what that gives — the
Composite jack too since v0.8.93 ("Composite: Video not connected": no
signal, a blank raster; before, an unpatched Composite input was never
reported).

## Analog motion graphics
Modules after the analog effects machines (scan processors, image
processors, phosphor screens, vision-mixer pattern generators). Category
*Analog motion graphics* in the browser.

Speed settings (spin, drift, scroll, flight speed, wind, ripple / wobble
speed) change the speed of the motion from where it is: turning one speeds
up, slows down or reverses it without a jump. A cable on a speed setting
modulates the speed, read once per frame.

* **Afterglow** (`afterglow`, `phosphor.rs`): the picture drawn on a CRT
  phosphor and filmed. Phosphor types after the JEDEC / RCA tables (P1, P2,
  P4, P7, P11, P12, P19, P20, P22, P26, P31, P39, P43, Custom), each with its
  decay law: exponential (Mn / Eu / Tb activators) or an inverse power law
  with a long faint tail (zinc sulphides; modelled as n-th order kinetics,
  so a bright spot fades faster at first than a dim one), several
  components per screen (P7: blue-white flash, yellow glow for seconds — the
  trail changes colour), trap saturation, the beam's gamma (decay in linear
  light), each row excited when the beam passes it (interlaced fields half
  a frame apart), the frame showing the light emitted during it (a camera
  filming the tube; *Exposure* = its shutter: short + fast phosphor shows
  only the band just drawn), halation (light scattered in the faceplate).
  Tube: monochrome (luma excites, phosphor colours) or colour (R, G, B guns;
  P22 = colour TV). *Clear* input darkens the screen; output 4 = the trails
  alone. The model (`Phosphor`) is reusable (e.g. for the camera module).
* **Scan processor** (`scanproc.rs`, after the Rutt/Etra Scan Processor and
  Scanimate): the picture is redrawn by a beam whose deflection the module
  bends — each scan line a path of the beam, drawn with sub-pixel splats in
  linear light; a faster beam leaves less light per pixel (*Speed
  brightness*: stretched parts dim, bunched-up parts brighten, as on the
  tube); *Spot* = beam size; overlapping lines add. Intensity (Z) from the
  video (colour or monochrome) or constant. Patch into Afterglow for the
  tube's glow.
  * **Raster displacement** (`rutt`): brightness lifts the scan lines (the
    Rutt/Etra landscape): amount, source (luma / R / G / B / inverted),
    smoothing, tilt of the plane, lean, horizontal / vertical lines or mesh.
  * **Line-only / wireframe** (`scanlines`): N lines with black between,
    horizontal / vertical / grid, brightness key, scrolling lines (they
    travel over the still picture, each showing the picture where it is;
    snapped to whole rows by default — crisp, stepping a row at a time —
    or at their exact place: smooth, a line between rows shared by both).
  * **Bend / twist / ripple** (`bend`): lines bent (arc, parabola, S, V),
    twisted (angle growing down the picture) and spun, rippled sideways /
    up-down by waves (sine, triangle, square, saw) travelling at a speed.
  * **Zoom / squash / rotate** (`deflect`): the sweep ramps scaled (negative
    = flipped), rotated (sin / cos), moved, bent out of linearity; a
    squashed raster brightens, the lines stay lines.
* **Luma / colour processors** (`lumafx.rs`, after the Sandin Image
  Processor, EMS Spectron and the colourisers; per sample, no delay, every
  setting modulatable at video rate):
  * **Colour by brightness bands** (`bands`): brightness between Low and
    High cut into N bands, each a palette colour (rainbow, thermal, heat,
    Scanimate, neon, ocean, grey steps, hue span); offset, colour cycling
    (bands / s), soft band edges, keep the picture's brightness, mix.
  * **Luma folding** (`fold`): gain around a centre, bias, folded back at
    black / white (triangle, sine, wrap, reflect once); on the brightness
    (colour kept), on R, G, B, or as grey.
  * **Solarize** (`solarize`): the tone curve bent at a threshold (invert
    highlights / shadows, Λ, V), soft knee, gain; brightness or each channel.
  * **Colour background** (`matte`): solid, linear / radial / diamond wash,
    four corners, hue sweep; HSL colours, hue cycling, spin, steps.
  * **Pattern wipe** (`wipe`): A → B with 28 patterns (horizontal, vertical,
    diagonals, barn doors, corners, box, diamond, circle / ellipse, crosses,
    triangle, hexagon, star, heart, clock, fan, spiral, blinds,
    checkerboard, random squares, zigzag and wavy edges), positioner,
    aspect, rotate / spin, repeat, count, soft edge, coloured border,
    reverse; out 4 = the key.
* **Video feedback** (`feedback`, `vfeedback.rs`): a camera filming the
  monitor showing its own picture: camera zoom (tunnel in / out), roll and
  roll speed (spirals), pan X / Y, viewing angle yaw / pitch (the monitor
  seen at a slant: keystoned, the tunnel curls), flip, defocus, sharpness;
  per pass hue shift, saturation, contrast, black level, gain (> 1 blooms),
  noise; the room around the monitor; delay (frames per pass); the input
  onto the monitor by add / mix / key over / lighten; Clear input.
  **Composite in**: a composite signal as the input (decoded locked to its
  burst; replaces R, G, B; SECAM: black and white). **Dirty** (composite
  loop): each pass goes out as composite and through the monitor's decoder
  (`compsim.rs`): chroma bandwidth, luma bandwidth, noise in the signal,
  notch decoder (cross-colour, dot crawl) or line comb (hanging dots), a
  demodulation phase error (NTSC: the hue turns every pass; PAL: the delay
  line turns it into fading colour; SECAM: colour shared by two lines) — the
  picture degrades as it goes down the tunnel.
* **Echo trails** (`echo`): a recursive video delay — an echo every Delay
  frames, Decay each, moved / zoomed / turned / hue-shifted per echo,
  combined by lighten / add / mix / behind; brightness key; Clear input.
* **Drop shadow / border / outline** (`shadow`): key from the fill's
  brightness, a Matte input or the brightest channel; drop shadow (offset,
  softness, opacity, colour), border grown around the shape (width,
  softness, colour), outline only, extruded 3D shadow (steps); over the BG
  inputs (else black); out 4 = the key.
* **Generators** (`mograph.rs`):
  * **Lissajous / oscilloscope graphics** (`lissajous`): a beam moved by
    X / Y / Z oscillators (ratios, cycles per frame, phase, phase drift,
    waveform), 3D spin / tilt, size, rotate, damping (harmonograph spiral);
    or the X / Y / Z inputs in scan order (scope XY mode, Z = brightness);
    beam points, spot, intensity, speed brightness, colour (one, by depth,
    rainbow, phosphor green, amber).
  * **Moiré / interference** (`moire`): two gratings (lines, rings, spokes,
    grid, dots, spiral; frequency, angle, drift, spin, centre) combined by
    multiply / add / difference / XOR / lighten; sharpness; two colours,
    red / cyan, or rainbow.
  * **Tunnel / zoom-through** (`tunnel`): round / square / hexagon /
    diamond / star; rings, checker, spiral, segments, smooth; speed, turn,
    twist, rings, segments, vanishing point and wobble, fog or light at the
    end, hue with depth.
  * **Starfield / particle field** (`starfield`): warp (streaks), fly
    through, snow (parallax, wind), drifting particles, burst; count, speed,
    streaks, size, brightness, colours, centre, spread, twinkle.

## RF link (`rf`)

A broadcast link: a TV transmitter, the air between it and a house, and the TV set's tuner, IF,
vision detector and sound decoder. The model: `crates/ntsc_stages/src/rf.rs` with
`rf/chan.rs` (the channel's parts), `rf/stereo.rs` (BTSC, A2, EIAJ, dbx-TV), `rf/nicam.rs`;
v0.8.136's remaster: DECISIONS 356.

* **The face (v0.8.136)**: all 69 settings, controls only, 533 × 532 px, no sections: eighteen
  choice / switch lines in threes (*Sound* system · its *Programme* (stereo or dual) · *SAP*;
  the input *Clamp* · the group-delay *Pre-corr.* · the 7 MHz systems' *Raster*; the
  *Co-ch.* carriers · the interfering *Carrier*'s modulation · the *Impulses*' source; *AFT* ·
  *Detector* · *Noise inv.*; *AGC* · *Sound IF* · *Sound trap*; *Decoder* · *Mains* ·
  *Rectifier*), then six rows of nine knobs along the signal: the transmitter (sound levels re
  the standard's, AM depth, ICPM, its differential gain, the white clipper) and the front end
  (*Antenna* level, *Noise fig.*, *RF AGC* take-over); the three echoes (delay, level, phase);
  the *Channel* frequency, the *Aircraft* (its echo's level and delay as it crosses, its speed,
  how often one comes), *Fading* and its time, *Impulses* and their level; the co-channel
  station (level, offset, its picture's drift), the adjacent carriers, the interfering
  carrier and its frequency, the tuner's *Overload* point; the receiver (*Fine tune*, *LO
  drift*, the AGC's attack / release / keyed time, the detector's *RX DG*, the IF's *RX DP*,
  the *Ref. coil*); its tired parts (IF coils 1–4, the video amplifier's *LF loss*, coupling
  and ageing, the supply's *Ripple*). "off" at the impairments' bottoms, "never" at the
  overload's top; a setting with nothing to act on is dimmed (an echo's delay without its
  level, SAP without BTSC, the AM depth without L, the keyed AGC's time on peak AGC, …). The
  inspector's **Help tab** (*Figures now*): what goes on the air (the carrier's levels, the video bandwidth,
  every sound carrier and its level), the channel (C/N from the antenna level, each echo, the
  aircraft's Doppler, the fading now, the impulses), the interference (each station or carrier,
  how far the strongest is from the tuner's 1 % cross-modulation), the receiver (the tuning —
  fine, drift, AFT, where the carrier sits in the IF —, the detector — PLL locked or hunting,
  its VCO —, the noise inverter's catch, the AGC's gain, the misaligned coils, the sound
  decoder: stereo / dual / mono, NICAM's lock and error rate, or not taken).
* **Jacks**: *Video (composite) in* (the programme), *Other station in* (the co-channel
  station's own programme: its picture moves through ours; unpatched, ours delayed drifts), the
  audio L / R in and out.
* **Transmitter**: the input clamp holds every line's back porch at blanking (hum, tilt, DC
  off); the white clipper; the standard's carrier levels (negative modulation 100 / 75 / 12.5 %,
  PAL-I 76 / 20 %, L 5 % at sync); the power amplifier's curve and soft saturation; the VSB
  filter with the receiver's group delay pre-corrected (FCC on M, BT.470 on B/G); the sound
  carriers at the standard's levels (B/G −13 dB, the others −10 dB re the vision peak; A2's
  second and NICAM −20 dB, NICAM −27 dB on D/K and L), FM limited to 100 % deviation behind a
  15 kHz low-pass.
* **Sound systems** (*Sound*: Auto takes the standard's own — NTSC-M / PAL-M BTSC, NTSC-J EIAJ,
  B/G A2, I / L / D/K NICAM): BTSC (pilot at fH, L − R at 2 fH with dbx-TV, SAP at 5 fH),
  A2 (carrier 2 with its 54.69 kHz pilot and ident), NICAM-728 (EN 300 163), EIAJ (the sub
  channel FM at 2 fH, the control tone at 3.5 fH); *Programme*: stereo or two programmes (A
  left, B right; the decoder's *SAP / 2nd* plays B). Through the whole link a left-only 1 kHz
  tone comes out with the right 30 dB under it on BTSC (the picture's line-rate buzz on its
  pilot holds it there, as on sets), 64 dB on A2, 38–80 dB on EIAJ; NICAM is digital (no
  errors at a good C/N; it unmutes after 0.5 s of clean frames).
* **The air**: three echoes (fractional delays, levels in dB re the direct signal: above 0 dB a
  leading ghost), an aircraft passing every so often (its echo's delay, Doppler and level from
  where it is: flutter as it crosses), slow log-normal fading, impulse noise (traffic's
  clusters or one engine's firing), the front end's C/N (the antenna level in dBµV over the
  thermal noise and the tuner's noise figure; above the RF AGC's take-over it stays), a
  co-channel station (precision offset, or ±500 Hz off and wandering), the adjacent channels,
  an interfering carrier (CW, or AM / FM with the programme's sound: crosshatch moving with
  it), the tuner's overload (cross-modulation from the strongest unwanted signal at the mixer).
* **The receiver**: the tuning (*Fine tune*, the oscillator's warm-up drift, the AFT taking
  95 % of the offset out with a 0.3 s time constant toward the reference coil), the IF (Nyquist
  slope, the colour subcarrier on the SAW's roll-off: mistuned, the colour fades gradually;
  four stagger-tuned coils that can be off), the vision detector (*Envelope*: the diode's
  quadrature distortion; *PLL*: a TDA9800-class loop, 60 kHz wide, a frequency aid while it
  hunts — it catches the carrier from −0.3 to +1 MHz and again after an outage; *Quasi-sync*:
  one tuned circuit's reference, its phase error growing off tune), its differential gain and
  the IF's differential phase, the noise inverter (impulses past 143 % of the sync tip go to
  blanking), the AGC (peak: a release slewing in dB, L's speeding up while black reads low;
  keyed: its own time constant, each line's gain from its key window's end), the sound
  (*Intercarrier*: the picture's buzz in it; *Quasi-split*: the QSS mixer's own carrier leaves
  the line-rate whine out; L always quasi-split). Nothing taking the link's sound, its sound
  receiver rests.
* **Older patches** (before 0.8.136) open as they were: the levels, depths and amplitudes
  converted, the C/N as an antenna level, and what the old link lacked (AFT, noise inverter,
  clamp, clipper, overload, the carriers' wander) left off.

## SDR (`sdr`)
A simulated stretch of radio spectrum shown like SDR software (SDR++ /
SDRangel): spectrum line on top, waterfall scrolling down under it, the MHz
axis between. Everything on the band is one complex baseband signal
computed every frame, so stations really overlap, beat and interfere.

* **Band:** starts at *Band start* (54 MHz by default: VHF TV channels 2–6
  of the NTSC-M plan); its width is *Band width (CPU)*: 2×, 3× (default) or
  4× the video sample rate — 28.6 / 43 / 57 MHz in NTSC, 35.5 / 53 / 71 MHz
  in PAL. Wider costs proportionally more CPU.
* **Transmitters:** Video 1–8 (composite in; the left input column) and
  Audio 1–8 (any signal in: an Audio source, a VCR's Audio out, an
  oscillator…; the second column, from the middle of the module). Each
  input has its modulation drop-down right beside it. Only patched inputs
  are on the air; each has a marker (V1–V8 orange, A1–A8 cyan) that drags
  along the band. Video modes:
  * AM-VSB negative (broadcast: sync tip = 100 % carrier, white 12.5 %,
    vestigial lower sideband);
  * AM-VSB positive (System L; the receiver's AGC for positive modulation:
    *RX n TV AGC (positive modulation)* — **Black level (gated back
    porch)**, default: the porch's fixed carrier level read after every
    sync, fast and independent of the picture (US 5272531, the
    black-level detector of TDA9812-type IFs; the porch gate keyed by the
    line timing — a flywheel on the sync tips — since v0.8.98: before, it
    was placed from each line's lowest box, which on a flat tip lands
    anywhere along it, so the gate started inside the tip — row streaks,
    1.7 codes even without noise, and a black level moving with the noise;
    heavy noise still darkens the picture and streaks its rows, as an
    envelope detector and a fast keyed AGC do), or **Peak white (slow)**:
    fast attack, ≈ 0.5 s decay (a dark scene slowly brightens; the test
    lines' white bars hold it). Before v0.8.93 a per-line white peak over
    ~20 lines set the gain, so a 50 % grey field came out near white and
    dark pictures were lifted — +70 codes on the SDR demo presets);
  * AM-VSB inverted (System L′, French Band I: the channel mirrored —
    vestige above the vision carrier, video and the AM sound carrier 6.5 MHz
    below it; positive modulation);
  * AM-DSB negative / positive (both sidebands whole, no vestigial filter:
    amateur TV transmitters, early TV);
  * wideband FM (satellite / amateur TV) with deviation.
  Level; a sound carrier at the standard's offset fed from any Audio input.
  Every AM mode costs the same CPU (one sideband filter whose shape
  differs). Audio: WFM, NFM, AM, DSB, USB, LSB with level, deviation, AM
  depth, pre-emphasis (50 / 75 µs). Defaults: V1–V3 on channels 2, 4, 5,
  V4 on channel 3, V5–V8 every 6 MHz above channel 5 (V6–V8 outside the
  ×2 band); A1–A7 in the 72–76 MHz gap, A8 above channel 5's sound carrier.
  Cables into the audio column are routed round the module (whatever the
  height of the module they come from) and in over its top edge, then down
  the gap between the columns.
* **Band artefacts:** noise floor, impulse noise (rate, level), spurs /
  birdies, DC spike (LO leakage), I/Q image, multipath echo (it can move:
  *Multipath Doppler* sweeps its notches across the band, *Echo level
  flutter* / rate pulse it — an aircraft), slow fading per transmitter, RF
  gain and ADC bits (overload clips the whole band: every station
  intermodulates). (v0.8.136) All sixteen are knobs on the module's face,
  after *Band start* and the two offsets — to their right and on a second
  row (ten to a row at the Medium display, seven Small, fourteen Large):
  *Noise floor*, *Impulses*, *Imp. level*, *Spurs*, *Spur level*, *DC
  spike*, *I/Q image*, *Echo delay*, *Echo level*, *Doppler*, *Flutter*,
  *Flut. rate*, *Fading*, *Fade rate*, *RF gain*, *ADC bits* (the full
  names on hover; "off" / "none" where the band has none of it).
* **Tuner:** *Tuner frequency error* (ppm of the LO, the band centre) and a
  *Warm-up drift* reached over the *Warm-up time*: every station sits off
  its marker (receivers tuned to the markers lose them: colour / sound
  off, sideband voices shifted); *LO phase noise* (rms, bandwidth) smears
  every carrier and lifts the noise beside strong stations; *LNA IIP3*
  (dBFS; 40 = clean): strong stations make phantom stations at 2f1 − f2
  and 2f2 − f1 well below ADC overload; *Anti-alias filter*: Ideal
  (nothing from outside the band: a transmitter set beyond the band sits at
  its edge) or Real (*passband* edge, *roll-off* dB/MHz): a transmitter
  beyond the band (V / A frequency above the band width) folds in from
  the other edge — I/Q sampling wraps; it moves the same way as in-band
  stations — attenuated by the filter at its true frequency.
* **Receivers:** RX 1 → *Video out*, RX 2 → *Audio L / R* (or L only, with
  RX 3 → R: see *Stereo*). No sound rides with *Video out*: a TV plays the
  SDR's sound only through cables from *Audio L / R* into its Audio
  inputs, and RX 2 / RX 3 run only while their outputs are patched. Modes: TV AM-VSB
  neg. / pos., TV AM-VSB inv. (L′), TV AM-DSB neg. / pos. and TV FM
  (SDRangel ATV-style: an asymmetric IF filter with *opposite-band cutoff*
  = the Nyquist slope around the vision carrier and *in-band cutoff* = the
  video edge — mirrored for L′, both sides for DSB; FM deviation). PAL /
  SECAM colour needs an in-band cutoff above the colour subcarrier (≈ 5.0
  MHz B/G, 5.5 I, 6.0 L: the default 4.2 MHz suits NTSC). WFM, NFM, AM,
  DSB, USB, LSB, CW (pitch), RAW (I → L, Q → R). Filter width (SDR++
  defaults on a mode change: WFM 150 kHz, NFM 12.5, AM 10, DSB 4.6,
  USB / LSB 2.8, CW 0.2, RAW 200), squelch (on / level in dBFS),
  de-emphasis, AGC attack / decay, volume. An audio mode on RX 1 gives its
  sound on *Video out*; a TV mode on RX 2 gives the composite on the audio
  outputs (to hear it).
* **Stereo.** All on the module's face:
  * *RX 3 follows RX 2 (2nd carrier)* with the *RX 3 offset* knob (default
    0.242 MHz, the German A2 / Zweikanalton spacing): a third receiver kept
    that far from RX 2.
  * *Audio L / R*: **one stream** — RX 2 gives both (split by its stereo
    decoder when it receives FM stereo; RAW: I / Q) — or **two streams** —
    Audio L = RX 2, Audio R = RX 3 (two carriers, each heard as mono). RX 3
    only runs for two streams.
  * *Stereo TX: L input / R input*: two Audio inputs made one FM stereo
    broadcast on the L input's transmitter (its frequency, level, deviation,
    pre-emphasis; its modulation drop-down then reads *WFM stereo*, the R
    input's *R of A…*, and the R input's own transmitter is off the air).
    The multiplex is the broadcast one: (L+R) / 2, a 19 kHz pilot (10 %),
    (L−R) / 2 on a 38 kHz suppressed carrier, 15 kHz audio. With another
    modulation than WFM the pair goes out as mono (L+R) / 2.
  * A WFM receiver decodes stereo by itself when it finds the pilot
    (PLL on 19 kHz; *ST* on its chip), mono otherwise. Measured separation
    at 440 Hz: ~66 dB in PAL, ~41 dB in NTSC (its 29.97 Hz frames make the
    sound clock jitter slightly); 9 kHz: ~42 / 35 dB.
* **RX 2 follows RX 1 (sound):** pairs the receivers like a TV set's
  sound: RX 2 stays *RX 2 offset* (a knob on the module, −10…+10 MHz,
  default 4.5 MHz; 5.5 for PAL B/G, 6.0 I, 6.5 L, −6.5 L′) away from RX 1,
  so tuning RX 1 to a channel brings its sound along. Dragging RX 2 (or
  clicking the band with RX 2 selected) sets the offset; its chip shows it.
* **On the display:** top chips per receiver (click: select it; the mode
  text opens the mode list; frequency, channel power in dBFS, *SQL* while
  the squelch is closed). Drag a passband to tune, its edges to set the
  filter width (TV AM: left edge = opposite-band cutoff, right edge =
  in-band cutoff, mirrored for L′, DSB: both edges the in-band cutoff;
  USB / LSB: the outer edge); click elsewhere on the band to
  tune the selected receiver there (to the kHz; Shift-click: to the Hz).
  Passbands, edges and TX markers glide after the mouse like the knobs
  (*Knob glide* in Patch settings). Shift = 1/100 of the speed, Ctrl + Shift = 1/1000
  (zoomed in: steps of a few Hz; frequencies are stored to ~4–8 Hz near
  70 MHz); the chips then show the frequency to the Hz. Double-click a TX
  marker: the selected receiver goes exactly onto that carrier (0 Hz
  apart, what DSB / SSB need). Wheel = zoom around the mouse, right-drag =
  pan. *Display*: size, FFT size (Nuttall window), averaging, rows per
  frame, dB range, colours. **Zoomed FFT** (v0.8.88, on by default): zoomed
  in 2× or more, the spectrum and waterfall are an FFT of the visible span
  only — mixed down, decimated (÷2 binomial stages + a FIR, their droop
  divided out) by about zoom ÷ 1.25 — so narrow signals are resolved
  (bins of span ÷ FFT size) instead of magnified; each waterfall row keeps
  the span it was made for (zooming or panning re-maps older rows, black
  outside them). Up to ~5 ms per frame at 256× (decimating ~10⁶ samples
  per FFT).
* **Band in / Band out** (band cables: violet, thick; the jacks are
  hexagons — a band cable fits only band jacks). *Band in* (under Video 8)
  is the antenna input: a whole radio band in absolute power (dBm), e.g.
  another SDR's Band out or a probe of the RF field module. It
  is added to the band before everything the receiver does to it — the
  tuner error, phase noise, multipath, impulses, the LNA and the ADC —, so
  the receivers, the waterfall and the TV work on it as on the SDR's own
  stations. *Antenna → Antenna input full scale* (−10 dBm) is the power
  that reads 0 dBFS at RF gain 0 dB (a −40 dBm carrier shows −30 dBFS);
  *Antenna input gain* is an amplifier or attenuator in the lead. A band of
  another width or band start is resampled and shifted (only what falls
  into this SDR's band comes in: with the ideal anti-alias filter nothing
  from outside it, with the real one the rest folds in at the filter's
  attenuation, as transmitters beyond the band do); that path arrives
  about 4 µs late, and the cable says what happens ("×3 → ×4, −4.16 MHz ·
  4 µs"). A band from another standard carries nothing (red cable).
  *Band out* carries the SDR's transmitters as an exciter sends them
  (clean: no fading, tuner error, noise or front end; a 0 dBFS transmitter
  leaves at *Band out: level of a 0 dBFS transmitter*, −10 dBm, so a cable
  straight into another SDR's Band in gives it the same stations at the
  same dBFS), or (*Band out carries*: *What it receives*) the ADC's band
  re-sent at that level. Bypassed, the SDR passes Band in on to Band out.
* **Channels** (receiver presets; the strip at the top of the SDR): a
  channel holds everything about the three receivers — each one's
  frequency, mode, filter / TV cutoffs, squelch, de-emphasis, AGC, CW
  pitch, volume —, RX 2 / RX 3 pairing and offsets and the Audio L / R
  choice (not the band, display or transmitters). `<` `>` switch channel
  (e.g. channel 1: TV FM video with RX 2 / RX 3 on two LSB sound carriers
  as stereo; channel 2: TV AM-VSB with mono sound on RX 3). As on a TV
  set, the receivers retune: frequencies, filter widths, TV cutoffs and
  pairing offsets glide to the new channel's (*Display → Channel change
  glide*, a time constant: 90 ms by default, settled in about half a
  second; 0 = at once); modes and switches change at once.
  *Save* puts the receivers' settings into the current channel (the first
  Save makes channel 1), `+` makes a new channel from them, `×`
  (double-click) deletes the current one. `CH 2/5 *`: the receivers differ
  from the channel (Save keeps them; hover for a summary). The inspector's
  *Channels* list names, selects, reorders and deletes them. Frequencies are
  kept above the band start: a channel follows the band if it is moved.
  Saved with the patch (node data).
* A narrow passband (SSB, CW: a few pixels at a wide view) has its
  filter-width handles just outside it (small grips on the selected
  receiver), so they can be dragged without tuning the receiver.
* A mistuned TV receiver shows what a real one does: torn, rolling,
  noisy picture; a narrow in-band cutoff loses the colour.

**Squelch** (each receiver's *squelch* switch and *level*, dBFS of the
channel power, as SDR#'s / SDR++'s): opens within a few ms of a signal at
the level, closes 3 dB below it after a tail — ~30 ms after a strong
signal, up to ~200 ms after one near the level — so the end of a
transmission ends in a short burst of noise, as on a radio, and a weak,
fluttering signal is not chopped.

## Radio-waves module: RF field
A 2D, top-down radio world (walls, buildings, vegetation, antennas) whose
channels feed the SDR through band cables (design: RF_DESIGN.md). The
module **RF field (radio waves)** (Analog devices, id `rf_field`) traces
on the GPU (ray tracing cores where the graphics card has them, else a
compute version) or on the CPU, and draws a live heatmap of the field on
its face, which is also the scene editor (below: *The editor*).

* **Jacks:** Video 1–4 and Audio 1–4 feed TX antennas through built-in
  modulators — the SDR's own transmitters (AM-VSB −/+, inverted VSB,
  DSB −/+, FM video with optional sound from Audio 1–4; WFM, NFM, AM, DSB,
  USB, LSB sound), each input's carrier and modulation in the inspector
  (*Video TX k* / *Audio TX k*, the SDR's settings). Band in 1–4 feed TX
  antennas with a band cable (e.g. an SDR's Band out: its transmitters as
  an exciter sends them). Probe 1–4 are band outputs: the field at the
  probes of that jack, in absolute power, into an SDR's Band in (which
  maps dBm to dBFS: −10 dBm reads 0 dBFS). Every SDR band width works
  (×2 / ×3 / ×4): the probes' band is the module's *Band start* / *Band
  width* (the SDR's keys; at the SDR's own settings the cable is taken as
  it is, otherwise the SDR resamples it — the cable's label says so).
* **Levels are real:** a TX antenna's `dbm` is its transmitter power at
  the antenna (a full-scale modulator: the sync-tip power of a TV
  transmitter), the antenna's gain comes on top (ERP = P·G). In free space
  at the *Calibration distance* (100 m) a probe receives exactly 3D Friis
  (λ/4πd)² — 0 dBm at 55.25 MHz reads −47.3 dBm at 100 m; beyond, the 2D
  world spreads 10 dB per decade (3 dB per doubling), not 20.
* **Environmental noise** (*Environmental noise*, ITU-R P.372: quiet rural,
  rural, residential (default), city, galactic only) is added at every
  probe: man-made + galactic noise, kT0·F_a over the band, falling with
  frequency (residential: −76 dBm over a ×3 NTSC band at 54 MHz; an LNA
  `gain` on the probe raises it with the signal).
* **The scene** is the node's data (JSON, saved with the patch; edited on
  the face, see *The editor*; inspector: *Example scenes* — ghost from a
  building (the default), free space 100 m,
  a metal wall (strong ghost), knife edge, office floor, two-element array
  (two dipoles on one feed: the two-source interference pattern), parabolic
  dish (a 30 m reflector with a dipole at its focus) — and *Scene (JSON)* to
  edit and apply). Metres, x east, y north, azimuth ° CCW from
  east; walls `a`, `b`, `mat`, `t`; blocks `poly`, `mat`; regions `poly`,
  `db_m`; antennas `role` tx / rx, `type`, `pos`, `az`, `f0` (MHz, 0 = auto:
  a TX its feed's carrier, a probe the band centre), `p` (type settings),
  TX `feed` (v1–v4, a1–a4, b1–b4), `dbm`, `amp_db` (band feeds), `ph`;
  probes `out` (1–4), `gain`; reflectors `chains` (below). Unknown fields are
  kept.
* **The channel** is traced on a worker thread (never the engine), again
  whenever the scene or a setting it depends on changes, within a few
  seconds (an office floor with 6 400 paths: 1.5 s here); until the first
  trace the probes are silent. A new channel crossfades from the old one
  over a frame: dragging or editing never clicks. The face draws the scene
  (north up, grid and scale bar) and the status: paths, trace time, each
  patched probe's level and its noise.
* **Tracer** settings: *Tracer* — Auto (default: the GPU's ray tracing
  cores if the card offers them through Vulkan, else the GPU compute
  version, else the CPU), or one of GPU ray query / GPU compute / CPU
  reference; reflections, wall transmissions, diffraction order, edge
  rays, amplitude cutoff, *Max delay spread* (paths longer are dropped,
  the face says how many), the GPU's *rays per TX* (2^16) and the CPU
  tracer's own limits (*rays per TX* 2^12, *reflections* 4) that keep it
  within seconds. A path ends when its interactions have taken more than
  *Path depth* (40 dB: reflections, wall transmissions and lossy regions
  together, exactly per path) — not after a fixed count of walls: at VHF a
  plasterboard wall costs 0.15 dB, so a TX reachable only through many
  thin walls is still heard (*Wall transmissions* 16 is only a safety
  cap). *Corner-to-corner diffraction along faces* (on): the field that
  creeps along a block's sides and round its far corners (2D: no roof)
  fills the area behind a building, as an exact moment-method solution of
  a metal block does (within 2 dB on average); off, that area stays black. The face says which tracer made the channel; the GPU
  tracer runs on a graphics device of its own (not the window's), tests
  itself when it starts and, on any GPU error or a lost device, the module
  carries on with the next tracer (the inspector's GPU line says why). The
  GPU finds the same paths as the CPU at the same settings (the exact
  geometry and every coefficient are computed the same way). Auto never
  uses a software renderer (Mesa lavapipe, WARP) as a "GPU": that would
  run on the CPU cores beyond the module's share; choosing a GPU tracer
  explicitly allows it.

* **Heatmap** (on the face, under the scene; *Heatmap* group): the field
  over the whole world at one frequency (*Heatmap frequency*, an offset in
  the band like the carriers: 1.25 MHz = V1's), computed from the traced
  beams — every reflection, transmission and diffracted beam adds its
  exact field in each cell, so interference fringes, standing waves before
  walls, shadows, the fill-in behind edges and the loss through walls show
  as they are. Levels are absolute: a cell reads what an isotropic probe
  there would receive (dBm; the probes' own level at that frequency, within
  0.01 dB). *Heatmap shows*: Power (dBm, *bottom* −90 / *top* −10, the
  SDR's colour gradients), |E| (linear), Phase (hue wheel), Wave
  (animated: the wave fronts moving out, a front crossing the world in
  *Wave view* 3 s — slowed for the eye, the signal's delays stay real).
  *Heatmap of*: all TX (coherent within a feed — an array's beam, the
  fringes of two antennas on one signal; antennas on different feeds add
  in power, as independent signals do), all TX as a power sum, or one TX.
  The label on the map says what is shown, at which frequency, who drew it
  (GPU ray query / GPU compute / CPU), its size and update time; the
  colour bar its range; the pointer reads the level under it. Power,
  phase or level changes recolour at once; a scene change re-traces at
  most *Heatmap updates* (5) times per second, after the probes' channel
  (the sound and picture never wait for the heatmap). On the GPU the map
  has *Heatmap cells across (GPU)* (640: 0.25 m cells in 160 m); on the
  CPU (no graphics card, or Auto without one) at most *cells across
  (CPU)* (256), fewer when the beams would take longer than *Heatmap time
  budget (CPU)* (2 s), within the module's quarter of the machine. Each
  diffracting corner's field (the sum of its incident fields' UTD
  coefficients) is worked out once on a grid of angles and distances
  and each cell reads it there (v0.8.113: the office floor's map ~14×
  faster on the CPU; on the GPU each cell of a corner's beams does a
  lookup instead of ~36 coefficients); a room's corner lit from inside
  diffracts too (the long straight lines from the building's corners are
  gone; lines of other causes remain, see TODO 18).
  *Heatmap levels*: Auto (default: the colour range follows the field —
  its top at the strongest 0.5 % of the cells, its bottom at the weakest
  1 %, at most *top − bottom* of the Fixed range apart) or Fixed (*bottom*
  / *top* as set). *Heatmap opacity* 0.85; *Heatmap* off switches it off.

* **CPU budget** (*CPU budget*, 25 % of the machine, for all RF modules
  together): what the module takes is measured — the tracer threads by
  their own CPU clocks, the modulators, band feeds and convolution by their
  run time — and a governor holds it to the budget: the heatmap updates
  less often first, then the channel is traced at reduced quality (a
  shallower path depth, then fewer wall transmissions and reflections,
  fewer rays)
  while edits come faster than the budget allows; the face says *quality
  reduced (budget)* and shows "RF CPU x % of the machine (cap 25 %)", and a
  full-quality channel follows by itself once the edits stop. The sound
  and the picture never wait for it (the engine side is measured, never
  held). On the GPU every pass is timed (where the card offers timestamps)
  and its work is cut into submissions of ~2 ms so the window's own
  drawing never stalls; the RF passes are held to 30 % of the GPU's time.
  The inspector and the performance log list the shares and each GPU
  kernel's time.
* **Convolution** (*Convolution*): Auto (default: the CPU, unless the
  convolution alone takes more than half the budget and a graphics card
  is already in use), CPU, or GPU (one frame later: the probes' output
  then lags the input by one video frame; a frame the GPU does not finish
  in time is computed by the CPU, so none is ever missing).
* *Impulse response precursor* (160 taps): the room the band-limited
  channel keeps before each path; 160 keeps the level within 0.13 dB
  1.25 MHz from the band edges at every band width without lengthening
  the filter (32, before: up to 0.5 dB; set 512 for < 0.05 dB). All probe
  outputs carry the same bulk delay of 160 samples (2.3–5.6 µs).

**The editor (on the face).** Everything is edited on the module's face,
which can be made as large as needed: drag the handle at its lower right
corner (the size is saved with the patch; choosing a *Display size* in the
inspector goes back to that preset size). The face has a tool bar, the map
(metres, north up), a side panel and the status line:

* **Map:** grid (the step follows the zoom; the scale bar and "grid … m"
  say how much), mouse wheel = zoom about the pointer, right- or
  middle-drag (or a drag on empty ground with *Select*) = pan, *Fit* (or F)
  = the whole world again. The heatmap lies under the scene with its colour
  bar; the pointer reads its position (m), the object under it and the
  field's level there. Over the map and the panel the wheel is the face's
  (the canvas does not scroll; Ctrl+wheel still zooms the canvas).
* **Tools** (tool bar, or a key while the pointer is on the face):
  * *Select / move* (S): click selects (the panel shows its settings),
    drag moves it; Shift = 1/10 of the movement (fine), Ctrl = snap to the
    nearest vertex (a wall end, a corner, an antenna) or else to the grid.
    The selection shows its handles: drag a vertex (a wall end, a polygon
    corner; a building's corner moves the walls joined there with it), or
    the orange azimuth handle of a directional antenna / a reflector's axis
    (Ctrl or Shift: 15° steps).
  * *Wall* (W): click the points of a polyline; Shift = 15° steps from the
    last point, Ctrl = snap; double-click, Enter or right-click finishes,
    clicking the first point closes it; Backspace removes the last point,
    Esc cancels. New walls: concrete, 0.2 m (change them in the panel).
  * *Building* (B): drag (or click two corners) a rectangle — four
    concrete walls of 0.25 m whose corners are joined (L-junctions); Shift
    = a square.
  * *Block* (K): click the corners of a solid block (reflects, no
    transmission; concave shapes are fine); click the first point,
    double-click or Enter closes it.
  * *Lossy region* (L): as a block — vegetation / crowds, 0.05 dB/m to
    start with (ITU-R P.833: 0.02–0.1 dB/m in woodland at VHF).
  * *TX antenna* (T) / *Probe* (P): click places one, a drag places it and
    aims it (azimuth towards the pointer; Shift / Ctrl: 15°). A new TX is a
    dipole on Video 1 at 20 dBm; a new probe a dipole on the first free
    Probe output.
  * *Parabolic reflector* (D) / *Circular-arc reflector* (A): click places
    the reflector's vertex, a drag aims its axis (the way its concave side
    faces). A new dish is 20 m of metal with a focal length of 8 m (f/D
    0.4); then drag its vertex handle (position) or its axis handle
    (rotation) and set the rest in the panel: shape, aperture, focal length
    / radius, facets (0 = as many as keep them within λ/16 of the curve at
    the top of the band; the panel says how many that is, and warns when a
    count you set is too low), material and thickness. The map draws the
    facets the tracer uses (joints dotted) and, for a selected parabola,
    its focus (F) — an editor aid: the simulation itself knows no focus.
  * *Measure* (M): click points — the length, the delay a wave takes along
    it (ns) and its length in wavelengths at the heatmap frequency; with 3
    or more points also the excess over the straight line from the first to
    the last point (TX → wall → probe: the ghost's delay and its phase in λ).
    Double-click / Enter finishes, Esc clears.
  * *Delete* (X): click an object to delete it; with any tool, Delete /
    Backspace deletes the selection (on the face these keys edit the scene,
    never the patch).
  * Undo / redo: Ctrl+Z / Ctrl+Y (or Ctrl+Shift+Z), or the tool bar's
    buttons — every scene edit, up to 200 steps (a number dragged in the
    panel is one step); Esc during a drag puts the object back.
* **Panel:** the selected object's settings — walls / blocks / reflectors:
  material (the ITU-R P.2040 list, or *Custom ε_r / σ* which makes a
  material of the scene's own), thickness, end points; lossy regions: loss
  per metre; antennas: name, TX / probe, type (isotropic, dipole, Yagi, LPDA,
  corner, array, horn, custom table) and that type's settings, azimuth,
  design frequency (0 = auto), position; a TX's feed (Video 1–4 / Audio 1–4
  / Band in 1–4), power (dBm; for a band feed the amplifier gain in dB) and
  phase; a probe's output (Probe 1–4) and LNA gain; a TX fed by Video 1–4
  or Audio 1–4 also shows that **modulator**: its modulation (video: AM-VSB
  negative / positive, FM, System L′, AM-DSB; sound: WFM, NFM, AM, DSB, USB,
  LSB), its carrier as an absolute frequency in MHz (clamped to the band,
  whose range is shown beside it), its level, and what that modulation uses
  (FM deviation; sound carrier source and level; deviation and pre-emphasis
  for WFM / NFM; depth for AM). The modulator belongs to the feed: every TX
  on it shares it. The tool bar's **Modulators** lists all eight (which TX
  each feeds, and whether its input is patched) to set them without
  selecting an antenna. These are the module's own settings (the same as in
  the inspector); changing them changes the signal at once and never makes
  the scene be traced again (a carrier change re-weights the paths already
  traced). With nothing selected
  (or *Scene…*): the world's size (100 m to 2 km), T-junction diffraction,
  the example scenes and your own presets (*Save scene* keeps the scene
  under a name in the patch; Load / × per preset). The wheel scrolls the
  panel when its contents are longer. Below: **|H(f)|** across the band
  for the selected TX and probe (the last TX and the last probe you
  selected; the orange line marks the TX's carrier, the orange ticks on its
  frequency axis every fed modulator's carrier, V1 … A4) and the
  **power-delay profile** (the band-limited impulse response's power with
  the paths as stems), both as a CW carrier at the TX's power would be
  received (dBm; dB for a band feed).
* **Overlays:** each probe's level chip (the carriers of every
  modulator-fed TX that has a signal on its feed, power-summed, each at its
  own frequency; (v0.8.136) then *band*: the mean power the band-fed TXs
  bring, their cables' spectra through each path's |H(f)|² — before, a
  probe reached by band-fed TXs alone read "no TX signal"; a TX on an
  unpatched feed reads "(no input)" and sends nothing). A band-fed TX's
  inspector shows its cable's power and what it radiates: the cable's
  power × its *Amplifier* (a band cable carries its sender's real power: an
  SDR's Band out puts its −20 dBFS transmitter, at the −10 dBm full scale,
  out at −30 dBm — 50 dB under a built-in modulator's 100 mW TX at full
  level; the amplifier is the power amplifier a real exciter needs).
  (v0.8.136) The paths to the selected probe (from every TX, the strongest
  200 within 40 dB, coloured blue → yellow → white by power; the six
  strongest labelled with their delay and level — dBm for a modulator, dB
  re the cable for a band feed) are a debug view: *Debug: paths to the
  selected probe* in the inspector's Debug group, off by default.
* **Status line:** who traced (GPU ray query / GPU compute / CPU), the
  update time (trace + channel), the paths, the CPU (the module's engine
  share, as above modules, and the tracer workers' share of the machine),
  *quality reduced (dragging)*, *updating…*, *GPU starting*, warnings, each
  patched output's level and noise; under it the tool's hint. A red chip
  says a job failed, or hung and was abandoned by the watchdog (any channel
  or heatmap job running longer than *Job time limit*, 120 s, in the
  inspector's Tracer group: it is logged, its GPU device is replaced and
  the module starts a fresh worker by itself).
* **RF job log:** the last 200 RF job events (each update's stages and
  times, which tracer ran it, GPU fallbacks, errors, the watchdog's
  actions) are kept in `rf_log.txt` in the `logs` folder beside the program — send it with a
  report when the field misbehaves; the inspector shows its newest lines
  and the performance log the last 30.
* **Quality while dragging:** while an object (or a number in the panel)
  is dragged, the channel and the heatmap are traced at *Quality while
  dragging* (0.25: a quarter of the rays, at most 3 reflections and 2 wall
  transmissions, the heatmap at half resolution) so the map follows the
  hand; full quality follows 0.3 s after the release. The sound and the
  picture never wait for the editor, the tracer or the heatmap (the probes
  carry the reduced channel while dragging and crossfade to each new one).
  Measured here (2-core VM, one tracer thread, CPU tracer): a drag update
  of the small examples takes 2–3 ms (channel) and 6–13 ms (heatmap), the
  dish 9 / 129 ms, the office floor 0.20 / 0.33 s (full quality 1.3 /
  2.3 s); on a 16-thread machine the tracer has 4 threads.

What it computes:

* **Propagation is truly 2D:** cylindrical spreading (10 dB per decade of
  distance), ½H0 phase, calibrated to 3D Friis at the calibration
  distance (above). Vertical polarisation only (owner decision).
* **Walls** reflect and transmit as real slabs (ITU-R P.2040 materials:
  concrete, brick, plasterboard, wood, glass, ceiling board, chipboard,
  plywood, marble, floorboard, metal, water, custom ε / σ; thickness
  matters); **blocks** reflect only; **lossy regions** attenuate per metre.
* **Edges diffract** (UTD with lossy faces): shadows behind buildings and
  wall ends are filled smoothly, without jumps at the shadow edge.
* **Curved reflectors** (scene `chains`; the editor's *Parabolic* / *Arc*
  reflector tools place them):
  a dish or curved wall is built from straight facets — `shape` "parabola"
  (`aperture`, `focal` length), "arc" (`aperture`, `radius`) or "poly" (your
  own `pts`), placed with `pos` (the vertex) and `az` (the way its concave
  side faces), any wall material (`mat`, `t`; default metal). The facets
  are as many as keep them within λ/16 of the curve at the top of the band
  (`facets` 0, the default; fewer are allowed, with a warning). Each lit
  facet re-radiates the field that reaches it (physical optics: its real
  reflection coefficient, from any antenna, at any angle, through other
  walls), and all facets add up together with every other path: a dish fed
  at its focus makes a real beam (a 30 m dish at 90 MHz: 13 dB over an
  isotropic 2D antenna, 6° wide, side lobes and nulls), a feed off the focus
  squints and broadens it, a dish small against the wavelength does almost
  nothing, and nothing in the simulation knows where the focus is — it is
  just what the geometry does. The joints between facets do not diffract;
  the reflector's two rims do (the shadow behind a dish fills in from its
  edges). Paths may meet other walls before and after the reflector (wall →
  dish → probe, dish → wall → probe); one reflector bounce per path.
* **Antennas** are real arrays of vertical elements with mutual coupling:
  dipole / whip, Yagi (narrowband: detuned it loses gain and can beam
  backwards), log-periodic (flat over 2:1), corner / panel reflector,
  phased array (its beam squints off the design frequency), horn, or a
  custom pattern table (CSV: MHz, angle, dB, phase).
* **Multipath** keeps exact delays: ghosts, fringes and frequency-selective
  fading follow from the geometry.

Limits: 2D only (no heights, no ground reflection, no roofs), vertical
polarisation only, one reflector bounce per path, diffraction along a
block's back face (a third order) is not modelled, the joints of a
faceted reflector do not diffract. Built and tested on Linux with a
software GPU (Mesa lavapipe) only: the GPU ray-query tracer on real ray
tracing cores, the GPU timestamps and ~2 ms submissions on a hardware
card, the Windows thread CPU clocks (`GetThreadTimes`) and the whole
module on Windows have never been run — the inspector's GPU and RF lines
and the performance log say what the owner's machine actually does.

## Receiver (`decoder.rs`)
Input connector (composite / S-Video / component / RGB), digital or analog
CRT sync (digital = an ideal line-locked timebase: every line on its own
sync edge, an ideal V detector; analog = free-running H and V oscillators
held by a flywheel AFC and a triggered V oscillator: V-hold rolling,
H-hold tearing, VCR skew and flagging at the field top; with no sync at
all the analog set keeps scanning on its own oscillators — rolling,
tearing picture — and the digital one free-runs its flywheels once a
field has come in without sync: no signal shows the noise (before v0.8.78
a digital set that never had sync stayed black)), **sync separator
quality** (the separator in both modes: 0 = cheap old set, no noise
filter — noise spikes pass as sync and feed the AFC — slow to re-acquire
its levels; 0.5 = typical; 1 = studio, also rejects short spikes; a
better separator is never worse), clamp modes (keyed clamps with memory,
or a real AC coupling; v0.8.92), sync slicer with level re-acquisition, video gain (fixed — like a TV's AV
input — or sync-referenced AGC), notch/comb Y/C, chroma bandwidth, peaking,
burst PLL (2nd-order APC loop, v0.8.92), ACC, colour killer, crystal error, hue drift,
PAL-D, SECAM discriminator, VBI data monitor, line-21 caption decoder
(*Closed captions*: 47 CFR 15.119(f) erasure — a channel / input change
erases both caption memories at once, so does the loss of valid data:
*erase after waveform loss* (line-21 waveform gone, 1.5 s default, the
Zilog Z86229's auto-blank time) and *erase after no data* (no caption data
for the channel, 16 s default, CEA-608's minimum; 0 = off); since v0.8.92,
before, the last caption stayed for ever). Brightness 0 lifts black by
1 % of white (since v0.8.46; before, brightness 0 left black at 0 % and
the darkest greys were crushed with the Standard setup — the same lift
needed brightness 0.01).

How the set interprets the signal (v0.8.87; every default is the previous
behaviour):
* **Y/C separation**: notch (since v0.8.92 a good set's luma trap: a 4th-order
  band-stop at the subcarrier, *Luma notch width* ±1.0 MHz at −3 dB (v0.8.93; ±0.6 in
  v0.8.92 left the chroma sidebands ±0.5 MHz only 5 dB down: hard hanging dots
  at colour edges) — luma to ~2.6 MHz on NTSC, ~3.4 MHz on PAL; it rings after an edge only; before,
  the luma was the composite less the 1 MHz chroma band-pass: −4.5 dB at
  2.5 MHz, −19 dB at 3 MHz, pre-shoot), comb 2-line (NTSC 1H · PAL 2H
  delay: hanging dots on horizontal colour edges), *no trap* (cheap set:
  the chroma stays in the luma as dots, softened by *Luma roll-off*),
  *ceramic trap* (a resonator of finite depth, width and detuning: dot
  residue, ringing), comb 3-line (NTSC ±1H · PAL ±2H), adaptive 3-line
  comb (uses the line above or below where only one matches: no hanging
  dots). The combs' delay line is fixed (v0.8.92): a whole number of half
  subcarrier cycles (NTSC 227.5 = 910 samples, PAL 567.5 over 2H), as a
  glass or CCD delay line — not the measured line period, which on a VCR
  wanders while its chroma stays subcarrier-locked (before: −45° hue on
  ~40 % of the rows on VHS playback). *Comb delay-line error* (ns, default
  0): a delay line off its length leaves dots and a hue / saturation
  error. NTSC-4.43 and SECAM have no comb (the subcarrier does not invert
  from line to line on 525 lines; SECAM's FM chroma cannot cancel): the
  notch is used and the status says so. SECAM's traps sit at 4.286 MHz,
  its notch with its own width (*SECAM luma notch width*, ±1.0 MHz).
  *Luma delay error* (ns): the luma ahead of / behind its colour.
* **Colour demodulator**: ideal U/V; I/Q (wide I, narrow Q: the 1954
  receivers); R-Y/B-Y equiband (both narrow: most consumer sets);
  wide-angle (detectors skewed toward the flesh axis with unequal gains and
  no correction: steady warm flesh tones, greens turn bluish, yellows
  orange); custom (both detector angles, gains, bandwidths, and whether
  the matrix corrects the axes).
* **Flesh tone / VIR**: flesh-tone correction (window: hues within ±range
  of the flesh axis pulled toward it; whole circle (auto tint, v0.8.92):
  the colour across the flesh axis line is scaled by 1 − 0.7 × strength, as
  the 70s demodulator-spreading / Q-reduction auto-tint circuits did: hues
  move toward the flesh axis or its opposite — oranges and magentas toward
  flesh, greens toward cyan / blue, blues toward cyan — and purples and
  yellow-greens lose saturation; the circle never collapses (before:
  greens moved toward yellow and strength 1 put every hue from 60° to 210°
  on the axis)), strength, axis, range, saturation of corrected colours. *VIR
  automatic hue / colour*: with VIR in the signal the set measures line 19
  as it decodes it and steers hue and colour until the reference decodes
  as the burst (this takes out its own drift, crystal error and the tint
  knob — the knobs are out of the loop, as on the 1977 GE sets — or keeps
  the knobs as a preference); loop time constant. Line 19 is counted from
  the V sync, so VIR works only with V locked; the reference must show its
  70 IRE chroma pedestal, 50 IRE luminance and 7.5 IRE black references;
  VIR counts as present after 2 of the last 5 fields and as gone after 4
  fields without it (US4198651; v0.8.98, was at once / 30 fields): then
  manual.
* **DC restore / ABL** (this group also holds the input clamp: *DC
  restore (input clamp)* and its time constants, see *Input DC restore*
  below; v0.8.93): *DC transmission (to the tube)* below 100 %: part of
  the picture's DC is lost between the clamp and the CRT (AC coupling
  with *Tube coupling time constant*), so the black
  level floats with the average picture level (dark scenes grey, bright
  scenes crush the blacks; *Picture level with no shift*). Since v0.8.92
  the average is that of the active picture lines only, each one an equal
  share of the field's time: at 0 % every flat field shows at the no-shift
  level (before, the line after the vertical interval carried the whole
  gap and the blanked edge pixels counted: ~9 % of the DC still passed).
  The tube coupling starts charged to the first field's APL, as a set
  that has been on the signal a while (v0.8.98; before it started
  discharged: at 0 % a 50 % field began at 196 instead of 105 and took the
  time constant to settle — 3 s: still 139 after 120 frames).
  *Beam-current limiter*: above a threshold of beam current, contrast and
  brightness are pulled down (fast attack, slow release; it acts during
  the field, so a bright lower half darkens on the way down). The limiter
  measures the beam current it leaves, brightness reduction included
  (v0.8.92; before, at *ABL brightness share* 1 the loop never saw its
  own reduction and dimmed too much).
* **Input DC restore** (*DC restore (input clamp)*, group *DC restore /
  ABL*; v0.8.92, v0.8.93): the back-porch and sync-tip clamps are clamps
  with memory — each line's porch (sync tip) moves the coupling
  capacitor's charge 1 − e^(−1/τ) of the way, *Input clamp time constant*
  τ = 3 lines by default (v0.8.93; was 5. A keyed first-order loop takes
  hum down by ~1 / (2π f τ): 60 Hz −23 dB, 50 Hz −24 dB, where 5 lines
  left −18 / −20 dB — a 0.2 V hum left 8.9 codes p-p on NTSC, now 5.6;
  PAL 6.5 → 4.0; 0.3 = the hard, line-by-line clamp). In snow a line's own porch noise does not shift
  that whole line: the horizontal brightness streaks of a hard clamp are
  gone, and hum or a DC step is taken out within a few lines. The
  back-porch gate (v0.8.93) is keyed by the sandcastle's burst key
  (TDA2579: from 2.7 µs after the sync's middle, 3.65 µs), the clamp
  pulse from ~1 µs into it (TDA4670) to its end — 6.05 to ~8.6 µs after
  0H, 2.5 µs over the burst, which a set's luma path has trapped out
  (here: a whole number of subcarrier cycles, the burst sums to nothing).
  Before v0.8.93 the gate was the porch after the burst only — 0.8 µs on
  NTSC against 1.55 µs on PAL: NTSC's streaks in snow were twice PAL's
  (RF 20 dB C/N, row SD: 7.5 vs 3.6; now 4.3 / 3.6 at the default, 3.6 /
  3.0 at 5 lines). On a badly distorted porch (a tilt or ringing across
  it) the earlier gate reads a different black than the old late one:
  the SDR's FM-TV demo patches show ~30 codes brighter. *Input clamp in noise* →
  *Slower in noise (US4516042)*: a noise detector on the porch slows the
  clamp as the noise rises (up to *Input clamp time constant in heavy
  noise (at least the normal one)*, 100 lines, at a porch noise of 25 % of
  the sync amplitude; a value below *Input clamp time constant* acts as
  it — the detector only slows the clamp). Its
  transient detector keeps a line far off (a DC step, an impulse) out of
  the noise measurement for a short time, unless that happens on more
  than 25 % of the lines (then it is noise); it does not speed the clamp
  up — as in the patent, a DC step in heavy noise is followed at the slow
  constant (0.1 V step in 0.02 V noise: 20 → 90 % in ~58 lines; without
  noise ~11). Before v0.8.93 a "step" switched the clamp to its fast
  constant: single noisy lines threw it (RF 20 dB: the picture 14 codes
  dark, 188 of 240 8-row blocks off by more than 8 codes; now 0, streaks
  7.5 → 2.2; RF impulses: 104 of 1440 rows off → 2). The noise detector
  does not sample the vertical interval (v0.8.98): the lines above the
  picture may carry data in the porch window it reads (teletext's run-in
  starts at ~9.9 µs, EN 300 706 §6.3: 12.0 µs +0.4 / −1.0 to the
  penultimate run-in '1'); the noise is held over them. Before, the
  run-in read as noise: with 100 mV hum the top 50 rows came out 2.2–2.6
  codes off. On a broad-pulse line (V sync) the back-porch gate lands on
  the serration, as a gate keyed from the sync's trailing edge, and the
  clamp keeps its level. The sync-tip clamp is self-keyed (v0.8.93): a
  peak clamp on the most negative excursion — the lowest 1 µs mean over
  the line and a quarter before the line's picture — so it holds without
  H lock (a torn picture kept its black level: before, it read 0.6–2 µs
  after the timebase's 0H and a torn picture went black); in noise it sits
  a little low (the diode charges on the noise peaks). It clamps the tip
  to the input's own sync depth: −300 mV on component (Y) / RGB (G), the
  system's on composite — divided by the video AGC's gain when the AGC is
  on (before v0.8.93 the depth at the wire: with the AGC a weak signal
  crushed the blacks, a strong one lifted them, ×2: +55 codes). The wires
  without sync (Pb / Pr, R / B) are always clamped at their back porch,
  with the same memory. *None (AC coupled)* is a real AC coupling: a
  series capacitor, no clamp — every wire settles to its own average
  (whole lines, sync and blanking included) with *Input coupling time
  constant (DC restore: None)* (100 ms); the set is aligned so that a
  picture at *Picture level with no shift* (`dc_ref`) is right. A static
  DC offset is blocked; the black level floats with the picture (a black
  field greyish, a white one darker; the blanking intervals keep part of
  the DC). The capacitor starts charged to the signal's mean over the
  first field, V sync included (v0.8.93: before, the broad pulses were
  left out and the picture started ~2 codes dark, settling over the time
  constant). With the sync AGC the no-shift point is the amplifier's bias
  after the AGC: at the wire it is ÷ the line's gain (v0.8.98; before, any
  gain but 1 moved black — NTSC ×0.5 +66 codes, ×1.5 −31). *DC transmission (to the tube)* and *Tube coupling time
  constant* are the separate, later coupling to the CRT (see *DC restore /
  ABL* above); `dc_ref` is the no-shift point of both.
* **Video gain** (*Video gain*, *Video AGC time constant*): Fixed (most
  sets' AV inputs) or a sync-referenced AGC — the sync amplitude (back
  porch − tip) keyed on every H pulse into a detector with a 10 ms time
  constant; each line is decoded with the gain of its own time (v0.8.93:
  before, every line of a block took the gain left at its end — a VCR's
  gain toggling per field showed each field at one gain, and end-of-field
  copy-protection back-porch pulses darkened the whole picture 18 %; now
  ~1 %, at the field's top, fading down). A real keyed AGC is fooled by
  such pulses over time, gradually. The AGC sits ahead of the Y/C
  separation: the chroma passes it as its burst does, and the ACC reads
  the burst after it (v0.8.98; before, the chroma never got the gain the
  ACC assumed: a signal at ×0.5 showed half the colour, ×1.5 one and a
  half). S-Video: the AGC detects the sync on Y and acts on Y; C goes to
  the chroma decoder on its own wire, its ACC alone sets its level. SECAM
  reads its black level in the burst key's gate (the zero-mean porch
  carrier averages out; v0.8.98: before, the breezeway 0.3 µs after the
  sync — with a slow 1 µs sync edge the AGC lifted the picture 13 codes).
* **Sharpness** (*peaking*, v0.8.92): a delay-line aperture corrector
  y + k·[y − ½(y(t − τ) + y(t + τ))], τ = 1 / (2 × *Peaking centre*): a
  band boost of 1 + k at the centre (k = 1: +6 dB), flat at DC and again
  at twice the centre, symmetric pre- / overshoot τ wide (TDA8366: centre
  3 MHz, 160 ns); the comb's repeat at 3 × centre is band-limited away.
  Before, it was a flat high-frequency shelf (+6 dB from the centre up to
  7 MHz at k = 1). It acts on component Y too (v0.8.93: sets with YPbPr
  inputs switch them onto the YUV path ahead of the picture-improvement
  stage, TDA4670 / TDA9178 style), not on RGB (SCART RGB is inserted
  after it, in the RGB processor). Likewise *Saturation* does not act on
  the RGB input (v0.8.98; TDA3505: saturation on the colour-difference
  signals, contrast and brightness on the inserted and matrixed RGB alike —
  before, saturation 0 turned an RGB picture grey); *Saturation on the RGB
  input* → *Yes (RGB matrixed to YUV)* is a set that converts its RGB input
  to YUV ahead of the colour control. Component enters ahead of it: the
  knob acts. *Luma delay error* acts on composite /
  S-Video only (it matches the chroma filters' delay; component and RGB
  have none).
* **Resampling** (v0.8.92): the picture's 13.5 MHz pixels to the sample
  grid (Source raster, encoder, picture-domain modules) and the
  receiver's sample grid back to pixels use a band-limited interpolator
  (10-tap Kaiser-windowed sinc, 512 phases): flat within ±0.15 dB to
  5 MHz. Before, linear interpolation at both ends lost −2.8 dB at 3 MHz
  and −5.5 dB at 4.2 MHz on S-Video / component with a flat encoder; now
  within 0.1 dB to 5 MHz. Every picture changes slightly (sharper luma).
  The receiver's luma resampler is also the anti-alias filter of that rate
  change (v0.8.93): cut off at the pixels' Nyquist (6.75 MHz, −6 dB;
  PAL / SECAM 4fsc: −0.5 dB at 5 MHz, −26 dB at 8.5 MHz). Before, luma
  above 6.75 MHz folded back into the picture (an 8.5 MHz sine on PAL
  S-Video showed as 5 MHz at 62 %; now 5 %); a set's video amplifier and
  spot attenuate it, they do not fold it. NTSC's 4fsc grid leaves little
  room above 6.75 MHz: a 7 MHz luma still folds to 6.5 MHz, 3 dB down.
* **Video output stage** (*Video output stage bandwidth (CRT driver; 0 =
  ideal)*, `crt_bw`, v0.8.98): the amplifier driving the tube's cathodes,
  after the RGB processor — every input, RGB included — a 2nd-order
  low-pass, −3 dB at the setting (5 MHz), 2 % step overshoot (Q 0.64),
  causal (it delays and softens an edge, rings a little after it). TDA6107JF:
  5.5 MHz small signal (60 V p-p), 4.5 MHz at 100 V p-p (about full drive),
  91 ns rise / fall, 2 % overshoot; the flash-protection resistor lowers it
  in circuit. On the screen only: the set's video outputs (TV Composite
  out, Decoder R, G, B) are taken before it and stay flat to 5 MHz. S-Video,
  screen against frame: 1 MHz −0.1 dB, 2 MHz −0.4, 3 MHz −1.0, 4 MHz −1.9,
  5 MHz −3.0, 6 MHz −4.0 (NTSC; PAL the same; with the resampler's cut 6 MHz
  is −6 dB on the screen; NTSC's 7 MHz fold at 6.5 MHz 15.4 → 9.5 codes).
  Designed magnitude-matched (Vicanek): the analog stage's response on the
  13.5 MHz pixel grid, within 0.5 dB to 5.5 MHz (a bilinear biquad's zero
  at 6.75 MHz would cut 6 MHz to −14 dB). Before v0.8.98 there was none: the screen's luma was flat to
  5 MHz.
* **Sync / deflection**: H AFC speed switch (normal / slow TV / fast VCR,
  multiplying the H AFC gain; see v0.8.92 below); *φ2 flyback correction* below
  100 %: the line's flyback delay follows the beam current (its own time
  constant), so bright parts of the picture shift or bend sideways (signed
  shift at full white). Interlace pairing (analog sync only): a fixed
  offset of one field, integrator noise and mains hum move the V retrace;
  the picture has one row per line, so beyond 50 % of the line pitch a
  field lands on the other field's rows (paired lines; with hum it comes
  and goes with the beat between mains and field rate). Paired lines
  light their rows twice per frame: the screen keeps its brightness and
  shows dark gaps between them (v0.8.93; before, half as bright). The
  set's mains is not tied to the station's field rate (arbitrary phase,
  frequency wandering by *Mains frequency wander*, 0.1 Hz rms): on 625 lines
  the hum makes the picture bounce slowly too (before v0.8.93 it did
  nothing there).
* **Killer / ACC**: killer per field or fast (per line: colour in bands),
  threshold (% of the nominal burst; default 10 % since v0.8.92, ≈ −20 dB:
  TDA3565 / NTE1813; was 30 %), hysteresis (dB), delay (fields), fast
  time constant — near the threshold the colour flickers. ACC detector
  (synchronous on the burst axis, an average (envelope) detector — noise
  reads as burst — or a peak detector: noise spikes pull the colour down,
  it recovers slowly: pumping), range, time constant (now acts on every
  detector), peak attack, regulation (0 = no ACC).

**Sync in noise** (v0.8.88): *Sync noise filter* Adaptive (default): when
the sync stays scarce for three blocks in a row while the signal is noisy
(the raw signal's median sample-to-sample step, as rms, over *from noise* —
25 % of the sync amplitude), the separator's filter widens (×1.5 per block,
up to *longest*, 2.5 µs), and narrows back once the porch is quiet. The set
then keeps a snowy, locked / rolling picture down to ~6 dB RF C/N (it lost
sync at ~15 dB). *Fixed*: the set's own filter. *Lines between rows*
(analog V, on): a line falling between two rows lights both by its
distance to each, so interlace pairing shows gradually (line structure
grows) instead of only at 50 %; since v0.8.93 all lines of both fields of
a frame add up per row, so a raster a little off the standard rate is
evenly bright (before: rows of half and one and a half brightness at any
off-rate but −1 %); the beam-current pass (partial DC restore,
ABL, φ2) now reads the decoded lines' R + G + B drive (any input), and the
φ2 shift moves the decoded rows. The colour-killer settings act on SECAM
too.

**Sync and deflection** (v0.8.92; the analog set as a real one, the
digital one ideal; *Analog (CRT)* is the default since v0.8.113 — a saved
patch keeps its receiver's choice):
* *Digital (ideal)*: each line starts on its own sync edge (nearest pulse
  within ±6 % of a line; the period carries over missing pulses; after a
  run of lines with nothing there it snaps to the next H sync, faster with
  a better separator). The H AFC settings below do not act on it; *H hold*
  only sets the rate it free-runs at without sync.
* *Analog (CRT)*: the line oscillator free-runs at *H hold* (default
  +0.5 % period: a set adjusted close to, not exactly on, the line rate;
  range ±10 %) and the φ1 loop holds it: a sawtooth phase comparator
  (linear ±6 µs, back to zero half a line away, so the half-line
  equalising pulses do not pull it; each pulse counts by its width;
  inhibited during the broad pulses), a critically damped lag-lead filter
  — *H AFC gain* (default 0.14: time constant ≈ 2 / gain ≈ 14 lines, the
  10–20 lines of a broadcast set; 1 = no flywheel, the old default) — and
  its *static gain* (5 kHz/µs, TDA2579: an off-tune hold shifts the
  locked picture slightly, 0.03 µs per %). *H hold-in range* ±5 % (TDA2579
  ±700–800 Hz): a source further off, or a hold turned beyond it, tears.
  The flywheel averages noise jitter (≈ half the digital set's) and
  follows a VCR's head-switching skew over ~14 lines, so the field top
  hooks a few pixels, opposite per field (2 µs skew + 1.5 µs flagging:
  ~5 px; Fast ~0, Slow ~15). Copy-protection pseudo-syncs in the vertical
  interval pull the ungated comparator a little: the top rows lean ~3 px,
  as on some older sets.
* *H AFC time constant*: Normal = the gain; Slow (TV) = × slow factor
  (0.25: ~57 lines) and the φ1 detector keyed to a 7.5 µs window while in
  lock (TDA2595; noise outside it is not seen; a VCR's skew then bends a
  large part of the field); Fast (VCR) = × fast factor (4: ~3.5 lines;
  least hooking, more jitter in noise). *Fast while out of lock*
  (default on): a coincidence detector (sync within half a sync width of
  the oscillator, smoothed over ~64 lines) switches Normal and Slow
  (v0.8.93; before Normal only: Slow took over a second to catch 3.5 %
  and never caught 4 %) to the fast constant while out of lock, as the
  TDA2579 / TDA2595 do for catching. Each constant has its own *static
  gain* (v0.8.93; TDA2579 slow 2, normal 5, fast 3 kHz/µs). *Fast during
  vertical blanking* (v0.8.93, default on, TDA2579): Normal runs fast from
  the equalising pulses to the first picture line, so a VCR's head-switch
  jump just before the V sync is caught before the picture (2 µs skew +
  1.5 µs flag: the top hooks ~2 px instead of ~5); not on a noisy signal
  (the TDA2579 then uses the slow, gated constant). The φ1 error measured
  at a line's sync moves the next line, not the line itself (v0.8.93).
* *H lock* in the status (analog) = that coincidence: the share of lines
  whose sync was where the oscillator expected it (before: any pulse
  within half a line, so a torn or shifted picture read 100 %); digital:
  the share of lines that started on a sync pulse of their own. The
  burst gate is keyed by the line timebase and (*Burst gate*, default)
  only on lines whose sync is in coincidence: no sync or a tearing
  picture — no burst, colour off (before: S-Video C alone on the
  composite input showed the bars in colour). *Line oscillator (flyback)*:
  the gate is keyed on every line; without sync it slides over the line
  and the burst loop and killer read whatever chroma passes under it (a
  flat colour field can keep the colour on, bars mostly not).
* *V hold*: the V oscillator free-runs a little below the field rate
  (*V free-running frequency*, 97 % at hold 0: TDA1170, 48.5 Hz for 50;
  a signal without V sync rolls slowly, ~1.8 times a second on NTSC) and
  the integrated V sync triggers it early, at most *V sync range*
  (default 15 % of the field rate above the free-run) faster. + = slower:
  the picture locks from −3 % (faster: it rolls up beyond) to +12 %
  (slower: it rolls down beyond), and re-locks after the sync was lost,
  rolling slowly into place (up to half a second). (v0.8.92: hold 0 was
  the middle of a 25 % range, free-running at 87.5 %: 7.5 rolls a
  second without V sync; presets with a hold below −3 % now roll.) A
  625-line 50 Hz signal on a 525-line set needs V hold ≈ +14 % to lock.
  Held far slow (free-running near half the field rate) the oscillator is
  triggered by every second V sync only: a steady picture, two fields per
  sweep; the status says "V: locked to every 2nd field (half rate)"
  (`v_div`, since v0.8.98; before just "locked").
* *Mains frequency* for the V integrator hum: Auto (60 Hz with 525 lines,
  50 Hz with 625; default) or manual (before: 60 Hz on every system).
* The analog V retrace now lines up with the first broad pulse's edge as
  the digital one does (the integrator delay was 0.81 τ, its 60 %
  crossing is at ln 2.5 τ = 0.92 τ: 1.2 µs late).
* Sync separator (v0.8.93): its input is clamped at line rate, as a real
  separator's: a sync-tip clamp (a level drop is followed at once, a
  sync tip that no longer reaches the stored one within the separator's
  time constant) and a keyed black level with the slicing level stored
  between tip and black, followed line by line (*Sync separator level
  time constant*, 0 = by the quality: cheap 10 lines, typical 3, studio
  2). 60 Hz hum and slow DC wander now leave hum bars only: 150 mV of hum
  gave 63 black rows and bent the field top ~20 px (analog), 300 mV and a
  ±100 mV square lost the picture; now locked, straight, no black rows
  (each DC step darkens a few lines until the luma clamp follows). A
  cheap set is still torn by very strong hum (300 mV with harmonics). A
  sync weaker than ~65 % of nominal is sliced at once (before: only after
  the slow level re-seed, a second on the cheap set); below 50 mV it is
  not believed. *Sync separator quality* above 0.5 (studio): a noise gate
  on the input holds the last good sample through impulses (far below the
  sync tip or far above peak white) and a pulse-width gate keeps short
  spikes out of the V integrator: impulse bursts no longer trigger the
  retrace early; in white noise the timing is the typical set's (it is
  limited by the noise itself; before v0.8.93 quality 1 was slightly worse
  there).
* Sync separator (v0.8.98, third pass):
  * Heavy noise on 525 lines no longer loses the sync for good: noise cuts
    the broad V pulses into H-wide pieces, and those were keyed as H
    pulses (their "porch" read at sync level), pulling the stored black
    level and sync amplitude down until the slicer failed — a dead zone
    at 0.6–0.8 × the sync amplitude of white noise (RF 17.5–19 dB) between
    noise that did and did not widen the filter. As a real separator (its
    key from the line oscillator, inhibited during V) nothing is keyed
    through the vertical sync now. *Fixed* noise filter now loses sync
    around 15 dB, as labelled (was 19 dB).
  * A falling or rising level (hum with harmonics, ~18 mV per line) is
    followed with one time constant: the slicing level rides on the
    coupled signal with the black level (before: its own RC behind the
    black level's, twice the lag), the separator clamp follows a smooth
    ramp of the line minima (before: any spread over 20 mV in 8 lines froze
    it), and a keyed separator
    (typical and better) moves its black level with a rising tip through
    the vertical interval. 200 mV of 60 Hz hum with strong harmonics
    (NTSC) and 300 mV (PAL) now keep the typical set locked (V was lost).
    The cheap separator is still torn by very strong hum.
  * Studio quality (noise gate): a pulse the gate touched (an impulse at
    or just before its edge) is not used for timing; the flywheel coasts
    over it. With RF impulses quality 0.75 / 1 now tear fewer rows than
    0.5 (before 2–3 × more: the gate's held samples displaced the pulse).
  * *Digital (ideal)*: a pulse far from the expected time (> 1 % of a
    line: a false pulse from an impulse) places its own line, but the
    next line is expected only halfway toward it and the period moves by
    at most 2 % of a line: one impulse costs one line (before: up to 8
    lines slid ~12 px each until the re-snap).
  * *Sync separator: weakest sync it slices* (new, 50 mV, TDA2579C pin 5
    minimum): a sync less deep than that below its porch is not separated
    (before: 14 mV still locked on a picture with setup).
* Sync slicer levels: when the H pulses are scarce on a signal that is not
  noisy, the levels are re-acquired from the sync tip, trying slicing
  levels at fractions of the nominal sync height above it: a sync crushed
  to ~0.1 V on a dark picture now locks (before: the level taken from the
  picture's mean put the slicer above the black level — no lock for good,
  digital; half the fields displaced, analog).
* Edge timing: pulses are found with the noise filter (0.5 µs typical) but
  timed on a ~0.15 µs filter (the TDA2579's input RC; widened with the
  noise filter): sharper timing in white noise (digital jitter 0.84 →
  0.66 px at 0.1 V noise). Sync quality above 0.5 no longer lengthens the
  noise filter (it reached 1 µs at quality 1 and was then the worst in
  noise and impulse noise).
* Lines a little further apart than the rows (an off-standard line rate,
  e.g. 1 % slow): a row no line has reached for two fields while the rows
  around it are drawn takes this field's nearest line, as a CRT shows the
  lines slightly spread without gaps (before: one dark row every ~100).
  (Since v0.8.93 only without *Lines between rows*; with it the lines'
  light is spread over the rows they fall between.)

**Colour decoding** (v0.8.92; NTSC / PAL; SECAM below):
* *Burst PLL* (APC loop): a crystal VCO, a burst-gated multiplying phase
  detector and a lag-lead filter, run on every line the burst gate is
  keyed (the vertical interval too: no re-acquisition at each field top).
  *Burst PLL gain* = its speed (phase correction per line; default 0.1,
  natural frequency ≈ 180 Hz, a ±800 Hz offset caught within a field; was
  0.5, a first-order ~2-line loop), *damping* 0.7, *static gain* 80 Hz/°
  (TDA3565: ≤ 5° for ±400 Hz; a crystal error now leaves ~1° per 80 Hz
  instead of e.g. 28° at 20 ppm with a slow loop), *colour oscillator
  hold range* ±800 Hz (the VCO's pulling range): a subcarrier further off
  is not held — the hue rotates and the killer, which senses the burst in
  phase with the oscillator, cuts the colour. The oscillator runs at the
  tracked frequency, so a source off frequency gives no hue ramp along the
  line (was 5° at 300 Hz). The loop works at any burst level (no fixed
  30 % gate: between the killer threshold and 30 % the colour came with a
  frozen reference), and the ACC reaches its full range.
* *PAL*: the V-switch is a flip-flop toggled every line; the ident (the
  burst's line-alternating component, synchronous with it) only corrects
  its phase, and is the PAL killer's input (before: each line decided from
  its own burst; with a lagging reference one line type flipped, alternate
  rows −180° / 52° for a 115° hue).
* *Killer / ACC*: synchronous burst detection (NTSC: the burst on the
  oscillator's −U axis; PAL: the ident): noise averages out, so a
  monochrome picture in noise reads ~0 (was 24 % of the burst at 0.1 V
  noise, 52 % at 20 dB C/N) and the ACC is unbiased (gain 0.996 at 0.1 V
  noise, was 0.96). The status *Burst* is that synchronous reading.
* *Chroma bandwidths*: every bandwidth (*Chroma bandwidth*, the
  demodulator's I / Q / equiband / custom ones) is the −3 dB point of the
  whole chroma channel: the band-pass before the demodulator now follows
  it (before: a fixed ±1 MHz band-pass, −3 dB at 0.81 MHz, whatever the
  setting). I/Q: the 1954 receiver's asymmetric band-pass (≈ 2–4.2 MHz;
  the lower side doubled above the Q band, so the wide I — only its lower
  sideband in a 4.2 MHz channel — decodes flat). S-Video C goes through the
  same band-pass, never narrower than the setting. A wider chroma channel
  also passes more luma detail as cross-colour, as on a real set.
* *PAL-D* (*Chroma line averaging*) is on by default and acts only in a
  PAL decoder's composite / S-Video chroma path (it changed component,
  RGB and NTSC pictures before).
* Component / RGB inputs: the status shows *Burst n/a* and *Colour
  present / none* (colour-difference signals there or not; was always
  "on").
* *SECAM* (v0.8.92): the Db / Dr switch is a flip-flop toggled every
  line; the line ident (the back-porch rest carrier, Db 4.25 / Dr
  4.406 MHz, read by the FM discriminator through the bell and signed by
  the flip-flop) charges the ident capacitor (*SECAM ident time
  constant*, 2 ms ≈ 31 lines), which corrects the flip-flop when it
  reads the wrong sign. A noisy line is no longer decoded with the other
  line's carrier (before: at 0.06 V noise 45 rows of a grey picture in a
  wrong colour; now noise gives "fire" streaks only). The killer reads the
  same synchronous ident, keyed only on lines with the sync in
  coincidence (*Burst gate*): a B&W programme in noise stays B&W (before:
  colour on at 0.03 V), a weak carrier keeps colour down to ≈ −20 dB at
  the default *Killer threshold* 10 % (TDA9141: −23 dB). The status
  *Burst* is that ident reading as the carrier it stands for (≈ 81 mV).
  Line ident only (as TDA8395 / TDA9141; the encoder sends no field-ident
  "bottles"). The encoder's HF pre-emphasis is now the BT.470 anti-bell
  filter with its phase, so the receiver's bell (268 kHz wide, as
  TDA9141) leaves the FM almost undelayed and luma and colour line up
  within 0.1 µs on bars and colour steps (before: colour 0.3–0.5 µs ahead
  of the luma, depending on the colour). *Y/C separation*, the traps,
  *Luma roll-off* and *Luma delay error* act in SECAM (they were
  ignored): *Notch* is the SECAM trap at the bell's centre 4.286 MHz,
  *SECAM luma notch width* ±1.0 MHz (TDA8310A: Q 2; SECAM's FM carrier
  swings over 3.9–4.76 MHz, a narrower trap leaves dots in saturated
  colours); *No trap* leaves the FM carrier in the luma; *Ceramic trap*
  sits at 4.286 MHz + detuning. The combs cannot work on SECAM (FM
  chroma, Db / Dr on alternate lines): the notch is used and the status
  says so.

**Colour decoding, second pass** (v0.8.93):
* *Burst PLL*: a passive lag-lead (the capacitor holds the frequency, the
  R2 drop steps the phase), its poles placed from *gain* (speed) and
  *damping*: stable at every setting (gain 1 with damping 0.3 killed the
  colour or rang ±14° line to line before), *static gain* as labelled at
  any speed (it was silently dropped below ~22 Hz/° at gain 0.5: 11° and a
  5° ramp along the line instead of 17.9°), no hue ramp when locked off
  frequency. A static gain too low for a fast loop makes it a plain lag
  filter (slower than asked). PAL: the loop takes the mean burst phase, not
  each line's ±45° swing (before: +0.5…+2° hue / +1…+4 % colour at the
  default gain, +24° / +33 % at gain 1, PAL-S Hanover bars); the colour is
  now the same at every gain. Keyed lines without burst leave the
  oscillator alone (its detector offset scales with the burst; no swing
  half kept in the integrator).
* *PAL ident*: the V-switch flip-flop is held for a line when the ident
  reads the wrong sign; noise or a missing burst only lets the ident
  decay (*PAL ident time constant*, new, 10 ms; was 0.5 ms). An oscillator
  outside its hold range beats with the burst: the ident averages to
  zero and the killer cuts the colour, as on a real set ("no colour" when
  off tune; before it kept colour with beat-coloured rows).
* *Killer*: defaults *hysteresis* 3 dB (TDA3565: colour off 3.2 V / on
  3.5 V) and *delay* 2 fields (was 0 / 0: one field of pure noise could
  switch the colour on). The status reports the field: *Colour on* when
  any picture line is coloured, with the share in bands (fast killer;
  before the last line's state).
* *Status Burst*: a magnitude (mV, ≥ 0: the vector average over the
  field's picture lines), with its phase against the oscillator when off
  by more than 20° (an unheld oscillator read "−130 mV" before). SECAM:
  the rest carrier's level, not limited at the nominal carrier (×2 read
  83 mV for 81 before).
* *ACC*: the averaging detectors' nominal reading is what the same filter
  reads on a standard signal with this set's keying and time constant:
  the colour no longer depends on sync mode, burst gate or ACC speed
  (0.989 with analog sync + coincidence keying, 0.97 with a 0.1 ms ACC
  before). The *Average* / *Peak* detectors read the burst's envelope
  cycle by cycle (phase-blind). Colorstripe (copy protection, part of the
  burst inverted on 2 of 17 / 4 of 21 lines) lowers a synchronous ACC's
  reading: the colour rises by 24 % / 45 % (as US7545937 describes for
  synchronous ACC loops; a fast ACC makes it horizontal stripes); an
  envelope ACC is not moved.
* *VIR*: the loop's correction is limited (*VIR colour correction range*
  ±6 dB, *VIR hue correction range* ±45°: US4344083's 90° phase range;
  was ±12 dB / any hue). A VCR's playback comb halves the line-19
  reference (US4400742: −6 dB, "a color television receiver with VIR
  control cannot reproduce the correct saturation"): a VIR set doubles the
  colour of a tape, as real ones did.
* *SECAM chroma bandwidth*: the colour-difference low-pass is −3 dB at
  *Chroma bandwidth*, as NTSC / PAL (it was −6 dB).
* *Luma delay line*: the composite luma path's own delay (notch, ceramic
  trap, roll-off: 30–120 ns) is taken out, so luma and colour line up
  within ~10 ns on composite (S-Video has none to take out); *Luma delay
  error* is the set's error on top.
* Component / RGB *Colour present*: any 16-pixel block of the picture
  with colour-difference over 1 % of white (at least 4 blocks): a small
  saturated logo counts (before the picture's mean: a 40 × 40 red square
  on grey read "none").

**Colour decoding, third pass** (v0.8.98):
* *PAL V-switch*: it never sticks. A wrong-sign ident holds the flip-flop,
  and while it is held the ident detector reads both swings (US4133002):
  the ident falls back to neutral and releases it, re-phased (or it tries
  again). The ident's level is taken after the ACC, so a weak burst within
  the ACC range re-phases it too. Before, a crystal error of 90–150 ppm
  (a 5–8° static phase error) killed the colour for good (alternate lines
  V-inverted with the killer off), and a 5 % burst stayed V-inverted.
* *PAL burst loop*: the reference switched with the V-switch now takes
  its swing from the burst itself when the two disagree (and, while the
  ident does not confirm the V-switch, the detector is averaged over line
  pairs: the ±45° swing cancels). A break in the line sequence (a delay
  step, a tape's field break) now only inverts V until the ident re-phases
  (~110 lines at the 10 ms ident); before, the oscillator was dragged
  > 90° off and the colour went to 0, then +26 % for a few frames. Noise
  behaviour unchanged. A PAL VCR in still / slow / search breaks
  the sequence every field (real decks without a chroma corrector do,
  US4258384): the top ~110 lines of each field come out V-inverted until
  the set re-identifies — realistic, kept; *PAL ident time constant*
  shortens it.
* *Fast killer*: keeps its hysteresis (aligned on the standard's burst
  pattern — SECAM: its rest-carrier pattern — so the burst-less
  V-interval lines do not dip it): off below 8.4 %, on above 11.9 % at the
  defaults (was off at 9–11 %, on at 11.5 %).
* *Comb delay-line error*: the fractional delay goes through the 10-tap
  band-limited interpolator (only the delay error's own loss: 10 ns 0.986,
  40 ns 0.806; the old 4-point interpolator added ×0.95…0.88).
* *Luma roll-off* is now −3 dB at its setting (a Q 0.6 section had
  −4.4 dB there).
* *Burst PLL damping* acts below gain 1 (at gain 1 the loop settles in one
  line, dead-beat: nothing for a damping to shape).
* *Hue drift (aging set)* is a slow wander over *Hue drift time scale*
  (new, 60 s), smooth (twice low-passed); the amount is its limit (rms
  ≈ 0.4 of it). Before, a per-field random walk of ~7 s that changed the
  hue by 0.4–1.5° between fields at 30°.
* *VIR*: only with V locked and a complete reference (above); the tint
  knob is out of the loop at any setting without *preference* (before,
  hue 90° left +45°, 180° +135°).

Several receivers (TV modules after the first, each in its own window)
decode side by side on the worker threads, each with its own settings and
in its own standard (a TV behind a standards converter). TVs wired alike
(the same outputs into the same inputs) with the same settings — a monitor
wall on one feed — share one decode: the extra screens cost only their
display. A TV with other settings, or another signal, is a full receiver
(about one decoder's CPU each).

## Display, recording, audio
The Display tab: interlace display (weave every field — the default —,
weave frame pairs, bob), capture rate and its conversion, field
presentation, the scope. (The GPU CRT model —
phosphor, beam, mask, geometry — was switched off by default since early
in development and is removed, v0.8.88: the picture is drawn as a plain
bilinear texture.)

Field presentation on the monitor (status shows the refresh, lock, which
presentation, queue, late fields, missed refreshes), weave by frame / bob /
weave every field, CPU budget meter (the slower of the patch and the receiver per
frame, as % of the frame period — they run at the same time on their own
threads; 100 % = frames start to be late).

**Screen timing: a CRT seen at the display rate (v0.8.96).** The screen
always gets the signal's field rate, whatever the receiver's V oscillator
does, and every picture is taken *by time*: one per field period of the
signal (59.94 / 50 a second), each showing the light of the lines the beam
drew in the two field periods before that instant — as a camera running at
the display rate sees a CRT. With the V locked that is exactly the set's
last two fields (the same pictures as before). A free-running V that is
slower or faster than the signal (rolling, V hold off) has no "pictures"
of its own: each display picture shows the raster where the beam has got
to, the newest field's lines above the beam and the previous field's below,
so the roll and the tear move on smoothly with every picture. (Before
v0.8.96 the screen took one picture per field of the *set*: a slow V made
the display repeat the last picture now and then, a fast one skip one —
the roll stuttered.) Within the two field periods a row shows the newest
two passes of the beam over it (a fast V's third pass replaces the oldest
rather than adding a bright band); a row no line reached there (a slow V's
gap, a field cut short by an early V retrace, the other field of a broken
interlace) shows the last line drawn on it, fading like phosphor from when
it was last lit (*Receiver → Screen persistence*, 1 ms default since
v0.8.98: a colour tube's P22 phosphors are dark within ~1 ms; 15 ms
before); a normal locked picture never has such rows.
**What the eye sees (v0.8.98).** With the set's V off the signal's rate
(rolling, a slow or fast V, a 50 Hz signal on a 525-line set) the two-period
window holds one, two or three passes of a row depending on where the
instant falls: pictures alternated ~1× / ~1.4× bright and half-bright bands
travelled — what a camera with a 1/30 s shutter sees, not the eye. Now each
row's brightness is the eye's smooth time integral (the two-period window
smoothed over the set's frame: exactly the pass rate, for any instant),
the detail still the newest two passes: a rolling picture is evenly bright,
dimmer as the set's V is slower (fewer passes a second; a fast V is not
brighter than locked); a locked picture is unchanged. Light above full
white (a row lit twice by paired lines or 240p) is no longer clipped: the
excess spreads to the neighbouring rows as the beam's spot does, so a
white 240p picture keeps its brightness (it came out at half). Pictures come at most one set field
late (a picture needs every line drawn before its instant). The rest of
the simulation is never slowed down or sped up by the receiver. When the
fields stop alternating (no interlace: unlocked V, broken sync), *Weave
(frame pairs)* stops pairing and shows every picture as it comes, as a CRT
does. In slow motion the beam draws each of the set's fields as it scans
them (one picture per set field).

**Field presentation (v0.8.97, *Display → Field presentation*).** How the
59.94 / 50 pictures a second meet the monitor's refresh:
* *Whole fields* (the default since v0.8.138): a new picture every k refreshes. On a monitor at a
  multiple of the field rate (60 / 120 / 240 Hz for NTSC, 50 / 100 Hz for
  PAL) every field is shown exactly k refreshes — no judder. Elsewhere the
  cadence is uneven: on a 165 Hz monitor (2.76 refreshes per field)
  3, 3, 3, 2 refreshes (18 / 12 ms), and fast motion — a rolling or tearing
  picture — jerks about 15 times a second.
* *Beam scan*: on every refresh the screen as the beam has drawn it up to
  that moment. The receiver tells, per picture row, when its light last
  changed (the newest line on it, or a line leaving the two-field
  window); the next picture's rows go in as the beam passes those moments
  and keep their content after (the phosphor's fade is already in the
  pictures). Every line appears at its own time ± half a refresh, whatever
  the refresh — what a CRT does, and what high-refresh "CRT beam
  simulators" do. Bob draws the bobbed pictures the same way. The pictures
  are still taken from the receiver at the field rate (the simulation
  keeps its speed); if one is late the beam waits for it. Only the
  changed rows go to the texture: about one picture's worth per field,
  as before, in 2–3 uploads per field.
* *Auto* (the default until v0.8.138; now *Whole fields*): beam scan at real time when the monitor is not at a
  multiple of the field rate, whole fields when it is.
* *Weave (frame pairs)* changes the picture once a frame by design, and the
  capture card's pictures (a capture rate other than the signal's) are
  frames: neither has line times, so they are always shown whole (the
  nearest-refresh cadence; on 165 Hz a frame lasts 5 or 6 refreshes). For
  the CRT look on such a monitor use *Weave (every field)* at the signal's
  rate.
* Back from slow motion the presenter keeps the refresh it measured
  (before v0.8.97 it assumed 60 Hz for its first 61 refreshes: on a 165 Hz
  monitor one field per refresh, the simulation 2.76× fast, for about a
  second; also a new TV window). Recordings are not affected (they take
  the receiver's pictures, not the screen's).

**Speed** (top bar): slows the whole simulation down, from real time to
1/1 000 000. The beam runs on a signal clock advanced by real time × speed
(a change of speed acts at once, also in the middle of a field); when it
finishes a field the next is taken from the receiver, and everything
upstream waits for it. Below real time each field is drawn the way the beam
scans it: line by line around 1/1000, pixel by
pixel around 1/100 000. The top bar shows the beam's line number (as in
the standard), picture row and pixel. The line being drawn shows new
picture up to the beam only, and the scope follows the beam: it shows the
lines under it (*Lines shown*), traced up to the beam. *Phosphor fade* (on by default) lets each line fade after
the beam passes (time constant in signal time, 2 ms default), as a
high-speed camera sees a CRT; off, the picture stays and is overwritten
line by line. Sound is muted while slowed; recordings still get every
field.
Recording: MP4 + AAC at the capture rate (set when the recording starts).
Settings (Audio / record): encoder GPU (NVENC) or CPU (x264 / x265), codec
H.264 or H.265, constant quality (CRF / CQ 0–51) or bitrate (kb/s, peaks to
1.5×), speed preset (fast / balanced / best), size 960×720 up to 2880×2160
(Lanczos upscale), 4:4:4 colour, audio 128–320 kb/s; defaults: NVENC H.264,
quality 20, 960×720, 4:2:0, 192 kb/s. NVENC is tested once in the background at
start-up; without it x264 is used (the tab says so). While recording, the
Audio / record tab shows the elapsed time and the file size so far, and any
recording error. The file name is asked in a dialog that does not stop
the window (the simulation and display keep running while it is open);
recording starts on Save. ffmpeg is started by the recorder's own thread
and the pictures wait in a queue of 3 s while its encoder starts (NVENC
can take a second): v0.8.57 and earlier dropped them after 0.4 s, and the
dropped pictures were made up by repeats — the freeze frames at the start
of recordings. Pictures the encoder still could not take in time are made
up by repeating the previous one (sound and picture stay in step); the
queue can hold about 250 MB of pictures (NTSC, 59.94 fps). If the picture
format changes mid-recording (another standard or capture rate), the file
is finished and the recording goes on in `name_2.mp4`, `name_3.mp4`, …
The speaker buffer starts at 140 ms (the depth of the picture queue). A
drop-out (the simulation could not deliver the sound in time) deepens it by
60 ms, up to 600 ms, so a heavy patch stops starving the sound after the
first drop-outs. Every 10 s without a drop-out it comes back down by what
it did not use in that time (its lowest level, less a 48 ms margin): after a
one-off hiccup it is back to 140 ms within 10 s (the excess sound dropped
with one short fade); with stalls that keep coming it stays just deep
enough for them. *Audio / record* shows the buffer, its target and the
drop-outs so far. (v0.8.125) A window that stops taking pictures (CRTX
opening or closing, a minimised window, a dialog) loses its oldest picture
once the speakers are down to 60 ms of sound, instead of the speakers
running dry; a standard switch's pause in the sound does not deepen the
buffer; a file streamed from ffmpeg is decoded half a second ahead (ffmpeg's
own pauses — its loop back to the start — no longer hold the patch).
The TV has **Audio L** and **Audio R** inputs (as a set's RCA audio jacks):
whatever is patched there is what the speakers and the recording play (an
Audio source's outputs; or composite video, brought down to 48 kHz, to hear
the line whine and field buzz); one alone plays on both sides.
Otherwise speakers (optional) and recordings get, by choice (*Audio / record*): the
untouched **programme audio** (default), or the **TV sound as received** —
the audio arriving with the TV's input, e.g. demodulated by an RF link with
everything the picture and the channel did to it. The chain always uses its
own copy to modulate carriers.

## Tools
`bin\simtest.exe` — headless test / benchmark:
* `simtest --list` — every module, port and parameter.
* `simtest --patch file.json --frames 12 --out x.ppm` — run a saved patch;
  prints ms/frame per module, per feedback loop and per physical cable.
* `simtest --sys PAL-B/G --frames 60 --enable vcr --set vcr.rec_spd=2 --out x.ppm`
  — `--sys` takes a label or a short form, any case (`PAL-N`, `pal-bg`,
  `secam-k`, `ntsc4`); an unknown / ambiguous one lists the names. With
  `--patch` the preset's system is used unless `--sys` overrides it.
* `--dec input=1` (S-Video; 2 component, 3 RGB: without devices the
  linear patch also cables the encoder's outputs for that input into the
  TV),
  `--set src.timing=1|2` (field/film)
* `--out` writes the receiver's decoded frame; add `--screen` for the main
  screen's picture as the window shows it (rows not redrawn fading with
  *Screen persistence*, gradual field pairing, weave by frame; also with
  `--live`). PSNR is printed against the Source's still test pattern (none
  for a file or a moving pattern; before v0.8.92 it always compared with
  the SMPTE bars), for the picture written (with `--screen` the screen's;
  before v0.8.93 always the decoded frame's).
* `simtest --sys NTSC-M --enable vcr --enable rf --live 10` — real-time pipeline fps.
  With `--live`: `SRC=file.mp4`, `FRAMING="mode=1,zoom=1.5,pan_x=50"`,
  `SEEK=<s>@<after s>` env vars; `--out` (before `--live`) saves the last frame.
* `RF_SOUND_DEBUG=1` — RF stage prints multichannel-sound pilot / NICAM BER stats.
* `PROF=1` — per-section timings of the VCR deck (ms/frame); every run also
  prints `chain hash`, a hash of the chain output used to prove that an
  optimisation leaves the result bit-identical (`DUMP=file` writes the raw
  chain output).
* (v0.8.157) **Golden check** (optimisations must not change any output,
  DECISIONS 429): `cargo test --profile fastdev --lib golden_dump -- --ignored`
  runs every module of the menu (but CRTX's camera and the desktop sound)
  under NTSC-M and PAL-B/G after the default patch — inputs from the Source /
  Encoder, every output taken by a mixer — and writes per output and programme
  audio a hash, sums and block means, and per module its time
  (`GOLDEN_OUT`, `GOLDEN_ONLY`, `GOLDEN_FRAMES`); `tools/golden_cmp.py BASE NEW`
  compares two runs (every output the same bits, else how far apart; module
  times). `tools/golden_sim.sh SIMTEST OUT` runs the whole chain (receiver and
  screen) over 41 scenarios — the ten systems, every comb and colour
  demodulator, sync and clamp modes, test patterns, streamed files through the
  framer — writing each one's chain hash and the decoded / raw / screen
  pictures' md5: two outputs compared with `diff`. (v0.8.159) In these tests every output
  stays to the end of the frame (`KEEP_OUTPUTS`): until v0.8.158 the engine had handed the
  modules' outputs back after their last reader and the goldens read them empty. (v0.8.158)
  `golden_params`
  (same command) does it for settings the defaults don't reach:
  `GOLDEN_PARAMS="module:key=v,key=v;module:key=v"` (`src.key` sets the
  Source), per entry its outputs' hash per frame and its time in `GOLDEN_OUT`;
  two runs compared with `diff`.

## CRTX (the CRT Simulator's tube as the display)
The **CRTX** button above the receiver video puts the main TV's picture on the
CRT Simulator's ray-traced tube instead of the 2D screen (v0.8.104,
DECISIONS 295). The receiver stays this program's — sync separator, H / V
oscillators and AFC, φ2, DC restore, AGC, colour decoding, contrast /
brightness / colour, beam limiter, video output stage (Receiver tab) — and
sends the tube what a chassis sends its deflection output stages and
cathodes: H drive at every line's 0H, V drive at each retrace, each picture
line's R'G'B' drive (not clipped: the tube cuts off below black and follows
overdrive). From there on it is the CRT Simulator: deflection and yoke, gun
and EHT, beam, shadow mask, phosphor, glass, cabinet and room, seen through
a camera. The 2D screen stops while CRTX is open (it keeps running only for a
recording: the recorder records the 2D picture).
- **Opening** switches the set on: relay, scan up, degauss after a second,
  the cathodes warming — the picture comes after about 2 s and reaches full
  brightness after about 8 (the first start after an update also compiles
  the tube's shaders, about 15 s; the message says so). Closing unplugs it;
  it cools while closed. **Power key**: click the key on the set (under the
  screen's right side) or the tab's Power off: spot killer, scan collapse,
  afterglow.
- **Mouse on the picture**: drag turns round the set, middle drag looks
  round, right drag moves, the wheel zooms up to the glass and then with the
  lens (Shift: finely); Ctrl + drag moves the magnet when it is on.
- **Speed**: the top bar's speed slider slows the tube too: below real time
  the beam draws the picture with its phosphor trail. (v0.8.165) The slow-motion look (the
  eye's persistence, its share of the picture) follows the slider at once, and the light the
  eye holds is kept as a rate: slowing down no longer flashes the screen white (the eye still
  held full speed's light, shown by the slow exposure: up to 45 times too bright for a third
  of a second), and slowed, the picture is as bright as its frames' own light at that speed
  (PAL's was twice that). The tube's frame clock keeps its pace while the speed moves.
- **Detach video** puts the tube's view in its own resizable window (F11:
  fullscreen); the camera frames the whole window.
- **Virtual camera** (CRTX tab): a second camera in the room — X, Y, Z
  (metres; the screen's centre is 0, 0, 0, z towards the viewer), pan, tilt,
  twist (degrees), field of view, picture size; *From the view* puts it where
  the view is, *Aim at the screen* turns it to the screen's centre. Its
  picture feeds the patch's **CRTX camera** source. It costs the GPU a second
  picture ("camera 2" in the GPU profile). Point it at the screen with the
  source patched through an Encoder to the TV for video feedback; the
  loop's delay is the drive queue's 8 fields (more while the RTX sound plays)
  plus about a frame. Its sliders move smoothly: the camera glides after
  them. Its picture holds the room's light as it holds the screen's, as
  much as its frames drew, and the tube camera takes it per field (v0.8.114),
  so a frame that comes early or late does not flash the room.
- **Tube camera** (CRTX tab): the pickup behind the virtual camera's lens
  when the CRTX camera source asks for Saticon or vidicon tubes: three
  tubes (R, G, B) set up as a technician would (focus, the spot's size, the
  scan's size: the electrons traced; about ten seconds the first time),
  their targets read by the beams on the tube's own clock, the light inside
  them traced with ray queries (at most half the GPU's rays, as the source
  sets). The source sends the camera's frames (its two fields, first field
  first) each once and in order, one kept in reserve (v0.8.113). (v0.8.124)
  Its fields begin 0.41 of a field off the CRT's frames, and each is read
  exactly once: before, with the CRT drawing one field of the stream a frame
  at the camera's own field rate, the frame boundaries sat on the camera's
  field boundaries and the clock's rounding lost whole runs of fields — the
  stutter (DECISIONS 336). *Show it in the room* draws it into the picture at true size where
  it stands: the lens, its view and the image it forms, the tube's glass,
  mesh, electrodes, focus coil and yoke wires, the electrons' paths, where
  the beam is, and the light's rays of the chosen tube.
- **CRTX tab**: the CRT Simulator's settings — tube frames per field (Auto,
  the default: the fewest whole frames a field that make 59.94 or more a
  second — NTSC 1, 59.94 a second; PAL 2, 100 a second — or 1–4: the tube
  draws at a whole multiple of the field rate, so its frames hold
  still against the scan; a frame that comes late draws the fields it
  missed, at most two, and the rest are skipped), render size, deflection (size, shift, S-correction, pincushion), electron beam
  (gamma, gun current, spot, focus, convergence, EHT, stray field, doming,
  X-ray view), screen, electrons, yoke and magnet, room, phosphor and light,
  cabinet, tube construction (Apply and rebuild: a new factory setup), and
  the GPU profile and budget (its performance governor cuts the GPU work into
  smaller submissions when another program needs the GPU; it never changes
  the picture, nor — v0.8.125 — the frame rate: it cuts finer only while the
  frame's whole GPU work, the tube camera's too, and the cuts' gaps stay
  within 70 % of the frame period, and holds the coarsest cut for 20 s after
  a late frame).
- **RTX sound** (CRTX tab, on by default, made for headphones): what the
  speakers play — the programme, or a test sound — comes out of the set's
  two speakers and is carried through its small speaker and case, the room
  (ray-traced echoes, the wave solver's bass) and a head to your two ears.
  Muted while the set is off and for 2.5 s after switching on. The picture
  waits as long as the sound path delays the sound. Needs the speakers on
  (Audio / record tab). Off: the speakers play the programme as before.
- **HDR**: with "Draw straight to the display (HDR)" (Windows, on by
  default) the tube presents its picture itself in a window of its own over
  the video — HDR (scRGB, else HDR10) when Windows has HDR on for that
  display ("Allow HDR"), SDR otherwise. (v0.8.156) Menus, drop-down lists,
  tooltips and windows that open over the picture are cut out of that window
  (its region: the picture less their rounded rectangles), so they show over
  it — they were hidden behind it. Off: the picture is copied back and drawn
  by this program, tone mapped to SDR.
- The tube runs on its own thread and its own Vulkan device (an RTX: ray
  query).

## Build
Native on Windows: `cargo build --release` (MSVC or GNU). For Zen 4 tuning
copy `cargo_config.toml` to `.cargo\config.toml` first.
Cross-build from Linux (used during development): rustup std for
windows-gnu is built from source with
`RUSTC_BOOTSTRAP=1 cargo build --release --target x86_64-pc-windows-gnu -Zbuild-std=std,panic_abort`
(needs mingw-w64 and the rust `library/` sources). Fast iteration profile:
`cargo build --profile fastdev`.

Workspace layout (v0.8.103, DECISIONS 294): a Cargo workspace, so an edit
recompiles only its own crate and the crates above it. All commands run at
the root (profiles live in the root `Cargo.toml` and apply to every crate);
the exe names stay `ntsc_synth.exe` / `simtest.exe`.

| Crate | Path | Contents | Depends on |
|---|---|---|---|
| `ntsc_base` | `crates/ntsc_base/` | `dsp`, `standard`, `stage` (Stage / ParamSet / wires), `prof`, `pattern` | — |
| `ntsc_signal` | `crates/ntsc_signal/` | `encoder` (generator), `vbi`, `decoder` (receiver) | ntsc_base |
| `ntsc_stages` | `crates/ntsc_stages/` | signal-chain stages (was `src/stages/`) | ntsc_base |
| `crt_core`, `crt_gpu`, `crt_audio` | `crates/crt_*/` | the CRT Simulator's tube (physics; Vulkan ray-query renderer; its sound types), imported unmodified (CRTX, DECISIONS 295) | glam, bytemuck, ash |
| `ntsc_crtx` | `crates/ntsc_crtx/` | CRTX host: drive queue, the tube thread (calibration, renderer, governor, power sequence, readback), orbit camera, virtual camera and its feed | ntsc_signal, crt_core, crt_gpu |
| `ntsc_synth` (root package) | `src/` | lib `ntsc_core`: patch engine + modules, radio-waves `rf`, picture stages, sources / media / audio, pipeline, presets, recorder; bins `ntsc_synth` (UI: `main.rs`, `patch_ui.rs`, `rf_face.rs`, `present.rs`, `crtx_ui.rs`) and `simtest` | the crates above |

`ntsc_core` re-exports the moved modules under their old paths
(`ntsc_core::dsp`, `ntsc_core::decoder`, `ntsc_core::stages`, …). Tests:
`cargo test --profile fastdev --target-dir target-perf --workspace --lib -- <name>`
(all crates' unit tests), `--bin ntsc_synth` (UI tests); radio-waves suite
`cargo test --profile fastdev --target-dir target-perf -p ntsc_synth --lib rf_ -- --include-ignored --test-threads 2`.

## Performance log
Status tab → **Write performance log (10 s)**: records 10 seconds and writes
`perf_log_<date>.txt` in the `logs` folder beside the program: the program version and file,
threads and free memory, the CPU budget (average / worst), patch and
receiver times, every module's time (average / worst / share of the patch),
each Source — how it plays (from RAM, or ffmpeg streaming, loading
progress, why it is not in RAM), time waiting for pictures, framer renders
and their time, rasterising time, late pictures —, the TVs in their own
windows, and the engine's internal sections.

## Hiccup log (audio drop-outs, picture lag)
Always on: every thread that can make the sound drop out or the picture lag
(display / present, receiver, patch, the audio device callback, the ffmpeg
audio input) writes a few numbers per frame or callback into a ring of the
last ~30 s (a few atomics each: no measurable cost). On every audio
under-run (at most one per 30 s), 2 s later, `hiccup_log_<date>.txt` is
written into the **`logs` folder beside the program** (where every log goes)
with the 10 s before and 2 s after it:
* a header: version, OS, hardware threads, thread priorities, the measured
  monitor refresh, the GPU adapter / backend / driver, the audio device
  (rate, channels, format, buffer, host);
* a **summary**: a VERDICT naming what stalled first and for how long
  (display back-pressure after a delayed present — and whether this app's
  GPU work queued behind another program's, or the present / surface
  acquire itself blocked —, the patch thread, decode, CPU preemption
  (wall time ≫ the thread's CPU time), the audio device callback pausing,
  the ffmpeg input running dry), the list of each stage's worst stall in
  the 1.5 s before the drop-out by start time, the lowest audio buffer,
  process CPU and (Windows) the GPU use of every other process;
* a legend and a CSV block (one row per record, times in µs, t in ms
  from the event) for detailed analysis.
* (v0.8.123) the CRTX camera source: every frame of the patch, which
  camera frame it sent and whether it had to send the last one again (no
  new camera frame: the picture stands still for a frame) or dropped some;
  the tube camera's frames (camera time scanned, fields read back); CRTX's
  GPU governor (the frame's GPU work cut finer while another process uses
  the GPU) on each change and once a second. The summary counts the repeats
  and lists, for each, what the tube did in the 300 ms before it (its
  longest frame, stream skipped, the drive running out) and how the
  governor stood (and whether it changed then). To report a stuttering
  virtual camera: **Dump hiccup log** while it stutters.
* (v0.8.125) each CRTX frame's GPU work by part (`tubegpu`: the tube
  camera's optics, target and reads, the frame's whole, frames per field,
  the governor holding its coarsest cut), summed in the summary's CRTX
  line; a patch run over 100 ms names its modules' times ("Long patch
  run"); the summary's rates cover only what was recorded.
* (v0.8.126) the pictures lost and repeated so far, by place (the *Frame
  log* below has each one's time).

Status tab: a live line (audio buffer minimum, under-runs, worst present
interval and missed vsyncs, worst GPU queue latency, worst back-pressure
wait, worst preemption, worst audio callback gap, other processes' GPU,
all over the last 5 s) to watch while another program runs, and **Dump
hiccup log** to write one at any moment. The performance log ends with the
same worst cases over its 10 s.

## Frame log (lost and repeated pictures)
(v0.8.126, owner: "not a single frame can be lost") Every place a picture of
the programme can be dropped, or shown twice, on its way from the Source to
the screen counts it. The top bar shows them as **Lost N** (red when any, else
green) and **repeated M** (amber when any, else green) (v0.8.151; v0.8.150 as
captions over the values; before, one readout **Lost N · repeated M**);
hovering shows the places, and the Status tab has the table and a **Reset**. Each event goes to
`frame_log.txt` in the **`logs` folder beside the program** with its time (UTC) and what
happened; an episode's first event at once, the rest of it (events less than
a second apart) in one line when it ends, or every 10 s while it lasts. The
places, in the order of the chain:
* *source: rate conversion* — a file at a rate the signal does not take
  whole (not retimed, above): file frames passed over or shown again.
* *source: decoder late* — ffmpeg's picture not there in time: the last one
  repeated, then one skipped to stay with the sound.
* *receiver: pacing* — a field period with no picture made (the last shown
  again), or more pictures than field periods (the oldest dropped): the
  receiver's safety net, not used while it keeps time.
* *capture card: rate conversion* — *Display → Capture rate* other than the
  signal's, by drop / repeat: 60 fps from 59.94 fields repeats one every
  16.7 s (a blend loses none as such).
* *receiver: window stalled* — the window took no field for 250 ms (or the
  speakers would have run dry): its oldest field dropped, the simulation
  paced by the clock until the window takes a field again (v0.8.128: it
  waited for two places free in the queue, which a window taking at the
  field rate never leaves — one stall kept it dropping fields and running
  ahead of the sound for good). Not counted while the window is minimized
  (nobody sees it); a TV window counts while it is open or in the grid.
* *receiver: CRTX tube stalled* — the same for the CRTX tube's drive.
* *screen* — the presenter: a field due and not made yet (the last shown
  again); after the window missed refreshes, the fields due are shown one a
  refresh on the refreshes after (a field lasts 2.75 refreshes at 165 Hz:
  none lost) — only locked at one refresh a field (60 Hz) is there no
  refresh to spare, and the ones beyond the first are dropped and counted.
* *CRTX tube* — fields the tube jumped over undrawn (a tube frame later than
  two fields: the stream keeps real time; a field less than half drawn
  counts), or frame time with no drive (the picture held: repeated).
* *recorder* — a picture the encoder did not take in time (the one before
  repeated in the file).
To check a setup: play a clip with a counter or a clock hand that moves
every field (60 fps for NTSC, 50 for PAL), watch the readout, and send
`frame_log.txt` with the hiccup log if anything is counted.
The file dialogs (a Source's file or folder, an audio file, *Load* / *Save
preset*) run on a thread of their own (v0.8.126), as the recorder's: the
window goes on while one is open (before, it stopped for as long as the
dialog was open, and the programme's fields were dropped). Any other stall
of the window (a window drag, where the system holds the window's thread)
still counts.

## Crash log
(v0.8.123) On an internal error (a panic: the program stops, except in the
RF worker, which catches its own), `crash_log_<seconds>.txt` is written into
the `logs` folder beside the program first (v0.8.136: every log the program
writes goes there — crash, frame, hiccup, performance and RF logs — not among
the program files): the version, the thread, the error and where it
happened (the call stack). Send it with a description of what was done just
before. (v0.8.124: the crash of v0.8.123 with many modules — "range end index
… out of range for slice of length 0" — is fixed: the patch's scheduler could
run a group of modules twice at once, DECISIONS 337.) (v0.8.134: v0.8.133 crashed at
startup with any patch — "unknown param mode" —: fixed, DECISIONS 350.)

## Versions
Backups of every delivered version are in `backups\` (ffmpeg excluded).
