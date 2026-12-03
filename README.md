<p align="center">
  <img src="docs/images/header.svg" alt="NTSC Synth" width="100%">
</p>

<p align="center">
  <a href="../../releases/latest"><b>Download for Windows</b></a>
  &nbsp;·&nbsp;
  <a href="docs/USER_MANUAL.md"><b>Manual</b></a>
  &nbsp;·&nbsp;
  <a href="BUILDING.md"><b>Build from source</b></a>
</p>

NTSC Synth is a video synthesizer for Windows, built on a real-time simulation of the analog
composite video waveform. Despite the name, the software supports all 10 analog video standards.
The entire waveform is simulated in a modular patchbay environment.

![NTSC Synth's patchbay and the receiver's picture](docs/images/screenshot.png)

## Developer's preamble:

Hi, this paragraph is me, Statpow; not Claude output. I would like to warn you, the user, that this entire project is AI output. It's a tool/toy I made for my own self and it got so great and so fun that I am deciding to share it with you for you to do with it whatever you so please. but with this I must warn you: Run it at your own risk. Do not run other user's patches if you do not know them on a friendly personal basis. this software might have vulnerabilities or simply endanger your system. I take no responsibility in this I just do not have the time, effort or knowledge to skim its hundreds of thousands lines of codes and comments. Claude is AI and makes mistakes.

I would also like to remind you that this is unlicensed. AKA "Do whatever the fuck you want with this" You can make your own branch, take full credit for it I really don't care. Just keep in mind that any 3rd party software in this project such as FFMPEG is still under their own license.

Any questions, feature request or whatever you wanna tell me? Reach me on discord: thisusersucksss

(I can be rude but I usually reply fast, don't be intimidated I am just a very impatient person)

Happy synthesising!

## Pictures

Each picture is the receiver's output, rebuilt from the simulated waveform.

<table>
  <tr>
    <td width="33%"><img src="docs/images/synth-spiral.jpg" alt="Rainbow spiral"><br><sub>Waveform generator → Polarizer → Colorizer, through a VCR</sub></td>
    <td width="33%"><img src="docs/images/pal-weak-signal.jpg" alt="PAL test card with a weak signal"><br><sub>PAL test card over the RF link: a weak signal and an echo</sub></td>
    <td width="33%"><img src="docs/images/vhs-worn-tape.jpg" alt="Colour bars from a worn tape"><br><sub>Colour bars played from a worn tape in the VCR</sub></td>
  </tr>
  <tr>
    <td width="33%"><img src="docs/images/synth-kaleidoscope.jpg" alt="Kaleidoscope pattern"><br><sub>Waveform generator → Mirror / kaleidoscope → Cosine palettes</sub></td>
    <td width="33%"><img src="docs/images/pal-co-channel.jpg" alt="PAL test card with co-channel interference"><br><sub>PAL test card with co-channel interference</sub></td>
    <td width="33%"><img src="docs/images/satellite-noise.jpg" alt="Colour bars with satellite noise"><br><sub>Colour bars over a weak satellite FM link</sub></td>
  </tr>
</table>

## Features

- **Standards:** NTSC-M, NTSC-J, NTSC-4.43, PAL-B/G, PAL-I, PAL-M, PAL-N, SECAM-B/G, SECAM-D/K
  and SECAM-L, interlaced or progressive.
- **Patch bay:** 113 modules, patched together with cables: sources, generators, colour, mixers,
  processors, spatial effects, audio and equipment. Each module has its own Help page in the
  program.
- **Equipment models:** VCR, LaserDisc player, time-base corrector, vision mixer, RF link, cable
  TV plant, satellite FM link, SDR receiver and a 2D radio field simulation.
- **Sources and output:** video files (through ffmpeg), test patterns and generators in; presets
  save the whole patch, and the output can be recorded to a video file.
- **CRTX:** a ray-traced, physically simulated CRT picture tube that can display the receiver's
  picture. It needs a GPU with Vulkan ray tracing.

![CRTX doing video feedback with its tube camera](docs/images/crtx-feedback.png)

Here is an example of CRTX using a video feedback setup with a tube camera.
[CRTX video showcase](https://www.youtube.com/watch?v=zGhB88qlilE)

## Download and run

1. Download `NTSC-Synth-v0.8.165-windows-x64.zip` from the
   [latest release](../../releases/latest).
2. Unzip it anywhere.
3. Run `ntsc_synth.exe`. Keep `ffmpeg.exe` in the same folder: it decodes video files.

The program is not code-signed. Windows SmartScreen may show "Windows protected your PC" the
first time; choose **More info**, then **Run anyway**.

To check the download, compare its fingerprint with `SHA256SUMS.txt` on the release page:
`certutil -hashfile NTSC-Synth-v0.8.165-windows-x64.zip SHA256` in a command prompt.

### Requirements

| Part | Needed |
|---|---|
| System | Windows 10 or 11, 64-bit |
| CPU | AVX2 and FMA: Intel 4th generation Core ("Haswell") or later, AMD Ryzen or later. For other CPUs, see [BUILDING.md](BUILDING.md). |
| GPU | DirectX 12 or Vulkan. CRTX also needs Vulkan 1.3 ray queries: NVIDIA GeForce RTX, AMD Radeon RX 6000 or later, Intel Arc. |
| Audio | Any output device (sound is optional) |

## Build from source

See [BUILDING.md](BUILDING.md). In short: install Rust from <https://rustup.rs>, then run
`build-windows.bat` on Windows, or `build-windows-cross.sh` on Linux (which is how the released
.exe is built).

The code is mapped in [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md), and the design decisions
behind it are in [docs/DECISIONS.md](docs/DECISIONS.md).

## License

NTSC Synth's own code is released into the public domain under **The Unlicense**: see
[LICENSE](LICENSE). Anyone may use, copy, change, sell or distribute it, for any purpose, without
asking. It is provided **as is**, with no warranty of any kind.

Third-party parts keep their own licences: the Rust libraries built into the program, the fonts,
the measured head data used by CRTX's sound, and ffmpeg, which is bundled in the Windows download
under the GNU GPL v3. See [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).

## Security

To report a security problem, see [SECURITY.md](SECURITY.md).
