# Security

## Reporting a problem

Please do not report security problems in public issues. Use GitHub's private reporting
instead: open the repository's **Security** tab and choose **Report a vulnerability**. Only the
maintainer sees the report.

Include what you found, which version (shown when you hover over the logo in the program's top
bar), and how to reproduce it.

## Downloads

Download NTSC Synth only from this repository's **Releases** page, and check the zip against
`SHA256SUMS.txt` there (see the README). The program is not code-signed.

## What the program does

NTSC Synth reads the files you open (videos, images, presets) and runs ffmpeg to decode videos:
the `ffmpeg.exe` next to `ntsc_synth.exe`, or else one on your PATH. It writes its logs and crash
reports into a `logs` folder beside the program. It has no network code: it sends nothing over
the network and has no update or telemetry service.
