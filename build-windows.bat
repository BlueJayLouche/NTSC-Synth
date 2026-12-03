@echo off
rem Builds ntsc_synth.exe on Windows.
rem Needs Rust (https://rustup.rs) with the Visual Studio C++ Build Tools, which rustup's installer
rem offers to install. The Rust version is fixed by rust-toolchain.toml; rustup installs it the
rem first time. See BUILDING.md.
setlocal
cd /d "%~dp0"
set NTSC_SYNTH_VERSION=0.8.165
cargo build --release --locked --bin ntsc_synth
if errorlevel 1 (
  echo Build failed.
  exit /b 1
)
echo.
echo Built: target\release\ntsc_synth.exe
echo Put ffmpeg.exe next to it to open video files.
