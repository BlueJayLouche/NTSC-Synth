#!/usr/bin/env bash
# Builds ntsc_synth.exe for Windows on Linux. This is how the released .exe is built.
# Needs rustup (https://rustup.rs) and MinGW-w64 (Debian / Ubuntu: sudo apt install mingw-w64).
# The Rust version is fixed by rust-toolchain.toml. See BUILDING.md.
set -euo pipefail
cd "$(dirname "$0")"
export NTSC_SYNTH_VERSION=0.8.165
export CARGO_TARGET_X86_64_PC_WINDOWS_GNU_LINKER=x86_64-w64-mingw32-gcc
if [ "${BUILD_STD:-0}" = "1" ]; then
  # Without the target's prebuilt standard library (no network for rustup): build it from the
  # rust-src component instead (rustup component add rust-src).
  RUSTC_BOOTSTRAP=1 cargo build --release --locked --target x86_64-pc-windows-gnu \
    -Zbuild-std=std,panic_abort --bin ntsc_synth
else
  rustup target add x86_64-pc-windows-gnu
  cargo build --release --locked --target x86_64-pc-windows-gnu --bin ntsc_synth
fi
echo "Built: target/x86_64-pc-windows-gnu/release/ntsc_synth.exe"
echo "Put ffmpeg.exe next to it to open video files."
