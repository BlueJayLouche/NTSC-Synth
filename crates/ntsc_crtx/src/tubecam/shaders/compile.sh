#!/bin/sh
# Compiles the tube camera's shaders to SPIR-V (glslangValidator, Vulkan
# SDK). The .spv files are checked in; this runs only after a shader edit.
cd "$(dirname "$0")" || exit 1
for f in tube_optics tube_resolve tube_target tube_overlay; do
  glslangValidator -V --target-env vulkan1.2 -I. "$f.comp" -o "spv/$f.spv" || exit 1
done
