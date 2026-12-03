#!/bin/sh
# Compiles the shaders to SPIR-V. Needs glslangValidator from the Vulkan SDK.
# The .spv files are checked in, so this only runs after a shader edit.
cd "$(dirname "$0")" || exit 1
for f in beam land resolve emit gather camera glare frost stage stage_light halation raybench scatter magnet sound wave wave_ears arrive cabinet; do
  glslangValidator -V --target-env vulkan1.2 -I. "$f.comp" -o "spv/$f.spv" -q || exit 1
done
glslangValidator -V --target-env vulkan1.2 present.vert -o spv/present_vert.spv -q || exit 1
glslangValidator -V --target-env vulkan1.2 present.frag -o spv/present_frag.spv -q || exit 1
