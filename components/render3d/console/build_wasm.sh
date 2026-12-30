#!/usr/bin/env bash
# Build the Scene Lab's C++ side (scene_lab.hpp and flat_lab.hpp: espp's gltf, png, collision,
# render3d, render2d and dirty_regions, the simulation of render3d's crates example and the table of
# render2d's pinball example) for the scene_lab web app, with a pinned Emscripten:
#
#   source <emsdk>/emsdk_env.sh   # emsdk install 4.0.10 && emsdk activate 4.0.10
#   components/render3d/console/build_wasm.sh [out.js]
#
# Writes components/render3d/web/scene_lab_wasm.js by default (gitignored): the WebAssembly
# module inlined (base64) in its loader, so the page works from file:// as well as from the
# published apps (the docs build runs this, then copies it beside the page). Without it the
# page says how to build it.
set -euo pipefail
EMSCRIPTEN_VERSION=4.0.10
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
components="$(cd "$here/../.." && pwd)"
have="$(emcc --version | head -1 | sed -E 's/.* ([0-9]+\.[0-9]+\.[0-9]+) .*/\1/')"
if [ "$have" != "$EMSCRIPTEN_VERSION" ]; then
  echo "need Emscripten $EMSCRIPTEN_VERSION (emsdk install/activate $EMSCRIPTEN_VERSION), have $have" >&2
  exit 1
fi
out="${1:-$components/render3d/web/scene_lab_wasm.js}"
mkdir -p "$(dirname "$out")"
fmt="$components/format/detail/fmt/include"
cgltf="$components/gltf/detail/cgltf"
[ -f "$fmt/fmt/format.h" ] || { echo "missing $fmt/fmt/format.h: git submodule update --init components/format/detail/fmt" >&2; exit 1; }
[ -f "$cgltf/cgltf.h" ] || { echo "missing $cgltf/cgltf.h: git submodule update --init components/gltf/detail/cgltf" >&2; exit 1; }
example="$components/render3d/crates_example/main"
pinball="$components/render2d/pinball_example/main"
functions=$(sed -nE 's/^[a-z].*[ *](sl_[a-z_]+)\(.*\{.*/_\1/p' "$here/scene_lab_wasm.cpp" | sort -u | paste -sd, -)
em++ -std=c++23 -Os -flto -fno-exceptions -fno-rtti -Wno-c23-extensions \
  -I"$here" -I"$example" -I"$pinball" -I"$components/render2d/example/main" \
  -I"$components/render2d/include" -I"$components/gltf/src" -I"$components/gltf/include" -isystem "$cgltf" -I"$components/png/include" \
  -I"$components/render3d/include" -I"$components/dirty_regions/include" \
  -I"$components/collision/include" -I"$components/math/include" \
  -I"$components/format/include" -isystem "$fmt" --embed-dir="$components/gltf/example/main" \
  "$here/scene_lab_wasm.cpp" "$here/scene_lab.cpp" "$here/flat_lab.cpp" \
  "$example/world.cpp" "$example/room.cpp" "$example/effects.cpp" "$pinball/table.cpp" \
  "$components/render2d/src/render2d.cpp" "$components/dirty_regions/src/dirty_regions.cpp" \
  "$components/gltf/src/gltf.cpp" "$components/gltf/src/cgltf.cpp" "$components/png/src/png.cpp" \
  "$components/render3d/src/render3d.cpp" \
  -sMODULARIZE -sEXPORT_NAME=SceneLabModule -sENVIRONMENT=web,node -sSINGLE_FILE=1 \
  -Wl,--wrap=malloc,--wrap=calloc,--wrap=realloc,--wrap=free \
  -sALLOW_MEMORY_GROWTH -sFILESYSTEM=0 -sASSERTIONS=0 -sSTACK_SIZE=1MB \
  -sEXPORTED_FUNCTIONS="$functions" \
  -sEXPORTED_RUNTIME_METHODS=UTF8ToString,HEAPU8 \
  -o "$out"
echo "wrote $out ($(wc -c < "$out" | tr -d ' ') bytes)"
