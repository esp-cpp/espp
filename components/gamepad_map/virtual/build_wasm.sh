#!/usr/bin/env bash
# Build the virtual gamepad map device for the Gamepad Map console's "virtual
# device" transport, with a pinned Emscripten:
#
#   source <emsdk>/emsdk_env.sh   # emsdk install 4.0.10 && emsdk activate 4.0.10
#   components/gamepad_map/virtual/build_wasm.sh [out.js]
#
# Writes components/gamepad_map/web/virtual_gamepad_map.js by default
# (gitignored): the WebAssembly module inlined (base64) in its loader, so the
# console picks it up from file:// as well as from the published apps (the
# docs build runs this, then copies it beside the page). A page without it
# does not offer the virtual device.
set -euo pipefail
EMSCRIPTEN_VERSION=4.0.10
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
components="$(cd "$here/../.." && pwd)"
have="$(emcc --version | head -1 | sed -E 's/.* ([0-9]+\.[0-9]+\.[0-9]+) .*/\1/')"
if [ "$have" != "$EMSCRIPTEN_VERSION" ]; then
  echo "need Emscripten $EMSCRIPTEN_VERSION (emsdk install/activate $EMSCRIPTEN_VERSION), have $have" >&2
  exit 1
fi
out="${1:-$components/gamepad_map/web/virtual_gamepad_map.js}"
mkdir -p "$(dirname "$out")"
for h in "$components/format/detail/fmt/include/fmt/format.h" \
         "$components/serialization/detail/alpaca/include/alpaca/alpaca.h"; do
  [ -f "$h" ] || { echo "missing $h: git submodule update --init components/format/detail/fmt components/serialization/detail/alpaca" >&2; exit 1; }
done
includes=(-I"$here")
for d in "$components"/*/include; do includes+=(-I"$d"); done
includes+=(-isystem "$components/format/detail/fmt/include"
           -isystem "$components/serialization/detail/alpaca/include")
exports=_vgm_create,_vgm_destroy,_vgm_alloc,_vgm_free,_vgm_feed,_vgm_tick,_vgm_output,_vgm_output_size,_vgm_set_button,_vgm_set_axis,_vgm_rumble_tests
em++ -std=c++23 -Oz -fno-exceptions -flto "${includes[@]}" \
  "$here/virtual_gamepad_map_wasm.cpp" \
  "$components/logger/src/logger.cpp" "$components/task/src/task.cpp" \
  -sMODULARIZE -sEXPORT_NAME=VirtualGamepadMapModule -sENVIRONMENT=web,node -sSINGLE_FILE=1 \
  -sALLOW_MEMORY_GROWTH -sASSERTIONS=0 \
  -sEXPORTED_FUNCTIONS="$exports" -sEXPORTED_RUNTIME_METHODS=HEAPU8 \
  -o "$out"
echo "wrote $out ($(wc -c < "$out" | tr -d ' ') bytes)"
