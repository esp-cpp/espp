#!/usr/bin/env bash
# Build the linkage console's C++ side (espp::FiveBar, espp::FourBar, espp::Workspace and
# what the page asks of them, linkage_console.hpp) for the linkage_console web app, with a
# pinned Emscripten:
#
#   source <emsdk>/emsdk_env.sh   # emsdk install 4.0.10 && emsdk activate 4.0.10
#   components/linkage/console/build_wasm.sh [out.js]
#
# Writes components/linkage/web/linkage_solver.js by default (gitignored): the
# WebAssembly module inlined (base64) in its loader, so the page works from
# file:// as well as from the published apps (the docs build runs this, then
# copies it beside the page). Without it the page says how to build it.
set -euo pipefail
EMSCRIPTEN_VERSION=4.0.10
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
components="$(cd "$here/../.." && pwd)"
have="$(emcc --version | head -1 | sed -E 's/.* ([0-9]+\.[0-9]+\.[0-9]+) .*/\1/')"
if [ "$have" != "$EMSCRIPTEN_VERSION" ]; then
  echo "need Emscripten $EMSCRIPTEN_VERSION (emsdk install/activate $EMSCRIPTEN_VERSION), have $have" >&2
  exit 1
fi
out="${1:-$components/linkage/web/linkage_solver.js}"
mkdir -p "$(dirname "$out")"
fmt="$components/format/detail/fmt/include"
[ -f "$fmt/fmt/format.h" ] || { echo "missing $fmt/fmt/format.h: git submodule update --init components/format/detail/fmt" >&2; exit 1; }
# header-only: the solver and what it builds on (math's formatters need fmt)
em++ -std=c++23 -Oz -fno-exceptions -flto -I"$here" -I"$components/linkage/include" \
  -I"$components/collision/include" -I"$components/math/include" -I"$components/format/include" -isystem "$fmt" \
  "$here/linkage_console_wasm.cpp" \
  -sMODULARIZE -sEXPORT_NAME=LinkageSolverModule -sENVIRONMENT=web,node -sSINGLE_FILE=1 \
  -sALLOW_MEMORY_GROWTH -sFILESYSTEM=0 -sASSERTIONS=0 \
  -sEXPORTED_FUNCTIONS=_lk_presets,_lk_set,_lk_precision,_lk_forward,_lk_inverse,_lk_reach,_lk_four_set,_lk_four_forward,_lk_four_inverse,_lk_four_nearest,_lk_four_path,_lk_read_file,_lk_limits,_lk_check,_lk_four_check,_lk_allowed,_lk_allowed_joints,_lk_four_allowed,_lk_moves,_lk_four_moves,_malloc,_free \
  -sEXPORTED_RUNTIME_METHODS=UTF8ToString,stringToNewUTF8 \
  -o "$out"
echo "wrote $out ($(wc -c < "$out" | tr -d ' ') bytes)"
