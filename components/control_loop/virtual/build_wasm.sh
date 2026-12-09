#!/usr/bin/env bash
# Build the virtual devices of the Control Lab and Drive Lab web apps' "virtual
# device" transport, with a pinned Emscripten:
#
#   source <emsdk>/emsdk_env.sh   # emsdk install 4.0.10 && emsdk activate 4.0.10
#   components/control_loop/virtual/build_wasm.sh [out_dir]
#
# Writes components/control_loop/web/virtual_control_loop.js and
# virtual_drive.js by default (gitignored): each a WebAssembly module inlined
# (base64) in its loader, so the
# web app picks it up from file:// as well as from the published apps (the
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
out_dir="${1:-$components/control_loop/web}"
mkdir -p "$out_dir"
for h in "$components/format/detail/fmt/include/fmt/format.h" \
         "$components/serialization/detail/alpaca/include/alpaca/alpaca.h"; do
  [ -f "$h" ] || { echo "missing $h: git submodule update --init components/format/detail/fmt components/serialization/detail/alpaca" >&2; exit 1; }
done
includes=(-I"$here")
for d in "$components"/*/include; do includes+=(-I"$d"); done
includes+=(-isystem "$components/format/detail/fmt/include"
           -isystem "$components/serialization/detail/alpaca/include")
build() { # name prefix factory
  local name=$1 prefix=$2 factory=$3 out="$out_dir/$1.js"
  local exports="_${prefix}_create,_${prefix}_destroy,_${prefix}_alloc,_${prefix}_free,_${prefix}_feed,_${prefix}_tick,_${prefix}_output,_${prefix}_output_size"
  em++ -std=c++23 -Oz -fno-exceptions -flto "${includes[@]}" \
    "$here/${name}_wasm.cpp" \
    "$components/logger/src/logger.cpp" "$components/task/src/task.cpp" \
    "$components/timer/src/timer.cpp" \
    "$components/plant/src/plant.cpp" \
    "$components/trajectory_planner/src/trajectory_planner.cpp" \
    -sMODULARIZE -sEXPORT_NAME="$factory" -sENVIRONMENT=web,node -sSINGLE_FILE=1 \
    -sALLOW_MEMORY_GROWTH -sASSERTIONS=0 \
    -sEXPORTED_FUNCTIONS="$exports" -sEXPORTED_RUNTIME_METHODS=HEAPU8 \
    -o "$out"
  echo "wrote $out ($(wc -c < "$out" | tr -d ' ') bytes)"
}
build virtual_control_loop vcl VirtualControlLoopModule
build virtual_drive vd VirtualDriveModule
