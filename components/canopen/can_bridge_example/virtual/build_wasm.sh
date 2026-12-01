#!/usr/bin/env bash
# Build the virtual CAN bridge for the web apps' "virtual device" transport,
# with a pinned Emscripten:
#
#   source <emsdk>/emsdk_env.sh   # emsdk install 4.0.10 && emsdk activate 4.0.10
#   components/canopen/can_bridge_example/virtual/build_wasm.sh [out.js]
#
# Writes components/canopen/web/virtual_can_bridge.js by default (gitignored):
# the WebAssembly module inlined (base64) in its loader, so the CAN bridge
# console and the DS402 panel pick it up from file:// as well as from the
# published apps (the docs build runs this, then copies it beside the pages).
# Pages without it simply do not offer the virtual device.
set -euo pipefail
EMSCRIPTEN_VERSION=4.0.10
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
example="$(cd "$here/.." && pwd)"
components="$(cd "$example/../.." && pwd)"
have="$(emcc --version | head -1 | sed -E 's/.* ([0-9]+\.[0-9]+\.[0-9]+) .*/\1/')"
if [ "$have" != "$EMSCRIPTEN_VERSION" ]; then
  echo "need Emscripten $EMSCRIPTEN_VERSION (emsdk install/activate $EMSCRIPTEN_VERSION), have $have" >&2
  exit 1
fi
out="${1:-$components/canopen/web/virtual_can_bridge.js}"
mkdir -p "$(dirname "$out")"
exports=_vcb_create,_vcb_destroy,_vcb_alloc,_vcb_free,_vcb_feed,_vcb_tick,_vcb_output,_vcb_output_size,_vcb_set_node_connected,_vcb_node_connected
em++ -std=c++23 -Oz -fno-exceptions -flto \
  -I"$example/main" -I"$here" \
  -I"$components/stream_frame/include" -I"$components/dispatcher/include" \
  -I"$components/canopen/include" \
  "$here/virtual_can_bridge_wasm.cpp" \
  -sMODULARIZE -sEXPORT_NAME=VirtualCanBridgeModule -sENVIRONMENT=web,node -sSINGLE_FILE=1 \
  -sALLOW_MEMORY_GROWTH -sFILESYSTEM=0 -sASSERTIONS=0 \
  -sEXPORTED_FUNCTIONS="$exports" -sEXPORTED_RUNTIME_METHODS=HEAPU8 \
  -o "$out"
echo "wrote $out ($(wc -c < "$out" | tr -d ' ') bytes)"
