#!/usr/bin/env bash
# Build the HID descriptor inspector's C++ side (hid-rp's ReportMap and
# decoders) for the hid_descriptor_inspector web app, with a pinned Emscripten:
#
#   source <emsdk>/emsdk_env.sh   # emsdk install 4.0.10 && emsdk activate 4.0.10
#   components/hid-rp/inspector/build_wasm.sh [out.js]
#
# Writes components/hid-rp/web/hid_inspector.js by default (gitignored): the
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
out="${1:-$components/hid-rp/web/hid_inspector.js}"
mkdir -p "$(dirname "$out")"
for h in "$components/hid-rp/detail/hid-rp/hid-rp/hid/rdf/parser.hpp" \
         "$components/format/detail/fmt/include/fmt/format.h"; do
  [ -f "$h" ] || { echo "missing $h: git submodule update --init components/hid-rp/detail/hid-rp components/format/detail/fmt" >&2; exit 1; }
done
includes=(-I"$here")
for d in "$components"/*/include; do includes+=(-I"$d"); done
includes+=(-isystem "$components/hid-rp/detail/hid-rp/hid-rp"
           -isystem "$components/format/detail/fmt/include")
# -fno-exceptions, as the firmware builds hid-rp (ReportMap::parse() checks the
# descriptor first, so its parser's assertions are never needed)
em++ -std=c++23 -Oz -fno-exceptions -flto "${includes[@]}" "$here/hid_inspector_wasm.cpp" \
  -sMODULARIZE -sEXPORT_NAME=HidInspectorModule -sENVIRONMENT=web,node -sSINGLE_FILE=1 \
  -sALLOW_MEMORY_GROWTH -sFILESYSTEM=0 -sASSERTIONS=0 \
  -sEXPORTED_FUNCTIONS=_hri_alloc,_hri_free,_hri_parse,_hri_decode,_hri_presets \
  -sEXPORTED_RUNTIME_METHODS=HEAPU8,UTF8ToString \
  -o "$out"
echo "wrote $out ($(wc -c < "$out" | tr -d ' ') bytes)"
