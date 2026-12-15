#!/usr/bin/env bash
# Build the hardware-test app for the given components, flash it to the board
# on PORT and run it. Exits 0 when every test case passes.
#
#   PORT=/dev/ttyACM0 test/hardware/run_on_hardware.sh neopixel [component...]
#
# Needs an ESP-IDF environment (export.sh) and the board, with the peripherals
# the tests drive, attached on PORT. Settings:
#   TARGET   chip (default esp32s3)
#   BOARD    extra sdkconfig defaults for the board's pins: a file name in
#            test/hardware/boards/ (e.g. qtpy-esp32s3) or a path
#   TIMEOUT  seconds to wait for the result after flashing (default 300)
#   BUILD    build directory (default test/hardware/build_<BOARD>, or
#            build_<TARGET> without a BOARD): each board keeps its own
#            sdkconfig, which is only created from the defaults the first time
#   BUILD_ONLY  set to 1 to only build (no PORT needed, nothing is flashed)
#   RESET    how to restart the board after flashing: rts (default), watchdog
#            or none (see read_result.py); a board file can set its default
#            with a "# reset: watchdog" line
set -euo pipefail

if [ $# -eq 0 ]; then
  echo "usage: PORT=<serial port> $0 <component> [component...]" >&2
  exit 2
fi
: "${IDF_PATH:?run this from an ESP-IDF environment (source export.sh)}"
BUILD_ONLY="${BUILD_ONLY:-0}"
if [ "$BUILD_ONLY" != 1 ]; then
  : "${PORT:?set PORT to the serial port of the board}"
fi

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
TARGET="${TARGET:-esp32s3}"
if [ -n "${BOARD:-}" ]; then
  BUILD="${BUILD:-$HERE/build_$(basename "$BOARD")}"
else
  BUILD="${BUILD:-$HERE/build_$TARGET}"
fi
TIMEOUT="${TIMEOUT:-300}"

defaults="$HERE/sdkconfig.defaults"
if [ -n "${BOARD:-}" ]; then
  board_file="$BOARD"
  [ -f "$board_file" ] || board_file="$HERE/boards/$BOARD"
  if [ ! -f "$board_file" ]; then
    echo "no board defaults: $BOARD (looked for $HERE/boards/$BOARD)" >&2
    exit 2
  fi
  defaults="$defaults;$board_file"
  if [ -z "${RESET:-}" ]; then
    RESET="$(sed -n 's/^# reset: *\([a-z]*\).*/\1/p' "$board_file" | head -n 1)"
  fi
fi
RESET="${RESET:-rts}"

components="$*"
# sdkconfig in the build dir, so the source tree stays clean and a different
# BUILD starts from the defaults
idf.py -C "$HERE" -B "$BUILD" -DSDKCONFIG="$BUILD/sdkconfig" -DIDF_TARGET="$TARGET" \
  -DSDKCONFIG_DEFAULTS="$defaults" -DESPP_HARDWARE_TESTS="${components// /;}" build
if [ "$BUILD_ONLY" = 1 ]; then
  exit 0
fi
idf.py -C "$HERE" -B "$BUILD" -DSDKCONFIG="$BUILD/sdkconfig" -p "$PORT" flash

LOG="$BUILD/hardware-serial.log"
python "$HERE/read_result.py" --port "$PORT" --timeout "$TIMEOUT" --log "$LOG" --reset "$RESET"
