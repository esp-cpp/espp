#!/usr/bin/env bash
# Build the target-test app for the given components and run it on an ESP32 and on
# an ESP32-S3 in QEMU. Exits 0 when every test case passes on both.
#
#   test/target/run_in_qemu.sh nvs [other components...]
#
# Needs an ESP-IDF environment (export.sh) with Espressif's QEMU installed
# (python $IDF_PATH/tools/idf_tools.py install qemu-xtensa), or QEMU=<path to
# qemu-system-xtensa>. TIMEOUT (seconds, default 120) bounds each run.
# TARGETS=esp32 or TARGETS=esp32s3 is for only one of them.
set -euo pipefail

if [ $# -eq 0 ]; then
  echo "usage: $0 <component> [component...]" >&2
  exit 2
fi
: "${IDF_PATH:?run this from an ESP-IDF environment (source export.sh)}"

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BUILD="${BUILD:-$HERE/build}"
TIMEOUT="${TIMEOUT:-120}"
QEMU="${QEMU:-$(command -v qemu-system-xtensa || true)}"
if [ -z "$QEMU" ]; then
  echo "qemu-system-xtensa not found: install it with idf_tools.py or set QEMU" >&2
  exit 2
fi

TARGETS="${TARGETS:-esp32 esp32s3}"
if [ "$TARGETS" != "${TARGETS%% *}" ]; then
  # several chips: once more for each, in a build directory of its own
  failed=""
  for target in $TARGETS; do
    build="$BUILD"
    [ "$target" = esp32 ] || build="${BUILD}_$target"
    echo "== $target"
    TARGETS="$target" BUILD="$build" "${BASH_SOURCE[0]}" "$@" || failed="$failed $target"
  done
  [ -z "$failed" ] || echo "failed on:$failed" >&2
  [ -z "$failed" ]
  exit
fi
case "$TARGETS" in
  esp32) machine=(-M esp32 -m 4M -global driver=timer.esp32.timg,property=wdt_disable,value=true) ;;
  esp32s3) machine=(-M esp32s3 -global driver=timer.esp32s3.timg,property=wdt_disable,value=true) ;;
  *)
    echo "there is no QEMU machine for $TARGETS here" >&2
    exit 2 ;;
esac

components="$*"
# sdkconfig in the build dir, so the source tree stays clean and a different
# BUILD starts from sdkconfig.defaults
idf.py -C "$HERE" -B "$BUILD" -DSDKCONFIG="$BUILD/sdkconfig" -DIDF_TARGET="$TARGETS" \
  -DESPP_TARGET_TESTS="${components// /;}" build
(cd "$BUILD" && python -m esptool --chip "$TARGETS" merge-bin --fill-flash-size 4MB \
  -o qemu_flash.bin @flash_args > /dev/null)

LOG="$BUILD/qemu-serial.log"
: > "$LOG"
"$QEMU" "${machine[@]}" \
  -drive file="$BUILD/qemu_flash.bin",if=mtd,format=raw \
  -nic none -nographic -monitor none -serial file:"$LOG" &
qemu_pid=$!
trap 'kill $qemu_pid 2>/dev/null || true' EXIT

result=""
for _ in $(seq 1 "$TIMEOUT"); do
  if grep -q "ESPP_TARGET_TESTS: PASS" "$LOG"; then result=PASS; break; fi
  if grep -q "ESPP_TARGET_TESTS: FAIL" "$LOG"; then result=FAIL; break; fi
  if ! kill -0 $qemu_pid 2>/dev/null; then break; fi
  sleep 1
done

# the doctest report, without the boot log
sed -n '/^\[doctest\]/,$p' "$LOG"
case "$result" in
  PASS) exit 0 ;;
  FAIL) exit 1 ;;
  *)
    echo "no result within ${TIMEOUT} s; the full serial log:" >&2
    cat "$LOG" >&2
    exit 1 ;;
esac
