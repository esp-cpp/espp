# Component target tests

Some components can only be tested with ESP-IDF itself underneath: `nvs` needs
the NVS library on a flash partition, other components need FreeRTOS, the
partition table or a peripheral driver. Their tests live in
`components/<name>/target_test/*.cpp`, use [doctest](../../external/doctest)
like the host tests ([../README.md](../README.md)), and run in this ESP-IDF app
on an ESP32 and an ESP32-S3: in Espressif's QEMU in CI, or on a board. (The S3 has
vector instructions, which some components use.)

Everything that does not need ESP-IDF belongs in a host test
(`components/<name>/test/`), which is faster and runs on Linux, macOS and
Windows. Tests that need peripherals QEMU does not emulate, or wiring, are
hardware tests (`components/<name>/hardware_test/`, see
[../hardware/README.md](../hardware/README.md)).

## Running

From an ESP-IDF environment (`source $IDF_PATH/export.sh`) with QEMU installed
(`python $IDF_PATH/tools/idf_tools.py install qemu-xtensa`):

```console
test/target/run_in_qemu.sh nvs              # one component's tests
test/target/run_in_qemu.sh nvs other_comp   # several in one app
```

For each of the two chips the script builds the app with those components' tests,
boots it in QEMU and prints the doctest report. It exits 0 when every test case
passes on both; `TARGETS=esp32` or `TARGETS=esp32s3` is for only one of them.
`TIMEOUT` (seconds, default 120) bounds each run; `QEMU=<path>` picks the binary
when `qemu-system-xtensa` is not on `PATH`; `BUILD=<dir>` moves the build
directory. The full serial logs are in `build/qemu-serial.log` and
`build_esp32s3/qemu-serial.log`.

On a board, build and flash the same app:

```console
idf.py -C test/target -B test/target/build -DSDKCONFIG=test/target/build/sdkconfig \
  -DESPP_TARGET_TESTS=nvs flash monitor
```

CI (`.github/workflows/target_tests.yml`) runs every component that has a
`target_test/` directory.

## Writing a target test

Add `components/<name>/target_test/<name>_target_test.cpp`:

```cpp
#include <doctest/doctest.h>

#include "nvs.hpp"

TEST_CASE("a string reads back exactly") {
  // ... CHECK / REQUIRE as in a host test
}
```

- No `main()`: the app's `main/main.cpp` runs every registered test case, then
  prints `ESPP_TARGET_TESTS: PASS` or `ESPP_TARGET_TESTS: FAIL`. An app with no
  registered test cases fails.
- The component is built with its own `REQUIRES`; the test file can include its
  headers and anything they depend on.
- Test cases share one boot (and one NVS partition), in file and declaration
  order; give each test its own keys or other state, and do not depend on what
  an earlier test case left behind.
- The app runs on the esp32 machine with 4 MB of flash, 4 MB of PSRAM and no
  network (`-nic none`).
