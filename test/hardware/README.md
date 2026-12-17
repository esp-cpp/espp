# Component hardware tests

Some behaviour can only be checked on a real board with the peripheral
attached: an LED strip being driven, a motor turning, a display or sensor on
its bus. Those tests live in `components/<name>/hardware_test/`, next to the
component, instead of in its example: the example stays a short, readable
"how to use it", and the tests can be as thorough as they need to be.

They use [doctest](../../external/doctest), like the host tests
([../README.md](../README.md)) and the QEMU target tests
([../target/README.md](../target/README.md)), and run in this ESP-IDF app on
the board. CI builds the app with every component's hardware tests (so they
keep compiling) but cannot run them: run them on your bench before merging a
change to a component that has them.

| Kind | Where | Runs on | Run by |
|---|---|---|---|
| host test | `components/<name>/test/` | your computer | CI, `./run_host_tests.sh` |
| target test | `components/<name>/target_test/` | an ESP32 in QEMU | CI, `test/target/run_in_qemu.sh` |
| hardware test | `components/<name>/hardware_test/` | a board with the hardware | you, `test/hardware/run_on_hardware.sh` |

## Running

From an ESP-IDF environment (`source $IDF_PATH/export.sh`), with the board and
the peripherals the tests drive attached:

```console
PORT=/dev/cu.usbmodem1101 BOARD=qtpy-esp32s3 test/hardware/run_on_hardware.sh neopixel rmt
```

The script builds the app with those components' hardware tests, flashes it,
resets the board, prints the doctest report and exits 0 when every test case
passes. Settings (environment variables):

- `PORT`: the board's serial port (required unless `BUILD_ONLY=1`).
- `TARGET`: the chip (default `esp32s3`).
- `BOARD`: sdkconfig defaults with the board's pins, a file in
  [boards/](boards/) (e.g. `qtpy-esp32s3`) or a path. Without it, each
  setting's default from the component's `hardware_test/Kconfig` applies.
- `TIMEOUT`: seconds to wait for the result (default 300).
- `BUILD`: the build directory (default `test/hardware/build_<BOARD>`, or
  `test/hardware/build_<TARGET>` without a `BOARD`).
- `BUILD_ONLY`: `1` only builds the app (no `PORT` needed, nothing is
  flashed), e.g. to check that the tests compile for a board.
- `RESET`: how the board is restarted after flashing: `rts` (default, like
  esptool's hard reset), `watchdog` (esptool resets the chip with its RTC
  watchdog: for a board that an RTS reset leaves in the ROM download mode) or
  `none`. A board file can set its default with a `# reset: watchdog` line.

The sdkconfig lives in the build directory and is only created from the
defaults the first time, so each board gets its own build directory by
default; delete it to pick up changed defaults. The full serial log is in
`<BUILD>/hardware-serial.log`. To change a setting for one run, use
`idf.py -C test/hardware -B <BUILD> menuconfig` ("espp hardware tests") and
run the script again with the same `BUILD`.

A crash fails the run at once: the app halts on a panic
(`CONFIG_ESP_SYSTEM_PANIC_PRINT_HALT`), and the script stops reading on a
`Guru Meditation`, `abort() was called`, `Backtrace:` or brownout line, or
when the board boots again after the app started (so a run that reboots and
then passes on its next boot is not a pass). To apply the same checks to a
saved serial log: `python test/hardware/read_result.py --replay <log>`.

Some tests also light LEDs, move motors, ... in a pattern for a person to
check (`[look]` lines in the report say what should be visible); the pass /
fail result does not depend on them.

## Writing a hardware test

Add `components/<name>/hardware_test/<name>_hardware_test.cpp`:

```cpp
#include <doctest/doctest.h>

#include "neopixel.hpp"

TEST_CASE("a local Neopixel can be shown and destroyed repeatedly") {
  // ... CHECK / REQUIRE as in a host test
}
```

and, when the test needs pins or other wiring, a
`components/<name>/hardware_test/Kconfig` with its settings in a menu named
after the component; their defaults should match a common board, and a file
in [boards/](boards/) should list them for each board people test on.

- If the tests use a component the tested one does not depend on (e.g. the
  `led_strip` tests drive the strip with `rmt`), list it in
  `components/<name>/hardware_test/requires.txt`, one name per line (`#`
  starts a comment). Do not add `REQUIRES` to `main/CMakeLists.txt`: see the
  comment there.
- Components that need packages from the ESP component registry (e.g.
  `camera`, on `espressif/esp_video`) build with the component manager on:
  the app then only adds the espp components the tests need (the tested ones,
  their `requires.txt`, and the `espp/<name>` dependencies in each one's
  `idf_component.yml`, recursively), so those manifests must list every espp
  component the code uses.
- A component whose manifest limits its `targets` (e.g. `camera`, ESP32-P4
  only) is only built for those targets; CI builds the tests for the ESP32-S3
  and, for the components that do not build for it, for the ESP32-P4
  ([components_for_target.sh](components_for_target.sh)).
- No `main()`: the app's `main/main.cpp` runs every registered test case, then
  prints `ESPP_HARDWARE_TESTS: PASS` or `ESPP_HARDWARE_TESTS: FAIL`.
- Test what needs the hardware: lifetimes (create / use / destroy in a loop,
  checking the free heap), timing (a blocking call takes as long as the
  transfer), errors (a bad pin is refused cleanly), several instances at once.
  Logic that does not need the hardware belongs in a host test.
- Test cases run in one boot, in file and declaration order; leave the
  hardware as you found it (LEDs off, motors stopped, ...) and do not depend on
  what an earlier test case did.
- A test case that needs optional wiring (e.g. a second LED strip) should check
  its setting and return with a `MESSAGE` saying it was skipped.
