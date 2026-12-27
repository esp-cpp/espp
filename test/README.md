# Component host tests

Every `components/<name>/test/` directory holds host tests for that component:
programs that build for your computer (no ESP-IDF, no hardware) and check the
component's logic. They run with ctest from the CMake project in this
directory, and CI runs them on Linux, macOS and Windows for every change under
`components/`.

Tests are written with [doctest](https://github.com/doctest/doctest)
(`external/doctest`). Each `TEST_CASE` names one behaviour of the component,
so a component's tests also show how to use it and what to expect from it.

Tests that need ESP-IDF itself (NVS on a flash partition, FreeRTOS, a driver)
are target tests instead: `components/<name>/target_test/`, run on an ESP32 in
QEMU. See [target/README.md](target/README.md).

Tests that need a real board with the hardware attached (an LED strip, a
motor, a display...) are hardware tests: `components/<name>/hardware_test/`,
run on the board with `test/hardware/run_on_hardware.sh`. See
[hardware/README.md](hardware/README.md).

## Running them

From the repository root, the simplest way runs everything (C++, the web
tools' node tests and the python package tests):

```
./run_host_tests.sh               # everything
./run_host_tests.sh stream_frame  # tests whose name matches
```

Or drive CMake and ctest yourself:

```
cmake -S test -B build/test
cmake --build build/test -j
ctest --test-dir build/test --output-on-failure      # everything
ctest --test-dir build/test -L stream_frame          # one component
ctest --test-dir build/test -L doctest               # only doctest-based tests
```

A doctest binary also runs on its own, with doctest's options:

```
build/test/components_stream_frame_test/stream_frame_host_test -s              # show every check
build/test/components_stream_frame_test/stream_frame_host_test -tc="*resync*"  # matching cases
build/test/components_stream_frame_test/stream_frame_host_test --help
```

The submodules the tests need:

```
git submodule update --init components/format/detail/fmt \
  components/serialization/detail/alpaca components/hid-rp/detail/hid-rp \
  components/state_machine/detail/magic_enum components/gltf/detail/cgltf \
  external/doctest
```

## Writing a test

1. Put the test in `components/<name>/test/<name>_host_test.cpp`:

   ```cpp
   #include <doctest/doctest.h>

   #include "stream_frame.hpp"

   namespace sf = espp::stream_frame;

   TEST_CASE("a frame round-trips through the parser") {
     const auto frame = sf::build_frame(/*reply=*/false, /*module=*/1, /*type=*/2);
     sf::StreamParser parser;
     const auto frames = parser.feed(frame);
     REQUIRE(frames.size() == 1); // stops this test case if it fails
     CHECK(frames[0].module == 1); // reports and carries on
     CHECK(frames[0].type == 2);
   }
   ```

   No `main()`: doctest provides it.

2. Declare it in `components/<name>/test/CMakeLists.txt`:

   ```cmake
   espp_add_component_test(stream_frame_host_test DOCTEST SOURCES stream_frame_host_test.cpp)
   ```

   `espp_add_component_test()` (in [EsppTest.cmake](EsppTest.cmake)) builds
   the test with every component's `include/` on the path and logger and task
   linked, runs it from its directory (so it can read fixtures by relative
   path), and labels it with the component's name. It also takes `INCLUDES`,
   `LIBS`, `LABELS`, `ARGS` and `TIMEOUT`.

3. Run `./run_host_tests.sh <name>`.

Some habits that make tests read well and fail usefully:

- Name each `TEST_CASE` after the behaviour it checks, as a sentence.
- Use `SUBCASE` for variations that share setup: each runs separately.
- One comparison per `CHECK`, so a failure prints both values
  (`CHECK(a == b)`, not `CHECK(a == b && c == d)`).
- `REQUIRE` before indexing into a result whose size you just checked.

## Testing a driver with a fake I2C bus

Drivers built on `espp::BasePeripheral` take their bus as callbacks, so a test
can hand them `espp::test::FakeI2cBus` ([include/fake_i2c_bus.hpp](include/fake_i2c_bus.hpp))
instead of a real I2C peripheral. Each fake device is a register map: set what
the driver should read, then check what it wrote and how it talked to the bus.

```cpp
#include <doctest/doctest.h>

#include "fake_i2c_bus.hpp"
#include "ina226.hpp"

TEST_CASE("bus voltage is 1.25 mV per LSB") {
  espp::test::FakeI2cBus bus;
  auto &dev = bus.add_device(0x40);
  dev.set_u16(0xFE, 0x5449); // manufacturer id
  dev.set_u16(0xFF, 0x2260); // die id
  dev.set_u16(0x02, 9600);   // bus voltage register
  espp::Ina226 ina({.write = bus.write_fn(), .read_register = bus.read_register_fn()});
  std::error_code ec;
  CHECK(ina.bus_voltage_volts(ec) == doctest::Approx(12.0f));
  CHECK(dev.u16(0x05) == 51); // the calibration it programmed
}
```

`on_read` / `on_write` hooks model device behaviour (a flag that clears when
read, a reset bit), `fail_next()` makes transfers fail like a NACK, and
`transactions()` lists every call the driver made.
[components/ina226/test](../components/ina226/test) is a complete example.

## Golden vectors shared with a web app

A protocol that a web app speaks too keeps one file of golden vectors next to
its C++ test, `<protocol>_vectors.txt`, one message per line:

```text
name <TAB> h2d|d2h <TAB> type (hex) <TAB> payload (hex) <TAB> value (JSON)
```

The JSON is the value as the web app's JS codec represents it. The C++ test
builds the catalogue from the protocol's encoders and checks the committed file
still matches it; a skipped test case rewrites it after a deliberate protocol
change. The web app's node test decodes each d2h payload to its JSON and
encodes each h2d JSON to its payload, so the two codecs cannot drift apart
unnoticed. `test/include/golden_vectors.hpp` has the pieces:

```cpp
#include "golden_vectors.hpp"

std::vector<espp::test::GoldenVector> my_vectors() {
  return {{"get_info", false, 0x01, {}, "{}"},
          {"ok", true, 0x83, encode_ok(0x01), "{\"requestType\":1}"}};
}
TEST_CASE("the committed vectors file matches this codec") {
  espp::test::check_vectors_file("my_vectors.txt", my_vectors());
}
TEST_CASE("generate the vectors file" * doctest::skip()) {
  espp::test::write_vectors_file("my_vectors.txt", "my protocol's golden vectors", my_vectors());
}
```

Regenerate a file from the test's directory (ctest runs it there):
`<build>/<test binary> --no-skip -tc="generate the vectors file"`.
[components/system/test](../components/system/test) and
[components/monitor/test](../components/monitor/test), read by
`components/system/web/test/system_codec_test.js`, are complete examples.

## Headers that include sdkconfig.h

ESP-IDF generates `sdkconfig.h` from the project's Kconfig choices. A header
that includes it unconditionally (the magnetic encoders do, for their
`*_MIN_DIFF` options) builds on the host against
[include/sdkconfig.h](include/sdkconfig.h), which holds each needed option's
Kconfig default, so a host test sees what a default firmware build sees.
Options a host cannot honour stay undefined (there is no `esp_timer`, so the
encoders run on `espp::Timer`). Add an option there, with its Kconfig default,
when a host-tested header needs it; the tests that use it check the value still
matches the component's Kconfig with
[include/kconfig_default.hpp](include/kconfig_default.hpp) (see
[components/as5600/test](../components/as5600/test)).

## A test with its own main()

A test that needs command-line options of its own declares
`DOCTEST_CUSTOM_MAIN` instead of `DOCTEST`, defines `DOCTEST_CONFIG_IMPLEMENT`
before including doctest, and runs a `doctest::Context` from its `main()`.
[components/desktop/test](../components/desktop/test) does that: its
`--gen [path]` option rewrites the golden-vector fixture it shares with the
web app, and a path argument picks the fixture to check.

## Standalone tests

A test directory without a `CMakeLists.txt` is still picked up: each `*.cpp`
in it is registered as a standalone program with its own `main()` (exit 0 =
pass), labelled `legacy`. Every existing test uses doctest; write new ones
that way.
