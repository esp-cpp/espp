#pragma once

// sdkconfig.h for the host tests (test/CMakeLists.txt puts test/include on
// every test's include path). ESP-IDF generates the real one from the
// project's Kconfig choices; a header that includes it unconditionally, as
// the magnetic encoders do, builds on the host against these values instead:
// each component's Kconfig default, so a host test sees what a default
// firmware build sees. Options a host cannot honour stay undefined (the
// encoders' *_USE_HIGH_RESOLUTION_TIMER: there is no esp_timer on a host).
//
// Add an option here when a host-tested header needs it, with its Kconfig
// default; the tests that use it check the value still matches the Kconfig
// (e.g. components/as5600/test).

// components/as5600/Kconfig
#define CONFIG_AS5600_MIN_DIFF 2

// components/mt6701/Kconfig
#define CONFIG_MT6701_MIN_DIFF 2
