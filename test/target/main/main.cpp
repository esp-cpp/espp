// Runs the doctest test cases linked into this app (the target_test/ files of
// the components in ESPP_TARGET_TESTS), then prints one result line that
// run_in_qemu.sh (or a person watching the serial port) waits for:
//   ESPP_TARGET_TESTS: PASS   or   ESPP_TARGET_TESTS: FAIL
#define DOCTEST_CONFIG_IMPLEMENT
#include <doctest/doctest.h>

#include <cstdio>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

extern "C" void app_main(void) {
  // no test cases means the tests were not linked in: fail rather than pass
  const auto registered = doctest::detail::getRegisteredTests().size();
  doctest::Context context;
  context.setOption("no-colors", true);
  const int result = context.run();
  const bool pass = result == 0 && registered > 0;
  if (registered == 0) {
    std::printf("no test cases are registered\n");
  }
  std::printf("ESPP_TARGET_TESTS: %s\n", pass ? "PASS" : "FAIL");
  std::fflush(stdout);
  while (true) {
    vTaskDelay(pdMS_TO_TICKS(1000));
  }
}
