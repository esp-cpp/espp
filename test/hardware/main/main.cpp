// Runs the doctest test cases linked into this app (the hardware_test/ files of
// the components in ESPP_HARDWARE_TESTS) on a real board, then prints one
// result line that run_on_hardware.sh (or a person watching the serial port)
// waits for:
//   ESPP_HARDWARE_TESTS: PASS   or   ESPP_HARDWARE_TESTS: FAIL
#define DOCTEST_CONFIG_IMPLEMENT
#include <doctest/doctest.h>

#include <cstdio>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

extern "C" void app_main(void) {
  // let the host open the serial port before the report starts
  vTaskDelay(pdMS_TO_TICKS(CONFIG_ESPP_HARDWARE_TESTS_START_DELAY_MS));
  // no test cases means the tests were not linked in: fail rather than pass
  const auto registered = doctest::detail::getRegisteredTests().size();
  doctest::Context context;
  context.setOption("no-colors", true);
  const int result = context.run();
  const bool pass = result == 0 && registered > 0;
  if (registered == 0) {
    std::printf("no test cases are registered\n");
  }
  std::printf("ESPP_HARDWARE_TESTS: %s\n", pass ? "PASS" : "FAIL");
  std::fflush(stdout);
  while (true) {
    vTaskDelay(pdMS_TO_TICKS(1000));
  }
}
