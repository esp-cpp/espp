// Hardware tests of espp::Neopixel: a single Neopixel and (optionally) an array,
// wired as set in components/neopixel/hardware_test/Kconfig (defaults: a QtPy
// ESP32-S3's on-board LED and a 5x5 Neopixel BFF on A3). See
// test/hardware/README.md.
#include <doctest/doctest.h>

#include <chrono>
#include <cstdio>
#include <thread>

#include <esp_heap_caps.h>
#include <esp_timer.h>

#include "neopixel.hpp"

using namespace std::chrono_literals;

namespace {

espp::Neopixel::Config single_config() {
  return {.data_gpio = CONFIG_ESPP_HW_TEST_NEOPIXEL_GPIO,
          .power_gpio = CONFIG_ESPP_HW_TEST_NEOPIXEL_POWER_GPIO};
}

// a Kconfig bool set to n is not defined at all, so it cannot be used in an
// expression directly
#if defined(CONFIG_ESPP_HW_TEST_NEOPIXEL_SHOW_PATTERNS)
constexpr bool kShowPatterns = true;
#else
constexpr bool kShowPatterns = false;
#endif

constexpr bool kHasArray = CONFIG_ESPP_HW_TEST_NEOPIXEL_ARRAY_GPIO >= 0;

espp::Neopixel::Config array_config() {
  return {.data_gpio = CONFIG_ESPP_HW_TEST_NEOPIXEL_ARRAY_GPIO,
          .num_leds = CONFIG_ESPP_HW_TEST_NEOPIXEL_ARRAY_NUM_LEDS};
}

size_t free_heap() { return heap_caps_get_free_size(MALLOC_CAP_DEFAULT); }

// The time a WS2812 frame takes on the wire with the component's encoding:
// 24 bits of 1.2 us per LED, then the 50 us reset code.
int64_t frame_us(size_t num_leds) { return static_cast<int64_t>(num_leds) * 24 * 12 / 10 + 50; }

// How long show() takes, in microseconds.
int64_t time_show(espp::Neopixel &leds) {
  const int64_t start = esp_timer_get_time();
  REQUIRE(leds.show());
  return esp_timer_get_time() - start;
}

void pattern(const char *what) {
  if (kShowPatterns) {
    std::printf("  [look] %s\n", what);
    std::fflush(stdout);
  }
}

void hold() {
  if (kShowPatterns)
    std::this_thread::sleep_for(500ms);
}

// The scenario of https://github.com/esp-cpp/espp/issues/990: a short-lived
// local Neopixel, e.g. to turn the LED off at startup.
void turn_off(const espp::Neopixel::Config &config) {
  espp::Neopixel leds(config);
  leds.set_all(espp::Rgb(0.0f, 0.0f, 0.0f));
  REQUIRE(leds.show());
}

} // namespace

TEST_CASE("a local Neopixel can be shown and destroyed repeatedly without leaking (#990)") {
  // the first one may allocate driver state that stays (e.g. the RMT group)
  turn_off(single_config());
  const size_t before = free_heap();
  for (int i = 0; i < 50; i++) {
    turn_off(single_config());
  }
  const size_t after = free_heap();
  MESSAGE("free heap before " << before << " B, after 50 more: " << after << " B");
  CHECK(after + 256 >= before);
}

TEST_CASE("show() returns only once the frame has been sent") {
  espp::Neopixel led(single_config());
  led.set_all(espp::Rgb(0.0f, 0.0f, 0.0f));
  time_show(led); // warm up
  const int64_t took = time_show(led);
  MESSAGE("show() of 1 LED took " << took << " us; the frame is " << frame_us(1) << " us");
  CHECK(took >= frame_us(1) * 9 / 10);
}

TEST_CASE("the single Neopixel shows red, green, blue, then off") {
  espp::Neopixel led(single_config());
  CHECK(led.num_leds() == 1);
  const struct {
    espp::Rgb color;
    const char *name;
  } steps[] = {{espp::Rgb(1.0f, 0.0f, 0.0f), "single LED: red"},
               {espp::Rgb(0.0f, 1.0f, 0.0f), "single LED: green"},
               {espp::Rgb(0.0f, 0.0f, 1.0f), "single LED: blue"},
               {espp::Rgb(0.0f, 0.0f, 0.0f), "single LED: off"}};
  for (const auto &step : steps) {
    led.set_color(step.color);
    pattern(step.name);
    CHECK(led.show());
    hold();
  }
}

TEST_CASE("a Neopixel array: every LED can be set, and show() waits for the whole frame") {
  if (!kHasArray) {
    MESSAGE("no array configured (CONFIG_ESPP_HW_TEST_NEOPIXEL_ARRAY_GPIO = -1): skipped");
    return;
  }
  constexpr size_t n = CONFIG_ESPP_HW_TEST_NEOPIXEL_ARRAY_NUM_LEDS;
  espp::Neopixel leds(array_config());
  CHECK(leds.num_leds() == n);

  // a rainbow across the array, the first LED white so the start is visible
  for (size_t i = 0; i < n; i++) {
    leds.set_color(espp::Hsv(360.0f * i / n, 1.0f, 0.2f), i);
  }
  leds.set_color(espp::Rgb(0.2f, 0.2f, 0.2f), 0);
  pattern("array: the first LED white, then a rainbow along the rest");
  time_show(leds); // warm up
  const int64_t took = time_show(leds);
  MESSAGE("show() of " << n << " LEDs took " << took << " us; the frame is " << frame_us(n)
                       << " us");
  CHECK(took >= frame_us(n) * 9 / 10);
  hold();

  // out-of-range indexes are ignored
  leds.set_color(espp::Rgb(1.0f, 1.0f, 1.0f), n);
  CHECK(leds.show());

  // each LED lit in turn (fast): exercises back-to-back frames
  pattern("array: one LED runs along the array");
  for (size_t i = 0; i < n; i++) {
    leds.set_all(espp::Rgb(0.0f, 0.0f, 0.0f));
    leds.set_color(espp::Rgb(0.0f, 0.0f, 0.3f), i);
    REQUIRE(leds.show());
    if (kShowPatterns)
      std::this_thread::sleep_for(40ms);
  }
  leds.set_all(espp::Rgb(0.0f, 0.0f, 0.0f));
  pattern("array: off");
  CHECK(leds.show());
}

TEST_CASE("a local Neopixel array can be shown and destroyed repeatedly without leaking") {
  if (!kHasArray) {
    MESSAGE("no array configured: skipped");
    return;
  }
  turn_off(array_config());
  const size_t before = free_heap();
  for (int i = 0; i < 50; i++) {
    turn_off(array_config());
  }
  const size_t after = free_heap();
  MESSAGE("free heap before " << before << " B, after 50 more: " << after << " B");
  CHECK(after + 256 >= before);
}

TEST_CASE("a single Neopixel and an array can be driven at the same time") {
  if (!kHasArray) {
    MESSAGE("no array configured: skipped");
    return;
  }
  espp::Neopixel led(single_config());
  espp::Neopixel leds(array_config());
  led.set_color(espp::Rgb(0.0f, 0.3f, 0.0f));
  leds.set_all(espp::Rgb(0.0f, 0.3f, 0.0f));
  pattern("single LED and array: all green");
  CHECK(led.show());
  CHECK(leds.show());
  hold();
  led.set_all(espp::Rgb(0.0f, 0.0f, 0.0f));
  leds.set_all(espp::Rgb(0.0f, 0.0f, 0.0f));
  pattern("single LED and array: off");
  CHECK(led.show());
  CHECK(leds.show());
}
