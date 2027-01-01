// Host tests for espp::Tt21100: reports with any number of fingers.
//
//   ./run_host_tests.sh tt21100

#include <algorithm>
#include <system_error>
#include <vector>

#include <doctest/doctest.h>

#include "tt21100.hpp"

namespace {
// The chip has one report at a time. It starts with its length, which can be read
// before the rest of it.
struct Chip {
  std::vector<uint8_t> report;
  void touch(int fingers) {
    report.assign(7 + 10 * fingers, 0);
    report[0] = static_cast<uint8_t>(report.size());
    report[2] = 1;
    report[5] = static_cast<uint8_t>(fingers);
    for (int i = 0; i < fingers; i++) {
      report[7 + 10 * i + 2] = static_cast<uint8_t>(10 + i); // x
      report[7 + 10 * i + 4] = static_cast<uint8_t>(20 + i); // y
    }
  }
  void button(bool pressed) {
    report.assign(14, 0);
    report[0] = 14;
    report[2] = 3;
    report[5] = pressed;
  }
  void read(uint8_t *data, size_t length) const {
    std::fill_n(data, length, uint8_t{0});
    std::copy_n(report.begin(), std::min(length, report.size()), data);
  }
};
} // namespace

TEST_CASE("any number of fingers is a touch, and none is the end of it") {
  Chip chip;
  chip.report = {2, 0};
  espp::Tt21100 touch({.read =
                           [&](uint8_t, uint8_t *d, size_t n) {
                             chip.read(d, n);
                             return true;
                           },
                       .log_level = espp::Logger::Verbosity::NONE});
  std::error_code ec;
  CHECK(!touch.update(ec)); // there is nothing new
  for (int fingers : {1, 2, 3, 4, 5, 7, 10, 3, 0, 1}) {
    chip.touch(fingers);
    CHECK(touch.update(ec));
    const auto state = touch.touch_state();
    REQUIRE(state.num_touch_points == std::min(fingers, 5)); // it keeps five
    for (int i = 0; i < state.num_touch_points; i++) {
      CHECK(state.points[i].x == 10 + i);
      CHECK(state.points[i].y == 20 + i);
    }
  }
  // the home button leaves the touch as it is, and the other way round
  chip.button(true);
  CHECK(touch.update(ec));
  CHECK(touch.get_home_button_state());
  CHECK(touch.get_num_touch_points() == 1);
  chip.touch(0);
  CHECK(touch.update(ec));
  CHECK(touch.get_home_button_state());
  chip.button(false);
  CHECK(touch.update(ec));
  CHECK(!touch.get_home_button_state());
  // a report that says more fingers than it has
  chip.touch(1);
  chip.report[5] = 4;
  CHECK(touch.update(ec));
  CHECK(touch.get_num_touch_points() == 1);
}
