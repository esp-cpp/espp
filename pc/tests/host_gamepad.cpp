// Host test and example for espp::HostGamepad, built against the installed
// espp library: lists the controllers this computer can read, and opens one if
// there is one. CI machines have no controller, so the test checks only what
// holds either way: with none (or an unknown one) asked for, nothing opens, the
// state stays released and centred, and poll() reports no change. With a
// controller plugged in (and, on Linux, permission to read /dev/input), run it
// by hand to watch its state for a few seconds.
#include <chrono>
#include <cstdio>
#include <thread>

#include "espp.hpp"

using namespace std::chrono_literals;

int main() {
  int failures = 0;
  auto check = [&](bool ok, const char *what) {
    if (!ok) {
      std::printf("FAIL: %s\n", what);
      failures++;
    }
  };

  // a controller nobody has: nothing opens, and the state is idle
  {
    espp::HostGamepad none({.device = "no-such-controller-0f3c"});
    check(!none.connected(), "an unknown controller does not open");
    check(!none.device().has_value(), "no device without a controller");
    check(!none.poll(), "poll() with no controller changes nothing");
    check(none.state() == espp::GamepadState{}, "the state is idle without a controller");
  }

  //! [host gamepad example]
  auto devices = espp::HostGamepad::list();
  std::printf("%zu controller(s):\n", devices.size());
  for (const auto &d : devices) {
    std::printf("  %s  %s (%s)\n", d.id.c_str(), d.name.c_str(), d.gamepad ? "gamepad" : "joystick");
  }

  espp::HostGamepad pad({.device = "", // the first one found; or an id, or part of a name
                         .log_level = espp::Logger::Verbosity::INFO});
  // a stick for driving: dead zone and calibration from espp::Joystick
  espp::Joystick stick({.x_calibration = {.center = 0.0f, .minimum = -1.0f, .maximum = 1.0f},
                        .y_calibration = {.center = 0.0f, .minimum = -1.0f, .maximum = 1.0f},
                        .type = espp::Joystick::Type::CIRCULAR,
                        .center_deadzone_radius = 0.1f,
                        .range_deadzone = 0.05f});
  const auto end = std::chrono::steady_clock::now() + (pad.connected() ? 5s : 0s);
  while (std::chrono::steady_clock::now() < end) {
    if (pad.poll()) {
      using A = espp::GamepadState::Axis;
      const auto s = pad.state();
      const float max = espp::GamepadState::AXIS_MAX;
      // forward is up on the stick, which is negative Y
      stick.update(s.axis(A::LeftX) / max, -s.axis(A::LeftY) / max);
      std::printf("stick %+.2f %+.2f  south %d\n", stick.x(), stick.y(),
                  s.pressed(espp::GamepadState::Button::South));
    }
    std::this_thread::sleep_for(10ms);
  }
  //! [host gamepad example]

  if (failures == 0) {
    std::printf("host_gamepad: PASS\n");
  }
  return failures == 0 ? 0 : 1;
}
